#!/usr/bin/env python3
"""Record and replay measured robot poses and gripper steps in Gazebo."""

import json
import math
import os
from pathlib import Path
from queue import Empty, Queue
from tempfile import NamedTemporaryFile
from threading import Event, Thread
import time
import tkinter as tk
from tkinter import filedialog, ttk

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import AttachedCollisionObject, MoveItErrorCodes, PlanningSceneComponents, RobotState
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectoryPoint

from kup_yaklas import (Approach, CUBE_ID, JAW_NAMES, JOINTS, TABLE_ID, cube_target, gazebo_cube_pose,
                        on_table, set_cube_pose, tabletop_height)


LABELS = {"plan": "Planlı poz", "linear": "Düz hat pozu", "open": "Çeneyi aç",
          "close": "Boş çeneyi kapat · 4 mm", "cube": "Küpü kavra · 30 mm", "jaw": "Çene açıklığı"}


def opening_to_travel(opening_mm):
    if type(opening_mm) not in (int, float) or not 4 <= opening_mm <= 44:
        raise ValueError("Çene açıklığı 4 ile 44 mm arasında olmalı.")
    return (44 - opening_mm) / 2000


def jaw_title(row):
    title = f"Çene {row['opening_mm']:g} mm"
    return title + " · parçayı tut" if row["hold_part"] else title


def jaw_duration(current_travel, target_travel):
    # Keep the cubic trajectory's peak speed below the 0.01 m/s joint limit.
    return max(0.28, 1.5 * abs(target_travel - current_travel) / 0.009)


def intersects_closing_zone(tool, cube):
    target, _ = cube_target(cube, True)
    position = tool.position
    horizontal = math.dist((position.x, position.y), target[:2])
    return horizontal <= 0.02 and -0.025 <= position.z - target[2] <= 0.010


def program_steps(document):
    if not isinstance(document, dict) or document.get("version") != 1 or document.get("joints") != list(JOINTS):
        raise ValueError("Dosya bu robotun öğretme programı biçiminde değil.")
    rows = document.get("steps")
    if not isinstance(rows, list):
        raise ValueError("Programın adım listesi eksik.")
    for row in rows:
        if not isinstance(row, dict) or row.get("kind") not in LABELS or not isinstance(row.get("label"), str):
            raise ValueError("Programda geçersiz bir adım var.")
        if not 0 < len(row["label"]) <= 48:
            raise ValueError("Adım adı 1–48 karakter olmalı.")
        if row["kind"] == "jaw":
            opening_to_travel(row.get("opening_mm"))
            if type(row.get("hold_part")) is not bool:
                raise ValueError("Çene adımında parça tutma seçimi eksik.")
        if row["kind"] in ("plan", "linear"):
            values = row.get("positions")
            if not isinstance(values, list) or len(values) != len(JOINTS) or any(
                type(value) not in (int, float) or not math.isfinite(value) or abs(value) > math.pi for value in values
            ):
                raise ValueError("Poz adımı geçersiz eklem açısı içeriyor.")
    return rows


def save_program(path, rows):
    document = {"version": 1, "joints": list(JOINTS), "steps": rows}
    program_steps(document)
    temporary = None
    try:
        with NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as stream:
            temporary = Path(stream.name)
            json.dump(document, stream, ensure_ascii=False, indent=2, allow_nan=False)
            stream.write("\n")
        os.replace(temporary, path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


class TeachingRobot(Approach):
    def __init__(self, stop, report_gap):
        super().__init__()
        self.stop = stop
        self.velocities = {}
        self.report_gap = report_gap
        self.last_gap_report = 0.0
        self.arm_action = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        self.jaw_action = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")

    def joints(self, msg):
        super().joints(msg)
        self.velocities = dict(zip(msg.name, msg.velocity))
        now = time.monotonic()
        if now - self.last_gap_report >= 0.08 and all(name in self.measured for name in JAW_NAMES):
            gap = 44 - 1000 * sum(self.measured[name] for name in JAW_NAMES)
            if math.isfinite(gap):
                self.report_gap(gap)
                self.last_gap_report = now

    def check_stop(self):
        if self.stop.is_set():
            raise RuntimeError("Program durduruldu.")

    def planning_mode(self):
        if "servo_node" in self.get_node_names():
            raise RuntimeError("Öğretme sırasında Servo'yu kapat ve MoveIt'i mode:=plan ile başlat.")
        response = self.call(GetParameters, "/move_group/get_parameters",
                             GetParameters.Request(names=["allow_trajectory_execution"]))
        if not response.values or not response.values[0].bool_value:
            raise RuntimeError("MoveIt planlama ve çalıştırma modunda olmalı.")

    def stopped_state(self):
        for _ in range(8):
            rclpy.spin_once(self, timeout_sec=0.0)
        self.measured.clear()
        state = self.robot_state()
        velocities = [self.velocities.get(name, math.inf) for name in JOINTS]
        if any(not math.isfinite(value) or abs(value) > 0.015 for value in velocities):
            raise RuntimeError("Kol hâlâ hareket ediyor. Durduktan sonra tekrar dene.")
        return state

    def capture(self):
        state = self.stopped_state()
        measured = dict(zip(state.joint_state.name, state.joint_state.position))
        return [measured[name] for name in JOINTS]

    def action(self, client, goal, timeout):
        self.check_stop()
        if not client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("Hareket kontrolcüsü hazır değil.")
        self.check_stop()
        handle = self.wait(client.send_goal_async(goal), 8.0, "Hareket isteği")
        if not handle.accepted:
            raise RuntimeError("Hareket isteği reddedildi.")
        future = handle.get_result_async()
        deadline = time.monotonic() + timeout
        while not future.done() and not self.stop.is_set() and time.monotonic() < deadline:
            rclpy.spin_until_future_complete(self, future, timeout_sec=0.1)
        if not future.done():
            self.wait(handle.cancel_goal_async(), 5.0, "İptal isteği")
            self.wait(future, 5.0, "Hareketin durması")
            self.check_stop()
            raise RuntimeError("Hareket zamanında tamamlanmadı ve iptal edildi.")
        result = self.wait(future, 0.1, "Hareket sonucu")
        self.check_stop()
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            detail = getattr(result.result, "error_string", "") or f"ROS durumu {result.status}"
            raise RuntimeError(f"Hareket tamamlanmadı. {detail}")
        return result.result

    def scene_items(self):
        return self.scene(PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
                          | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)

    @staticmethod
    def held_cube(scene):
        return next((item.object for item in scene.robot_state.attached_collision_objects
                     if item.link_name == "tool0" and item.object.id == CUBE_ID), None)

    def move_pose(self, row):
        state = self.stopped_state()
        current = dict(zip(state.joint_state.name, state.joint_state.position))
        if max(abs(current[name] - value) for name, value in zip(JOINTS, row["positions"])) <= 0.002:
            return
        wanted = RobotState(is_diff=True)
        wanted.joint_state.name = list(JOINTS)
        wanted.joint_state.position = row["positions"]
        desired = self.pose(wanted)
        xyz = (desired.position.x, desired.position.y, desired.position.z)
        if row["kind"] == "linear":
            trajectory = self.cartesian(state, desired, xyz, "Öğretilen düz hat")
            result = trajectory.joint_trajectory
            end = dict(zip(result.joint_names, result.points[-1].positions))
            if max(abs(end[name] - value) for name, value in zip(JOINTS, row["positions"])) > 0.04:
                raise RuntimeError("Düz hat, kaydedilen eklem duruşuna ulaşmıyor.")
        else:
            trajectory = self.free_plan(state, dict(zip(JOINTS, row["positions"])))
        held = self.held_cube(self.scene_items())
        goal = ExecuteTrajectory.Goal(trajectory=trajectory, controller_names=["arm_controller"])
        result = self.action(self.arm_action, goal, 100.0)
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"MoveIt hareketi tamamlamadı (kod {result.error_code.val}).")
        actual = self.capture()
        if max(abs(a - b) for a, b in zip(actual, row["positions"])) > 0.055:
            raise RuntimeError("Ölçülen eklemler kaydedilen poza ulaşmadı.")
        if held is not None:
            center, _ = gazebo_cube_pose()
            tip = self.pose(self.robot_state()).position
            if math.dist(center, (tip.x, tip.y, tip.z)) > 0.035:
                self.set_cube_in_world(held, gazebo_cube_pose())
                raise RuntimeError("Gazebo'da küp çeneyi takip etmedi. Sıra durduruldu.")

    def grip(self, travel, tolerance):
        self.robot_state()
        duration = round(jaw_duration(self.measured["left_jaw"], travel) * 1e9)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ["left_jaw"]
        point = JointTrajectoryPoint(positions=[travel], velocities=[0.0])
        point.time_from_start.sec, point.time_from_start.nanosec = divmod(duration, 1_000_000_000)
        goal.trajectory.points = [point]
        goal.goal_tolerance = [JointTolerance(name="left_jaw", position=tolerance)]
        result = self.action(self.jaw_action, goal, 25.0)
        if result.error_code != 0:
            raise RuntimeError(f"Çene hedefi tamamlanmadı (kod {result.error_code}).")
        self.measured.clear()
        self.robot_state()
        return 0.044 - sum(self.measured[jaw] for jaw in JAW_NAMES)

    def grip_cube(self, opening_mm=None):
        table, cube = self.world_objects()
        measurement = gazebo_cube_pose()
        cube = set_cube_pose(cube, measurement)
        target, width = cube_target(cube, True)
        tip = self.pose(self.stopped_state())
        if math.dist((tip.position.x, tip.position.y, tip.position.z), target) > 0.005:
            raise RuntimeError(f"Kavrama için TCP hedefi [{target[0]:.3f}, {target[1]:.3f}, {target[2]:.3f}] m. "
                               f"Ölçülen [{tip.position.x:.3f}, {tip.position.y:.3f}, {tip.position.z:.3f}] m.")
        if abs(tip.orientation.w) < 0.999 or max(map(abs, measurement[1])) > 0.08:
            raise RuntimeError("Bu denemede çene aşağı bakmalı ve küp tabla eksenlerine paralel durmalı.")
        if opening_mm is None:
            opening_mm = width * 1000 - 2
        width_mm = width * 1000
        if not width_mm - 4 <= opening_mm <= width_mm - 0.5:
            raise RuntimeError(f"Parça {width_mm:.1f} mm. Temas için hedefi {width_mm - 4:.1f}–{width_mm - 0.5:.1f} mm aralığına ayarla.")
        gap = self.grip(opening_to_travel(opening_mm), 0.0025)
        if abs(gap - width) > 0.003:
            raise RuntimeError("Ölçülen çene açıklığı küpe uymuyor.")
        support = tabletop_height(table) + cube.primitives[0].dimensions[2] / 2 + 0.0005
        geometry = set_cube_pose(cube, gazebo_cube_pose(), support)
        self.apply_scene(attachment=AttachedCollisionObject(link_name="tool0", object=geometry,
                                                            touch_links=["left_finger", "right_finger"]))
        return gap

    def release_part(self, scene, held, travel):
        table = next((item for item in scene.world.collision_objects if item.id == TABLE_ID), None)
        position, _ = gazebo_cube_pose()
        if table is None or not on_table(table, held, *position[:2]):
            raise RuntimeError("Parçayı bırakmak için çeneyi tablanın üstüne getir.")
        height = tabletop_height(table) + held.primitives[0].dimensions[2] / 2
        if abs(position[2] - height) > 0.012:
            raise RuntimeError("Çeneyi açmadan önce parçayı tablanın hemen üstüne indir.")
        gap = self.grip(travel, 0.0015)
        if gap < held.primitives[0].dimensions[0] + 0.001:
            raise RuntimeError("Çene parçanın serbest kalacağı kadar açılmadı.")
        self.set_cube_in_world(held, gazebo_cube_pose())
        return gap

    def set_jaw_opening(self, opening_mm, hold_part):
        travel = opening_to_travel(opening_mm)
        scene = self.scene_items()
        held = self.held_cube(scene)
        if held is not None:
            width_mm = held.primitives[0].dimensions[0] * 1000
            if hold_part and width_mm - 4 <= opening_mm <= width_mm - 0.5:
                return self.grip(travel, 0.0025)
            if not hold_part and opening_mm >= width_mm + 3:
                return self.release_part(scene, held, travel)
            raise RuntimeError(f"Parça çenede. Bırakmak için ‘Parçayı tut’ seçimini kaldır ve en az {width_mm + 3:.1f} mm gir.")
        if hold_part:
            return self.grip_cube(opening_mm)

        cube = next((item for item in scene.world.collision_objects if item.id == CUBE_ID), None)
        if cube is not None and opening_mm <= cube.primitives[0].dimensions[0] * 1000 + 1:
            if intersects_closing_zone(self.pose(self.stopped_state()), cube):
                raise RuntimeError("Parça çenenin arasında. Kavrama adımı için ‘Parçayı tut’ seçeneğini işaretle.")
        gap = self.grip(travel, 0.0015)
        if abs(gap * 1000 - opening_mm) > 3:
            raise RuntimeError(f"Ölçülen açıklık {gap * 1000:.1f} mm, hedef {opening_mm:g} mm.")
        return gap

    def run_step(self, row):
        self.check_stop()
        kind = row["kind"]
        if kind in ("plan", "linear"):
            self.move_pose(row)
        elif kind == "jaw":
            return self.set_jaw_opening(row["opening_mm"], row["hold_part"])
        elif kind == "open":
            return self.set_jaw_opening(44.0, False)
        elif kind == "cube":
            return self.grip_cube()
        elif kind == "close":
            return self.set_jaw_opening(4.0, False)


class TeachingPanel:
    def __init__(self, root):
        self.root = root
        self.steps = []
        self.stop = Event()
        self.jobs, self.events = Queue(), Queue()
        self.busy = False
        self.active_job = None
        self.closing = False
        self.controls = []
        self.live_controls = []
        self.preview_timer = None
        self.pending_preview = None
        self.last_preview = None
        self.syncing_opening = False
        self.opening_initialized = False
        self.committed_opening = 44.0
        self.status = tk.StringVar(value="RViz’de hedefi sürükle, Plan & Execute ile kolu götür, ardından pozu kaydet.")
        self.label = tk.StringVar()
        self.motion = tk.StringVar(value="Planlı poz")
        self.opening = tk.StringVar(value="44")
        self.slider = tk.DoubleVar(value=44.0)
        self.measured_opening = tk.StringVar(value="Ölçülen — mm")
        self.hold_part = tk.BooleanVar(value=False)
        self.live_jaw = tk.BooleanVar(value=True)
        self.root.title("Robot kolu · Poz öğretme")
        self.root.minsize(720, 468)
        self.layout()
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.bind("<Escape>", lambda _: self.stop_run())
        self.thread = Thread(target=self.worker, name="ros-teaching", daemon=False)
        self.thread.start()
        self.root.after(60, self.pump)

    def button(self, parent, label, command):
        button = ttk.Button(parent, text=label, command=command)
        button.pack(side="left", padx=(0, 6))
        self.controls.append(button)
        return button

    def layout(self):
        panel = ttk.Frame(self.root, padding=16)
        panel.pack(fill="both", expand=True)
        ttk.Label(panel, text="Poz öğretme", font=("DejaVu Sans", 20, "bold")).pack(anchor="w")
        ttk.Label(panel, text="Ölçülen pozları ve seçtiğin çene açıklıklarını sıraya ekle.").pack(anchor="w", pady=(2, 12))
        capture = ttk.Frame(panel)
        capture.pack(fill="x", pady=(0, 6))
        self.controls.append(ttk.Entry(capture, textvariable=self.label, width=18))
        self.controls[-1].pack(side="left", padx=(0, 6))
        ttk.Label(capture, text="Adım adı").pack(side="left", padx=(0, 12))
        mode = ttk.Combobox(capture, textvariable=self.motion, values=("Planlı poz", "Düz hat pozu"), state="readonly", width=13)
        mode.pack(side="left", padx=(0, 6))
        self.controls.append(mode)
        self.button(capture, "Poz kaydet", self.capture)
        grips = ttk.Frame(panel)
        grips.pack(fill="x", pady=(0, 4))
        ttk.Label(grips, text="Hedef çene açıklığı (mm)").pack(side="left", padx=(0, 5))
        spinbox = ttk.Spinbox(grips, textvariable=self.opening, from_=4.0, to=44.0, increment=0.5, width=6,
                              command=self.commit_opening)
        spinbox.bind("<Return>", self.commit_opening)
        spinbox.bind("<FocusOut>", self.commit_opening)
        spinbox.pack(side="left", padx=(0, 8))
        scale = ttk.Scale(grips, from_=4.0, to=44.0, variable=self.slider, command=self.slide_opening)
        scale.pack(side="left", fill="x", expand=True, padx=(0, 10))
        ttk.Label(grips, textvariable=self.measured_opening).pack(side="right")
        self.live_controls.extend((spinbox, scale))

        jaw_commands = ttk.Frame(panel)
        jaw_commands.pack(fill="x", pady=(0, 8))
        live = ttk.Checkbutton(jaw_commands, text="Canlı ayar", variable=self.live_jaw,
                               command=self.live_changed)
        live.pack(side="left", padx=(0, 8))
        self.live_controls.append(live)
        hold = ttk.Checkbutton(jaw_commands, text="Parçayı tut", variable=self.hold_part)
        hold.pack(side="left", padx=(0, 8))
        self.live_controls.append(hold)
        self.button(jaw_commands, "Uygula", self.apply_opening)
        self.button(jaw_commands, "Açıklığı kaydet", self.add_jaw)

        listing = ttk.Frame(panel)
        listing.pack(fill="both", expand=True)
        self.listing = tk.Listbox(listing, height=9, activestyle="dotbox", exportselection=False)
        scroll = ttk.Scrollbar(listing, command=self.listing.yview)
        self.listing.configure(yscrollcommand=scroll.set)
        self.listing.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")

        commands = ttk.Frame(panel)
        commands.pack(fill="x", pady=(10, 6))
        self.button(commands, "Seçileni sil", self.remove)
        self.button(commands, "Dosyaya kaydet", self.save)
        self.button(commands, "Dosya aç", self.load)
        self.play_button = self.button(commands, "Sırayı oynat", self.play)
        self.stop_button = ttk.Button(commands, text="Durdur · Esc", command=self.stop_run, state="disabled")
        self.stop_button.pack(side="left")
        ttk.Label(panel, textvariable=self.status, wraplength=684).pack(anchor="w", pady=(5, 0))

    def make_row(self, kind):
        name = self.label.get().strip() or LABELS[kind]
        return {"kind": kind, "label": name[:48]}

    def capture(self):
        kind = "linear" if self.motion.get() == "Düz hat pozu" else "plan"
        self.submit("capture", self.make_row(kind), "Gazebo konumu okunuyor…")

    def read_opening(self):
        try:
            opening_mm = float(self.opening.get().strip().replace(",", "."))
            opening_to_travel(opening_mm)
            return opening_mm
        except ValueError:
            self.status.set("4 ile 44 mm arasında bir açıklık gir.")
            return None

    def add_jaw(self):
        opening_mm = self.read_opening()
        if opening_mm is None:
            return
        row = self.make_row("jaw")
        row.update(opening_mm=opening_mm, hold_part=self.hold_part.get())
        if not self.label.get().strip():
            row["label"] = jaw_title(row)
        self.append(row)

    def slide_opening(self, value):
        if self.syncing_opening or self.closing:
            return
        opening_mm = round(float(value) * 2) / 2
        self.opening.set(f"{opening_mm:g}")
        self.opening_changed(opening_mm)

    def commit_opening(self, _event=None):
        if self.closing or self.syncing_opening:
            return
        opening_mm = self.read_opening()
        if opening_mm is None:
            return
        self.sync_slider(opening_mm)
        self.opening_changed(opening_mm)

    def sync_slider(self, opening_mm):
        self.syncing_opening = True
        try:
            self.slider.set(opening_mm)
        finally:
            self.syncing_opening = False

    def opening_changed(self, opening_mm):
        self.opening_initialized = True
        if self.committed_opening != opening_mm:
            self.committed_opening = opening_mm
            self.schedule_preview(opening_mm)

    def clear_preview(self):
        if self.preview_timer is not None:
            self.root.after_cancel(self.preview_timer)
        self.preview_timer = None
        self.pending_preview = None

    def live_changed(self):
        if not self.live_jaw.get():
            self.clear_preview()

    def schedule_preview(self, opening_mm):
        if not self.live_jaw.get() or self.closing or (self.busy and self.active_job != "preview"):
            return
        request = (opening_mm, self.hold_part.get())
        self.clear_preview()
        if request == self.last_preview:
            return
        self.preview_timer = self.root.after(280, lambda: self.queue_preview(request))

    def apply_opening(self):
        opening_mm = self.read_opening()
        if opening_mm is not None:
            self.clear_preview()
            self.queue_preview((opening_mm, self.hold_part.get()))

    def queue_preview(self, request):
        self.preview_timer = None
        if self.closing:
            return
        if self.busy:
            if self.active_job == "preview":
                self.pending_preview = request
            return
        self.last_preview = request
        opening_mm, hold_part = request
        data = {"kind": "jaw", "opening_mm": opening_mm, "hold_part": hold_part}
        self.submit("preview", data, f"Çene {opening_mm:g} mm hedefine gidiyor…")

    def append(self, row):
        self.steps.append(row)
        self.label.set("")
        self.refresh()
        self.status.set(f"Kaydedildi · {row['label']}")

    def refresh(self):
        self.listing.delete(0, tk.END)
        for index, row in enumerate(self.steps, 1):
            title = row["label"]
            detail = jaw_title(row) if row["kind"] == "jaw" else LABELS[row["kind"]]
            if title != detail:
                title += f" · {detail}"
            self.listing.insert(tk.END, f"{index}. {title}")

    def remove(self):
        if self.listing.curselection():
            del self.steps[self.listing.curselection()[0]]
            self.refresh()

    def save(self):
        name = filedialog.asksaveasfilename(defaultextension=".json", filetypes=[("Poz programı", "*.json")])
        if name:
            try:
                save_program(Path(name), self.steps)
                self.status.set(f"Program kaydedildi · {Path(name).name}")
            except (OSError, ValueError) as error:
                self.status.set(str(error))

    def load(self):
        name = filedialog.askopenfilename(filetypes=[("Poz programı", "*.json")])
        if name:
            try:
                self.steps = program_steps(json.loads(Path(name).read_text(encoding="utf-8")))
                self.refresh()
                self.status.set(f"Program açıldı · {Path(name).name}")
            except (OSError, ValueError, TypeError) as error:
                self.status.set(str(error))

    def play(self):
        if not self.steps:
            self.status.set("Önce bir poz veya çene adımı kaydet.")
            return
        self.submit("play", list(self.steps), "Program başlatılıyor…")

    def submit(self, kind, data, message):
        if self.busy or self.closing:
            return
        if kind != "preview":
            self.clear_preview()
        self.stop.clear()
        self.active_job = kind
        self.set_busy(True)
        self.status.set(message)
        self.jobs.put((kind, data))

    def set_busy(self, busy):
        self.busy = busy
        for widget in self.controls:
            widget.state(["disabled"] if busy else ["!disabled"])
        for widget in self.live_controls:
            widget.state(["disabled"] if busy and self.active_job != "preview" else ["!disabled"])
        self.stop_button.state(["!disabled"] if busy else ["disabled"])

    def stop_run(self):
        self.clear_preview()
        self.last_preview = None
        if self.busy:
            self.stop.set()
            self.status.set("Durdurma isteniyor…")

    def worker(self):
        robot = TeachingRobot(self.stop, lambda gap: self.events.put(("gap", gap)))
        try:
            while True:
                try:
                    job = self.jobs.get(timeout=0.04)
                except Empty:
                    rclpy.spin_once(robot, timeout_sec=0.01)
                    continue
                if job is None:
                    return
                kind, data = job
                try:
                    if kind == "capture":
                        data["positions"] = robot.capture()
                        self.events.put(("append", data))
                    else:
                        robot.planning_mode()
                        if kind == "preview":
                            gap = robot.run_step(data)
                            self.events.put(("done", f"Hedef {data['opening_mm']:g} mm · Ölçülen {gap * 1000:.1f} mm"))
                        else:
                            for index, row in enumerate(data):
                                robot.check_stop()
                                self.events.put(("progress", (index, len(data), row["label"])))
                                robot.run_step(row)
                            self.events.put(("done", "Program tamamlandı."))
                except Exception as error:
                    self.events.put(("failed", str(error)))
        finally:
            robot.destroy_node()

    def pump(self):
        while True:
            try:
                kind, data = self.events.get_nowait()
            except Empty:
                break
            if kind == "gap":
                self.measured_opening.set(f"Ölçülen {data:.1f} mm")
                if not self.opening_initialized and not self.busy and self.opening.get() == "44":
                    opening_mm = min(44.0, max(4.0, round(data, 1)))
                    self.opening_initialized = True
                    self.committed_opening = opening_mm
                    self.opening.set(f"{opening_mm:g}")
                    self.sync_slider(opening_mm)
            elif kind == "progress":
                index, count, label = data
                self.listing.selection_clear(0, tk.END)
                self.listing.selection_set(index)
                self.listing.see(index)
                self.status.set(f"Adım {index + 1}/{count} · {label}")
            else:
                if kind == "failed" or self.active_job == "play":
                    self.last_preview = None
                self.active_job = None
                self.set_busy(False)
                if kind == "append":
                    self.append(data)
                else:
                    self.status.set(data)
                if self.pending_preview is not None and not self.stop.is_set():
                    request, self.pending_preview = self.pending_preview, None
                    self.queue_preview(request)
        if self.closing and not self.thread.is_alive():
            self.root.destroy()
        else:
            self.root.after(60, self.pump)

    def close(self):
        if not self.closing:
            self.closing = True
            self.stop_run()
            self.jobs.put(None)


def main():
    root = tk.Tk()
    rclpy.init(args=[])
    panel = TeachingPanel(root)
    try:
        root.mainloop()
    finally:
        panel.close()
        panel.thread.join()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
