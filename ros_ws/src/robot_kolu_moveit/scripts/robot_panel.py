#!/usr/bin/env python3
"""Gazebo ve MoveIt Servo için simülasyon kontrol paneli."""

import argparse
import time
import tkinter as tk
from math import degrees

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from geometry_msgs.msg import TwistStamped
from moveit_msgs.msg import ServoStatus
from moveit_msgs.srv import ServoCommandType
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint


PREVIEW = "/servo_node/preview_trajectory"
CANDIDATE = "/servo_node/trajectory_candidate"
TWIST_TOPIC = "/servo_node/delta_twist_cmds"
JOINTS = ("j1_base", "j2_shoulder", "j3_elbow", "j4_wrist_roll", "j5_wrist_pitch", "j6_tool_roll")
HALTS = {ServoStatus.INVALID, ServoStatus.HALT_FOR_COLLISION, ServoStatus.HALT_FOR_SINGULARITY,
         ServoStatus.JOINT_BOUND}
STATUS_LABELS = {
    ServoStatus.NO_WARNING: "Normal",
    ServoStatus.DECELERATE_FOR_APPROACHING_SINGULARITY: "Tekilliğe yaklaşırken yavaşlıyor",
    ServoStatus.HALT_FOR_SINGULARITY: "Tekillik nedeniyle durdu",
    ServoStatus.DECELERATE_FOR_LEAVING_SINGULARITY: "Tekillikten uzaklaşırken yavaşlıyor",
    ServoStatus.DECELERATE_FOR_COLLISION: "Çarpışmaya yaklaşırken yavaşlıyor",
    ServoStatus.HALT_FOR_COLLISION: "Çarpışma nedeniyle durdu",
    ServoStatus.JOINT_BOUND: "Eklem sınırı nedeniyle durdu",
    ServoStatus.INVALID: "Servo komutu geçersiz",
}

BG, CARD, BORDER = "#101619", "#192226", "#344549"
TEXT, MUTED, MINT, RED = "#eef5f2", "#aec1bc", "#a6efd1", "#ffb0aa"


class Robot(Node):
    def __init__(self, expected):
        super().__init__("robot_kolu_panel", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.expected = expected
        self.ready = False
        self.status_code = None
        self.positions = {}
        self.last_state = 0.0
        self.on_status = lambda _: None
        self.on_guard = lambda _: None
        self.on_result = lambda _: None
        self.twist = self.create_publisher(TwistStamped, TWIST_TOPIC, 10)
        self.create_subscription(ServoStatus, "/servo_node/status", self.receive_status, 10)
        self.create_subscription(String, "/robot_kolu/servo_guard", self.receive_guard, 10)
        self.create_subscription(JointState, "/joint_states", self.receive_state, qos_profile_sensor_data)
        self.params = self.create_client(GetParameters, "/servo_node/get_parameters")
        self.command_type = self.create_client(ServoCommandType, "/servo_node/switch_command_type")
        self.gripper = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")
        self.gripper_busy = False
        self.gripper_goal = None
        self.cancel_pending = False

    def receive_status(self, message):
        self.status_code = message.code
        self.on_status(message.code)

    def receive_state(self, message):
        self.positions.update(zip(message.name, message.position))
        self.last_state = time.monotonic()

    def receive_guard(self, message):
        self.on_guard(message.data)

    def send(self, axis=None, value=0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        if axis is not None:
            setattr(msg.twist.linear, axis, value)
        self.twist.publish(msg)

    def servo_endpoint(self):
        matches = [tuple(info.endpoint_gid) for info in self.get_subscriptions_info_by_topic(TWIST_TOPIC)
                   if info.node_name == "servo_node" and info.node_namespace == "/"]
        return matches[0] if len(matches) == 1 else None

    def move_gripper(self, opening):
        if not self.gripper.server_is_ready():
            self.on_result("Çene kontrolcüsü hazır değil.")
            return
        self.gripper_busy = True
        self.cancel_pending = False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ["left_jaw"]
        point = JointTrajectoryPoint(positions=[opening], velocities=[0.0])
        point.time_from_start.sec = 4
        goal.trajectory.points = [point]
        goal.goal_tolerance = [JointTolerance(name="left_jaw", position=0.0015)]
        self.on_result("Çene açma komutu gönderildi." if opening == 0.0 else "Çene kapatma komutu gönderildi.")
        self.gripper.send_goal_async(goal).add_done_callback(self.gripper_accepted)

    def gripper_accepted(self, future):
        if future.exception() is not None:
            self.finish_gripper(f"Çene komutu gönderilemedi. {future.exception()}")
            return
        self.gripper_goal = future.result()
        if not self.gripper_goal.accepted:
            self.finish_gripper("Çene komutu reddedildi.")
            return
        self.gripper_goal.get_result_async().add_done_callback(self.gripper_result)
        if self.cancel_pending:
            self.gripper_goal.cancel_goal_async()

    def gripper_result(self, future):
        if future.exception() is not None:
            self.finish_gripper(f"Çene sonucu alınamadı. {future.exception()}")
            return
        result = future.result()
        if result.status == GoalStatus.STATUS_CANCELED:
            self.finish_gripper("Çene komutu iptal edildi.")
        elif result.status == GoalStatus.STATUS_SUCCEEDED and result.result.error_code == 0:
            self.finish_gripper("Çene hedefe ulaştı.")
        else:
            detail = result.result.error_string or f"Kod {result.result.error_code}"
            self.finish_gripper(f"Çene hedefe ulaşamadı. {detail}")

    def finish_gripper(self, message):
        self.gripper_goal = None
        self.gripper_busy = False
        self.on_result(message)

    def cancel_gripper(self):
        self.cancel_pending = self.gripper_busy
        if self.gripper_goal is not None:
            self.gripper_goal.cancel_goal_async()


class Panel:
    def __init__(self, root, robot):
        self.root = root
        self.robot = robot
        self.request = None
        self.endpoint = None
        self.motion = None
        self.guard_latched = False
        self.zero_remaining = 0
        self.clock_value = 0
        self.last_clock = 0.0
        self.next_send = 0.0
        self.next_refresh = 0.0
        self.is_live = robot.expected == CANDIDATE
        self.connection = tk.StringVar(value="Bağlantı bekleniyor")
        self.status = tk.StringVar(value="Durum bekleniyor")
        self.feedback = tk.StringVar(value="Başlamak için Servo’ya bağlan.")
        self.jaw = tk.StringVar(value="— mm")
        self.joint_text = {name: tk.StringVar(value="—") for name in JOINTS}
        robot.on_status = self.receive_status
        robot.on_guard = self.receive_guard
        robot.on_result = self.feedback.set

        root.title("Robot Kolu · Kontrol Paneli")
        root.configure(bg=BG)
        root.minsize(700, 504)
        root.geometry("756x530")
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.bind("<ButtonRelease-1>", lambda _: self.stop_motion(), add="+")
        root.bind("<Escape>", lambda _: self.stop())
        root.bind("<FocusOut>", lambda _: root.after_idle(self.check_focus), add="+")
        self.layout()
        root.after(16, self.tick)

    def label(self, parent, caption="", *, variable=None, size=11, color=TEXT, bg=CARD, bold=False):
        return tk.Label(parent, text=caption, textvariable=variable, fg=color, bg=bg,
                        font=("DejaVu Sans", size, "bold" if bold else "normal"), anchor="w")

    def button(self, parent, caption, command=None, *, fg=TEXT, bg=BORDER):
        return tk.Button(parent, text=caption, command=command, bg=bg, fg=fg,
                         activebackground=MINT, activeforeground=BG, disabledforeground=MUTED,
                         relief="flat", padx=12, pady=6, takefocus=True,
                         font=("DejaVu Sans", 10, "bold"), highlightthickness=0)

    def section(self, parent):
        return tk.Frame(parent, bg=CARD, padx=18, pady=15, highlightbackground=BORDER, highlightthickness=1)

    def layout(self):
        shell = tk.Frame(self.root, bg=BG, padx=22, pady=18)
        shell.pack(fill="both", expand=True)
        shell.columnconfigure(0, weight=3, uniform="panel")
        shell.columnconfigure(1, weight=2, uniform="panel")
        title = tk.Frame(shell, bg=BG)
        title.grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 14))
        self.label(title, "Robot kolu", size=25, bg=BG, bold=True).pack(anchor="w")
        mode = "Gazebo sürüşü" if self.is_live else "Servo önizleme"
        self.label(title, mode, color=MINT, bg=BG, bold=True).pack(anchor="w")

        arm = self.section(shell)
        arm.grid(row=1, column=0, sticky="nsew", padx=(0, 12))
        arm.columnconfigure(1, weight=1)
        arm.columnconfigure(2, weight=1)
        self.label(arm, "Uç nokta sürüşü", size=15, bold=True).grid(row=0, column=0, columnspan=3, sticky="w")
        self.label(arm, "Taban eksenleri · Basılı tutarak sür", color=MUTED).grid(
            row=1, column=0, columnspan=3, sticky="w", pady=(3, 9))
        self.jog_buttons = []
        for row, axis in enumerate("xyz", start=2):
            self.label(arm, axis.upper(), bold=True).grid(row=row, column=0, padx=(0, 12), sticky="w")
            for column, sign in enumerate((-1, 1), start=1):
                key = "−" if sign < 0 else "+"
                btn = self.button(arm, axis.upper() + key)
                btn.configure(takefocus=False)
                btn.bind("<ButtonPress-1>", lambda _, a=axis, s=sign: self.start_motion(a, s))
                btn.bind("<Leave>", lambda _: self.stop_motion())
                btn.grid(row=row, column=column, sticky="ew", padx=3, pady=3)
                self.jog_buttons.append(btn)
        self.button(arm, "Durdur  ·  Esc", self.stop, fg=BG, bg=RED).grid(
            row=5, column=0, columnspan=3, sticky="ew", pady=(12, 0))

        state = self.section(shell)
        state.grid(row=1, column=1, sticky="nsew")
        self.label(state, "Eklem açıları", size=15, bold=True).grid(row=0, column=0, sticky="w", pady=(0, 9))
        names = ("J1  Taban", "J2  Omuz", "J3  Dirsek", "J4  Bilek dönüşü", "J5  Bilek eğimi", "J6  Uç dönüşü")
        for row, (name, caption) in enumerate(zip(JOINTS, names), start=1):
            self.label(state, caption, color=MUTED).grid(row=row, column=0, sticky="w", pady=3)
            self.label(state, variable=self.joint_text[name], bold=True).grid(row=row, column=1, sticky="e", padx=(12, 0))

        jaw = self.section(shell)
        jaw.grid(row=2, column=0, sticky="ew", padx=(0, 12), pady=(12, 0))
        self.label(jaw, "Çene açıklığı", bold=True).grid(row=0, column=0, sticky="w")
        self.label(jaw, variable=self.jaw, color=MINT).grid(row=0, column=1, sticky="e")
        jaw.columnconfigure(0, weight=1)
        jaw.columnconfigure(1, weight=1)
        self.open_button = self.button(jaw, "Aç · 44 mm", lambda: self.command_gripper(0.0))
        self.close_button = self.button(jaw, "Kapat · 4 mm", lambda: self.command_gripper(0.02))
        self.open_button.grid(row=1, column=0, sticky="ew", padx=(0, 4), pady=(7, 0))
        self.close_button.grid(row=1, column=1, sticky="ew", padx=(4, 0), pady=(7, 0))

        status = self.section(shell)
        status.grid(row=2, column=1, sticky="nsew", pady=(12, 0))
        self.label(status, variable=self.connection, color=MUTED).pack(anchor="w")
        self.status_label = self.label(status, variable=self.status, color=MINT, bold=True)
        self.status_label.configure(wraplength=218, justify="left")
        self.status_label.pack(anchor="w", fill="x")
        self.connect_button = self.button(status, "Servo’ya bağlan", self.connect)
        self.connect_button.pack(anchor="w", pady=(4, 0))
        self.label(shell, variable=self.feedback, bg=BG, color=MUTED).grid(
            row=3, column=0, columnspan=2, sticky="w", pady=(11, 0))
        self.update_buttons()

    def connect(self):
        self.stop_motion()
        self.robot.ready = False
        self.endpoint = self.robot.servo_endpoint()
        if self.endpoint is None or not self.robot.params.service_is_ready() or not self.robot.command_type.service_is_ready():
            self.feedback.set("Servo servisleri hazır değil. Başlatma terminalini kontrol et.")
            return
        future = self.robot.params.call_async(GetParameters.Request(names=["moveit_servo.command_out_topic"]))
        self.request = (future, time.monotonic() + 5, self.check_output)
        self.connection.set("Servo’ya bağlanıyor…")

    def check_output(self, result):
        if not result.values or result.values[0].string_value != self.robot.expected:
            self.connection.set("Mod uyuşmuyor")
            self.feedback.set("Panel ile Servo aynı modda başlatılmalı.")
            return
        change = ServoCommandType.Request(command_type=ServoCommandType.Request.TWIST)
        self.request = (self.robot.command_type.call_async(change), time.monotonic() + 5, self.check_twist)

    def check_twist(self, result):
        self.robot.ready = result.success and self.robot.servo_endpoint() == self.endpoint
        self.connection.set("Servo bağlı" if self.robot.ready else "Bağlantı kurulamadı")
        self.feedback.set("Sürüş için bir yön düğmesini basılı tut." if self.robot.ready else "Servo bağlantısını kontrol et.")

    def receive_status(self, code):
        if code == ServoStatus.NO_WARNING and self.motion is None and self.status_label.cget("fg") == RED:
            return
        self.status.set(STATUS_LABELS.get(code, f"Servo durumu {code}"))
        self.status_label.configure(fg=RED if code in HALTS else MINT)
        if code in HALTS and self.motion is not None:
            self.stop_motion()

    def receive_guard(self, message):
        if self.is_live:
            self.guard_latched = True
            self.stop_motion()
            self.feedback.set(message)
            self.update_buttons()

    def healthy(self, now):
        return (self.robot.ready and now - self.last_clock < 0.5 and now - self.robot.last_state < 0.5
                and self.robot.servo_endpoint() == self.endpoint)

    def start_motion(self, axis, direction):
        now = time.monotonic()
        if self.guard_latched or self.request is not None or not self.healthy(now) or self.robot.gripper_busy:
            return
        if self.motion is not None:
            return
        self.receive_status(ServoStatus.NO_WARNING if self.robot.status_code is None else self.robot.status_code)
        self.zero_remaining = 0
        self.motion = (axis, direction * 0.6, now + 2.0)
        self.next_send = 0.0

    def stop_motion(self):
        if self.motion is not None:
            self.motion = None
            self.robot.send()
            self.zero_remaining = 2

    def stop(self):
        self.stop_motion()
        self.robot.cancel_gripper()
        self.feedback.set("Panel hareket komutunu durdurdu.")

    def check_focus(self):
        if self.root.focus_displayof() is None:
            self.stop_motion()

    def command_gripper(self, opening):
        if not self.is_live or self.robot.gripper_busy:
            return
        if not self.healthy(time.monotonic()):
            self.feedback.set("Çene komutu için Gazebo verisi ve Servo bağlantısı gerekli.")
            return
        if self.motion is not None:
            self.feedback.set("Çeneyi kullanmadan önce yön düğmesini bırak.")
            return
        self.robot.move_gripper(opening)

    @staticmethod
    def set_enabled(button, enabled):
        if (str(button.cget("state")) != "disabled") != enabled:
            button.configure(state="normal" if enabled else "disabled")

    def update_buttons(self):
        ready = self.healthy(time.monotonic())
        self.set_enabled(self.connect_button, self.request is None and not ready)
        for button in self.jog_buttons:
            self.set_enabled(button, ready and not self.guard_latched and not self.robot.gripper_busy)
        for button in (self.open_button, self.close_button):
            enabled = ready and self.is_live and self.motion is None and not self.robot.gripper_busy
            self.set_enabled(button, enabled)

    def refresh_readouts(self, now):
        positions = self.robot.positions if now - self.robot.last_state < 0.5 else {}
        for name, var in self.joint_text.items():
            var.set(f"{degrees(positions[name]):+.1f}°" if name in positions else "—")
        if "left_jaw" in positions and "right_jaw" in positions:
            gap = 44.0 - 1000.0 * (positions["left_jaw"] + positions["right_jaw"])
            self.jaw.set(f"{gap:.1f} mm")
        else:
            self.jaw.set("— mm")
        if self.robot.ready:
            if self.robot.servo_endpoint() != self.endpoint:
                self.robot.ready = False
                self.connection.set("Servo bağlantısı kesildi")
                self.feedback.set("Sürüşe devam etmek için Servo’ya yeniden bağlan.")
            else:
                self.connection.set("Servo bağlı" if self.healthy(now) else "Gazebo verisi bekleniyor")
        self.update_buttons()

    def tick(self):
        if not rclpy.ok():
            self.close()
            return
        for _ in range(8):
            rclpy.spin_once(self.robot, timeout_sec=0)
        now = time.monotonic()
        clock = self.robot.get_clock().now().nanoseconds
        if clock > self.clock_value:
            self.last_clock = now
        elif clock != self.clock_value:
            self.stop_motion()
            self.last_clock = 0.0
        self.clock_value = clock
        if self.request:
            future, deadline, callback = self.request
            if future.done() or now >= deadline:
                self.request = None
                if future.done() and not future.exception():
                    callback(future.result())
                else:
                    future.cancel()
                    self.connection.set("Bağlantı kurulamadı")
                    self.feedback.set("Servo servisi yanıt vermedi.")
        if self.motion:
            axis, rate, deadline = self.motion
            if not self.healthy(now) or now >= deadline:
                self.stop_motion()
            elif now >= self.next_send:
                self.robot.send(axis, rate)
                self.next_send = now + 0.025
        elif self.zero_remaining:
            self.robot.send()
            self.zero_remaining -= 1
        if now >= self.next_refresh:
            self.refresh_readouts(now)
            self.next_refresh = now + 0.12
        self.root.after(15, self.tick)

    def close(self):
        if rclpy.ok():
            self.stop()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--apply", action="store_true", help="Gazebo sürüş modunu kullan.")
    args = parser.parse_args()
    root = tk.Tk()
    rclpy.init(args=[])
    robot = Robot(CANDIDATE if args.apply else PREVIEW)
    try:
        Panel(root, robot)
        root.mainloop()
    finally:
        robot.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
