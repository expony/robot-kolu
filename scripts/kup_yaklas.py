#!/usr/bin/env python3
"""Run individual stages or a complete pick-and-place cycle in Gazebo."""

import argparse
from copy import deepcopy
import math
import random
import re
import subprocess
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints, JointConstraint,
                             MoveItErrorCodes, PlanningSceneComponents, RobotState)
from moveit_msgs.srv import (ApplyPlanningScene, GetCartesianPath, GetMotionPlan, GetPlanningScene,
                             GetPositionFK, GetPositionIK)
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


JOINTS = ("j1_base", "j2_shoulder", "j3_elbow", "j4_wrist_roll", "j5_wrist_pitch", "j6_tool_roll")
JAW_NAMES = ("left_jaw", "right_jaw")
MAX_JOINT_STEP = 0.08  # rad
CUBE_ID = "kup_test_parca"
TABLE_ID = "kup_test_tabla"
LIFT_HEIGHT = 0.030
PLACE_Y = -0.038


def cube_target(cube, grasp):
    center = cube.pose.position
    width, _, height = cube.primitives[0].dimensions
    offset = -0.005 if grasp else 0.017
    return (center.x, center.y, center.z + height / 2 + offset), width


def seconds(point):
    return point.time_from_start.sec + point.time_from_start.nanosec / 1e9


def gazebo_cube_pose():
    try:
        response = subprocess.run(["gz", "model", "-m", CUBE_ID, "--pose"], capture_output=True,
                                  text=True, check=True, timeout=12)
    except (OSError, subprocess.SubprocessError) as error:
        raise RuntimeError(f"Gazebo'dan küp konumu okunamadı: {error}") from error
    rows = re.findall(r"^\s*\[([^\[\]\n]+)\]\s*$", response.stdout, re.MULTILINE)
    try:
        position, rpy = (tuple(float(value) for value in row.split()) for row in rows)
        if len(position) == len(rpy) == 3 and all(map(math.isfinite, (*position, *rpy))):
            return position, rpy
    except ValueError:
        pass
    raise RuntimeError("Gazebo küp konumu okunamadı. GZ_PARTITION ve küp modelini kontrol et.")


def set_cube_pose(cube, measurement, support_floor=None):
    updated = deepcopy(cube)
    updated.header.frame_id = "base_link"
    (x, y, z), (roll, pitch, yaw) = measurement
    if support_floor is not None:
        z = max(z, support_floor)
    updated.pose.position.x, updated.pose.position.y, updated.pose.position.z = x, y, z
    cr, cp, cy = (math.cos(value / 2) for value in (roll, pitch, yaw))
    sr, sp, sy = (math.sin(value / 2) for value in (roll, pitch, yaw))
    orientation = updated.pose.orientation
    orientation.x = sr * cp * cy - cr * sp * sy
    orientation.y = cr * sp * cy + sr * cp * sy
    orientation.z = cr * cp * sy - sr * sp * cy
    orientation.w = cr * cp * cy + sr * sp * sy
    return updated


def set_gazebo_cube_position(x, y, z):
    payload = f'name: "{CUBE_ID}" position: {{x: {x} y: {y} z: {z}}} orientation: {{w: 1}}'
    try:
        result = subprocess.run([
            "gz", "service", "-s", "/world/robot_lab/set_pose",
            "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
            "--timeout", "5000", "--req", payload,
        ], check=True, timeout=12, capture_output=True, text=True)
    except (OSError, subprocess.SubprocessError) as error:
        raise RuntimeError(f"Gazebo küpün konumunu değiştiremedi: {error}") from error
    if not re.search(r"\bdata:\s*true\b", result.stdout, re.IGNORECASE):
        raise RuntimeError("Gazebo küpün yeni konumunu onaylamadı.")


def tabletop_height(table):
    return table.pose.position.z + table.primitives[0].dimensions[2] / 2


def on_table(table, cube, x, y):
    return all(abs(value - center) + part / 2 + 0.010 <= support / 2
               for value, center, part, support in zip(
                   (x, y), (table.pose.position.x, table.pose.position.y),
                   cube.primitives[0].dimensions, table.primitives[0].dimensions))


def adaptive_drop_y(pick_y):
    return PLACE_Y if abs(pick_y - PLACE_Y) >= 0.04 else -0.105


def check_and_slow(trajectory, measured, speed_limit=0.035, duration_limit=24.0):
    names = trajectory.joint_names
    if len(names) != len(JOINTS) or set(names) != set(JOINTS) or len(trajectory.points) < 2:
        raise RuntimeError("Planın eklem listesi veya yörünge noktaları eksik.")
    previous = [measured[name] for name in names]
    previous_time, top_speed = 0.0, 0.0
    for index, point in enumerate(trajectory.points):
        at = seconds(point)
        values = point.positions
        if len(values) != len(names) or not all(math.isfinite(value) for value in values):
            raise RuntimeError("Plan geçersiz eklem konumu içeriyor.")
        delta = max(abs(a - b) for a, b in zip(previous, values))
        if index == 0 and delta > 0.01:
            raise RuntimeError("Plan ölçülen başlangıç konumundan uzak.")
        if delta > MAX_JOINT_STEP or at < previous_time or (index and at == previous_time):
            raise RuntimeError("Planın eklem adımı veya zamanlaması geçersiz.")
        if at > previous_time:
            top_speed = max(top_speed, delta / (at - previous_time))
        top_speed = max(top_speed, max(map(abs, point.velocities), default=0.0))
        previous, previous_time = values, at

    factor = max(1.0, top_speed / speed_limit)
    if seconds(trajectory.points[-1]) * factor > duration_limit:
        raise RuntimeError("Hareket için planlanan süre sınırı aşıldı.")
    for point in trajectory.points:
        stamp = round(seconds(point) * factor * 1e9)
        point.time_from_start.sec, point.time_from_start.nanosec = divmod(stamp, 1_000_000_000)
        point.velocities = [value / factor for value in point.velocities]
        point.accelerations = [value / factor**2 for value in point.accelerations]


class Approach(Node):
    def __init__(self):
        super().__init__("kup_yaklas")
        self.measured = {}
        self.create_subscription(JointState, "/joint_states", self.joints, qos_profile_sensor_data)

    def joints(self, msg):
        self.measured.update(zip(msg.name, msg.position))

    def wait(self, future, timeout, name):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(f"{name} zamanında yanıt vermedi.")
        if future.exception() is not None:
            raise RuntimeError(f"{name} hata verdi: {future.exception()}")
        return future.result()

    def call(self, srv, name, request):
        client = self.create_client(srv, name)
        if not client.wait_for_service(timeout_sec=8.0):
            raise RuntimeError(f"{name} servisine ulaşılamadı. MoveIt planlama oturumu açık olmalı.")
        return self.wait(client.call_async(request), 12.0, name)

    def scene(self, components):
        request = GetPlanningScene.Request()
        request.components.components = components
        return self.call(GetPlanningScene, "/get_planning_scene", request).scene

    def world_objects(self):
        scene = self.scene(PlanningSceneComponents.WORLD_OBJECT_GEOMETRY)
        items = {item.id: item for item in scene.world.collision_objects}
        if not {TABLE_ID, CUBE_ID} <= items.keys():
            raise RuntimeError("MoveIt sahnesinde tabla ve küp görünmüyor.")
        return items[TABLE_ID], items[CUBE_ID]

    def cube(self):
        return self.world_objects()[1]

    def robot_state(self):
        keys = JOINTS + JAW_NAMES
        deadline = time.monotonic() + 6.0
        while not all(name in self.measured for name in keys) and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not all(name in self.measured and math.isfinite(self.measured[name]) for name in keys):
            raise RuntimeError("Gazebo'dan eklem konumları alınamadı.")
        state = RobotState(is_diff=True)
        state.joint_state.name = list(keys)
        state.joint_state.position = [self.measured[name] for name in keys]
        return state

    def pose(self, state):
        request = GetPositionFK.Request(fk_link_names=["tool0"], robot_state=state)
        request.header.frame_id = "base_link"
        result = self.call(GetPositionFK, "/compute_fk", request)
        if result.error_code.val != MoveItErrorCodes.SUCCESS or not result.pose_stamped:
            raise RuntimeError("Kol ucunun konumu hesaplanamadı.")
        return result.pose_stamped[0].pose

    def plan(self, grasp=False):
        cube = self.cube()
        state = self.robot_state()
        start = dict(zip(state.joint_state.name, state.joint_state.position))
        if any(abs(start[jaw]) > 0.001 for jaw in JAW_NAMES):
            raise RuntimeError("Önce çeneyi 44 mm açık konuma getir.")
        tool = self.pose(state)
        current = (tool.position.x, tool.position.y, tool.position.z)
        target, width = cube_target(cube, grasp)
        if abs(tool.orientation.w) < 0.999 or math.dist(current, target) > 0.035:
            raise RuntimeError("Kol kısa inişin başlangıç bölgesinin dışında.")
        if grasp:
            approach, _ = cube_target(cube, False)
            if math.dist(current, approach) > 0.004:
                raise RuntimeError("Kavramadan önce kol küpün üstündeki yaklaşma noktasında olmalı.")
        if not 0.001 < current[2] - target[2]:
            raise RuntimeError("Kol ucu yaklaşma yüksekliğinde veya altında. Yeni iniş komutu verilmedi.")

        stage = "Kavrama inişi" if grasp else "Planlanan yaklaşma"
        return self.cartesian(state, tool, target, stage), target, width

    def cartesian(self, state, tool, target, stage):
        start = dict(zip(state.joint_state.name, state.joint_state.position))
        tool.position.x, tool.position.y, tool.position.z = target
        request = GetCartesianPath.Request(start_state=state, group_name="arm", link_name="tool0",
                                         waypoints=[tool], max_step=0.004, avoid_collisions=True,
                                         revolute_jump_threshold=MAX_JOINT_STEP)
        request.header.frame_id = "base_link"
        request.max_velocity_scaling_factor = 0.1
        request.max_acceleration_scaling_factor = 0.1
        result = self.call(GetCartesianPath, "/compute_cartesian_path", request)
        print(f"{stage} {result.fraction:.0%} · Hedef TCP [{target[0]:.3f}, {target[1]:.3f}, {target[2]:.3f}] m")
        if result.error_code.val != MoveItErrorCodes.SUCCESS or result.fraction < 0.999:
            raise RuntimeError(f"Yol tamamlanamadı (MoveIt kodu {result.error_code.val}).")
        check_and_slow(result.solution.joint_trajectory, start)
        final_state = RobotState(is_diff=True)
        joint_trajectory = result.solution.joint_trajectory
        final_state.joint_state.name = list(joint_trajectory.joint_names)
        final_state.joint_state.position = list(joint_trajectory.points[-1].positions)
        final = self.pose(final_state).position
        if math.dist((final.x, final.y, final.z), target) > 0.002:
            raise RuntimeError("Yörüngenin bitişi hesaplanan yaklaşma noktasından uzak.")
        return result.solution

    def execute(self, trajectory, target, timeout=45.0):
        action = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        if not action.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("MoveIt yörünge çalıştırma eylemi hazır değil.")
        goal = ExecuteTrajectory.Goal(trajectory=trajectory, controller_names=["arm_controller"])
        handle = self.wait(action.send_goal_async(goal), 8.0, "Yaklaşma komutu")
        if not handle.accepted:
            raise RuntimeError("Yaklaşma komutu reddedildi.")
        try:
            result = self.wait(handle.get_result_async(), timeout, "Yörünge hareketi")
        except RuntimeError:
            self.wait(handle.cancel_goal_async(), 3.0, "Hareketi iptal etme")
            raise
        if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"Yaklaşma çalıştırılamadı (MoveIt kodu {result.result.error_code.val}).")
        self.measured.clear()
        actual = self.pose(self.robot_state()).position
        error = math.dist((actual.x, actual.y, actual.z), target)
        print(f"Ölçülen TCP [{actual.x:.3f}, {actual.y:.3f}, {actual.z:.3f}] m")
        if error > 0.004:
            raise RuntimeError(f"Ölçülen uç noktası hedefe {1000 * error:.1f} mm uzak.")

    def free_plan(self, state, target_joints):
        request = GetMotionPlan.Request()
        plan = request.motion_plan_request
        plan.group_name = "arm"
        plan.start_state = state
        plan.num_planning_attempts = 3
        plan.allowed_planning_time = 5.0
        plan.max_velocity_scaling_factor = 0.2
        plan.max_acceleration_scaling_factor = 0.15
        goal = Constraints()
        goal.joint_constraints = [JointConstraint(joint_name=name, position=target_joints[name],
                                                  tolerance_above=0.002, tolerance_below=0.002, weight=1.0)
                                  for name in JOINTS]
        plan.goal_constraints = [goal]
        result = self.call(GetMotionPlan, "/plan_kinematic_path", request).motion_plan_response
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"Ölçülen başlangıçtan çarpışmasız plan bulunamadı (MoveIt kodu {result.error_code.val}).")
        start = dict(zip(state.joint_state.name, state.joint_state.position))
        check_and_slow(result.trajectory.joint_trajectory, start, speed_limit=0.07, duration_limit=60.0)
        return result.trajectory

    def adaptive_approach(self, cube):
        self.measured.clear()
        state = self.robot_state()
        if any(abs(self.measured[name]) > 0.001 for name in JAW_NAMES):
            raise RuntimeError("Uyarlanabilir çevrim açık çeneyle başlamalı.")
        target, _ = cube_target(cube, False)
        tool = self.pose(state)
        actual = (tool.position.x, tool.position.y, tool.position.z)
        if math.dist(actual, target) <= 0.002 and abs(tool.orientation.w) >= 0.999:
            return

        request = GetPositionIK.Request()
        ik = request.ik_request
        ik.group_name = "arm"
        ik.ik_link_name = "tool0"
        ik.robot_state = state
        ik.avoid_collisions = True
        ik.timeout.sec = 1
        ik.pose_stamped.header.frame_id = "base_link"
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = target
        pose.orientation.w = 1.0
        ik.pose_stamped.pose = pose
        result = self.call(GetPositionIK, "/compute_ik", request)
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"Küp üzerinde erişilebilir yaklaşma pozu bulunamadı (MoveIt kodu {result.error_code.val}).")
        solution = result.solution.joint_state
        values = dict(zip(solution.name, solution.position))
        if any(name not in values or not math.isfinite(values[name]) for name in JOINTS):
            raise RuntimeError("Ters kinematik çözümünde geçerli altı eklem açısı yok.")
        trajectory = self.free_plan(state, values)
        print(f"Ölçülen koldan yaklaşma planı hazır · Hedef [{target[0]:.3f}, {target[1]:.3f}, {target[2]:.3f}] m")
        self.execute(trajectory, target, timeout=100.0)

    def close_on_cube(self, width):
        # Leave 2 mm total preload compared with the cube's nominal width.
        travel = (0.044 - width + 0.002) / 2
        if not 0.0 < travel < 0.02:
            raise RuntimeError("Küp boyutu çenenin geçerli kavrama aralığı dışında.")
        gap = self.move_jaws(travel, 0.002)
        print(f"Ölçülen çene açıklığı {1000 * gap:.1f} mm · Küp genişliği {1000 * width:.1f} mm")
        if abs(gap - width) > 0.004:
            raise RuntimeError("Çene açıklığı küpün genişliğiyle uyuşmuyor.")
        print("Çene küp genişliğine kadar kapandı. Küpü kaldırmadan konumunu gözle kontrol et.")

    def move_jaws(self, travel, tolerance):
        action = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")
        if not action.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("Çene kontrolcüsü hazır değil.")
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ["left_jaw"]
        point = JointTrajectoryPoint(positions=[travel], velocities=[0.0])
        point.time_from_start.sec = 3
        goal.trajectory.points = [point]
        goal.goal_tolerance = [JointTolerance(name="left_jaw", position=tolerance)]
        handle = self.wait(action.send_goal_async(goal), 8.0, "Çene komutu")
        if not handle.accepted:
            raise RuntimeError("Çene komutu reddedildi.")
        try:
            result = self.wait(handle.get_result_async(), 20.0, "Çene hareketi")
        except RuntimeError:
            self.wait(handle.cancel_goal_async(), 3.0, "Çene komutunu iptal etme")
            raise
        self.measured.clear()
        self.robot_state()
        if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code != 0:
            detail = result.result.error_string or str(result.result.error_code)
            raise RuntimeError(f"Çene kontrolcüsü hedefi tamamlamadı. {detail}")
        return 0.044 - sum(self.measured[jaw] for jaw in JAW_NAMES)

    def apply_scene(self, attachment=None, world_object=None):
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.robot_state.is_diff = True
        if attachment is not None:
            request.scene.robot_state.attached_collision_objects = [attachment]
        if world_object is not None:
            request.scene.world.collision_objects = [world_object]
        result = self.call(ApplyPlanningScene, "/apply_planning_scene", request)
        if not result.success:
            raise RuntimeError("MoveIt küpün çarpışma durumunu güncelleyemedi.")

    def set_cube_in_world(self, attached, measurement):
        detach = AttachedCollisionObject(link_name="tool0", object=CollisionObject(
            id=CUBE_ID, operation=CollisionObject.REMOVE))
        self.apply_scene(attachment=detach)
        cube = set_cube_pose(attached, measurement)
        cube.operation = CollisionObject.ADD
        self.apply_scene(world_object=cube)

    def lift(self, apply):
        cube = self.cube()
        measured_cube = gazebo_cube_pose()
        box_center, rpy = measured_cube
        goal, width = cube_target(cube, True)
        state = self.robot_state()
        gap = 0.044 - sum(self.measured[jaw] for jaw in JAW_NAMES)
        tool = self.pose(state)
        current = (tool.position.x, tool.position.y, tool.position.z)
        scene_center = (cube.pose.position.x, cube.pose.position.y, cube.pose.position.z)
        if math.dist(current, goal) > 0.004 or abs(gap - width) > 0.004:
            raise RuntimeError("Kol kavrama konumunda ve çene küp genişliğinde olmalı.")
        if math.dist(box_center, scene_center) > 0.005 or max(abs(angle) for angle in rpy[:2]) > 0.08:
            raise RuntimeError("Küp beklenen konumdan kaymış veya eğilmiş. Gazebo'da konumunu kontrol et.")

        # Avoid treating sub-millimeter tabletop contact as penetration in the planning scene.
        geometry = set_cube_pose(cube, measured_cube, support_floor=scene_center[2] + 0.0005)
        attachment = AttachedCollisionObject(link_name="tool0", object=geometry,
                                             touch_links=["left_finger", "right_finger"])
        target = (current[0], current[1], current[2] + LIFT_HEIGHT)
        keep_attachment = False
        self.apply_scene(attachment=attachment)
        try:
            trajectory = self.cartesian(state, tool, target, "Kaldırma planı")
            if not apply:
                print("Kaldırma planı geçerli. Ölçerek kaldırmak için --lift --apply kullan.")
                return
            self.execute(trajectory, target)
            measured_cube = gazebo_cube_pose()
            after = measured_cube[0]
            rise = after[2] - box_center[2]
            lateral = math.dist(after[:2], box_center[:2])
            print(f"Gazebo küp yüksekliği {box_center[2]:.3f} → {after[2]:.3f} m · Fark {1000 * rise:.1f} mm")
            keep_attachment = abs(rise - LIFT_HEIGHT) <= 0.006 and lateral <= 0.008
            if not keep_attachment:
                raise RuntimeError("Küp çeneyle birlikte yükselmedi veya yana kaydı.")
            print("Kavrama doğrulandı. Küp çeneyle birlikte yükseldi.")
        finally:
            if not keep_attachment:
                if apply:
                    try:
                        measured_cube = gazebo_cube_pose()
                    except RuntimeError as error:
                        self.get_logger().warning(str(error))
                self.set_cube_in_world(cube, measured_cube)

    def place(self, apply, adaptive=False):
        scene = self.scene(PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
                           | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        table = next((obj for obj in scene.world.collision_objects if obj.id == TABLE_ID), None)
        held = next((obj.object for obj in scene.robot_state.attached_collision_objects
                     if obj.link_name == "tool0" and obj.object.id == CUBE_ID), None)
        if table is None or held is None:
            raise RuntimeError("Önce küpü --lift --apply ile kaldır. Tabla ve taşınan küp MoveIt sahnesinde olmalı.")

        width, _, height = held.primitives[0].dimensions
        level = tabletop_height(table) + height / 2
        cube_start, _ = gazebo_cube_pose()
        state = self.robot_state()
        tool = self.pose(state)
        current = (tool.position.x, tool.position.y, tool.position.z)
        gap = 0.044 - sum(self.measured[jaw] for jaw in JAW_NAMES)
        if abs(gap - width) > 0.004 or not 0.020 < cube_start[2] - level < 0.038:
            raise RuntimeError("Küp beklenen kaldırılmış konumda ve çene arasında olmalı.")
        place_y = adaptive_drop_y(cube_start[1]) if adaptive else PLACE_Y
        travel = place_y - cube_start[1]
        expected_travel = 0.025 < abs(travel) < 0.18 if adaptive else 0.048 < travel < 0.072
        if not expected_travel or math.dist(cube_start[:2], current[:2]) > 0.006:
            raise RuntimeError("Küp beklenen taşıma başlangıcında değil.")
        if not on_table(table, held, cube_start[0], place_y):
            raise RuntimeError("Seçilen bırakma noktası tabla sınırına fazla yakın.")
        over_place = (current[0], current[1] + travel, current[2])
        lower = (over_place[0], over_place[1], current[2] + level + 0.003 - cube_start[2])

        carrying = self.cartesian(state, tool, over_place, "Taşıma planı")
        end_state = deepcopy(state)
        segment = carrying.joint_trajectory
        final_positions = dict(zip(segment.joint_names, segment.points[-1].positions))
        end_state.joint_state.position = [final_positions.get(name, value) for name, value
                                          in zip(state.joint_state.name, state.joint_state.position)]
        self.cartesian(end_state, self.pose(end_state), lower, "Bırakma inişi planı")
        if not apply:
            print("Taşıma ve iniş planları geçerli. Uygulamak için --place --apply kullan.")
            return

        self.execute(carrying, over_place)
        transported, _ = gazebo_cube_pose()
        if math.dist(transported, (cube_start[0], place_y, cube_start[2])) > 0.008:
            self.set_cube_in_world(held, gazebo_cube_pose())
            raise RuntimeError("Küp taşıma sırasında beklenen konumu takip etmedi.")

        real_state = self.robot_state()
        descent = self.cartesian(real_state, self.pose(real_state), lower, "Güncel bırakma inişi")
        self.execute(descent, lower)
        at_release, _ = gazebo_cube_pose()
        if math.dist(at_release, (cube_start[0], place_y, level + 0.003)) > 0.008:
            self.set_cube_in_world(held, gazebo_cube_pose())
            raise RuntimeError("Küp bırakma noktasına ulaşmadı.")

        gap = self.move_jaws(0.0, 0.0015)
        released = gazebo_cube_pose()
        self.set_cube_in_world(held, released)
        xyz = released[0]
        print(f"Bırakılan küp [{xyz[0]:.3f}, {xyz[1]:.3f}, {xyz[2]:.3f}] m · Çene {gap * 1000:.1f} mm")
        if gap < 0.041 or math.dist(xyz, (cube_start[0], place_y, level)) > 0.007:
            raise RuntimeError("Küpün tabla üzerindeki bırakma konumu doğrulanamadı.")

        real_state = self.robot_state()
        retreat = self.cartesian(real_state, self.pose(real_state), over_place, "Çeneyi kaldırma planı")
        self.execute(retreat, over_place)
        settled, _ = gazebo_cube_pose()
        if math.dist(settled, xyz) > 0.004:
            self.apply_scene(world_object=set_cube_pose(held, gazebo_cube_pose()))
            raise RuntimeError("Çene uzaklaşınca küp bırakılan konumda kalmadı.")
        print("Al-bırak döngüsü doğrulandı. Küp tabla üzerinde kaldı, açık çene yukarı çekildi.")

    def adaptive_cube(self):
        table, cube = self.world_objects()
        actual = gazebo_cube_pose()
        (x, y, z), angles = actual
        level = tabletop_height(table) + cube.primitives[0].dimensions[2] / 2
        if not on_table(table, cube, x, y) or abs(z - level) > 0.004:
            raise RuntimeError("Küp tabla üzerinde ve kenarlardan yeterince uzakta olmalı.")
        if max(map(abs, angles)) > 0.08:
            raise RuntimeError("İlk değişken konum testi için küp tabla eksenlerine paralel olmalı.")
        measured_cube = set_cube_pose(cube, actual)
        measured_cube.operation = CollisionObject.ADD
        self.apply_scene(world_object=measured_cube)
        print(f"Gazebo'da ölçülen alma konumu [{x:.3f}, {y:.3f}, {z:.3f}] m", flush=True)
        return measured_cube

    def randomize(self):
        table, cube = self.world_objects()
        self.adaptive_cube()
        state = self.robot_state()
        if any(abs(self.measured[jaw]) > 0.001 for jaw in JAW_NAMES):
            raise RuntimeError("Rastgele başlangıç için önce çene açık olmalı.")
        base = random.choice((-1, 1)) * random.uniform(0.12, 0.21)
        values = (base, -0.08, 0.14, 0.03, -0.09, 0.04)
        target_joints = dict(zip(JOINTS, values))
        start_trajectory = self.free_plan(state, target_joints)
        target_state = RobotState(is_diff=True)
        target_state.joint_state.name = list(JOINTS)
        target_state.joint_state.position = list(values)
        tip = self.pose(target_state).position
        level = tabletop_height(table) + cube.primitives[0].dimensions[2] / 2
        if tip.z < level + 0.04:
            raise RuntimeError("Test başlangıcında çene tabla üzerinde yeterince yüksekte değil.")
        self.execute(start_trajectory, (tip.x, tip.y, tip.z), timeout=100.0)
        print(f"Farklı kol başlangıcı hazır · Taban hedefi {math.degrees(base):+.1f}°", flush=True)

        x, y = random.uniform(0.355, 0.410), random.uniform(-0.130, -0.082)
        if not on_table(table, cube, x, y):
            raise RuntimeError("Rastgele küp hedefi tabla üzerinde yeterli boşluk bırakmıyor.")
        set_gazebo_cube_position(x, y, level + 0.002)
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            position, _ = gazebo_cube_pose()
            if math.dist(position, (x, y, level)) <= 0.003:
                return
            time.sleep(0.15)
        raise RuntimeError("Rastgele küp konumu Gazebo'da doğrulanamadı.")

    def cycle(self, adaptive=False):
        cube = self.adaptive_cube() if adaptive else self.cube()
        center = cube.pose.position
        nominal = (center.x, center.y, center.z)
        actual, _ = gazebo_cube_pose()
        if (not adaptive and not 0.048 < PLACE_Y - nominal[1] < 0.072) or math.dist(actual, nominal) > 0.004:
            raise RuntimeError("Küp, Gazebo ve MoveIt sahnesinde aynı alma noktasında olmalı.")

        print("[1/4] Yaklaşma", flush=True)
        if adaptive:
            self.adaptive_approach(cube)
        else:
            trajectory, target, _ = self.plan()
            self.execute(trajectory, target)
        print("[2/4] Kavrama", flush=True)
        trajectory, target, width = self.plan(grasp=True)
        self.execute(trajectory, target)
        self.close_on_cube(width)
        print("[3/4] Kaldırma", flush=True)
        self.lift(apply=True)
        print("[4/4] Taşıma ve bırakma", flush=True)
        self.place(apply=True, adaptive=adaptive)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    stages = parser.add_mutually_exclusive_group()
    stages.add_argument("--grasp", action="store_true", help="Plan the short descent and grip from the approach pose.")
    stages.add_argument("--lift", action="store_true", help="Check and lift the cube after grasping.")
    stages.add_argument("--place", action="store_true", help="Transport and place the lifted cube on the table.")
    stages.add_argument("--cycle", action="store_true", help="Run all four validated stages from a fresh scene.")
    stages.add_argument("--adaptive", action="store_true", help="Pick from the measured cube and arm positions.")
    stages.add_argument("--random-test", action="store_true", help="Randomize both starting positions and run the adaptive cycle.")
    parser.add_argument("--apply", action="store_true", help="Plan geçerliyse Gazebo'da uygula.")
    args = parser.parse_args()
    if (args.cycle or args.adaptive or args.random_test) and not args.apply:
        parser.error("Tam çevrim komutlarına --apply ekle.")
    rclpy.init(args=[])
    node = Approach()
    try:
        if args.random_test:
            node.randomize()
            node.cycle(adaptive=True)
            return 0
        if args.adaptive:
            node.cycle(adaptive=True)
            return 0
        if args.cycle:
            node.cycle()
            return 0
        if args.lift:
            node.lift(args.apply)
            return 0
        if args.place:
            node.place(args.apply)
            return 0
        trajectory, target, width = node.plan(grasp=args.grasp)
        if args.apply:
            node.execute(trajectory, target)
            if args.grasp:
                node.close_on_cube(width)
            else:
                print("Yaklaşma doğrulandı. Çene açık ve küpün üstünde.")
        else:
            stage = "Kavrama inişi" if args.grasp else "Yaklaşma"
            print(f"{stage} planı geçerli. Uygulamak için --apply kullan.")
        return 0
    except RuntimeError as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
