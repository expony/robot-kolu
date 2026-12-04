#!/usr/bin/env python3
"""Check short Servo goals against measured joints and the MoveIt planning scene."""

import math
import time

from builtin_interfaces.msg import Duration
from moveit_msgs.srv import GetStateValidity
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


JOINTS = ("j1_base", "j2_shoulder", "j3_elbow", "j4_wrist_roll", "j5_wrist_pitch", "j6_tool_roll")
MAX_DEVIATION = 0.06  # rad from the current measurement, at most 3.4 degrees
MAX_SPEED = 0.35  # rad/s, consistent with the Gazebo arm joint limits
MAX_AGE = 0.25  # seconds of wall time without a joint update or validity result


def check_step(goal, measured):
    if len(goal) != len(JOINTS) or not all(math.isfinite(value) for value in goal):
        return "Servo geçersiz eklem hedefi üretti."
    offset = max(abs(target - actual) for target, actual in zip(goal, measured))
    if offset > MAX_DEVIATION:
        return f"Büyük eklem adımı engellendi ({math.degrees(offset):.1f}°)."
    return None


def nanoseconds(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class Guard(Node):
    def __init__(self):
        super().__init__("servo_guard")
        self.positions = {}
        self.last_state = 0.0
        self.pending = None
        self.blocked = None
        self.arm = self.create_publisher(JointTrajectory, "/arm_controller/joint_trajectory", 10)
        self.status = self.create_publisher(String, "/robot_kolu/servo_guard", 10)
        self.validator = self.create_client(GetStateValidity, "/check_state_validity")
        self.create_subscription(JointState, "/joint_states", self.receive_state, qos_profile_sensor_data)
        self.create_subscription(JointTrajectory, "/servo_node/trajectory_candidate", self.receive, 1)
        self.create_timer(0.02, self.poll)

    def receive_state(self, msg):
        self.positions.update(zip(msg.name, msg.position))
        self.last_state = time.monotonic()

    def measured(self):
        if time.monotonic() - self.last_state > MAX_AGE:
            return None
        if not all(name in self.positions and math.isfinite(self.positions[name]) for name in JOINTS):
            return None
        return tuple(self.positions[name] for name in JOINTS)

    def send(self, goal, seconds):
        duration = round(seconds * 1e9)
        stamp = Duration(sec=duration // 1_000_000_000, nanosec=duration % 1_000_000_000)
        point = JointTrajectoryPoint(positions=list(goal), time_from_start=stamp)
        self.arm.publish(JointTrajectory(joint_names=list(JOINTS), points=[point]))

    def block(self, reason):
        if self.blocked is None:
            self.blocked = reason
            actual = self.measured()
            if actual is not None:
                self.send(actual, 0.08)
            self.get_logger().error(reason)
        self.status.publish(String(data=f"{self.blocked} Servo oturumunu yeniden başlat."))

    def receive(self, msg):
        if self.blocked:
            self.block(self.blocked)
            return
        actual = self.measured()
        if actual is None or not self.get_clock().now().nanoseconds:
            return
        if set(msg.joint_names) != set(JOINTS) or len(msg.joint_names) != len(JOINTS) or not msg.points:
            self.block("Servo yörüngesindeki eklemler geçersiz.")
            return
        indices = [msg.joint_names.index(name) for name in JOINTS]
        if any(len(point.positions) != len(JOINTS) for point in msg.points):
            self.block("Servo yörüngesinde eksik eklem konumu var.")
            return
        for point in msg.points:
            reason = check_step([point.positions[i] for i in indices], actual)
            if reason:
                self.block(reason)
                return
        if self.pending is not None or not self.validator.service_is_ready():
            return

        stamp = nanoseconds(msg.header.stamp) + nanoseconds(msg.points[-1].time_from_start)
        if abs(self.get_clock().now().nanoseconds - stamp) > 250_000_000:
            return
        goal = tuple(msg.points[-1].positions[i] for i in indices)
        # Check both the midpoint and the endpoint of the small linear joint-space segment.
        midpoint = [(target + value) / 2 for target, value in zip(goal, actual)]
        requests = [self.request_validity(values) for values in (midpoint, goal)]
        self.pending = (goal, requests, time.monotonic())

    def request_validity(self, values):
        request = GetStateValidity.Request(group_name="arm")
        request.robot_state.is_diff = True
        state = dict(self.positions)
        state.update(zip(JOINTS, values))
        request.robot_state.joint_state.name = list(state)
        request.robot_state.joint_state.position = list(state.values())
        return self.validator.call_async(request)

    def poll(self):
        if self.pending is None:
            return
        goal, requests, start = self.pending
        if self.blocked or time.monotonic() - start > MAX_AGE:
            self.pending = None
            for request in requests:
                if not request.done():
                    request.cancel()
            if not self.blocked:
                self.block("Çarpışma kontrolü zamanında yanıt vermedi.")
            return
        if not all(request.done() for request in requests):
            return
        self.pending = None
        for request in requests:
            if request.exception() is not None:
                self.block("Çarpışma kontrolü tamamlanamadı.")
                return
            result = request.result()
            if not result.valid:
                if result.contacts:
                    contact = result.contacts[0]
                    pair = f" ({contact.contact_body_1}, {contact.contact_body_2})"
                else:
                    pair = ""
                self.block(f"MoveIt geçersiz hareketi engelledi{pair}.")
                return
        actual = self.measured()
        if actual is None:
            return
        reason = check_step(goal, actual)
        if reason:
            self.block(reason)
            return
        offset = max(abs(target - value) for target, value in zip(goal, actual))
        self.send(goal, max(0.08, offset / MAX_SPEED))


def main():
    rclpy.init()
    node = Guard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
