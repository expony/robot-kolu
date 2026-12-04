#!/usr/bin/env python3
"""Execute a short, explicitly simulation-only joint-space bring-up test."""

import argparse
import math
import time

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


ARM_JOINTS = (
    "j1_base", "j2_shoulder", "j3_elbow",
    "j4_wrist_roll", "j5_wrist_pitch", "j6_tool_roll",
)
ARM_SAMPLE = (0.12, -0.10, 0.20, 0.10, -0.15, 0.10)
JAW_JOINTS = ("left_jaw", "right_jaw")


class RobotDemo(Node):
    def __init__(self):
        super().__init__("robot_kolu_demo")
        self.positions = {}
        self.subscription = self.create_subscription(
            JointState, "/joint_states", self.receive_positions, qos_profile_sensor_data,
        )
        self.arm = self.trajectory_client("arm_controller")
        self.gripper = self.trajectory_client("gripper_controller")

    def trajectory_client(self, name):
        return ActionClient(self, FollowJointTrajectory, f"/{name}/follow_joint_trajectory")

    def receive_positions(self, message):
        self.positions.update(zip(message.name, message.position))

    def wait_for_positions(self, names, values, tolerance, timeout=6.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            measured = [self.positions.get(name, math.inf) for name in names]
            if all(abs(actual - goal) <= tolerance for actual, goal in zip(measured, values)):
                return measured
        raise RuntimeError(f"Expected {dict(zip(names, values))}, got {self.positions}.")

    def execute(self, client, names, positions, seconds):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(names)
        goal.trajectory.points = [
            JointTrajectoryPoint(
                positions=list(positions),
                velocities=[0.0] * len(positions),
                time_from_start=Duration(sec=seconds),
            ),
        ]
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=8.0)
        if not future.done():
            raise RuntimeError("Timed out sending trajectory goal.")
        handle = future.result()
        if not handle.accepted:
            raise RuntimeError("Controller rejected the trajectory.")
        future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, future, timeout_sec=20.0)
        if not future.done():
            canceled = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, canceled, timeout_sec=3.0)
            raise RuntimeError("Trajectory timed out. Stop Gazebo and check the controller logs.")
        response = future.result()
        if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code != 0:
            raise RuntimeError(f"Controller returned {response.status}: {response.result.error_string}")

    def cycle_jaws(self):
        for target in (0.020, 0.0):
            self.execute(self.gripper, ("left_jaw",), (target,), 4)
            left, right = self.wait_for_positions(JAW_JOINTS, (target, target), 0.0015)
            gap_mm = 44.0 - 1000.0 * (left + right)
            self.get_logger().info(f"Measured jaw opening: {gap_mm:.1f} mm")

    def run(self, gripper_only=False):
        if gripper_only:
            if not self.gripper.wait_for_server(timeout_sec=15.0):
                raise RuntimeError("Gripper trajectory controller unavailable.")
            for _ in range(3):
                self.cycle_jaws()
            self.get_logger().info("Three gripper cycles verified.")
            return

        for client in (self.arm, self.gripper):
            if not client.wait_for_server(timeout_sec=15.0):
                raise RuntimeError("Trajectory controller unavailable. Check the simulator launch.")
        start = (0.0,) * len(ARM_JOINTS)
        self.wait_for_positions(ARM_JOINTS + JAW_JOINTS, start + (0.0, 0.0), 0.01)
        self.execute(self.arm, ARM_JOINTS, ARM_SAMPLE, 4)
        self.wait_for_positions(ARM_JOINTS, ARM_SAMPLE, 0.025)
        self.get_logger().info("Six joint targets verified.")

        self.cycle_jaws()

        self.execute(self.arm, ARM_JOINTS, start, 4)
        self.wait_for_positions(ARM_JOINTS, start, 0.025)
        self.get_logger().info("Returned to the start pose.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gripper-only", action="store_true", help="Check three close/open cycles.")
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init()
    node = RobotDemo()
    try:
        node.run(gripper_only=args.gripper_only)
        return 0
    except (RuntimeError, ValueError) as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
