#!/usr/bin/env python3
"""Send one short, low-speed Cartesian jog to MoveIt Servo in the simulator."""

import argparse
import time

from geometry_msgs.msg import TwistStamped
from moveit_msgs.msg import ServoStatus
from moveit_msgs.srv import ServoCommandType
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory


PREVIEW = "/servo_node/preview_trajectory"
CONTROLLER = "/arm_controller/joint_trajectory"
CANDIDATE = "/servo_node/trajectory_candidate"
HALTS = {
    ServoStatus.INVALID,
    ServoStatus.HALT_FOR_COLLISION,
    ServoStatus.HALT_FOR_SINGULARITY,
    ServoStatus.JOINT_BOUND,
}


class Jog(Node):
    def __init__(self, topic):
        super().__init__("robot_kolu_jog", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.publisher = self.create_publisher(TwistStamped, "/servo_node/delta_twist_cmds", 10)
        self.status_sub = self.create_subscription(ServoStatus, "/servo_node/status", self.status, 10)
        self.trajectory_sub = self.create_subscription(JointTrajectory, topic, self.trajectory, 10)
        if topic == CONTROLLER:
            self.create_subscription(String, "/robot_kolu/servo_guard", self.guard_status, 10)
        self.latest_code = None
        self.halt_message = None
        self.received = 0

    def call(self, service, name, request):
        client = self.create_client(service, name)
        if not client.wait_for_service(timeout_sec=8.0):
            raise RuntimeError(f"Service unavailable: {name}")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=4.0)
        if not future.done():
            raise RuntimeError(f"Service timeout: {name}")
        return future.result()

    def status(self, msg):
        if msg.code != self.latest_code:
            self.get_logger().info(f"Servo [{msg.code}]: {msg.message}")
            self.latest_code = msg.code
        if msg.code in HALTS and self.halt_message is None:
            self.halt_message = msg.message

    def trajectory(self, msg):
        if msg.points:
            self.received += 1

    def guard_status(self, msg):
        self.halt_message = msg.data

    def send(self, axis, speed):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        setattr(msg.twist.linear, axis, speed)
        self.publisher.publish(msg)

    def wait_for_clock(self):
        initial = self.get_clock().now().nanoseconds
        deadline = time.monotonic() + 6.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.publisher.get_subscription_count() and self.get_clock().now().nanoseconds > initial:
                return
        raise RuntimeError("Gazebo clock is paused or the Servo subscriber is unavailable.")

    def run(self, direction, expected_output):
        params = GetParameters.Request(names=["moveit_servo.command_out_topic"])
        result = self.call(GetParameters, "/servo_node/get_parameters", params)
        servo_output = CANDIDATE if expected_output == CONTROLLER else PREVIEW
        if not result.values or result.values[0].string_value != servo_output:
            raise RuntimeError(f"This jog expects {expected_output}. Check the launch mode.")

        mode = ServoCommandType.Request(command_type=ServoCommandType.Request.TWIST)
        if not self.call(ServoCommandType, "/servo_node/switch_command_type", mode).success:
            raise RuntimeError("Servo rejected TWIST mode.")
        self.wait_for_clock()
        self.halt_message = None
        initial_count = self.received
        axis, sign = direction
        speed = 0.6 if sign == "+" else -0.6
        start = self.get_clock().now().nanoseconds
        deadline = time.monotonic() + 6.0
        next_send = time.monotonic()
        try:
            while self.get_clock().now().nanoseconds - start < 500_000_000:
                if self.halt_message:
                    raise RuntimeError(f"Servo halted: {self.halt_message}")
                now = time.monotonic()
                if now >= deadline:
                    raise RuntimeError("Gazebo clock stopped or ran too slowly.")
                if now >= next_send:
                    self.send(axis, speed)
                    next_send = now + 0.025
                rclpy.spin_once(self, timeout_sec=max(0.0, next_send - time.monotonic()))
        finally:
            if rclpy.ok():
                for _ in range(3):
                    self.send(axis, 0.0)
                    rclpy.spin_once(self, timeout_sec=0.03)
        if self.halt_message:
            raise RuntimeError(f"Servo halted: {self.halt_message}")
        count = self.received - initial_count
        if count == 0:
            raise RuntimeError(f"No trajectory received on {expected_output}. Check Servo status.")
        self.get_logger().info(f"Received {count} Servo trajectories on {expected_output}.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("direction", choices=["x+", "x-", "y+", "y-", "z+", "z-"])
    parser.add_argument("--apply", action="store_true", help="Require the Gazebo output mode.")
    args = parser.parse_args()
    rclpy.init(args=[])
    expected = CONTROLLER if args.apply else PREVIEW
    node = Jog(expected)
    try:
        node.run(args.direction, expected)
        return 0
    except RuntimeError as error:
        node.get_logger().error(str(error))
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
