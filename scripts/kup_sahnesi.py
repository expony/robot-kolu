#!/usr/bin/env python3
"""Place a tabletop and a 30 mm cube in the running Robot Kolu simulation."""

from dataclasses import dataclass
import subprocess
import sys

from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
import rclpy
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive


@dataclass(frozen=True)
class Box:
    name: str
    size: tuple[float, float, float]
    center: tuple[float, float, float]
    color: str
    mass: float | None = None

    def collision_object(self):
        obj = CollisionObject()
        obj.id = self.name
        obj.header.frame_id = "base_link"
        obj.pose.position.x, obj.pose.position.y, obj.pose.position.z = self.center
        obj.pose.orientation.w = 1.0
        shape = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(self.size))
        at_origin = Pose()
        at_origin.orientation.w = 1.0
        obj.primitives = [shape]
        obj.primitive_poses = [at_origin]
        obj.operation = CollisionObject.ADD
        return obj

    def sdf(self):
        size = " ".join(str(value) for value in self.size)
        geometry = f"<geometry><box><size>{size}</size></box></geometry>"
        if self.mass is None:
            inertial = ""
            static = "true"
        else:
            x, y, z = self.size
            ixx = self.mass * (y * y + z * z) / 12
            iyy = self.mass * (x * x + z * z) / 12
            izz = self.mass * (x * x + y * y) / 12
            inertial = (f"<inertial><mass>{self.mass}</mass><inertia>"
                        f"<ixx>{ixx}</ixx><iyy>{iyy}</iyy><izz>{izz}</izz>"
                        "<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>")
            static = "false"
        return (f'<sdf version="1.9"><model name="{self.name}"><static>{static}</static>'
                f'<link name="body">{inertial}<collision name="box">{geometry}</collision>'
                f'<visual name="box">{geometry}<material><ambient>{self.color}</ambient>'
                f'<diffuse>{self.color}</diffuse></material></visual></link></model></sdf>')

    def spawn(self):
        x, y, z = (str(value) for value in self.center)
        subprocess.run([
            "ros2", "run", "ros_gz_sim", "create", "-world", "robot_lab",
            "-name", self.name, "-string", self.sdf(), "-allow_renaming=false",
            "-x", x, "-y", y, "-z", z,
        ], check=True, timeout=20)


TABLE = Box("kup_test_tabla", (0.22, 0.26, 0.30), (0.40, -0.045, 0.15), "0.31 0.35 0.37 1")
CUBE = Box("kup_test_parca", (0.030, 0.030, 0.030), (0.382, -0.098, 0.315), "0.12 0.66 0.81 1", 0.025)


def main():
    rclpy.init()
    node = Node("kup_sahnesi")
    try:
        client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
        if not client.wait_for_service(timeout_sec=8.0):
            raise RuntimeError("MoveIt sahne servisi hazır değil. RViz'i başlattığın MoveIt oturumu açık kalmalı.")
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.robot_state.is_diff = True
        request.scene.world.collision_objects = [item.collision_object() for item in (TABLE, CUBE)]
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=8.0)
        if not future.done() or not future.result().success:
            raise RuntimeError("MoveIt küp ve tablayı planlama sahnesine alamadı.")

        for item in (TABLE, CUBE):
            try:
                item.spawn()
            except (subprocess.CalledProcessError, subprocess.TimeoutExpired) as error:
                raise RuntimeError(f"Gazebo modeli eklenemedi ({item.name}): {error}") from error
        print("Tabla ve 30 mm küp Gazebo'ya ve MoveIt sahnesine eklendi.")
        return 0
    except RuntimeError as error:
        print(error, file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
