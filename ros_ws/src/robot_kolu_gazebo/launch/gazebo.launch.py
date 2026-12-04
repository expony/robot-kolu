"""Bring up the arm in Gazebo and load its trajectory controllers."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription
from launch.actions import RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    share = Path(get_package_share_directory("robot_kolu_gazebo"))
    gazebo_share = Path(get_package_share_directory("ros_gz_sim"))
    gui = LaunchConfiguration("gui")
    render_engine = LaunchConfiguration("render_engine")
    world = str(share / "worlds" / "robot_lab.sdf")
    robot_description = xacro.process_file(
        str(share / "urdf" / "robot_kolu.urdf.xacro"),
        mappings={
            "controllers_file": str(share / "config" / "controllers.yaml"),
            # Keep nominal jaw commands off DART's hard stops in Gazebo.
            "jaw_physics_clearance": "0.001",
        },
    ).toxml()

    def simulator(args, condition):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo_share / "launch" / "gz_sim.launch.py")),
            launch_arguments={"gz_args": args}.items(),
            condition=condition,
        )

    def spawner(*controllers):
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                *controllers,
                "--controller-manager", "/controller_manager",
                "--controller-manager-timeout", "45",
                "--switch-timeout", "20",
            ],
            output="screen",
        )

    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"use_sim_time": True, "robot_description": robot_description}],
        output="screen",
    )
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-world", "robot_lab", "-name", "robot_kolu", "-topic", "/robot_description"],
        output="screen",
    )
    controllers = spawner("joint_state_broadcaster", "arm_controller", "gripper_controller")

    def after_spawn(event, _context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason="Gazebo model spawn failed."))]
        return [controllers]

    def after_controllers(event, _context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason="Robot controller startup failed."))]
        return []

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="Start Gazebo GUI."),
        DeclareLaunchArgument(
            "render_engine",
            default_value="ogre2",
            choices=["ogre", "ogre2"],
            description="Gazebo GUI renderer. Use ogre for older graphics drivers.",
        ),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=after_spawn)),
        RegisterEventHandler(OnProcessExit(target_action=controllers, on_exit=after_controllers)),
        simulator([f'-r "{world}" --render-engine ', render_engine], IfCondition(gui)),
        simulator(f'-s -r "{world}"', UnlessCondition(gui)),
        clock_bridge,
        state_publisher,
        spawn,
    ])
