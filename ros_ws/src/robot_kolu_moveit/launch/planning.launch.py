"""Connect MoveIt to the robot that is already running in Gazebo."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    share = Path(get_package_share_directory("robot_kolu_moveit"))
    sim = Path(get_package_share_directory("robot_kolu_gazebo"))
    config = (
        MoveItConfigsBuilder("robot_kolu", package_name="robot_kolu_moveit")
        .robot_description(
            file_path=sim / "urdf" / "robot_kolu.urdf.xacro",
            mappings={"controllers_file": str(sim / "config" / "controllers.yaml")},
        )
        .robot_description_semantic(file_path="config/robot_kolu.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(
            file_path="config/moveit_controllers.yaml",
            moveit_manage_controllers=False,
        )
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .planning_scene_monitor(publish_robot_description_semantic=True)
        .to_moveit_configs()
    )

    simulated_time = {"use_sim_time": True}
    mode = LaunchConfiguration("mode")
    planned_execution = PythonExpression(["'", mode, "' == 'plan'"])
    servo_enabled = PythonExpression(["'", mode, "' != 'plan'"])
    live_servo = PythonExpression(["'", mode, "' == 'servo'"])
    servo_output = PythonExpression([
        "'/servo_node/trajectory_candidate' if '", mode,
        "' == 'servo' else '/servo_node/preview_trajectory'",
    ])
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true", description="Open RViz."),
        DeclareLaunchArgument(
            "mode",
            default_value="plan",
            choices=["plan", "servo_preview", "servo"],
            description="Planned execution, Servo dry run, or Servo control of Gazebo.",
        ),
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            parameters=[
                config.to_dict(),
                simulated_time,
                {"allow_trajectory_execution": ParameterValue(planned_execution, value_type=bool)},
            ],
            output="screen",
        ),
        Node(
            package="moveit_servo",
            executable="servo_node",
            name="servo_node",
            parameters=[
                str(share / "config" / "servo.yaml"),
                config.robot_description,
                config.robot_description_semantic,
                config.robot_description_kinematics,
                config.joint_limits,
                simulated_time,
                {
                    "update_period": 0.02,
                    "planning_group_name": "arm",
                    "moveit_servo.command_out_topic": ParameterValue(servo_output, value_type=str),
                },
            ],
            condition=IfCondition(servo_enabled),
            output="screen",
        ),
        Node(
            package="robot_kolu_moveit",
            executable="servo_guard",
            parameters=[simulated_time],
            condition=IfCondition(live_servo),
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(share / "config" / "planning.rviz")],
            parameters=[
                config.robot_description,
                config.robot_description_semantic,
                config.robot_description_kinematics,
                config.planning_pipelines,
                config.joint_limits,
                simulated_time,
            ],
            condition=IfCondition(LaunchConfiguration("rviz")),
            output="screen",
        ),
    ])
