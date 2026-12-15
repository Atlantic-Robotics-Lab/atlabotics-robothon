"""Start only the moveit_interface node. move_group has to be running already:

ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=ur5e
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    urdf = get_package_share_directory("ur_description") + "/urdf/ur.urdf.xacro"

    moveit_config = (
        MoveItConfigsBuilder("ur", package_name="ur_moveit_config_builder")
        .robot_description(file_path=urdf, mappings={"ur_type": "ur5e", "name": "ur"})
        .robot_description_semantic(file_path="srdf/ur.srdf.xacro", mappings={"name": "ur"})
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    moveit_interface = Node(
        package="moveit_interface",
        executable="moveit_interface",
        output="screen",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
            moveit_config.planning_pipelines,
            # empty = use robot.config_file from move_group_params.yaml
            {"robot_config_file": LaunchConfiguration("robot_config_file")},
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_config_file",
                default_value="",
                description="Robot setup YAML, relative to config/ (for example robot/ur5e.yaml)",
            ),
            moveit_interface,
        ]
    )
