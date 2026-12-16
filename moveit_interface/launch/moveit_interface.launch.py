"""Start only the moveit_interface node, for the robot given by robot:=ur5e (default) or robot:=fr3.

move_group has to be running already:

  ur5e:  ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=ur5e
  fr3:   franka_fr3_moveit_config's moveit.launch.py, with move_group/ExecuteTaskSolutionCapability
         added to the move_group capabilities (MTC needs it to execute)

The robot argument selects the robot model the node plans with and the setup file
config/robot/<robot>.yaml (arm group, base frame, tool frames, gripper, named poses).
robot_config_file:=robot/other.yaml overrides the setup file.
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

ROBOTS = ["ur5e", "fr3"]


def _share(package, needed_for):
    try:
        return get_package_share_directory(package)
    except PackageNotFoundError:
        raise RuntimeError(
            f"robot:={needed_for} needs the package '{package}', which is not installed "
            "or not sourced."
        )


def _require_file(path, needed_for):
    if not os.path.isfile(path):
        raise RuntimeError(f"robot:={needed_for}: expected file not found: {path}")
    return path


def _ur5e_config():
    urdf = _require_file(
        os.path.join(_share("ur_description", "ur5e"), "urdf", "ur.urdf.xacro"), "ur5e"
    )
    return (
        MoveItConfigsBuilder("ur", package_name="ur_moveit_config_builder")
        .robot_description(file_path=urdf, mappings={"ur_type": "ur5e", "name": "ur"})
        .robot_description_semantic(file_path="srdf/ur.srdf.xacro", mappings={"name": "ur"})
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )


def _fr3_config():
    # Robot model from franka_description (links fr3_link0..8, fr3_hand, fr3_hand_tcp).
    franka = _share("franka_description", "fr3")
    urdf = _require_file(os.path.join(franka, "robots", "fr3", "fr3.urdf.xacro"), "fr3")
    srdf = _require_file(os.path.join(franka, "robots", "fr3", "fr3.srdf.xacro"), "fr3")
    return (
        MoveItConfigsBuilder("fr3", package_name="fr3_moveit_config_builder")
        .robot_description(file_path=urdf, mappings={"hand": "true", "ee_id": "franka_hand"})
        .robot_description_semantic(file_path=srdf, mappings={"hand": "true", "ee_id": "franka_hand"})
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )


def _launch_setup(context):
    robot = LaunchConfiguration("robot").perform(context)
    if robot == "ur5e":
        moveit_config = _ur5e_config()
    elif robot == "fr3":
        moveit_config = _fr3_config()
    else:
        raise RuntimeError(f"Unknown robot '{robot}', use one of {ROBOTS}")

    # The setup file always follows the robot, so a robot:=fr3 launch can never run with the
    # UR names from move_group_params.yaml.
    robot_config_file = LaunchConfiguration("robot_config_file").perform(context)
    if not robot_config_file:
        robot_config_file = f"robot/{robot}.yaml"

    return [
        Node(
            package="moveit_interface",
            executable="moveit_interface",
            output="screen",
            parameters=[
                moveit_config.robot_description,
                moveit_config.robot_description_semantic,
                moveit_config.robot_description_kinematics,
                moveit_config.joint_limits,
                moveit_config.planning_pipelines,
                {"robot_config_file": robot_config_file},
            ],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot",
                default_value="ur5e",
                choices=ROBOTS,
                description="Robot to plan for",
            ),
            DeclareLaunchArgument(
                "robot_config_file",
                default_value="",
                description="Robot setup YAML relative to config/. Empty = robot/<robot>.yaml",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )


# ---------------------------------------------------------------------------
# Not in use, kept for later: start move_group (and RViz) from this launch, so the vendor
# launch only has to run the hardware (ur_control.launch.py / franka_bringup franka.launch.py
# with franka_fr3_moveit_config's fr3_ros_controllers.yaml). Tested on fake hardware with
# go_home, without RViz. To enable:
#   1. uncomment the constants and _move_group_nodes() below, above _launch_setup()
#   2. in _launch_setup(), replace "return [interface node]" with the lines under "return"
#   3. add the two launch arguments to generate_launch_description()
#   4. uncomment the two exec_depend lines in package.xml
# ---------------------------------------------------------------------------
#
# # Only the RViz layout is taken from the vendor MoveIt packages.
# RVIZ_CONFIGS = {
#     "ur5e": ("ur_moveit_config", "view_robot.rviz"),
#     "fr3": ("franka_fr3_moveit_config", "moveit.rviz"),
# }
#
#
# def _move_group_nodes(context, robot, moveit_config):
#     nodes = [
#         Node(
#             package="moveit_ros_move_group",
#             executable="move_group",
#             output="screen",
#             parameters=[
#                 moveit_config.to_dict(),
#                 {"capabilities": "move_group/ExecuteTaskSolutionCapability"},
#             ],
#         )
#     ]
#     if robot == "fr3":
#         # franka_bringup starts only the broadcasters, not the arm controller.
#         nodes.append(
#             Node(
#                 package="controller_manager",
#                 executable="spawner",
#                 arguments=["fr3_arm_controller", "--controller-manager-timeout", "60"],
#                 output="screen",
#             )
#         )
#     if LaunchConfiguration("rviz").perform(context).lower() == "true":
#         package, name = RVIZ_CONFIGS[robot]
#         nodes.append(
#             Node(
#                 package="rviz2",
#                 executable="rviz2",
#                 output="log",
#                 arguments=["-d", os.path.join(_share(package, robot), "rviz", name)],
#                 parameters=[
#                     moveit_config.robot_description,
#                     moveit_config.robot_description_semantic,
#                     moveit_config.robot_description_kinematics,
#                     moveit_config.planning_pipelines,
#                 ],
#             )
#         )
#     return nodes
#
# --- return (the Node above assigned to `interface`) ---
#
#     if LaunchConfiguration("move_group").perform(context).lower() != "true":
#         return [interface]
#
#     return _move_group_nodes(context, robot, moveit_config) + [interface]
#
# --- launch arguments ---
#
#             DeclareLaunchArgument(
#                 "move_group",
#                 default_value="false",
#                 choices=["true", "false"],
#                 description="Also start move_group (only if no other move_group is running)",
#             ),
#             DeclareLaunchArgument(
#                 "rviz",
#                 default_value="true",
#                 choices=["true", "false"],
#                 description="Start RViz together with move_group (ignored if move_group:=false)",
#             ),
