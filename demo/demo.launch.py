"""Panda + MoveIt 2 + RViz with vegam_moveit as the OMPL response adapter.

Based on moveit_resources_panda_moveit_config/launch/demo.launch.py, trimmed to
the OMPL pipeline. ros2_control runs mock hardware, so execution in RViz
follows the timed trajectory exactly.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("moveit_resources_panda")
        .robot_description(file_path="config/panda.urdf.xacro")
        .robot_description_semantic(file_path="config/panda.srdf")
        .planning_scene_monitor(
            publish_robot_description=True, publish_robot_description_semantic=True
        )
        .trajectory_execution(file_path="config/gripper_moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    # Lower every arm joint's jerk limit (the Panda config ships 300 rad/s^3) so the
    # jerk-limited ramps are easy to see.
    max_jerk = float(os.environ.get("DEMO_MAX_JERK", "50"))
    for name, lim in moveit_config.joint_limits["robot_description_planning"]["joint_limits"].items():
        if name.startswith("panda_joint"):
            lim.update(has_jerk_limits=True, max_jerk=max_jerk)

    # Swap MoveIt's default time parameterization for Vegam (see config/vegam.yaml).
    ompl = moveit_config.planning_pipelines["ompl"]
    ompl["response_adapters"] = [
        "vegam_moveit/AddVegamTimeParameterization",
        "default_planning_response_adapters/ValidateSolution",
        "default_planning_response_adapters/DisplayMotionPath",
    ]
    ompl["vegam"] = {
        "sample_period": 0.004,
        "blend_tolerance": 0.01,
        "max_blend_retries": 3,
        "require_jerk_limits": True,
    }

    panda_share = get_package_share_directory("moveit_resources_panda_moveit_config")
    rviz_config = os.environ.get("DEMO_RVIZ_CONFIG", "/demo/demo.rviz")
    nodes = [
            Node(
                package="moveit_ros_move_group",
                executable="move_group",
                output="screen",
                parameters=[moveit_config.to_dict()],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                output="log",
                arguments=["-d", rviz_config],
                parameters=[
                    moveit_config.robot_description,
                    moveit_config.robot_description_semantic,
                    moveit_config.planning_pipelines,
                    moveit_config.robot_description_kinematics,
                    moveit_config.joint_limits,
                ],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                arguments=["0", "0", "0", "0", "0", "0", "world", "panda_link0"],
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[moveit_config.robot_description],
            ),
            Node(
                package="controller_manager",
                executable="ros2_control_node",
                parameters=[os.path.join(panda_share, "config", "ros2_controllers.yaml")],
                remappings=[("/controller_manager/robot_description", "/robot_description")],
                output="screen",
            ),
            *[
                Node(
                    package="controller_manager",
                    executable="spawner",
                    arguments=[name, "-c", "/controller_manager"],
                )
                for name in (
                    "joint_state_broadcaster",
                    "panda_arm_controller",
                    "panda_hand_controller",
                )
            ],
        ]
    if os.environ.get("DEMO_PLOT", "1") != "0":
        nodes.append(
            ExecuteProcess(
                cmd=["python3", os.path.join(os.path.dirname(__file__), "plot_panel.py")],
                output="screen",
            )
        )
    return LaunchDescription(nodes)
