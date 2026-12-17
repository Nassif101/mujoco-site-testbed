"""The test bed in ROS 2: the bridge on one scenario (the plant, its clock, odometry, joint states, lidar, workers and
the boxes for RViz), the robot's description and transforms, RViz, and optionally the arm's controllers.

    ros2 launch mujoco_site_testbed testbed.launch.py [scenario:=v2_open_yard_nav] [catalog:=] [seed:=1]
        [real_time_factor:=1.0] [arm_control:=false] [rviz:=true] [run_dir:=]

Drive with /cmd_vel (e.g. `ros2 run teleop_twist_keyboard teleop_twist_keyboard`); with arm_control:=true the arm
follows /arm_controller/follow_joint_trajectory.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory("mujoco_site_testbed"))
    robot_description = (share / "robot" / "mobile_manipulator.urdf").read_text(encoding="utf-8")
    arguments = [
        DeclareLaunchArgument("scenario", default_value="v2_open_yard_nav", description="a scenario of the catalog"),
        DeclareLaunchArgument("catalog", default_value="", description="a catalog file (empty: the test bed's)"),
        DeclareLaunchArgument("seed", default_value="1"),
        DeclareLaunchArgument("real_time_factor", default_value="1.0"),
        DeclareLaunchArgument("arm_control", default_value="false", description="the arm's controllers"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("run_dir", default_value="", description="where plant_truth.json goes (empty: none)"),
    ]
    bridge = Node(
        package="mujoco_site_testbed", executable="testbed_bridge", name="testbed_bridge", output="screen",
        parameters=[{
            "scenario": ParameterValue(LaunchConfiguration("scenario"), value_type=str),
            "catalog": ParameterValue(LaunchConfiguration("catalog"), value_type=str),
            "seed": ParameterValue(LaunchConfiguration("seed"), value_type=int),
            "real_time_factor": ParameterValue(LaunchConfiguration("real_time_factor"), value_type=float),
            "arm_control": ParameterValue(LaunchConfiguration("arm_control"), value_type=bool),
            "run_dir": ParameterValue(LaunchConfiguration("run_dir"), value_type=str),
        }])
    map_to_odom = Node(
        package="tf2_ros", executable="static_transform_publisher", name="map_to_odom",
        arguments=["--frame-id", "map", "--child-frame-id", "odom"], parameters=[{"use_sim_time": True}])
    state_publisher = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}])
    rviz = Node(
        package="rviz2", executable="rviz2", arguments=["-d", str(share / "rviz" / "testbed.rviz")],
        parameters=[{"use_sim_time": True}], condition=IfCondition(LaunchConfiguration("rviz")))
    # the bridge hosts the controller manager; the spawners load the arm's controllers into it
    spawners = Node(
        package="controller_manager", executable="spawner",
        arguments=["arm_joint_state_broadcaster", "arm_controller", "--controller-manager-timeout", "60"],
        output="screen", condition=IfCondition(LaunchConfiguration("arm_control")))
    return LaunchDescription(arguments + [bridge, map_to_odom, state_publisher, rviz, spawners])
