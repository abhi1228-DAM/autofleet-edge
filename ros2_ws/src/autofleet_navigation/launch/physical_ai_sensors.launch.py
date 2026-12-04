"""Start the single-robot Gazebo world, ROS bridges and complete TF tree."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    share = get_package_share_directory("autofleet_navigation")
    world = os.path.join(share, "worlds", "physical_ai_arena.sdf")
    start_gazebo = LaunchConfiguration("start_gazebo")
    start_bridge = LaunchConfiguration("start_bridge")
    use_sim_time = LaunchConfiguration("use_sim_time")

    gazebo = ExecuteProcess(
        cmd=["ign", "gazebo", "-s", "-r", world],
        additional_env={"DISPLAY": ":1", "LIBGL_ALWAYS_SOFTWARE": "1"},
        output="screen",
        condition=IfCondition(start_gazebo),
    )
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ros_gz_bridge",
        arguments=[
            "/model/vehicle_blue/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist",
            "/model/vehicle_blue/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry",
            "/model/vehicle_blue/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan",
            "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock",
        ],
        output="screen",
        condition=IfCondition(start_bridge),
    )
    odom_tf = Node(
        package="autofleet_navigation",
        executable="odom_tf_broadcaster",
        name="autofleet_odom_tf_broadcaster",
        parameters=[{"use_sim_time": use_sim_time, "odom_topic": "/model/vehicle_blue/odometry"}],
        output="screen",
    )
    lidar_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="autofleet_lidar_static_tf",
        arguments=["0.801", "0", "0.275", "0", "0", "0", "vehicle_blue/chassis", "vehicle_blue/lidar_link"],
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
    )
    return LaunchDescription([
        DeclareLaunchArgument("start_gazebo", default_value="true"),
        DeclareLaunchArgument("start_bridge", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        gazebo,
        bridge,
        odom_tf,
        lidar_tf,
    ])
