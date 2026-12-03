"""Full simulation-only LiDAR SLAM + Nav2 stack for the single blue robot."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from ament_index_python.packages import get_package_share_directory
import os


def _launch_nav2(context, *args, **kwargs):
    enabled = LaunchConfiguration("start_nav2").perform(context).lower() in ("true", "1", "yes")
    if not enabled:
        return []
    nav2_share = get_package_share_directory("nav2_bringup")
    share = get_package_share_directory("autofleet_navigation")
    params = os.path.join(share, "config", "nav2_params.yaml")
    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_share, "launch", "navigation_launch.py")),
        launch_arguments={
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "params_file": params,
            "autostart": "True",
            "use_composition": "False",
        }.items(),
    )
    return [GroupAction(actions=[SetRemap(src="/cmd_vel", dst="/model/vehicle_blue/cmd_vel"), include])]


def generate_launch_description():
    share = get_package_share_directory("autofleet_navigation")
    sensors_launch = os.path.join(share, "launch", "physical_ai_sensors.launch.py")
    slam_params = os.path.join(share, "config", "slam_toolbox.yaml")
    start_gazebo = LaunchConfiguration("start_gazebo")
    start_bridge = LaunchConfiguration("start_bridge")
    start_slam = LaunchConfiguration("start_slam")
    start_nav2 = LaunchConfiguration("start_nav2")
    use_sim_time = LaunchConfiguration("use_sim_time")

    sensors = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sensors_launch),
        launch_arguments={
            "start_gazebo": start_gazebo,
            "start_bridge": start_bridge,
            "use_sim_time": use_sim_time,
        }.items(),
    )
    slam = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[slam_params, {"use_sim_time": use_sim_time}],
        condition=IfCondition(start_slam),
    )
    delayed_navigation = TimerAction(
        period=3.0,
        actions=[slam, OpaqueFunction(function=_launch_nav2)],
    )
    return LaunchDescription([
        DeclareLaunchArgument("start_gazebo", default_value="true"),
        DeclareLaunchArgument("start_bridge", default_value="true"),
        DeclareLaunchArgument("start_slam", default_value="true"),
        DeclareLaunchArgument("start_nav2", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        sensors,
        delayed_navigation,
    ])
