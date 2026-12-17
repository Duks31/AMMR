import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter, SetRemap

# The skid-steer controller (diff_drive_controller) listens here.
DRIVE_CMD_TOPIC = "/skid_steer_controller/cmd_vel_unstamped"


def nav2_navigation(nav2_bringup, use_sim, nav2_params):
    """
    Nav2 planner/controller/BT stack.

    Velocity path inside navigation_launch.py (Humble):
        controller_server  --cmd_vel_nav-->  velocity_smoother  --cmd_vel_smoothed (-> cmd_vel)
        behavior_server    --cmd_vel  (spin / backup / drive_on_heading recoveries)

    Launch-level remaps are applied *before* each node's own remaps and the
    first matching rule wins, so we only remap the two outputs, by name,
    instead of a blanket /cmd_vel remap (which would make controller_server
    bypass the velocity smoother).
    """
    return GroupAction(
        actions=[
            SetRemap(src="cmd_vel_smoothed", dst=DRIVE_CMD_TOPIC),
            SetRemap(src="behavior_server:cmd_vel", dst=DRIVE_CMD_TOPIC),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_bringup, "launch", "navigation_launch.py")
                ),
                launch_arguments={
                    "use_sim_time": use_sim,
                    "params_file": nav2_params,
                }.items(),
            ),
        ]
    )


def launch_setup(context, *args, **kwargs):
    use_sim = LaunchConfiguration("use_sim_time").perform(context)
    mode = LaunchConfiguration("mode").perform(context)
    map_yaml = os.path.expanduser(LaunchConfiguration("map").perform(context))

    cika_bringup = get_package_share_directory("cika_bringup")
    nav2_bringup = get_package_share_directory("nav2_bringup")
    slam_toolbox_dir = get_package_share_directory("slam_toolbox")

    if use_sim == "true":
        ekf_params = os.path.join(cika_bringup, "config", "ekf_sim.yaml")
        nav2_params = os.path.join(cika_bringup, "config", "nav2_params_sim.yaml")
    else:
        ekf_params = os.path.join(cika_bringup, "config", "ekf_real.yaml")
        nav2_params = os.path.join(cika_bringup, "config", "nav2_params_real.yaml")

    slam_params = os.path.join(cika_bringup, "config", "mapper_params_online_async.yaml")

    actions = [
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            output="screen",
            parameters=[ekf_params, {"use_sim_time": use_sim == "true"}],
        )
    ]

    if mode == "slam":
        # slam_toolbox owns map -> odom and publishes /map. Nav2 runs on top of
        # the growing map so you can explore with "Nav2 Goal" clicks in RViz
        # (or keep driving with the joystick).
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(slam_toolbox_dir, "launch", "online_async_launch.py")
                ),
                launch_arguments={
                    "use_sim_time": use_sim,
                    "slam_params_file": slam_params,
                }.items(),
            )
        )
        actions.append(nav2_navigation(nav2_bringup, use_sim, nav2_params))

    elif mode == "navigation":
        if not os.path.isfile(map_yaml):
            actions.append(
                LogInfo(
                    msg=f"[cika_nav] Map '{map_yaml}' not found. Build one with "
                    "mode:=slam, then save it with: ros2 run nav2_map_server "
                    "map_saver_cli -f ~/cika_maps/cika_map"
                )
            )
        # map_server + AMCL own map -> odom.
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_bringup, "launch", "localization_launch.py")
                ),
                launch_arguments={
                    "use_sim_time": use_sim,
                    "map": map_yaml,
                    "params_file": nav2_params,
                }.items(),
            )
        )
        actions.append(nav2_navigation(nav2_bringup, use_sim, nav2_params))

    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "mode",
                default_value="slam",
                choices=["slam", "navigation"],
                description="slam = build a map (Nav2 runs on the live map), "
                "navigation = AMCL on a saved map + Nav2",
            ),
            DeclareLaunchArgument(
                "use_sim_time", default_value="true", description="Use simulation time"
            ),
            DeclareLaunchArgument(
                "map",
                default_value="~/cika_maps/cika_map.yaml",
                description="Map yaml used in navigation mode",
            ),
            SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
            OpaqueFunction(function=launch_setup),
        ]
    )
