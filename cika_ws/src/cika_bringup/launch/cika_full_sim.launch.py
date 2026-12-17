import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    # Get package directories
    bringup_dir = get_package_share_directory("cika_bringup")
    nav_dir = get_package_share_directory("cika_navigation")

    mode_arg = DeclareLaunchArgument(
        name="mode",
        default_value="slam",
        choices=["slam", "navigation"],
        description="slam = build map, navigation = localize + Nav2",
    )   

    gui_arg = DeclareLaunchArgument(
        name="gui",
        default_value="false",
        description="Launch Gazebo GUI",
    )

    map_arg = DeclareLaunchArgument(
        name="map",
        default_value="~/cika_maps/cika_map.yaml",
        description="Saved map yaml, used when mode:=navigation",
    )

    rviz_arg = DeclareLaunchArgument(
        name="rviz",
        default_value="true",
        description="Launch RViz",
    )

    mission_arg = DeclareLaunchArgument(
        name="mission",
        default_value="false",
        description="true = also run the arm (MoveIt + task_server), the sim waste "
                    "detector and the task manager: the full find, pick and sort loop",
    )

    mode = LaunchConfiguration("mode")
    mission = IfCondition(LaunchConfiguration("mission"))

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, "launch", "gazebo.launch.py")
        ),
        launch_arguments={
            "gui": LaunchConfiguration("gui"),
            "use_sim_time": "true"
        }.items(),
    )

    nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_dir, "launch", "cika_nav.launch.py")), 
        launch_arguments={
            "use_sim_time": "true",
            "mode": mode,
            "map": LaunchConfiguration("map"),
        }.items(),
    )

    # Include Display Launch
    display_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_dir, "launch", "display.launch.py")),
        launch_arguments={"use_sim_time": "true"}.items(),
    )

    # ── Mission: arm, sim detector, task manager ─────────────────────────────
    moveit_config = (
        MoveItConfigsBuilder("robot_arm", package_name="cika_manipulator")
        .robot_description(file_path=os.path.join(
            get_package_share_directory("cika_description"), "urdf", "cika.xacro"))
        .robot_description_semantic(file_path="config/cika.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    moveit_params = [moveit_config.to_dict(), {"use_sim_time": True}]

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=moveit_params + [{"publish_robot_description_semantic": True}],
        condition=mission,
    )
    task_server = Node(
        package="cika_manipulator",
        executable="task_server",
        name="task_server",
        output="screen",
        # The sim gripper opens wider than the SRDF "open" pose allows on the real one.
        parameters=moveit_params + [{"gripper_open_position": 1.3}],
        condition=mission,
    )
    waste_detector = Node(
        package="cika_bringup",
        executable="sim_waste_detector",
        output="screen",
        parameters=[{"use_sim_time": True}],
        condition=mission,
    )
    task_manager = Node(
        package="cika_task_manager",
        executable="task_manager_node.py",
        name="task_manager_node",
        output="screen",
        parameters=[
            os.path.join(get_package_share_directory("cika_task_manager"), "config", "task_manager.yaml"),
            {"use_sim_time": True},
        ],
        condition=mission,
    )

    delayed_nav = TimerAction(period=12.0, actions=[nav_launch])
    # The arm needs its controllers (spawned by gazebo.launch.py); the task manager
    # waits for Nav2 and the arm action servers itself, so it starts last.
    delayed_arm = TimerAction(period=15.0, actions=[move_group, task_server, waste_detector])
    delayed_task_manager = TimerAction(period=25.0, actions=[task_manager])
    delayed_display = TimerAction(period=17.0, actions=[display_launch],
                                  condition=IfCondition(LaunchConfiguration("rviz")))

    return LaunchDescription([
        mode_arg, # --- 3. RETURN IT: Make sure the master launch knows it exists ---
        gui_arg,
        map_arg,
        mission_arg,
        rviz_arg,
        gazebo_launch,
        delayed_nav,
        delayed_display,
        delayed_arm,
        delayed_task_manager,
    ])
