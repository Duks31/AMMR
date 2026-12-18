import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit


def generate_launch_description():
    cika_description = get_package_share_directory("cika_description")
    ros_gz_sim = get_package_share_directory("ros_gz_sim")

    controllers_yaml = os.path.join(cika_description, "config", "controllers.yaml")

    bridge_config = os.path.join(
        get_package_share_directory("cika_bringup"), "config", "ros_gz_bridge.yaml"
    )

    model_arg = DeclareLaunchArgument(
        name="model",
        default_value=os.path.join(cika_description, "urdf", "cika.xacro"),
        description="Absolute path to robot xacro file",
    )

    gui_arg = DeclareLaunchArgument(
        name="gui",
        default_value="true",
        choices=["true", "false"],
        description="Flag to enable/disable Gazebo GUI (true for GUI, false for headless)",
    )

    gazebo_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=[str(Path(cika_description).parent.resolve())],
    )

    robot_description = ParameterValue(
        Command(["xacro ", LaunchConfiguration("model"), " joint_limit_margin:=0.05"]),
        value_type=str,
    )

    world_path = os.path.join(cika_description, "worlds", "warehouse_world.sdf")

    laser_filter_yaml = os.path.join(
        get_package_share_directory("cika_bringup"), "config", "laser_filter.yaml"
    )

    joy_ps5_params = os.path.join(
        get_package_share_directory("cika_bringup"), "config", "joy_ps5.yaml"
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {
                "robot_description": robot_description,
                "use_sim_time": True,
            }
        ],
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        launch_arguments=[
            (
                "gz_args",
                [
                    PythonExpression(
                        [
                            "'-s ' if '",
                            LaunchConfiguration("gui"),
                            "' == 'false' else ''",
                        ]
                    ),
                    "-v 2 -r ",
                    world_path,
                ],
            )
        ],
    )

    ros_gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"config_file": bridge_config}],
        output="screen",
    )

    spawn_entity_node = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic",
            "robot_description",
            "-name",
            "cika",
            "-x",
            "0.0",
            "-y",
            "0.0",
            "-z",
            "0.15",
        ],
    )

    gz_spawn_entity = TimerAction(
        period=3.0,
        actions=[spawn_entity_node],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "120",
        ],
    )

    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
            "--service-call-timeout",
            "30.0",
        ],
    )

    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "gripper_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
            "--service-call-timeout",
            "30.0",
        ],
    )

    # GazeboSimROS2ControlPlugin owns this 
    # ros2_control_node = Node(
    #     package="controller_manager",
    #     executable="ros2_control_node",
    #     parameters=[
    #         {"robot_description": robot_description},
    #         controllers_yaml,
    #         {"use_sim_time": True},
    #     ],
    #     output="screen",
    # )

    skid_steer_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "skid_steer_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "120",
        ],
        remappings=[
            ("/cmd_vel", "/skid_steer_controller/cmd_vel_unstamped"),
        ],
    )

    nvidia_offload = SetEnvironmentVariable(name="__NV_PRIME_RENDER_OFFLOAD", value="1")
    nvidia_vendor = SetEnvironmentVariable(
        name="__GLX_VENDOR_LIBRARY_NAME", value="nvidia"
    )

    laser_filter_node = Node(
        package="laser_filters",
        executable="scan_to_scan_filter_chain",
        # Keep the default node name: laser_filter.yaml is keyed on
        # scan_to_scan_filter_chain, so renaming the node drops every filter.
        parameters=[laser_filter_yaml],
        remappings=[("scan", "/scan_raw"), ("scan_filtered", "/scan")],
        output="screen",
    )

    joy_ps5_node = Node(
        package="joy",
        executable="joy_node",
        parameters=[joy_ps5_params],
    )

    joy_ps5_teleop_node = Node(
        package="teleop_twist_joy",
        executable="teleop_node",
        parameters=[joy_ps5_params],
        remappings=[("/cmd_vel", "/skid_steer_controller/cmd_vel_unstamped")],
    )

    delay_joint_state_broadcaster_after_spawn = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_entity_node,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    # This creates the "waiting room"
    delayed_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner, 
            on_exit=[
                skid_steer_controller_spawner, 
                arm_controller_spawner, 
                gripper_controller_spawner
            ]
        )
    )

    # Holds objects the gripper has closed on (DetachableJoint), and releases the
    # objects Gazebo welds to the gripper at load. See sim_grasp_attacher.py.
    sim_grasp_attacher = Node(
        package="cika_bringup",
        executable="sim_grasp_attacher",
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    return LaunchDescription(
        [
            model_arg,
            gui_arg,
            gazebo_resource_path,
            nvidia_offload,
            nvidia_vendor,
            robot_state_publisher_node,
            gazebo,
            gz_spawn_entity,
            # ros2_control_node, ← REMOVED, GazeboSimROS2ControlPlugin owns this
            ros_gz_bridge,
            laser_filter_node,
            joy_ps5_node,
            joy_ps5_teleop_node,
            delay_joint_state_broadcaster_after_spawn,
            delayed_controllers,
            sim_grasp_attacher,
        ]
    )
