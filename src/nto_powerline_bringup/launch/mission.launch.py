"""Single-entrypoint ROS 2 launch file for NTO power line inspection mission."""

from datetime import datetime
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    project_dir_arg = DeclareLaunchArgument(
        "project_dir",
        default_value=os.getcwd(),
        description="Path to NTO-LR-Mops-67 repository root",
    )
    work_dir_arg = DeclareLaunchArgument(
        "work_dir",
        default_value=os.path.expanduser("~/.nto_ws"),
        description="Writable directory for debug_runs and bags",
    )
    auto_start_arg = DeclareLaunchArgument(
        "auto_start",
        default_value="false",
        description="Automatically start autonomous mission on launch",
    )
    web_port_arg = DeclareLaunchArgument(
        "web_port",
        default_value="8080",
        description="HTTP port for Baroque web dashboard",
    )
    save_debug_arg = DeclareLaunchArgument(
        "save_debug_artifacts",
        default_value="true",
        description="Save annotated debug images and JSON reports to debug_runs/",
    )
    record_bag_arg = DeclareLaunchArgument(
        "record_bag",
        default_value="false",
        description="Record MCAP rosbag of mission topics into bags/",
    )

    params_file = PathJoinSubstitution([
        FindPackageShare("nto_powerline_bringup"),
        "config",
        "mission_params.yaml",
    ])
    project_dir = LaunchConfiguration("project_dir")
    work_dir = LaunchConfiguration("work_dir")
    aruco_yaml = PathJoinSubstitution([project_dir, "config", "nto_aruco.yaml"])
    world_sdf = PathJoinSubstitution([project_dir, "worlds", "nto_world.sdf"])
    debug_dir = PathJoinSubstitution([work_dir, "debug_runs"])
    bag_output = PathJoinSubstitution([
        work_dir, "bags", datetime.now().strftime("mission_%Y%m%d_%H%M%S")
    ])

    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="aruco_map_alias",
        arguments=[
            "--x", "0", "--y", "0", "--z", "0",
            "--roll", "0", "--pitch", "0", "--yaw", "0",
            "--frame-id", "map", "--child-frame-id", "aruco_map",
        ],
        output="screen",
    )

    vision_node = Node(
        package="nto_powerline_vision",
        executable="tower_inspector_node",
        name="tower_inspector_node",
        output="screen",
        parameters=[
            params_file,
            {
                "save_debug_artifacts": ParameterValue(
                    LaunchConfiguration("save_debug_artifacts"), value_type=bool
                ),
                "debug_output_dir": debug_dir,
            },
        ],
    )

    mission_node = Node(
        package="nto_powerline_mission",
        executable="mission_manager_node",
        name="mission_manager_node",
        output="screen",
        parameters=[
            params_file,
            {
                "auto_start": ParameterValue(
                    LaunchConfiguration("auto_start"), value_type=bool
                ),
                "debug_output_dir": debug_dir,
            },
        ],
    )

    web_node = Node(
        package="nto_powerline_web",
        executable="web_server_node",
        name="web_server_node",
        output="screen",
        parameters=[
            params_file,
            {
                "port": ParameterValue(
                    LaunchConfiguration("web_port"), value_type=int
                ),
                "aruco_yaml_path": aruco_yaml,
                "world_sdf_path": world_sdf,
            },
        ],
    )

    bag_record = ExecuteProcess(
        condition=IfCondition(LaunchConfiguration("record_bag")),
        cmd=[
            "ros2", "bag", "record",
            "--storage", "mcap",
            "--output", bag_output,
            "/clock", "/tf", "/tf_static",
            "/aruco_tracker/pose",
            "/mavros/local_position/pose", "/mavros/extended_state",
            "/front_camera/camera/image_raw", "/front_camera/camera/camera_info",
            "/main_camera/camera/image_raw", "/main_camera/camera/camera_info",
            "/insulators", "/nto/towers_detected",
            "/nto/mission/state", "/nto/mission/status_text", "/nto/mission/route",
            "/nto/vision/debug_image", "/nto/vision/markers", "/nto/vision/inspect_target",
        ],
        output="screen",
    )

    return LaunchDescription([
        SetEnvironmentVariable("PYTHONUNBUFFERED", "1"),
        project_dir_arg,
        work_dir_arg,
        auto_start_arg,
        web_port_arg,
        save_debug_arg,
        record_bag_arg,
        static_tf,
        vision_node,
        mission_node,
        web_node,
        bag_record,
    ])
