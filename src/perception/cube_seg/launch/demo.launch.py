from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_demo(context):
    live = not LaunchConfiguration("image").perform(context)
    slots_config = LaunchConfiguration("slots_config").perform(context)
    building_spots_config = LaunchConfiguration("building_spots_config").perform(context)
    if slots_config and building_spots_config:
        raise ValueError("Choose either slots_config or building_spots_config")
    track_slots = bool(slots_config or building_spots_config)
    if track_slots and not live:
        raise ValueError("Occupancy tracking requires the live RGB-D camera")
    if slots_config:
        slots_config = str(Path(slots_config).expanduser().resolve(strict=True))
    if building_spots_config:
        building_spots_config = str(Path(building_spots_config).expanduser().resolve(strict=True))
    segment = Node(
        package="cube_seg", executable="segment", output="screen",
        parameters=[{
            "model": LaunchConfiguration("model"),
            "depth_topic": "/cube_seg/demo_depth" if live else "",
            "camera_info_topic": "/cube_seg/demo_camera_info",
        }, *([slots_config] if slots_config else [])],
        remappings=[("image", "/cube_seg/demo_image")],
    )
    demo = Node(
        package="cube_seg", executable="demo", output="screen",
        parameters=[{
            "image_path": ParameterValue(LaunchConfiguration("image"), value_type=str),
            "output_path": ParameterValue(LaunchConfiguration("output"), value_type=str),
            "headless": ParameterValue(LaunchConfiguration("headless"), value_type=bool),
        }],
        remappings=[
            ("demo_image", "/cube_seg/demo_image"),
            ("demo_depth", "/cube_seg/demo_depth"),
            ("demo_camera_info", "/cube_seg/demo_camera_info"),
        ],
    )
    nodes = [segment, demo]
    if live:
        nodes.append(Node(
            package="cube_odom", executable="transform_detections", output="screen",
            parameters=[{"publish_camera_pose": track_slots}, *([slots_config] if slots_config else [])],
        ))
    if track_slots:
        nodes.append(Node(
            package="cube_odom", executable="track_slots", output="screen",
            parameters=[slots_config] if slots_config else [{"building_spots_config": building_spots_config}],
            remappings=[
                ("aligned_depth", "/cube_seg/demo_depth"),
                ("camera_info", "/cube_seg/demo_camera_info"),
            ],
        ))
    handlers = [
        RegisterEventHandler(OnProcessExit(
            target_action=node, on_exit=[EmitEvent(event=Shutdown(reason="Cube processing node stopped"))],
        ))
        for node in nodes
    ]
    return handlers + nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value="nano640", choices=["nano640", "general", "specialist", "cobotsort"]),
        DeclareLaunchArgument("image", default_value=""),
        DeclareLaunchArgument("output", default_value=""),
        DeclareLaunchArgument("slots_config", default_value="", description="ROS parameter YAML for fixed cube slots"),
        DeclareLaunchArgument("building_spots_config", default_value="", description="YAML with map building spots"),
        DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"]),
        OpaqueFunction(function=launch_demo),
    ])
