from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_demo(context):
    live = not LaunchConfiguration("image").perform(context)
    segment = Node(
        package="cube_seg", executable="segment", output="screen",
        parameters=[{
            "model": LaunchConfiguration("model"),
            "depth_topic": "/cube_seg/demo_depth" if live else "",
            "camera_info_topic": "/cube_seg/demo_camera_info",
        }],
        remappings=[("image", "/cube_seg/demo_image")],
    )
    demo = Node(
        package="cube_seg", executable="demo", output="screen",
        parameters=[{
            "image_path": ParameterValue(LaunchConfiguration("image"), value_type=str),
            "output_path": ParameterValue(LaunchConfiguration("output"), value_type=str),
        }],
        remappings=[
            ("demo_image", "/cube_seg/demo_image"),
            ("demo_depth", "/cube_seg/demo_depth"),
            ("demo_camera_info", "/cube_seg/demo_camera_info"),
        ],
    )
    return [
        RegisterEventHandler(OnProcessExit(
            target_action=segment, on_exit=[EmitEvent(event=Shutdown(reason="Segmenter stopped"))],
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=demo, on_exit=[EmitEvent(event=Shutdown(reason="Demo stopped"))],
        )),
        segment,
        demo,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value="general", choices=["general", "specialist"]),
        DeclareLaunchArgument("image", default_value=""),
        DeclareLaunchArgument("output", default_value=""),
        OpaqueFunction(function=launch_demo),
    ])
