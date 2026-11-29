from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import PathJoinSubstitution
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():
    default_config_file = PathJoinSubstitution(
        [FindPackageShare("static_tf_publish"), "config", "static_tf.yaml"]
    )

    launch_args = [
        DeclareLaunchArgument("config_file", default_value=default_config_file),
    ]

    static_tf_node = Node(
        package="static_tf_publish",
        executable="static_tf_from_config.py",
        name="lidar_to_chassis_static_tf",
        parameters=[
            {
                "config_file": LaunchConfiguration("config_file"),
            }
        ],
        output="screen",
    )

    return LaunchDescription(launch_args + [static_tf_node])
