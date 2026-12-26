from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="dual_csv"),
        DeclareLaunchArgument("input_csv", default_value=""),
        DeclareLaunchArgument("pack_path", default_value=""),
        DeclareLaunchArgument("output_dir", default_value="/tmp/w11_ros2_out"),
        DeclareLaunchArgument("qos_profile", default_value="reliable_record"),
        DeclareLaunchArgument("max_window_ms", default_value="5.0"),
        DeclareLaunchArgument("rate_scale", default_value="2.0"),
        Node(
            package="stereo_imu_ros2",
            executable="pair_diagnostics_node",
            name="stereo_imu_pair_diagnostics",
            output="screen",
            parameters=[{
                "output_dir": LaunchConfiguration("output_dir"),
                "qos_profile": LaunchConfiguration("qos_profile"),
                "max_window_ms": LaunchConfiguration("max_window_ms"),
            }],
        ),
        Node(
            package="stereo_imu_ros2",
            executable="dataset_publisher_node",
            name="stereo_imu_dataset_publisher",
            output="screen",
            parameters=[{
                "mode": LaunchConfiguration("mode"),
                "input_csv": LaunchConfiguration("input_csv"),
                "pack_path": LaunchConfiguration("pack_path"),
                "qos_profile": LaunchConfiguration("qos_profile"),
                "rate_scale": LaunchConfiguration("rate_scale"),
            }],
        ),
    ])
