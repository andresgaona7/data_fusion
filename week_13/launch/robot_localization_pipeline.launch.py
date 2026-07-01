from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def package_file(package_name, *parts):
    return PathJoinSubstitution([FindPackageShare(package_name), *parts])


def generate_launch_description():
    package_name = "my_robot_localization"

    ekf_odom_config = package_file(package_name, "config", "ekf_odom.yaml")
    ekf_map_config = package_file(package_name, "config", "ekf_map.yaml")
    navsat_config = package_file(package_name, "config", "navsat_transform.yaml")

    return LaunchDescription(
        [
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_odom_node",
                output="screen",
                parameters=[ekf_odom_config],
                remappings=[
                    ("odometry/filtered", "odometry/filtered"),
                ],
            ),
            Node(
                package="robot_localization",
                executable="navsat_transform_node",
                name="navsat_transform_node",
                output="screen",
                parameters=[navsat_config],
                remappings=[
                    ("imu", "imu/data"),
                    ("gps/fix", "gps/fix"),
                    ("odometry/filtered", "odometry/filtered"),
                    ("odometry/gps", "odometry/gps"),
                ],
            ),
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_map_node",
                output="screen",
                parameters=[ekf_map_config],
                remappings=[
                    ("odometry/filtered", "odometry/global"),
                ],
            ),
        ]
    )
