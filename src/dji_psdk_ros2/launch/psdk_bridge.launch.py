from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params_file = LaunchConfiguration("params_file")
    use_mock_adapter = LaunchConfiguration("use_mock_adapter")

    default_params = PathJoinSubstitution([
        FindPackageShare("dji_psdk_ros2"),
        "config",
        "psdk_bridge.yaml",
    ])

    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default_params),
        DeclareLaunchArgument("use_mock_adapter", default_value="true"),
        Node(
            package="dji_psdk_ros2",
            executable="psdk_bridge_node",
            name="dji_psdk_bridge",
            output="screen",
            parameters=[
                params_file,
                {"use_mock_adapter": ParameterValue(use_mock_adapter, value_type=bool)},
            ],
        ),
    ])
