from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue  # <--- 추가


def generate_launch_description():

    marker_size_arg = DeclareLaunchArgument(
        'marker_size',
        default_value='0.025',
        description='marker size double value')
    marker_size = LaunchConfiguration('marker_size')

    tracker_enabled_arg = DeclareLaunchArgument(              # <--- 추가
        'tracker_enabled',                                    # <--- 추가
        default_value='true',                                 # <--- 추가
        description='whether aruco_tracker starts enabled')   # <--- 추가

    tracker_node = Node(
        package='final_project',
        executable='aruco_tracker',
        name='aruco_tracker',
        output='screen',
        parameters=[{
            'marker_size': marker_size,
            'enabled': ParameterValue(                        # <--- 추가
                LaunchConfiguration('tracker_enabled'),       # <--- 추가
                value_type=bool,                              # <--- 추가
            ),                                                # <--- 추가
        }],
    )

    parking_node = Node(
        package='final_project',
        executable='aruco_parking',
        name='aruco_parking',
        output='screen',
    )

    return LaunchDescription([
        marker_size_arg,
        tracker_enabled_arg,                                  # <--- 추가
        tracker_node,
        parking_node,
    ])