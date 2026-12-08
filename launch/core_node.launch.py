from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    marker_size_arg = DeclareLaunchArgument(
        'marker_size',
        default_value='0.025',
        description='marker size double value'
    )
    marker_size = LaunchConfiguration('marker_size')

    scenario_yaml = PathJoinSubstitution([
        FindPackageShare('final_project'),
        'config',
        'scenario.yaml'
    ])

    launch_initial_pose = Node(
        package='final_project',
        executable='go_to_pose',
        output='screen',
    )

    launch_aruco = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('final_project'),
                'pkg_tools',
                'launch',
                'aruco.launch.py'
            ])
        ]),
        launch_arguments={
            'marker_size': marker_size,
        }.items(),
    )

    launch_nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('final_project'),
                'pkg_tools',
                'launch',
                'navigation2.launch.py'
            ])
        ]),
        launch_arguments={
            'use_sim': 'false',
            'nav2_start_rviz': 'true',

            'map_yaml_file': PathJoinSubstitution([
                FindPackageShare('final_project'),
                'pkg_tools',
                'map',
                'map.yaml'
            ]),

            'params_file': PathJoinSubstitution([
                FindPackageShare('final_project'),
                'pkg_tools',
                'param',
                'turtlebot3_hsc.yaml'
            ])
        }.items(),
    )
    
    launch_manipulator = Node(
        package='final_project',
        executable='moveit_py_demo',
        arguments=['--serve'],
        output='screen',
    )

    core_node = Node(
            package='final_project',
            executable='core',
            name='core',
            output='screen',
            parameters=[
                scenario_yaml,
            ]
        )
        
    launch_llm = Node(
        package='final_project',
        executable='llm_cmd',
        prefix='gnome-terminal --wait --',
        output='screen',
    )

    launch_rqt = Node(
        package='rqt_gui',
        executable='rqt_gui',
        arguments=['--perspective-file',PathJoinSubstitution([FindPackageShare('final_project'), 'robot.perspective']),],
        output='screen'
    )

    return LaunchDescription([
        marker_size_arg,

        launch_initial_pose,
        launch_aruco,
        launch_nav2,
        launch_manipulator,
        launch_llm,
        core_node,
        launch_rqt,
    ])
