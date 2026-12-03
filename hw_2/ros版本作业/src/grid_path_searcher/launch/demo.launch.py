import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    """Build the nodes once the launch arguments have been resolved.

    The ROS 1 file used <remap from="~waypoints" to="..."/>; in ROS 2 the
    private topic of a node created inside a component is addressed with the
    ``~/`` prefix, so the mappings below read almost identically.
    """
    map_size_x = LaunchConfiguration('map_size_x')
    map_size_y = LaunchConfiguration('map_size_y')
    map_size_z = LaunchConfiguration('map_size_z')

    start_x = LaunchConfiguration('start_x')
    start_y = LaunchConfiguration('start_y')
    start_z = LaunchConfiguration('start_z')

    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')

    demo_node = Node(
        package='grid_path_searcher',
        executable='demo_node',
        name='demo_node',
        output='screen',
        parameters=[{
            'map/margin': 0.0,
            'map/resolution': 0.2,
            'map/x_size': map_size_x,
            'map/y_size': map_size_y,
            'map/z_size': map_size_z,
            'planning/start_x': start_x,
            'planning/start_y': start_y,
            'planning/start_z': start_z,
        }],
        remappings=[
            ('~/waypoints', '/waypoint_generator/waypoints'),
            ('~/map', '/random_complex/global_map'),
        ],
    )

    random_complex = Node(
        package='grid_path_searcher',
        executable='random_complex',
        name='random_complex',
        output='screen',
        parameters=[{
            'init_state_x': start_x,
            'init_state_y': start_y,
            'map/x_size': map_size_x,
            'map/y_size': map_size_y,
            'map/z_size': map_size_z,
            'map/circle_num': 40,
            'map/obs_num': 300,
            'map/resolution': 0.1,
            'ObstacleShape/lower_rad': 0.1,
            'ObstacleShape/upper_rad': 0.7,
            'ObstacleShape/lower_hei': 1.0,
            'ObstacleShape/upper_hei': 3.0,
            'CircleShape/lower_circle_rad': 0.6,
            'CircleShape/upper_circle_rad': 2.0,
            'sensing/rate': 0.5,
        }],
    )

    waypoint_generator = Node(
        package='waypoint_generator',
        executable='waypoint_generator',
        name='waypoint_generator',
        output='screen',
        parameters=[{
            'waypoint_type': 'manual-lonely-waypoint',
        }],
        remappings=[
            ('~/goal', '/goal'),
        ],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        condition=IfCondition(use_rviz),
        output='screen',
    )

    return [demo_node, random_complex, waypoint_generator, rviz_node]


def generate_launch_description():
    share_dir = get_package_share_directory('grid_path_searcher')
    default_rviz = os.path.join(share_dir, 'launch', 'rviz_config', 'demo.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('map_size_x', default_value='10.0'),
        DeclareLaunchArgument('map_size_y', default_value='10.0'),
        DeclareLaunchArgument('map_size_z', default_value='2.0'),

        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('start_z', default_value='1.0'),

        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='Start rviz2 together with the demo'),
        DeclareLaunchArgument('rviz_config', default_value=default_rviz,
                              description='Full path of the rviz2 configuration file'),

        OpaqueFunction(function=_launch_setup),
    ])
