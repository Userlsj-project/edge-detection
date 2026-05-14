import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share  = get_package_share_directory('shkim_opencv')
    rviz_config = os.path.join(pkg_share, 'config', 'sobel_edge.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('device_index', default_value='0'),
        DeclareLaunchArgument('frame_rate',   default_value='30.0'),
        DeclareLaunchArgument('ksize',        default_value='3'),
        DeclareLaunchArgument('width',        default_value='640'),
        DeclareLaunchArgument('height',       default_value='480'),

        Node(
            package='shkim_opencv',
            executable='sobel_edge_node',
            name='sobel_edge_node',
            parameters=[{
                'device_index': LaunchConfiguration('device_index'),
                'frame_rate':   LaunchConfiguration('frame_rate'),
                'ksize':        LaunchConfiguration('ksize'),
                'width':        LaunchConfiguration('width'),
                'height':       LaunchConfiguration('height'),
            }],
            output='screen',
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
        ),
    ])
