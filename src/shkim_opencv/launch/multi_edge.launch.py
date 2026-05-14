from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('device_index',      default_value='0'),
        DeclareLaunchArgument('frame_rate',        default_value='30.0'),
        DeclareLaunchArgument('width',             default_value='640'),
        DeclareLaunchArgument('height',            default_value='480'),
        DeclareLaunchArgument('sobel_ksize',       default_value='3'),
        DeclareLaunchArgument('canny_threshold1',  default_value='50.0'),
        DeclareLaunchArgument('canny_threshold2',  default_value='150.0'),
        DeclareLaunchArgument('laplacian_ksize',   default_value='3'),

        Node(
            package='shkim_opencv',
            executable='multi_edge_node',
            name='multi_edge_node',
            parameters=[{
                'device_index':     LaunchConfiguration('device_index'),
                'frame_rate':       LaunchConfiguration('frame_rate'),
                'width':            LaunchConfiguration('width'),
                'height':           LaunchConfiguration('height'),
                'sobel_ksize':      LaunchConfiguration('sobel_ksize'),
                'canny_threshold1': LaunchConfiguration('canny_threshold1'),
                'canny_threshold2': LaunchConfiguration('canny_threshold2'),
                'laplacian_ksize':  LaunchConfiguration('laplacian_ksize'),
            }],
            output='screen',
        ),
    ])
