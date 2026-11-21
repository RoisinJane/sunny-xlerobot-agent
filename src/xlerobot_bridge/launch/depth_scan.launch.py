"""Front horizontal depth slice; not a replacement for full obstacle coverage."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([Node(
        package='depthimage_to_laserscan', executable='depthimage_to_laserscan_node',
        name='head_depth_scan', output='screen',
        parameters=[{'scan_time': .1, 'range_min': .15, 'range_max': 3.,
                     'scan_height': 10, 'output_frame': 'camera_color_frame'}],
        remappings=[('depth', '/camera/depth/image_raw'),
                    ('depth_camera_info', '/camera/color/camera_info'), ('scan', '/scan')])])
