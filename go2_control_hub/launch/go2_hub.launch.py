from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('web_port', default_value='8080', description='Web server port'),
        DeclareLaunchArgument('camera_name', default_value='realsense', description='RealSense camera name'),
        DeclareLaunchArgument('rs_width', default_value='424', description='RealSense width'),
        DeclareLaunchArgument('rs_height', default_value='240', description='RealSense height'),
        DeclareLaunchArgument('rs_fps', default_value='15', description='RealSense FPS'),
        DeclareLaunchArgument('jpeg_quality', default_value='50', description='JPEG compression quality'),
        DeclareLaunchArgument('stream_fps', default_value='10', description='MJPEG stream FPS'),
        DeclareLaunchArgument('front_cam_device', default_value='-1', description='Front camera device index (-1=auto)'),

        # RealSense Camera Node
        Node(
            package='go2_control_hub',
            executable='realsense_node',
            name='realsense_node',
            output='screen',
            parameters=[{
                'camera_name': LaunchConfiguration('camera_name'),
                'width': LaunchConfiguration('rs_width'),
                'height': LaunchConfiguration('rs_height'),
                'fps': LaunchConfiguration('rs_fps'),
                'jpeg_quality': LaunchConfiguration('jpeg_quality'),
                'enable_depth': True,
                'enable_color': True,
            }],
        ),

        # Front Camera Node (Unitree built-in camera via V4L2 - skips RealSense devices)
        Node(
            package='go2_control_hub',
            executable='front_camera_node',
            name='front_camera_node',
            output='screen',
            parameters=[{
                'device_index': LaunchConfiguration('front_cam_device'),
                'width': 320,
                'height': 240,
                'fps': 15,
                'jpeg_quality': LaunchConfiguration('jpeg_quality'),
            }],
        ),

        # Robot Control Node
        Node(
            package='go2_control_hub',
            executable='robot_control_node',
            name='robot_control_node',
            output='screen',
        ),

        # Web Server Node
        Node(
            package='go2_control_hub',
            executable='web_server_node',
            name='web_server_node',
            output='screen',
            parameters=[{
                'port': LaunchConfiguration('web_port'),
                'stream_fps': LaunchConfiguration('stream_fps'),
                'jpeg_quality': LaunchConfiguration('jpeg_quality'),
            }],
        ),
    ])
