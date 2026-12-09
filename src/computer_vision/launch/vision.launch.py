from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'camera_topic', default_value='/oakd/rgb/preview/image_raw'),
        DeclareLaunchArgument(
            'model_path', default_value=PathJoinSubstitution([
                FindPackageShare('computer_vision'), 'models', 'yolov8s.pt'])),
        DeclareLaunchArgument('waypoints_file', default_value=''),
        Node(
            package='computer_vision', executable='object_detection',
            output='screen',
            remappings=[('/oakd/rgb/preview/image_raw', LaunchConfiguration('camera_topic'))],
            parameters=[{'model_path': LaunchConfiguration('model_path')}],
        ),
        Node(
            package='computer_vision', executable='context_manager', output='screen',
            parameters=[{'waypoints_file': LaunchConfiguration('waypoints_file')}],
        ),
    ])
