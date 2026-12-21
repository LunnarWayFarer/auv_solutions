from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model'),
        DeclareLaunchArgument('knowledge'),
        DeclareLaunchArgument('url', default_value='http://host.docker.internal:11434'),
        DeclareLaunchArgument('vehicle', default_value='auv_01'),
        DeclareLaunchArgument('output', default_value='/tmp/auv-diagnostic-reports.jsonl'),
        Node(package='auv_diagnostics', executable='diagnostic_agent',
             namespace=LaunchConfiguration('vehicle'),
             parameters=[{'model': LaunchConfiguration('model'),
                          'knowledge': LaunchConfiguration('knowledge'),
                          'url': LaunchConfiguration('url')}]),
        Node(package='auv_diagnostics', executable='diagnostic_report_recorder',
             namespace=LaunchConfiguration('vehicle'),
             parameters=[{'output': LaunchConfiguration('output')}]),
    ])
