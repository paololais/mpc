import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory('mpc')
    rviz_config = os.path.join(package_share, 'rviz', 'mpc_view.rviz')

    default_csv = os.path.expanduser(
        '~/ros2_ws/src/mpc/results/run.csv'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Start RViz2'
        ),
        DeclareLaunchArgument(
            'record',
            default_value='true',
            description='Record simulation results to CSV'
        ),
        DeclareLaunchArgument(
            'output_file',
            default_value=default_csv,
            description='CSV output path'
        ),

        Node(
            package='mpc',
            executable='simulator_node',
            name='simulator_node',
            output='screen',
        ),

        Node(
            package='mpc',
            executable='trajectory_node',
            name='trajectory_node',
            output='screen',
        ),
        
        Node(
            package='mpc',
            executable='mpc_node',
            name='mpc_node',
            output='screen',
        ),

        Node(
            package='mpc',
            executable='results_logger_node',
            name='results_logger_node',
            parameters=[{
                'output_file': LaunchConfiguration('output_file')
            }],
            condition=IfCondition(LaunchConfiguration('record')),
            output='screen',
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            condition=IfCondition(LaunchConfiguration('rviz')),
            output='screen',
        ),
    ])