import math
import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def load_mpc_parameters(config_file):
    try:
        with open(config_file, 'r', encoding='utf-8') as stream:
            config = yaml.safe_load(stream)

        params = config['mpc_node']['ros__parameters']
        if not isinstance(params, dict):
            raise ValueError('mpc_node.ros__parameters must be a mapping')
        if params.get('controller_type') != 'mpc':
            raise ValueError("controller_type must be 'mpc'")

        int_keys = ('horizon',)
        float_keys = (
            'dt', 'q_x', 'q_y', 'q_theta', 'r_v', 'r_omega', 's_v',
            's_omega', 'max_linear_velocity', 'min_linear_velocity',
            'max_angular_velocity', 'max_linear_acceleration',
            'max_angular_acceleration',
        )
        for key in int_keys:
            if type(params[key]) is not int:
                raise ValueError(f'{key} must be an integer')
        for key in float_keys:
            value = params[key]
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f'{key} must be numeric')
            params[key] = float(value)
            if not math.isfinite(params[key]):
                raise ValueError(f'{key} must be finite')

        if params['horizon'] <= 0 or params['dt'] <= 0.0:
            raise ValueError('horizon and dt must be positive')
        if params['min_linear_velocity'] > params['max_linear_velocity']:
            raise ValueError('min_linear_velocity must not exceed max_linear_velocity')
        if any(params[key] < 0.0 for key in (
                'q_x', 'q_y', 'q_theta', 'r_v', 'r_omega', 's_v', 's_omega')):
            raise ValueError('MPC weights must be nonnegative')
        if any(params[key] <= 0.0 for key in (
                'max_linear_velocity', 'max_angular_velocity',
                'max_linear_acceleration', 'max_angular_acceleration')):
            raise ValueError('velocity and acceleration limits must be positive')

        return {
            'controller_type': params['controller_type'],
            'horizon': params['horizon'],
            'dt': params['dt'],
            'q_x': params['q_x'],
            'q_y': params['q_y'],
            'q_theta': params['q_theta'],
            'r_v': params['r_v'],
            'r_omega': params['r_omega'],
            's_v': params['s_v'],
            's_omega': params['s_omega'],
            'min_linear_velocity': params['min_linear_velocity'],
            'max_linear_velocity': params['max_linear_velocity'],
            'max_angular_velocity': params['max_angular_velocity'],
            'max_linear_acceleration': params['max_linear_acceleration'],
            'max_angular_acceleration': params['max_angular_acceleration'],
        }
    except (
        OSError, yaml.YAMLError, KeyError, TypeError, ValueError, OverflowError
    ) as error:
        get_logger('mpc').warning(
            f'Could not load MPC config "{config_file}": {error}. '
            'Using hard-coded MPC defaults.'
        )
        return {}


def generate_launch_description():
    package_share = get_package_share_directory('mpc')
    rviz_config = os.path.join(package_share, 'rviz', 'mpc_view.rviz')
    mpc_config = os.path.join(package_share, 'config', 'mpc_params.yaml')
    mpc_parameters = load_mpc_parameters(mpc_config)

    default_csv = os.path.expanduser(
        '~/ros2_ws/src/mpc/results/run.csv'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'initial_x',
            default_value='0.0',
            description='Initial simulator x position'
        ),
        DeclareLaunchArgument(
            'initial_y',
            default_value='0.0',
            description='Initial simulator y position'
        ),
        DeclareLaunchArgument(
            'initial_theta',
            default_value='0.785',
            description='Initial simulator heading'
        ),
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
            parameters=[{
                'dt': mpc_parameters.get('dt', 0.05),
                'initial_x': LaunchConfiguration('initial_x'),
                'initial_y': LaunchConfiguration('initial_y'),
                'initial_theta': LaunchConfiguration('initial_theta'),
            }],
            output='screen',
        ),

        Node(
            package='mpc',
            executable='trajectory_node',
            name='trajectory_node',
            parameters=[{'dt': mpc_parameters.get('dt', 0.05)}],
            output='screen',
        ),

        Node(
            package='mpc',
            executable='mpc_node',
            name='mpc_node',
            parameters=[mpc_parameters] if mpc_parameters else [],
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
