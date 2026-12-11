
from copy import deepcopy
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


DEFAULT_EXPERIMENT_CONFIG = {
    'common': {
        'dt': 0.05,
        'min_linear_velocity': 0.0,
        'max_linear_velocity': 1.0,
        'max_angular_velocity': 2.0,
        'max_linear_acceleration': 1.5,
        'max_angular_acceleration': 4.0,
    },
    'mpc': {
        'horizon': 20,
        'q_x': 10.0,
        'q_y': 10.0,
        'q_theta': 3.0,
        'r_v': 0.5,
        'r_omega': 0.2,
        's_v': 0.1,
        's_omega': 0.1,
    },
    'pid': {
        'kp_linear': 1.5,
        'ki_linear': 0.0,
        'kd_linear': 0.1,
        'kp_angular': 3.0,
        'ki_angular': 0.0,
        'kd_angular': 0.1,
        'max_integral': 1.0,
    },
    'trajectory': {
        'speed_variation_enabled': False,
        'speed_change_start': 5.0,
        'speed_change_end': 8.0,
        'speed_scale': 0.6,
    },
    'plant_disturbance': {
        'enabled': False,
        'start_time': 5.0,
        'end_time': 6.0,
        'angular_velocity': 0.5,
    },
}


def load_experiment_config(config_file):
    try:
        with open(config_file, 'r', encoding='utf-8') as stream:
            config = yaml.safe_load(stream)

        if not isinstance(config, dict):
            raise ValueError('configuration root must be a mapping')

        for section, defaults in DEFAULT_EXPERIMENT_CONFIG.items():
            values = config.get(section)
            if not isinstance(values, dict) or set(values) != set(defaults):
                raise ValueError(
                    f'{section} must contain exactly {set(defaults)}')
            for key, default in defaults.items():
                value = values[key]
                if isinstance(default, bool):
                    if not isinstance(value, bool):
                        raise ValueError(f'{section}.{key} must be boolean')
                elif section == 'mpc' and key == 'horizon':
                    if type(value) is not int:
                        raise ValueError(f'{section}.{key} must be an integer')
                else:
                    if isinstance(value, bool) or not isinstance(value, (int, float)):
                        raise ValueError(f'{section}.{key} must be numeric')
                    values[key] = float(value)
                    if not math.isfinite(values[key]):
                        raise ValueError(f'{section}.{key} must be finite')

        common = config['common']
        mpc = config['mpc']
        pid = config['pid']
        trajectory = config['trajectory']
        disturbance = config['plant_disturbance']

        if common['dt'] <= 0.0 or mpc['horizon'] <= 0:
            raise ValueError('dt and MPC horizon must be positive')
        if common['min_linear_velocity'] > common['max_linear_velocity']:
            raise ValueError('minimum linear velocity exceeds maximum')
        if any(common[key] <= 0.0 for key in (
                'max_linear_velocity', 'max_angular_velocity',
                'max_linear_acceleration', 'max_angular_acceleration')):
            raise ValueError(
                'velocity and acceleration limits must be positive')
        if (common['min_linear_velocity'] >
                common['max_linear_acceleration'] * common['dt']):
            raise ValueError(
                'minimum linear velocity is unreachable from rest under acceleration limit')
        if any(mpc[key] < 0.0 for key in (
                'q_x', 'q_y', 'q_theta', 'r_v', 'r_omega', 's_v', 's_omega')):
            raise ValueError('MPC weights must be nonnegative')
        if pid['max_integral'] < 0.0:
            raise ValueError('PID max_integral must be nonnegative')
        if (trajectory['speed_change_start'] < 0.0 or
                trajectory['speed_change_end'] <= trajectory['speed_change_start'] or
                not 0.1 <= trajectory['speed_scale'] <= 10.0):
            raise ValueError('invalid trajectory speed variation profile')
        if (disturbance['start_time'] < 0.0 or
                disturbance['end_time'] <= disturbance['start_time']):
            raise ValueError('invalid plant disturbance interval')

        return config
    except (OSError, yaml.YAMLError, KeyError, TypeError, ValueError, OverflowError) as error:
        get_logger('mpc').warning(
            f'Could not load experiment config "{config_file}": {error}. '
            'Using hard-coded defaults for both controllers and the experiment.'
        )
        return deepcopy(DEFAULT_EXPERIMENT_CONFIG)


def generate_launch_description():
    package_share = get_package_share_directory('mpc')

    rviz_config = os.path.join(
        package_share, 'rviz', 'mpc_view.rviz')

    config_file = os.path.join(
        package_share, 'config', 'mpc_params.yaml')

    experiment_config = load_experiment_config(config_file)
    common = experiment_config['common']
    mpc = experiment_config['mpc']
    pid = experiment_config['pid']
    trajectory = experiment_config['trajectory']
    disturbance = experiment_config['plant_disturbance']

    shared_parameters = {
        'dt': common['dt'],
        'min_linear_velocity': common['min_linear_velocity'],
        'max_linear_velocity': common['max_linear_velocity'],
        'max_angular_velocity': common['max_angular_velocity'],
        'max_linear_acceleration': common['max_linear_acceleration'],
        'max_angular_acceleration': common['max_angular_acceleration'],
    }
    mpc_parameters = {
        'controller_type': 'mpc',
        **shared_parameters,
        **mpc,
    }
    pid_parameters = {
        'controller_type': 'pid',
        **shared_parameters,
        **pid,
    }

    results_dir = os.path.expanduser(
        '~/ros2_ws/src/mpc/results')

    mpc_condition = IfCondition(
        PythonExpression([
            "'", LaunchConfiguration('controller'), "' == 'mpc'"
        ])
    )

    pid_condition = IfCondition(
        PythonExpression([
            "'", LaunchConfiguration('controller'), "' == 'pid'"
        ])
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'controller',
            default_value='mpc',
            choices=['mpc', 'pid'],
            description='Controller to run: mpc or pid'
        ),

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
            default_value='0.785398',
            description='Initial simulator heading in radians'
        ),

        DeclareLaunchArgument(
            'speed_variation_enabled',
            default_value=str(trajectory['speed_variation_enabled']).lower(),
            description='Enable configured trajectory speed variation'
        ),

        DeclareLaunchArgument(
            'speed_change_start',
            default_value=str(trajectory['speed_change_start']),
            description='Time when trajectory speed variation starts'
        ),

        DeclareLaunchArgument(
            'speed_change_end',
            default_value=str(trajectory['speed_change_end']),
            description='Time when trajectory speed returns to normal'
        ),

        DeclareLaunchArgument(
            'speed_scale',
            default_value=str(trajectory['speed_scale']),
            description='Trajectory speed multiplier during speed variation'
        ),

        DeclareLaunchArgument(
            'disturbance_enabled',
            default_value=str(disturbance['enabled']).lower(),
            description='Enable configured simulator yaw-rate disturbance'
        ),

        DeclareLaunchArgument(
            'disturbance_start',
            default_value=str(disturbance['start_time']),
            description='Time when simulator disturbance starts'
        ),

        DeclareLaunchArgument(
            'disturbance_end',
            default_value=str(disturbance['end_time']),
            description='Time when simulator disturbance ends'
        ),

        DeclareLaunchArgument(
            'disturbance_angular_velocity',
            default_value=str(disturbance['angular_velocity']),
            description='Additive yaw rate during simulator disturbance'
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
            default_value=[
                results_dir, '/',
                LaunchConfiguration('controller'),
                '_run.csv'
            ],
            description='CSV output path'
        ),

        # Simulator
        Node(
            package='mpc',
            executable='simulator_node',
            name='simulator_node',
            parameters=[{
                'dt': common['dt'],
                'initial_x': LaunchConfiguration('initial_x'),
                'initial_y': LaunchConfiguration('initial_y'),
                'initial_theta': LaunchConfiguration('initial_theta'),
                'disturbance_enabled': ParameterValue(
                    LaunchConfiguration('disturbance_enabled'), value_type=bool),
                'disturbance_start': ParameterValue(
                    LaunchConfiguration('disturbance_start'), value_type=float),
                'disturbance_end': ParameterValue(
                    LaunchConfiguration('disturbance_end'), value_type=float),
                'disturbance_angular_velocity': ParameterValue(
                    LaunchConfiguration('disturbance_angular_velocity'), value_type=float),
            }],
            output='screen',
        ),

        # Reference trajectory
        Node(
            package='mpc',
            executable='trajectory_node',
            name='trajectory_node',
            parameters=[{
                'dt': common['dt'],
                'speed_variation_enabled': ParameterValue(
                    LaunchConfiguration('speed_variation_enabled'), value_type=bool),
                'speed_change_start': ParameterValue(
                    LaunchConfiguration('speed_change_start'), value_type=float),
                'speed_change_end': ParameterValue(
                    LaunchConfiguration('speed_change_end'), value_type=float),
                'speed_scale': ParameterValue(
                    LaunchConfiguration('speed_scale'), value_type=float),
            }],
            output='screen',
        ),

        # MPC controller: started only when controller:=mpc
        Node(
            package='mpc',
            executable='mpc_node',
            name='mpc_node',
            parameters=[mpc_parameters],
            condition=mpc_condition,
            output='screen',
        ),

        # PID controller: started only when controller:=pid
        Node(
            package='mpc',
            executable='pid_node',
            name='pid_node',
            parameters=[pid_parameters],
            condition=pid_condition,
            output='screen',
        ),

        # Shared results logger
        Node(
            package='mpc',
            executable='results_logger_node',
            name='results_logger_node',
            parameters=[{
                'output_file': LaunchConfiguration('output_file'),
                'controller_type': LaunchConfiguration('controller'),
            }],
            condition=IfCondition(LaunchConfiguration('record')),
            output='screen',
        ),

        # RViz
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            condition=IfCondition(LaunchConfiguration('rviz')),
            output='screen',
        ),
    ])
