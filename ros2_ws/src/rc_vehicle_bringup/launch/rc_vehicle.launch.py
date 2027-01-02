from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def load_parameters(path, node_name):
    with open(path) as f:
        return yaml.safe_load(f)[node_name]['ros__parameters']


def generate_launch_description():
    config = Path(get_package_share_directory('rc_vehicle_bringup')) / 'config'
    controllers_yaml = str(config / 'controllers.yaml')
    params_yaml = str(config / 'rc_vehicle_params.yaml')
    urdf = str(Path(get_package_share_directory('rc_vehicle_description'))
               / 'urdf' / 'rc_vehicle.urdf.xacro')

    controller = load_parameters(controllers_yaml, 'bicycle_steering_controller')
    wheelbase = controller['wheelbase']
    description = yaml.safe_load((config / 'rc_vehicle_description.yaml').read_text())

    robot_description = Command([
        'xacro ', urdf,
        f' wheelbase:={wheelbase}',
        f" wheel_radius:={controller['traction_wheel_radius']}",
        *[f' {name}:={value}' for name, value in description.items()],
        ' use_mock_hardware:=', LaunchConfiguration('use_mock_hardware'),
        ' use_mock_gpio:=', LaunchConfiguration('use_mock_gpio'),
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_mock_hardware', default_value='false',
            description='Use mock_components instead of rc_vehicle_driver'),
        DeclareLaunchArgument(
            'use_mock_gpio', default_value='false',
            description='Run rc_vehicle_driver without PWM output'),
        # Also supplies /robot_description to controller_manager
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'robot_description': ParameterValue(robot_description, value_type=str),
            }]),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[controllers_yaml]),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_state_broadcaster', 'bicycle_steering_controller']),
        Node(
            package='rc_vehicle_command',
            executable='vehicle_command_adapter',
            name='vehicle_command_adapter',
            parameters=[params_yaml, {
                'wheelbase': wheelbase,
                'max_steering_angle': description['max_steering_angle'],
            }]),
    ])
