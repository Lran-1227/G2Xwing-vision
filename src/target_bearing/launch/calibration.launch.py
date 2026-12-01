"""USB camera + ROS monocular checkerboard calibration; no detector or HDMI node."""
import math
import re

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def setup(context):
    with open(LaunchConfiguration('calibration_config').perform(context), encoding='utf-8') as stream:
        settings = yaml.safe_load(stream)
    size = str(settings['board_size'])
    if not re.fullmatch(r'[1-9][0-9]*x[1-9][0-9]*', size) or min(map(int, size.split('x'))) < 3:
        raise ValueError('board_size must contain inner corner counts, e.g. 11x8')
    square = float(settings['square_m'])
    delay = float(settings['startup_delay_s'])
    if not math.isfinite(square) or square <= 0 or not math.isfinite(delay) or delay < 0:
        raise ValueError('square_m must be positive; startup_delay_s must be nonnegative')
    queue = int(settings['queue_size'])
    coefficients = int(settings['k_coefficients'])
    if queue < 1 or not 1 <= coefficients <= 3:
        raise ValueError('queue_size must be positive; k_coefficients must be 1..3')
    topic = str(settings['image_topic'])
    camera = Node(
        package='target_bearing', executable='camera_node', name='target_camera',
        parameters=[LaunchConfiguration('config'), {'topic': topic}], output='screen')
    calibrator = Node(
        package='camera_calibration', executable='cameracalibrator',
        arguments=['--size', size, '--square', str(square), '--pattern', 'chessboard',
                   '--camera_name', str(settings['camera_name']), '--no-service-check',
                   '--queue-size', str(queue), '--k-coefficients', str(coefficients)],
        remappings=[('image', topic), ('camera', '/camera')], output='screen')
    handlers = [RegisterEventHandler(OnProcessExit(
        target_action=node,
        on_exit=[EmitEvent(event=Shutdown(reason='Calibration pipeline exited'))]))
        for node in (camera, calibrator)]
    return [*handlers, camera, TimerAction(period=delay, actions=[calibrator])]


def generate_launch_description():
    share = FindPackageShare('target_bearing')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution([
            share, 'config', 'target.yaml']), description='Camera acquisition parameters'),
        DeclareLaunchArgument('calibration_config', default_value=PathJoinSubstitution([
            share, 'config', 'calibration.yaml']), description='Checkerboard calibration settings'),
        OpaqueFunction(function=setup),
    ])
