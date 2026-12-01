from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration('config')
    camera = Node(package='target_bearing', executable='camera_node', name='target_camera',
                  parameters=[config], output='screen', condition=IfCondition(LaunchConfiguration('camera')))
    bearing = Node(package='target_bearing', executable='bearing_node', name='target_bearing',
                   parameters=[config], output='screen')
    hdmi = Node(package='target_hdmi', executable='hdmi_node', name='target_hdmi',
                parameters=[config], output='screen', condition=IfCondition(LaunchConfiguration('hdmi')))
    handlers = [RegisterEventHandler(OnProcessExit(target_action=node,
                on_exit=[EmitEvent(event=Shutdown(reason='A pipeline node exited'))]))
                for node in (camera, bearing, hdmi)]
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution([
            FindPackageShare('target_bearing'), 'config', 'target.yaml'])),
        DeclareLaunchArgument('camera', default_value='false', description='Start optional USB source'),
        DeclareLaunchArgument('hdmi', default_value='true'),
        *handlers, camera, bearing, hdmi,
    ])
