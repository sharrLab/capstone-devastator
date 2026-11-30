import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    ws = os.path.expanduser('~/linorobot2_ws')

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('linorobot2_bringup'),
            'launch', 'rplidar_a2m12.launch.py')))

    bridge = ExecuteProcess(
        cmd=['python3', os.path.join(ws, 'nano_bridge.py')],
        output='screen')

    pack = ExecuteProcess(
        cmd=['python3', '-u', os.path.join(ws, 'scan_pack.py')],
        output='screen')

    mux = Node(
        package='twist_mux', executable='twist_mux', name='twist_mux',
        output='screen',
        parameters=[{
            'use_stamped': False,
            'topics': {
                'manual': {'topic': 'cmd_vel_manual', 'timeout': 0.5, 'priority': 100},
                'follow': {'topic': 'cmd_vel_follow', 'timeout': 0.5, 'priority': 50},
                'nav': {'topic': 'cmd_vel_safe', 'timeout': 0.5, 'priority': 10}}}],
        remappings=[('cmd_vel_out', 'cmd_vel')])

    follower = ExecuteProcess(
        cmd=['python3', '-u', os.path.join(ws, 'person_follower.py')],
        output='screen')

    return LaunchDescription([lidar, bridge, pack, mux, follower])
