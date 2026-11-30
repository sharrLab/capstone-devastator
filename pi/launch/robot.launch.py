import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    ws = os.path.expanduser('~/linorobot2_ws')

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('linorobot2_bringup'),
            'launch', 'rplidar_a2m12.launch.py')))

    bridge = ExecuteProcess(
        cmd=['python3', os.path.join(ws, 'nano_bridge.py')],
        output='screen')

    # Penghindar dimulai belakangan agar LiDAR dan jembatan Nano sudah siap
    avoider = TimerAction(
        period=6.0,
        actions=[ExecuteProcess(
            cmd=['python3', os.path.join(ws, 'obstacle_avoider.py')],
            output='screen')])

    return LaunchDescription([lidar, bridge, avoider])
