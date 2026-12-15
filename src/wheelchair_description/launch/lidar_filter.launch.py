from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    packageDir = Path(get_package_share_directory('wheelchair_description'))
    filterConfig = str(packageDir / 'config' / 'lidar_filter.yaml')

    lidarFilter = Node(
        package='laser_filters',
        executable='scan_to_scan_filter_chain',
        name='scan_to_scan_filter_chain',
        parameters=[filterConfig, {'use_sim_time': True}],
        remappings=[
            ('scan', '/scan'),
            ('scan_filtered', '/scan_filtered')
        ],
        output='screen'
    )

    return LaunchDescription([lidarFilter])
