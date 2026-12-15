import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    packagePath = get_package_share_directory('wheelchair_description')

    configPath = os.path.join(
        packagePath,
        'config',
        'scan_merger.yaml'
    )

    mergerNode = ComposableNode(
        package='scan_2d_merger',
        plugin='util::LaserScanMerger',
        name='scan_merger',
        parameters=[
            configPath,
            {'use_sim_time': True}
        ]
    )

    mergerContainer = ComposableNodeContainer(
        name='scan_merger_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[mergerNode],
        output='screen'
    )

    return LaunchDescription([
        mergerContainer
    ])