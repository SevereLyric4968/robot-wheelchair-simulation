from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    descriptionDir = Path(get_package_share_directory('wheelchair_description'))
    gazeboDir = Path(get_package_share_directory('ros_gz_sim'))

    urdfPath = descriptionDir / 'urdf' / 'wheelchair.urdf'
    controllerPath = descriptionDir / 'config' / 'controllers.yaml'

    robotDescription = urdfPath.read_text()

    gui = LaunchConfiguration('gui')

    gazeboArgs = [
        PythonExpression(["'-s ' if '", gui, "' == 'false' else ''"]),
        '-r ',
        str(descriptionDir / 'worlds' / 'domestic_benchmark_v1.sdf'),
        ' --render-engine ogre'
    ]

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(gazeboDir / 'launch' / 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': gazeboArgs
        }.items()
    )

    robotStatePublisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robotDescription,
            'use_sim_time': True
        }]
    )

    spawnRobot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'wheelchair',
            '-z', '0.05'
        ],
        output='screen'
    )

    jointStateBroadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager'
        ],
        output='screen'
    )

    diffDriveController = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diff_drive_base_controller',
            '--controller-manager', '/controller_manager',
            '--param-file', str(controllerPath)
        ],
        output='screen'
    )

    clockBridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ],
        output='screen'
    )

    lidarBridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
        ],
        output='screen'
    )

    rearLidarBridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/scan_rear@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
        ],
        output='screen'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Launch Gazebo with graphical interface'
        ),

        gazebo,
        robotStatePublisher,
        clockBridge,
        lidarBridge,
        rearLidarBridge,
        spawnRobot,

        RegisterEventHandler(
            OnProcessExit(
                target_action=spawnRobot,
                on_exit=[jointStateBroadcaster]
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=jointStateBroadcaster,
                on_exit=[diffDriveController]
            )
        )
    ])