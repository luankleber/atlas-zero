import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node


def generate_launch_description():

    package_name = 'atlas-zero'

    package_share = get_package_share_directory(package_name)

    world_file = os.path.join(
        package_share,
        'worlds',
        'solar-field.world'
    )

    # Robot State Publisher
    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                package_share,
                'launch',
                'rsp.launch.py'
            )
        ),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    # Gazebo Classic
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('gazebo_ros'),
                'launch',
                'gazebo.launch.py'
            )
        ),
        launch_arguments={
            'world': world_file
        }.items()
    )

    # Spawn robot
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'atlas_zero',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.5',
        ],
        output='screen'
    )

    delayed_spawn = TimerAction(
        period=5.0,
        actions=[spawn_entity]
    )

    # Motion Manager
    motion_manager = Node(
        package=package_name,
        executable='motion_manager.py',
        output='screen'
    )

    # ArUco Docking
    aruco_docking = Node(
        package=package_name,
        executable='aruco_docking.py',
        output='screen'
    )

    delayed_aruco = TimerAction(
        period=7.0,
        actions=[aruco_docking]
    )

    # Docking Dashboard
    docking_dashboard = Node(
        package=package_name,
        executable='docking_dashboard.py',
        output='screen'
    )

    delayed_dashboard = TimerAction(
        period=9.0,
        actions=[docking_dashboard]
    )

    return LaunchDescription([
        rsp,
        gazebo,
        delayed_spawn,
        motion_manager,
        delayed_aruco,
        delayed_dashboard
    ])