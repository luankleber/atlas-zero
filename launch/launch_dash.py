import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    TimerAction,
    GroupAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node, SetRemap


def generate_launch_description():

    package_name = 'atlas-zero'

    package_share = get_package_share_directory(package_name)

    # =====================================================
    # ARQUIVOS
    # =====================================================

    world_file = os.path.join(
        package_share,
        'worlds',
        'solar-field.world'
    )

    nav2_params_file = os.path.join(
        package_share,
        'config',
        'nav2_params.yaml'
    )

    occupancy_map_file = os.path.join(
        package_share,
        'maps',
        'atlas_occupancy.yaml'
    )

    keepout_map_file = os.path.join(
        package_share,
        'maps',
        'atlas_keepout.yaml'
    )

    filter_info_file = os.path.join(
        package_share,
        'config',
        'costmap_filter_info.yaml'
    )

    # =====================================================
    # ROBOT STATE PUBLISHER
    # =====================================================

    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                package_share,
                'launch',
                'rsp.launch.py'
            )
        ),
        launch_arguments={
            'use_sim_time': 'true'
        }.items()
    )

    # =====================================================
    # GAZEBO
    # =====================================================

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

    # =====================================================
    # SPAWN DO ROBÔ
    # =====================================================

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'atlas_zero',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.5'
        ],
        output='screen'
    )

    delayed_spawn = TimerAction(
        period=5.0,
        actions=[spawn_entity]
    )

    # =====================================================
    # MOTION MANAGER
    # =====================================================

    motion_manager = Node(
        package=package_name,
        executable='motion_manager.py',
        parameters=[{'use_sim_time': True, 'simulation_speed_control': True}],
        output='screen'
    )

    # =====================================================
    # ARUCO DOCKING
    # =====================================================

    aruco_docking = Node(
        package=package_name,
        executable='aruco_docking.py',
        output='screen'
    )

    delayed_aruco = TimerAction(
        period=7.0,
        actions=[aruco_docking]
    )

    # =====================================================
    # DASHBOARD
    # =====================================================

    docking_dashboard = Node(
        package=package_name,
        executable='docking_dashboard.py',
        parameters=[{'use_sim_time': True, 'simulation_speed_control': True}],
        output='screen'
    )

    delayed_dashboard = TimerAction(
        period=9.0,
        actions=[docking_dashboard]
    )
    
    # =========================================================
    # LOCALIZAÇÃO GLOBAL POR GPS
    # =========================================================

    gps_localization = Node(
        package=package_name,
        executable='gps_localization.py',
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    navsat_transform = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform_node',
        parameters=[
            os.path.join(package_share, 'config', 'navsat_transform.yaml')
        ],
        remappings=[
            ('gps/fix', '/gps/fix'),
            ('gps/filtered', '/gps/filtered'),
            ('odometry/gps', '/odometry/gps'),
            ('odometry/filtered', '/odom')
        ],
        output='screen'
    )

    delayed_localization = TimerAction(
        period=10.0,
        actions=[
            gps_localization,
            navsat_transform
        ]
    )

        # =====================================================
    # MAP SERVER - LOCALIZAÇÃO GLOBAL VIA GPS
    # =====================================================

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        parameters=[
            {
                'use_sim_time': True,
                'yaml_filename': occupancy_map_file
            }
        ],
        output='screen'
    )

    lifecycle_manager_map = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        parameters=[
            {
                'use_sim_time': True,
                'autostart': True,
                'node_names': ['map_server']
            }
        ],
        output='screen'
    )

    delayed_map_server = TimerAction(
        period=12.0,
        actions=[
            map_server,
            lifecycle_manager_map
        ]
    )

    # =====================================================
    # NAV2 - SOMENTE NAVEGAÇÃO
    # =====================================================

    navigation_launch_file = os.path.join(
        get_package_share_directory('nav2_bringup'),
        'launch',
        'navigation_launch.py'
    )

    nav2 = GroupAction(
        actions=[

            SetRemap(
                src='/cmd_vel',
                dst='/nav_cmd_vel'
            ),

            SetRemap(
                src='cmd_vel_smoothed',
                dst='/nav_smoothed_cmd_vel'
            ),

            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    navigation_launch_file
                ),
                launch_arguments={

                    'params_file': nav2_params_file,

                    'use_sim_time': 'true',

                    'autostart': 'true',

                    'use_composition': 'False',

                    'use_respawn': 'False',

                    'log_level': 'info',

                }.items()
            )
        ]
    )

    delayed_nav2 = TimerAction(
        period=15.0,
        actions=[nav2]
    )
    # =====================================================
    # KEEPOUT MAP SERVER
    # =====================================================

    keepout_map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='keepout_map_server',

        parameters=[
            {
                'use_sim_time': True,
                'yaml_filename': keepout_map_file
            }
        ],

        remappings=[
            ('map', '/keepout_map')
        ],

        output='screen'
    )

    # =====================================================
    # COSTMAP FILTER INFO SERVER
    # =====================================================

    costmap_filter_info_server = Node(
        package='nav2_map_server',
        executable='costmap_filter_info_server',
        name='costmap_filter_info_server',

        parameters=[
            filter_info_file
        ],

        output='screen'
    )

    # A margem para o centro da base pertence ao planejador global.
    # O controlador local testa o footprint contra a máscara física.
    global_keepout_map = Node(
        package='nav2_map_server',
        executable='map_server',
        name='global_keepout_map_server',
        parameters=[{'use_sim_time': True, 'yaml_filename': os.path.join(
            package_share, 'maps', 'atlas_keepout_base.yaml'
        )}],
        remappings=[('map', '/keepout_base_map')],
        output='screen'
    )
    global_keepout_info = Node(
        package='nav2_map_server',
        executable='costmap_filter_info_server',
        name='global_keepout_info_server',
        parameters=[{
            'use_sim_time': True, 'type': 0, 'base': 0.0, 'multiplier': 1.0,
            'filter_info_topic': '/global_keepout_filter_info',
            'mask_topic': '/keepout_base_map'
        }],
        output='screen'
    )

    # =====================================================
    # LIFECYCLE MANAGER - KEEPOUT
    # =====================================================

    lifecycle_manager_keepout = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_keepout',

        parameters=[
            {
                'use_sim_time': True,
                'autostart': True,
                'node_names': [
                    'keepout_map_server',
                    'costmap_filter_info_server',
                    'global_keepout_map_server',
                    'global_keepout_info_server'
                ]
            }
        ],

        output='screen'
    )

    delayed_keepout = TimerAction(
        period=15.0,
        actions=[
            keepout_map_server,
            costmap_filter_info_server,
            global_keepout_map,
            global_keepout_info,
            lifecycle_manager_keepout
        ]
    )

    # =====================================================
    # LAUNCH DESCRIPTION
    # =====================================================

    return LaunchDescription([
        rsp,
        gazebo,
        delayed_spawn,
        motion_manager,
        delayed_aruco,
        delayed_dashboard,
        delayed_localization,
        delayed_map_server,
        delayed_nav2,
        delayed_keepout,
    ])