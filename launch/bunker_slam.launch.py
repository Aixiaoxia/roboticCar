"""Launch House simulation or RTAB-Map on an already running Bunker."""
import os
import subprocess
from datetime import datetime
from math import isfinite
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


WORKSPACE = next(
    (parent for parent in Path(__file__).resolve().parents if (parent / 'setup_humble.bash').is_file()),
    Path.home() / 'agx_ws',
)


def load_package_environment(package, prefix):
    try:
        return get_package_share_path(package)
    except PackageNotFoundError:
        setup = prefix / 'local_setup.bash'
        if not setup.is_file():
            raise RuntimeError(f'ROS package {package} is missing. Build the workspace at {prefix.parent}.') from None
        environment = subprocess.check_output([
            '/bin/bash', '-c', 'source "$1" >&2 && /usr/bin/env -0', 'bash', str(setup),
        ])
        for entry in os.fsdecode(environment).split('\0'):
            name, _, value = entry.partition('=')
            if name in {'AMENT_PREFIX_PATH', 'LD_LIBRARY_PATH', 'PATH', 'PYTHONPATH'}:
                os.environ[name] = value
        return get_package_share_path(package)


def load_rtabmap_environment(package):
    prefix = Path.home() / 'rtabmap_ros' / 'install'
    share_path = load_package_environment(package, prefix)
    lib_dir = str(Path.home() / '.local' / 'rtabmap-0.24.2' / 'lib')
    library_paths = os.environ.get('LD_LIBRARY_PATH', '').split(os.pathsep)
    if share_path.is_relative_to(prefix) and Path(lib_dir).is_dir() and lib_dir not in library_paths:
        os.environ['LD_LIBRARY_PATH'] = os.pathsep.join([lib_dir, *filter(None, library_paths)])


def include(package, filename, **arguments):
    path = get_package_share_path(package) / 'launch' / filename
    return GroupAction([
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(str(path)),
            launch_arguments=arguments.items(),
        ),
    ])


def map_path_in_use(database):
    for suffix in ('', '-journal', '-wal', '-shm'):
        path = Path(f'{database}{suffix}')
        if path.exists() or path.is_symlink():
            return True
    return False


def launch_stack(context):
    scene = LaunchConfiguration('scene').perform(context)
    mode = LaunchConfiguration('mode').perform(context)
    odom_source = LaunchConfiguration('odom_source').perform(context)
    if scene == 'house' and odom_source != 'wheel':
        raise RuntimeError('odom_source:=visual and fused are available for scene:=real.')
    sensor = LaunchConfiguration('mapping_sensor').perform(context)
    with_scan = sensor == 'rgbd_lidar'
    optimize_max_error = LaunchConfiguration('optimize_max_error').perform(context)
    threshold = 200.0
    if optimize_max_error:
        if scene != 'real' or not with_scan:
            raise RuntimeError('optimize_max_error requires real RGB-D + LiDAR mapping.')
        try:
            threshold = float(optimize_max_error)
        except ValueError:
            raise RuntimeError('optimize_max_error must be a positive number.') from None
        if not isfinite(threshold) or threshold <= 0:
            raise RuntimeError('optimize_max_error must be a positive number.')
    suffix = '_rgbd_lidar' if with_scan else ''
    db_arg = LaunchConfiguration('database_path').perform(context)
    default_db = WORKSPACE / 'map' / f'bunker_{scene}{suffix}.db'
    database = Path(db_arg).expanduser().absolute() if db_arg else default_db
    localization = 'false' if mode == 'map' else 'true'
    if mode == 'map':
        if not db_arg and map_path_in_use(database):
            timestamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
            database = default_db.with_name(f'{default_db.stem}_{timestamp}.db')
        if map_path_in_use(database):
            raise RuntimeError(f'Map path already in use: {database}. Choose a new database_path.')
        database.parent.mkdir(parents=True, exist_ok=True)
    elif not database.is_file() or not database.stat().st_size:
        raise RuntimeError(f'Map database missing or empty: {database}')

    load_rtabmap_environment('rtabmap_demos' if scene == 'house' else 'rtabmap_launch')
    if with_scan and scene == 'real':
        load_rtabmap_environment('rtabmap_demos')
    if with_scan:
        lidar_config = get_package_share_path('rtabmap_demos') / 'params' / 'bunker_rgbd_lidar.ini'
        if not lidar_config.is_file():
            raise RuntimeError(f'Missing LiDAR configuration: {lidar_config}. Rebuild rtabmap_demos.')
    actions = [LogInfo(msg=f'RTAB-Map database: {database} (mapping_sensor={sensor})')]
    rtabmap_viz = LaunchConfiguration('rtabmap_viz').perform(context)
    if not rtabmap_viz:
        rtabmap_viz = 'true' if scene == 'house' else 'false'
    rviz = LaunchConfiguration('rviz').perform(context)
    system_schemas = Path('/usr/share/glib-2.0/schemas')
    if scene == 'house':
        if rviz == 'true' and (system_schemas / 'gschemas.compiled').is_file():
            actions.append(SetEnvironmentVariable('GSETTINGS_SCHEMA_DIR', str(system_schemas)))
        actions.append(include(
            'rtabmap_demos', 'bunker/bunker_house_rgbd.launch.py',
            database_path=str(database), localization=localization,
            nav2='true' if mode == 'nav' else 'false',
            gui=LaunchConfiguration('gui'), rviz=rviz,
            mapping_sensor=sensor, rtabmap_viz=rtabmap_viz,
        ))
        return actions

    if mode == 'nav':
        nav2_params_arg = LaunchConfiguration('nav2_params').perform(context)
        nav2_params = Path(nav2_params_arg).expanduser().absolute()
        if not nav2_params.is_file():
            raise RuntimeError('Real navigation requires nav2_params:=<Bunker Nav2 YAML>.')
        actions.append(include(
            'nav2_bringup', 'navigation_launch.py',
            use_sim_time='false', autostart='true', params_file=str(nav2_params),
        ))

    actions.append(LogInfo(msg=f'Odometry source: {odom_source}'))
    if odom_source != 'wheel':
        fused = odom_source == 'fused'
        actions.append(Node(
            package='rtabmap_odom', executable='rgbd_odometry', name='bunker_rgbd_odometry',
            output='own_log',
            parameters=[{
                'frame_id': 'base_link',
                'odom_frame_id': 'odom',
                'guess_frame_id': 'odom_wheel' if fused else '',
                'subscribe_rgbd': True,
                'publish_tf': True,
                'publish_null_when_lost': not fused,
                'qos': 1,
                'Reg/Force3DoF': 'true',
                'Odom/ResetCountdown': '5' if fused else '0',
            }],
            remappings=[('rgbd_image', '/rtabmap/rgbd_image'), ('odom', '/odom')],
        ))

    scan_arguments = {}
    if with_scan:
        if LaunchConfiguration('start_lidar_driver').perform(context) == 'true':
            driver_share = load_package_environment(
                'vp100_ros2', Path.home() / 'originbot_lidar_ws' / 'install',
            )
            actions.append(Node(
                package='vp100_ros2', executable='vp100_ros2_node', name='vp100_ros2_node',
                output='own_log',
                parameters=[
                    str(driver_share / 'params' / 'vp100.yaml'),
                    {'frame_id': LaunchConfiguration('lidar_frame')},
                ],
                remappings=[('scan', LaunchConfiguration('scan_topic'))],
            ))
        actions.append(Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='bunker_slam_lidar_tf', output='own_log',
            condition=IfCondition(LaunchConfiguration('publish_lidar_tf')),
            arguments=[
                '--frame-id', 'base_link', '--child-frame-id', LaunchConfiguration('lidar_frame'),
                '--x', LaunchConfiguration('lidar_x'), '--y', LaunchConfiguration('lidar_y'),
                '--z', LaunchConfiguration('lidar_z'), '--roll', LaunchConfiguration('lidar_roll'),
                '--pitch', LaunchConfiguration('lidar_pitch'), '--yaw', LaunchConfiguration('lidar_yaw'),
            ],
        ))
        scan_arguments = {
            'cfg': str(lidar_config),
            'subscribe_scan': 'true',
            'scan_topic': LaunchConfiguration('scan_topic'),
            'qos_scan': LaunchConfiguration('qos_scan'),
            'odom_tf_linear_variance': '0.001',
            'odom_tf_angular_variance': '0.001',
        }
        scan_arguments['args'] = f'--RGBD/OptimizeMaxError {threshold:g}'
        actions.append(LogInfo(msg=f'RTAB-Map RGBD/OptimizeMaxError: {threshold:g}'))
    actions.append(
        include(
            'rtabmap_launch', 'rtabmap.launch.py',
            use_sim_time='false', localization=localization, database_path=str(database),
            frame_id='base_link', visual_odometry='false', odom_topic='/odom',
            odom_frame_id='odom' if with_scan or odom_source == 'fused' else '',
            rgb_topic='/camera/color/image_raw', depth_topic=LaunchConfiguration('depth_topic'),
            camera_info_topic='/camera/color/camera_info', rgbd_sync='true', depth='false',
            slam_output='own_log',
            approx_sync='true', qos='1', rtabmap_viz=rtabmap_viz, rviz='false', **scan_arguments,
        ),
    )
    if rviz == 'true':
        config_name = 'bunker_nav2.rviz' if mode == 'nav' else 'bunker_rtabmap.rviz'
        rviz_config = WORKSPACE / 'config' / config_name
        # Keep the ROS library paths while preventing Snap's GTK/Qt modules from loading.
        rviz_env = dict(os.environ)
        for name in (
            'GIO_MODULE_DIR', 'GIO_EXTRA_MODULES', 'GTK_PATH', 'GTK_MODULES',
            'GTK_EXE_PREFIX', 'GTK_IM_MODULE_FILE', 'GTK_IM_MODULE',
            'QT_IM_MODULE', 'QT_PLUGIN_PATH', 'QT_QPA_PLATFORM_PLUGIN_PATH', 'LD_PRELOAD',
        ):
            rviz_env.pop(name, None)
        rviz_env['LD_LIBRARY_PATH'] = os.pathsep.join(
            path for path in rviz_env.get('LD_LIBRARY_PATH', '').split(os.pathsep)
            if path and not path.startswith('/snap/')
        )
        if (system_schemas / 'gschemas.compiled').is_file():
            rviz_env['GSETTINGS_SCHEMA_DIR'] = str(system_schemas)
        actions.append(Node(
            package='rviz2', executable='rviz2', output='own_log',
            arguments=['-d', str(rviz_config)], env=rviz_env,
            remappings=[('/scan', LaunchConfiguration('scan_topic'))] if mode == 'nav' else [],
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scene', default_value='house', choices=['house', 'real']),
        DeclareLaunchArgument('mode', default_value='map', choices=['map', 'localize', 'nav']),
        DeclareLaunchArgument('odom_source', default_value='wheel', choices=['wheel', 'visual', 'fused']),
        DeclareLaunchArgument('mapping_sensor', default_value='rgbd', choices=['rgbd', 'rgbd_lidar']),
        DeclareLaunchArgument(
            'database_path', default_value='',
            description='Defaults to map/bunker_<scene>[_rgbd_lidar].db',
        ),
        DeclareLaunchArgument(
            'start_lidar_driver', default_value='true', choices=['true', 'false'],
            description='Start the OriginBot VP100L driver in real RGB-D + LiDAR mode',
        ),
        DeclareLaunchArgument(
            'publish_lidar_tf', default_value='true', choices=['true', 'false'],
            description='Publish base_link to lidar_frame in real RGB-D + LiDAR mode',
        ),
        DeclareLaunchArgument(
            'lidar_frame', default_value='laser_link', description='Real LaserScan header.frame_id',
        ),
        # Initial mount estimate: 0.15 m above the Astra, yaw +90 degrees viewed from above.
        DeclareLaunchArgument('lidar_x', default_value='0.090'),
        DeclareLaunchArgument('lidar_y', default_value='0.0'),
        DeclareLaunchArgument('lidar_z', default_value='0.689'),
        DeclareLaunchArgument('lidar_roll', default_value='0.0'),
        DeclareLaunchArgument('lidar_pitch', default_value='0.0'),
        DeclareLaunchArgument('lidar_yaw', default_value='1.5707963267948966'),
        DeclareLaunchArgument(
            'optimize_max_error', default_value='',
            description='Override the real RGB-D + LiDAR graph error ratio (effective default: 200)',
        ),
        DeclareLaunchArgument('scan_topic', default_value='/scan', description='Real LaserScan topic'),
        DeclareLaunchArgument(
            'qos_scan', default_value='2', choices=['0', '1', '2'],
            description='Real scan reliability: 0=system default, 1=reliable, 2=best effort',
        ),
        DeclareLaunchArgument('rtabmap_viz', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('depth_topic', default_value='/camera/depth/image_raw'),
        DeclareLaunchArgument('nav2_params', default_value='', description='Nav2 parameters for real navigation'),
        OpaqueFunction(function=launch_stack),
    ])
