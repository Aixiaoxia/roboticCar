"""Start the Bunker base, Astra Pro, and optional 2D LiDAR."""
from math import isfinite
from pathlib import Path

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap


def launch_base(context):
    source = LaunchConfiguration('odom_source').perform(context)
    base_launch = get_package_share_path('bunker_base') / 'launch' / 'bunker_base.launch.py'
    actions = []
    if source == 'visual':
        # Keep the wheel transform available for diagnostics without competing for base_link.
        actions.append(SetRemap('/tf', '/bunker/wheel_tf'))
    actions.append(IncludeLaunchDescription(
        AnyLaunchDescriptionSource(str(base_launch)),
        launch_arguments={
            'port_name': LaunchConfiguration('port_name'),
            'is_bunker_mini': LaunchConfiguration('is_bunker_mini'),
            'odom_frame': 'odom' if source == 'wheel' else 'odom_wheel',
            'odom_topic_name': '/odom' if source == 'wheel' else '/wheel/odom',
        }.items(),
    ))
    return [GroupAction(actions)]


def launch_lidar(context):
    launch_file = LaunchConfiguration('lidar_launch').perform(context)
    frame = LaunchConfiguration('lidar_frame').perform(context)
    axes = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')
    pose = [LaunchConfiguration(f'lidar_{axis}').perform(context) for axis in axes]
    actions = []
    if frame or any(pose):
        try:
            valid_pose = all(isfinite(float(value)) for value in pose)
        except ValueError:
            valid_pose = False
        if not frame or frame == 'base_link' or frame.startswith('/') or not valid_pose:
            raise RuntimeError(
                'Set lidar_frame to the LaserScan frame and supply all six lidar pose values.'
            )
        arguments = ['--frame-id', 'base_link', '--child-frame-id', frame]
        for axis, value in zip(axes, pose):
            arguments.extend([f'--{axis}', value])
        actions.append(Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='bunker_lidar_tf', arguments=arguments,
        ))
    if launch_file:
        path = Path(launch_file).expanduser().absolute()
        if not path.is_file():
            raise RuntimeError(f'LiDAR launch file not found: {path}')
        actions.append(GroupAction([
            IncludeLaunchDescription(AnyLaunchDescriptionSource(str(path))),
        ]))
    return actions


def generate_launch_description():
    camera_launch = get_package_share_path('astra_camera') / 'launch' / 'astra_pro.launch.xml'

    return LaunchDescription([
        DeclareLaunchArgument('port_name', default_value='can0'),
        DeclareLaunchArgument('is_bunker_mini', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('depth_registration', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('camera_x', default_value='0.090'),
        DeclareLaunchArgument('camera_y', default_value='0.0'),
        DeclareLaunchArgument('camera_z', default_value='0.539'),
        DeclareLaunchArgument('camera_roll', default_value='0.0'),
        DeclareLaunchArgument('camera_pitch', default_value='0.0'),
        DeclareLaunchArgument('camera_yaw', default_value='0.0'),
        DeclareLaunchArgument('odom_source', default_value='wheel', choices=['wheel', 'visual', 'fused']),
        DeclareLaunchArgument('lidar_launch', default_value='', description='Optional driver launch file'),
        DeclareLaunchArgument('lidar_frame', default_value='', description='Optional LaserScan frame for static TF'),
        *[DeclareLaunchArgument(f'lidar_{axis}', default_value='') for axis in
          ('x', 'y', 'z', 'roll', 'pitch', 'yaw')],
        OpaqueFunction(function=launch_lidar),
        OpaqueFunction(function=launch_base),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(str(camera_launch)),
            launch_arguments={
                'depth_registration': LaunchConfiguration('depth_registration'),
                'tf_publish_rate': '0.0',
            }.items(),
        ),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            arguments=[
                '--x', LaunchConfiguration('camera_x'), '--y', LaunchConfiguration('camera_y'),
                '--z', LaunchConfiguration('camera_z'),
                '--roll', LaunchConfiguration('camera_roll'),
                '--pitch', LaunchConfiguration('camera_pitch'),
                '--yaw', LaunchConfiguration('camera_yaw'),
                '--frame-id', 'base_link', '--child-frame-id', 'camera_link',
            ],
        ),
    ])
