"""Start Bunker camera extrinsic calibration capture."""
from datetime import datetime
from pathlib import Path
import math

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


WORKSPACE = next(
    (parent for parent in Path(__file__).resolve().parents if (parent / 'setup_humble.bash').is_file()),
    Path.home() / 'agx_ws',
)


def start_capture(context):
    tag_size = float(LaunchConfiguration('tag_size').perform(context))
    if not math.isfinite(tag_size) or tag_size <= 0:
        raise RuntimeError('tag_size must be the measured positive black-border edge length in meters.')

    output_arg = LaunchConfiguration('output').perform(context)
    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    output = output_arg or str(WORKSPACE / f'camera_extrinsic_{timestamp}.jsonl')
    recorder = Node(
        package='bunker_tag_follower', executable='record_extrinsic', output='screen',
        emulate_tty=True,
        parameters=[{'tag_size': tag_size, 'output': ParameterValue(output, value_type=str)}],
    )

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(WORKSPACE / 'launch' / 'bunker_hardware.launch.py')),
            condition=IfCondition(LaunchConfiguration('start_hardware')),
            launch_arguments={
                'port_name': LaunchConfiguration('port_name'),
                'is_bunker_mini': LaunchConfiguration('is_bunker_mini'),
                'odom_source': 'wheel',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(WORKSPACE / 'launch' / 'apriltag_astra.launch.py')),
            launch_arguments={'tag_size': str(tag_size)}.items(),
        ),
        RegisterEventHandler(OnProcessExit(
            target_action=recorder, on_exit=[Shutdown(reason='Extrinsic capture finished')],
        )),
        recorder,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('tag_size', description='Measured black border edge length in meters'),
        DeclareLaunchArgument('port_name', default_value='can0'),
        DeclareLaunchArgument('is_bunker_mini', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('start_hardware', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('output', default_value='', description='JSONL path; defaults to a new file'),
        OpaqueFunction(function=start_capture),
    ])
