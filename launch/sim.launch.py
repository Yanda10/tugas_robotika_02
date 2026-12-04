import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Pengaturan tiap lintasan: world, posisi start (x, y, yaw), jarak antar sensor,
# sumber peta untuk sensor IR, dan file parameter PID.
TRACKS = {
    'lf': {
        'world': 'line_track.world',
        'pose': ('-1.5', '-3.0', '0.0'),
        'ir_pitch': '0.03',
        'track_uri': 'model://lf_track/track.txt',
        'track_pgm': '',
        'track_size': '8.0',
        'params': 'lf_params.yaml',
    },
    'compact': {
        'world': 'compact_track.world',
        'pose': ('-0.24', '-0.73', '0.0'),
        'ir_pitch': '0.03',
        'track_uri': 'model://compact_track/track.txt',
        'track_pgm': '',
        'track_size': '3.0',
        'params': 'compact_params.yaml',
    },
    'circuit': {
        'world': 'circuit_track.world',
        'pose': ('0.0', '-1.59', '0.0'),
        'ir_pitch': '0.03',
        'track_uri': '',
        'track_pgm': 'model://circuit_track/track.pgm',
        'track_size': '4.5',  # harus sama dengan <size> di models/circuit_track/model.sdf
        'params': 'circuit_params.yaml',
    },
}


def launch_setup(context):
    pkg_share = get_package_share_directory('lf_sim')
    track = LaunchConfiguration('track').perform(context)
    if track not in TRACKS:
        raise RuntimeError(f"track harus salah satu dari {list(TRACKS)}, bukan '{track}'")
    cfg = TRACKS[track]

    xacro_file = os.path.join(pkg_share, 'urdf', 'lf_robot.urdf.xacro')
    mesh = LaunchConfiguration('mesh').perform(context)
    if mesh not in ('ringan', 'sedang', 'maks'):
        raise RuntimeError(f"mesh harus ringan, sedang, atau maks, bukan '{mesh}'")
    xacro_cmd = (f"xacro {xacro_file} ir_pitch:={cfg['ir_pitch']} "
                 f"track_size:={cfg['track_size']} mesh:={mesh}")
    if cfg['track_uri']:
        xacro_cmd += f" track_uri:={cfg['track_uri']}"
    if cfg['track_pgm']:
        xacro_cmd += f" track_pgm:={cfg['track_pgm']}"
    robot_description = ParameterValue(Command(xacro_cmd), value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')),
        launch_arguments={'world': os.path.join(pkg_share, 'worlds', cfg['world']),
                          'verbose': 'false'}.items())

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')

    x, y, yaw = cfg['pose']
    spawn = Node(
        package='gazebo_ros', executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'lf_robot',
                   '-x', x, '-y', y, '-z', '0.01', '-Y', yaw],
        output='screen')

    follower = Node(
        package='lf_sim', executable='line_follower_node',
        parameters=[os.path.join(pkg_share, 'config', cfg['params']), {'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('controller')),
        output='screen')

    return [gazebo, rsp, spawn, follower]


def generate_launch_description():
    pkg_share = get_package_share_directory('lf_sim')
    pkg_prefix = get_package_prefix('lf_sim')
    return LaunchDescription([
        DeclareLaunchArgument('track', default_value='lf',
                              description='Lintasan: lf (besar), compact (RLC ringkas), atau circuit (teman)'),
        DeclareLaunchArgument('mesh', default_value='sedang',
                              description='Detail tampilan robot: ringan (57 rb segitiga), '
                                          'sedang (127 rb), atau maks (247 rb)'),
        DeclareLaunchArgument('controller', default_value='true',
                              description='Jalankan kontroler PID otomatis'),
        # Supaya Gazebo menemukan model lintasan dan plugin buatan sendiri
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', os.path.join(pkg_share, 'models')),
        # Supaya mesh robot 'package://lf_sim/meshes/...' ditemukan Gazebo
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', os.path.dirname(pkg_share)),
        AppendEnvironmentVariable('GAZEBO_PLUGIN_PATH', os.path.join(pkg_prefix, 'lib')),
        OpaqueFunction(function=launch_setup),
    ])
