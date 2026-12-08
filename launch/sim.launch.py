import os
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parent.parent          # root repo (/ws)


def _true(v):
    return str(v).strip().lower() in ('1', 'true', 'yes', 'on')


def _setup(context):
    lc = lambda k: LaunchConfiguration(k).perform(context)
    pkg = get_package_share_directory('lf_robot')
    gz = get_package_share_directory('gazebo_ros')

    cfg = ROOT / 'config' / 'line_follower.yaml'
    models = ROOT / 'maps' / 'models'
    xacro_file = Path(pkg) / 'urdf' / 'lf_robot.urdf.xacro'
    world = lc('world')
    if world.lower() in ('', 'empty'):
        world = ''                                    # world kosong bawaan Gazebo

    # Cek file lebih dulu: error jelas, bukan Gazebo yang menggantung.
    need = [cfg, xacro_file, models / 'track' / 'model.config',
            models / 'track' / 'meshes' / 'track.png',
            models / 'track' / 'meshes' / 'track_black.stl',
            Path(pkg) / 'meshes' / 'base_link.stl',
            Path(pkg) / 'meshes' / 'left_wheel_1.stl',
            Path(pkg) / 'meshes' / 'right_wheel_1.stl']
    if world:
        need.append(Path(world))
    missing = [str(p) for p in need if not p.exists()]
    if missing:
        raise RuntimeError('File tidak ditemukan (sudah colcon build & source?):\n  ' + '\n  '.join(missing))

    # xacro diproses di sini -> kalau URDF salah, error langsung muncul di terminal.
    ir_mode = lc('ir_mode').strip().lower()
    if ir_mode not in ('ray', 'texture', 'camera'):
        raise RuntimeError(f"ir_mode={ir_mode!r} tidak valid (ray | texture | camera)")
    rate = lc('ir_rate').strip()                          # kosong = bawaan tiap mode (ray 100 Hz, camera 30 Hz)
    urdf = xacro.process_file(str(xacro_file), mappings={
        'ir_rays': 'true' if ir_mode == 'ray' else 'false',                # ray sensor hanya di mode ray
        'ir_cameras': 'true' if ir_mode == 'camera' else 'false',          # kamera hanya di mode camera
        'ir_ground_truth': 'true' if ir_mode == 'texture' else 'false',    # p3d hanya di mode texture
        **({'ir_ray_rate': rate} if (rate and ir_mode == 'ray') else {}),
        **({'ir_rate': rate} if (rate and ir_mode == 'camera') else {})}).toxml()
    # Gazebo Classic sering gagal memuat package:// -> ganti ke path file absolut
    urdf = urdf.replace('package://lf_robot/', 'file://' + pkg + '/')

    ov = {k: float(lc(k)) for k in ('kp', 'ki', 'kd', 'base_speed') if lc(k).strip() != ''}
    ov.update({k: lc(k) for k in ('junction_policy', 'junction_sequence') if lc(k).strip() != ''})

    actions = [
        # Cegah gzserver menggantung mencari model lewat internet.
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', str(models)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gz, 'launch', 'gazebo.launch.py')),
            launch_arguments={'world': world, 'gui': lc('gui'),
                              'verbose': lc('verbose')}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output='screen',
             parameters=[{'use_sim_time': True, 'robot_description': urdf}]),
        # Spawn ditunda supaya gzserver selesai memuat world dulu.
        TimerAction(period=float(lc('spawn_delay')), actions=[
            Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
                 arguments=['-topic', 'robot_description', '-entity', 'lf_robot',
                            '-x', lc('x'), '-y', lc('y'), '-z', '0.02', '-Y', lc('yaw')])]),
    ]
    if _true(lc('camera')):
        actions.append(Node(package='lf_robot', executable='ir_sensor_node', output='screen',
                            parameters=[str(cfg), {'mode': ir_mode,
                                                   'track_image': str(models / 'track' / 'meshes' / 'track.png')}]))
    if _true(lc('follow')):
        actions.append(Node(package='lf_robot', executable='line_follower_node',
                            output='screen', parameters=[str(cfg), ov]))
    return actions


def generate_launch_description():
    d = DeclareLaunchArgument
    return LaunchDescription([
        d('x', default_value='1.317'), d('y', default_value='1.508'),
        d('yaw', default_value='3.14159'),
        d('kp', default_value=''), d('ki', default_value=''), d('kd', default_value=''),
        d('base_speed', default_value=''),
        d('junction_policy', default_value='', description='straight|left|right'),
        d('junction_sequence', default_value='', description='mis. "L,S,R"'),
        d('follow', default_value='true', description='false = robot hanya spawn'),
        d('camera', default_value='true', description='false = ir_sensor_node tidak dijalankan (isolasi masalah)'),
        d('ir_mode', default_value='ray',
          description='ray = IR reflektif (ray sensor + laser_retro map); texture = baca gambar lantai; camera = 14 kamera (berat)'),
        d('ir_rate', default_value='', description='Hz tiap sensor IR; kosong = bawaan (ray 100, camera 30)'),
        d('gui', default_value='true'),
        d('verbose', default_value='false'),
        d('spawn_delay', default_value='6.0'),
        d('world', default_value=str(ROOT / 'maps' / 'line_follower.world'),
          description="path world, atau 'empty' untuk world kosong"),
        OpaqueFunction(function=_setup),
    ])
