import os
from pathlib import Path

import xacro
import yaml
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


def _load_arenas():
    """config/arenas.yaml -> ({nama: konfigurasi}, nama arena bawaan)."""
    data = yaml.safe_load((ROOT / 'config' / 'arenas.yaml').read_text())
    default = data.pop('default_arena')
    return {k: v for k, v in data.items() if isinstance(v, dict)}, default


def _setup(context):
    lc = lambda k: LaunchConfiguration(k).perform(context)
    pkg = get_package_share_directory('lf_robot')
    gz = get_package_share_directory('gazebo_ros')

    cfg = ROOT / 'config' / 'line_follower.yaml'
    models = ROOT / 'maps' / 'models'
    xacro_file = Path(pkg) / 'urdf' / 'lf_robot.urdf.xacro'

    # Arena: arena_inspire | arena_test (config/arenas.yaml). Menentukan world, ukuran map, dan pose spawn.
    arenas, default_arena = _load_arenas()
    arena = lc('arena').strip() or default_arena
    if arena not in arenas:
        raise RuntimeError(f"arena={arena!r} tidak dikenal; pilihan: {' | '.join(arenas)}")
    ar = arenas[arena]
    mdir = models / arena
    world = lc('world').strip()
    if world == '':
        world = str(ROOT / 'maps' / 'worlds' / f'{arena}.world')   # world milik arena
    elif world.lower() == 'empty':
        world = ''                                    # world kosong bawaan Gazebo
    spawn = ar.get('spawn', {})
    x, y, yaw = (lc(k).strip() or str(spawn.get(k, d)) for k, d in (('x', 0.0), ('y', 0.0), ('yaw', 0.0)))

    # PID per arena: config/pid/<arena>.yaml (atau pid_file:=...). Ditumpuk di atas line_follower.yaml.
    pid_arg = lc('pid_file').strip()
    pid_cfg = Path(pid_arg) if pid_arg else ROOT / 'config' / 'pid' / f'{arena}.yaml'

    # Cek file lebih dulu: error jelas, bukan Gazebo yang menggantung.
    need = [cfg, pid_cfg, xacro_file, mdir / 'model.config',
            mdir / 'meshes' / 'track.png',
            mdir / 'meshes' / 'track_black.stl',
            Path(pkg) / 'meshes' / 'base_link.stl',
            Path(pkg) / 'meshes' / 'left_wheel_1.stl',
            Path(pkg) / 'meshes' / 'right_wheel_1.stl']
    if world:
        need.append(Path(world))
    missing = [str(p) for p in need if not p.exists()]
    if missing:
        raise RuntimeError('File tidak ditemukan (sudah colcon build & source?):\n  ' + '\n  '.join(missing))

    # xacro diproses di sini -> kalau URDF salah, error langsung muncul di terminal.
    rate = lc('ir_rate').strip()                          # kosong = bawaan (100 Hz)
    urdf = xacro.process_file(str(xacro_file), mappings={'ir_ray_rate': rate} if rate else {}).toxml()
    # Gazebo Classic sering gagal memuat package:// -> ganti ke path file absolut
    urdf = urdf.replace('package://lf_robot/', 'file://' + pkg + '/')

    # Urutan prioritas parameter PID (yang belakangan menang): line_follower.yaml < config/pid/<arena>.yaml < argumen launch
    ov = {k: float(lc(k)) for k in ('kp', 'ki', 'kd', 'base_speed') if lc(k).strip() != ''}
    ov.update({k: lc(k) for k in ('junction_policy', 'junction_sequence') if lc(k).strip() != ''})

    print(f'[sim.launch] arena={arena} world={world or "empty"} spawn=({x}, {y}, yaw {yaw}) '
          f'map={ar["width"]}x{ar["height"]} m ir_rate={rate or 100}Hz\n'
          f'[sim.launch] PID: {pid_cfg}' + (f'  + argumen launch {ov}' if ov else ''), flush=True)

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
                            '-x', x, '-y', y, '-z', '0.02', '-Y', yaw])]),
    ]
    if _true(lc('ir_node')):
        actions.append(Node(package='lf_robot', executable='ir_sensor_node', output='screen',
                            parameters=[str(cfg)]))
    if _true(lc('follow')):
        actions.append(Node(package='lf_robot', executable='line_follower_node',
                            output='screen', parameters=[str(cfg), str(pid_cfg), ov]))
    return actions


def generate_launch_description():
    d = DeclareLaunchArgument
    _, default_arena = _load_arenas()
    return LaunchDescription([
        d('arena', default_value=default_arena,
          description='arena_inspire | arena_test (config/arenas.yaml): menentukan map, world, dan pose spawn'),
        d('x', default_value='', description='pose spawn; kosong = dari arenas.yaml'),
        d('y', default_value='', description='pose spawn; kosong = dari arenas.yaml'),
        d('yaw', default_value='', description='pose spawn (rad); kosong = dari arenas.yaml'),
        d('kp', default_value=''), d('ki', default_value=''), d('kd', default_value=''),
        d('base_speed', default_value=''),
        d('junction_policy', default_value='', description='straight|left|right'),
        d('junction_sequence', default_value='', description='mis. "L,S,R"'),
        d('pid_file', default_value='',
          description='file PID/kecepatan/percabangan; kosong = config/pid/<arena>.yaml'),
        d('follow', default_value='true', description='false = robot hanya spawn'),
        d('ir_node', default_value='true', description='false = ir_sensor_node tidak dijalankan (isolasi masalah)'),
        d('ir_rate', default_value='', description='Hz tiap sensor IR reflektif; kosong = bawaan 100'),
        d('gui', default_value='true'),
        d('verbose', default_value='false'),
        d('spawn_delay', default_value='6.0'),
        d('world', default_value='',
          description="path world; kosong = maps/worlds/<arena>.world, 'empty' = world kosong"),
        OpaqueFunction(function=_setup),
    ])
