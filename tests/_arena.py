"""Helper tes offline: baca config/arenas.yaml (ukuran map, path gambar/mesh, pose spawn), parameter pengendali gabungan
(line_follower.yaml + config/pid/<arena>.yaml, urutan sama dgn launch), dan geometri robot dari URDF."""
import os
import re
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _yaml(root, *parts):
    with open(os.path.join(root, *parts)) as f:
        return yaml.safe_load(f)


def arena_names(root=ROOT):
    d = _yaml(root, 'config', 'arenas.yaml')
    return [k for k, v in d.items() if isinstance(v, dict)], d['default_arena']


def load(name=None, root=ROOT):
    d = _yaml(root, 'config', 'arenas.yaml')
    name = name or d['default_arena']
    if name not in d or not isinstance(d[name], dict):
        raise SystemExit(f"arena '{name}' tidak ada; pilihan: {', '.join(k for k, v in d.items() if isinstance(v, dict))}")
    a = d[name]
    mdir = os.path.join(root, 'maps', 'models', name, 'meshes')
    sp = a.get('spawn', {})
    return dict(name=name, width=float(a['width']), height=float(a['height']),
                png=os.path.join(mdir, 'track.png'), stl=os.path.join(mdir, 'track_black.stl'),
                x=float(sp.get('x', 0.0)), y=float(sp.get('y', 0.0)), yaw=float(sp.get('yaw', 0.0)))


def pid_path(name, root=ROOT):
    return os.path.join(root, 'config', 'pid', f'{name}.yaml')


def controller_params(name, root=ROOT):
    """Parameter line_follower_node untuk satu arena: line_follower.yaml ditimpa config/pid/<arena>.yaml."""
    base = _yaml(root, 'config', 'line_follower.yaml')['line_follower_node']['ros__parameters']
    if not os.path.exists(pid_path(name, root)):
        raise SystemExit(f'{pid_path(name, root)} tidak ada (PID per arena, lihat README)')
    return {**base, **_yaml(root, 'config', 'pid', f'{name}.yaml')['line_follower_node']['ros__parameters']}


def robot_geometry(root=ROOT):
    """Dari URDF (satu-satunya sumber): skala s, posisi sensor IR (x, y; BELUM dikali s), jumlah sinar per sensor."""
    with open(os.path.join(root, 'src', 'lf_robot', 'urdf', 'lf_robot.urdf.xacro')) as f:
        xacro = f.read()
    return dict(
        S=float(re.search(r'name="s"\s+value="([0-9.]+)"', xacro).group(1)),
        POS=[(float(x), float(y)) for x, y in
             re.findall(r'<xacro:ir_sensor idx="\d+" x="([-0-9.]+)" y="([-0-9.]+)"', xacro)],
        RAYS=int(re.search(r'name="ir_ray_n"\s+value="(\d+)"', xacro).group(1)))
