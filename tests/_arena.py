"""Helper tes offline: baca config/arenas.yaml -> ukuran map, path gambar/mesh, pose spawn, kebijakan percabangan."""
import os
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def arena_names():
    d = yaml.safe_load(open(os.path.join(ROOT, 'config', 'arenas.yaml')))
    return [k for k, v in d.items() if isinstance(v, dict)], d['default_arena']


def load(name=None, root=ROOT):
    d = yaml.safe_load(open(os.path.join(root, 'config', 'arenas.yaml')))
    name = name or d['default_arena']
    if name not in d or not isinstance(d[name], dict):
        raise SystemExit(f"arena '{name}' tidak ada; pilihan: {', '.join(k for k, v in d.items() if isinstance(v, dict))}")
    a = d[name]
    mdir = os.path.join(root, 'maps', 'models', name, 'meshes')
    sp = a.get('spawn', {})
    return dict(name=name, width=float(a['width']), height=float(a['height']),
                png=os.path.join(mdir, 'track.png'), stl=os.path.join(mdir, 'track_black.stl'),
                x=float(sp.get('x', 0.0)), y=float(sp.get('y', 0.0)), yaw=float(sp.get('yaw', 0.0)),
                junction_policy=a.get('junction_policy'), junction_sequence=a.get('junction_sequence'))
