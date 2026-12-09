#!/usr/bin/env python3
"""Cek konfigurasi SEBELUM launch (tanpa ROS): config/line_follower.yaml dan semua config/pid/<arena>.yaml.
Yang dicek: sintaks YAML, tipe tiap parameter terhadap nilai default yang dideklarasikan node (tipe beda = node mati
saat start), rentang nilai (di luar rentang = diganti default oleh node), nama parameter yang salah ketik, dan
setiap arena di config/arenas.yaml punya file PID.
Pakai: python3 tests/check_config.py"""
import os, re, sys, types
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def load_yaml(path):
    try:
        with open(path) as f:
            return yaml.safe_load(f)
    except (yaml.YAMLError, OSError) as e:
        sys.exit(f'GAGAL - {os.path.relpath(path, ROOT)} tidak bisa dibaca: {e}\n'
                 '(biasanya: komentar tanpa spasi sebelum #, atau ": " di dalam teks)')


cfg = load_yaml(os.path.join(ROOT, 'config', 'line_follower.yaml'))

for m in ['rclpy', 'rclpy.node', 'rclpy.qos', 'sensor_msgs', 'sensor_msgs.msg', 'std_msgs',
          'std_msgs.msg', 'geometry_msgs', 'geometry_msgs.msg', 'rcl_interfaces', 'rcl_interfaces.msg']:
    sys.modules.setdefault(m, types.ModuleType(m))
sys.modules['rclpy.node'].Node = object
sys.modules['rclpy.qos'].qos_profile_sensor_data = None
for n, mod in [('LaserScan', 'sensor_msgs.msg'), ('Int32', 'std_msgs.msg'),
               ('Twist', 'geometry_msgs.msg'), ('SetParametersResult', 'rcl_interfaces.msg'),
               ('ParameterDescriptor', 'rcl_interfaces.msg')]:
    setattr(sys.modules[mod], n, object)
sys.path.insert(0, os.path.join(ROOT, 'src', 'lf_robot'))
import lf_robot.line_follower_node as L          # noqa: E402

errors = []
q = cfg['line_follower_node']['ros__parameters']
KNOWN = set(L.DEFAULTS) | set(L.STR_DEFAULTS) | set(L.STARTUP_ONLY) | {'enabled', 'state_topic', 'cmd_topic', 'use_sim_time'}


def check_params(label, params):
    """Tipe, rentang, dan nama parameter line_follower_node dalam satu berkas."""
    for k, v in params.items():
        if k not in KNOWN:
            errors.append(f'{label}: parameter {k!r} tidak dikenal node (salah ketik? akan diabaikan)')
    for k, v in {**L.DEFAULTS, **L.STR_DEFAULTS}.items():
        if k in params and type(params[k]) is not type(v):
            errors.append(f'{label}: {k}: node mengharapkan {type(v).__name__}, yaml {type(params[k]).__name__} ({params[k]!r})')
    for k, (lo, hi) in L.RANGES.items():
        if k in params and isinstance(params[k], (int, float)) and not (lo <= float(params[k]) <= hi):
            errors.append(f'{label}: {k}={params[k]} di luar rentang {lo}..{hi} (node akan memakai default {L.DEFAULTS[k]})')
    for k, ch in L.STR_CHOICES.items():
        if k in params and str(params[k]).strip().lower() not in ch:
            errors.append(f'{label}: {k}={params[k]!r} harus salah satu {ch}')


check_params('line_follower.yaml', q)
if len(q['sensor_y']) != len(q['front_idx']) and max(q['front_idx']) >= len(q['sensor_y']):
    errors.append('line_follower.yaml: front_idx di luar jumlah sensor')

arenas = [k for k, v in load_yaml(os.path.join(ROOT, 'config', 'arenas.yaml')).items() if isinstance(v, dict)]
for name in arenas:                                    # tiap arena wajib punya config/pid/<arena>.yaml
    rel = os.path.join('config', 'pid', f'{name}.yaml')
    path = os.path.join(ROOT, rel)
    if not os.path.exists(path):
        errors.append(f'arena {name}: {rel} tidak ada (launch akan berhenti dengan error)')
        continue
    check_params(rel, load_yaml(path).get('line_follower_node', {}).get('ros__parameters', {}))
pid_dir = os.path.join(ROOT, 'config', 'pid')
for fn in sorted(os.listdir(pid_dir)) if os.path.isdir(pid_dir) else []:
    if fn.endswith('.yaml') and fn[:-5] not in arenas:
        errors.append(f'config/pid/{fn}: bukan arena di arenas.yaml (hanya bisa dipakai lewat pid_file:=)')

src = open(os.path.join(ROOT, 'src/lf_robot/lf_robot/ir_sensor_node.py')).read()
decl = {k: eval(v) for k, v in re.findall(r"d\('(\w+)',\s*([^)]+?)\)", src)}
iq = cfg['ir_sensor_node']['ros__parameters']
for k, v in iq.items():
    if k in decl and type(decl[k]) is not type(v):
        errors.append(f'ir_sensor_node.{k}: node mengharapkan {type(decl[k]).__name__}, yaml {type(v).__name__} ({v!r})')
if iq.get('n_sensors') != len(q['sensor_y']):
    errors.append(f"n_sensors ({iq.get('n_sensors')}) != jumlah sensor_y ({len(q['sensor_y'])})")

print('\n'.join('GAGAL - ' + e for e in errors) if errors else f'OK - {1 + len(arenas)} berkas yaml valid (line_follower.yaml + PID {", ".join(arenas)}), tipe & rentang cocok')
sys.exit(1 if errors else 0)
