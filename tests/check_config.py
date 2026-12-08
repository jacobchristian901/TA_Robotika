#!/usr/bin/env python3
"""Cek config/line_follower.yaml SEBELUM launch (tanpa ROS): sintaks YAML, tipe tiap parameter terhadap nilai
default yang dideklarasikan node (tipe beda = node mati saat start), dan rentang nilai.
Pakai: python3 tests/check_config.py"""
import os, re, sys, types
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
cfg_path = os.path.join(ROOT, 'config', 'line_follower.yaml')
try:
    cfg = yaml.safe_load(open(cfg_path))
except yaml.YAMLError as e:
    sys.exit(f'GAGAL - YAML tidak valid: {e}\n(biasanya: komentar tanpa spasi sebelum #, atau ": " di dalam teks)')

for m in ['rclpy', 'rclpy.node', 'rclpy.qos', 'sensor_msgs', 'sensor_msgs.msg', 'nav_msgs', 'nav_msgs.msg', 'std_msgs',
          'std_msgs.msg', 'geometry_msgs', 'geometry_msgs.msg', 'rcl_interfaces', 'rcl_interfaces.msg']:
    sys.modules.setdefault(m, types.ModuleType(m))
sys.modules['rclpy.node'].Node = object
sys.modules['rclpy.qos'].qos_profile_sensor_data = None
for n, mod in [('LaserScan', 'sensor_msgs.msg'), ('Odometry', 'nav_msgs.msg'), ('Int32', 'std_msgs.msg'),
               ('Twist', 'geometry_msgs.msg'), ('SetParametersResult', 'rcl_interfaces.msg'),
               ('ParameterDescriptor', 'rcl_interfaces.msg')]:
    setattr(sys.modules[mod], n, object)
sys.path.insert(0, os.path.join(ROOT, 'src', 'lf_robot'))
import lf_robot.line_follower_node as L          # noqa: E402

errors = []
q = cfg['line_follower_node']['ros__parameters']
for k, v in {**L.DEFAULTS, **L.STR_DEFAULTS}.items():
    if k in q and type(q[k]) is not type(v):
        errors.append(f'line_follower_node.{k}: node mengharapkan {type(v).__name__}, yaml {type(q[k]).__name__} ({q[k]!r})')
for k, (lo, hi) in L.RANGES.items():
    if k in q and not (lo <= float(q[k]) <= hi):
        errors.append(f'line_follower_node.{k}={q[k]} di luar rentang {lo}..{hi} (akan diganti default)')
if len(q['sensor_y']) != len(q['front_idx']) and max(q['front_idx']) >= len(q['sensor_y']):
    errors.append('front_idx di luar jumlah sensor')

src = open(os.path.join(ROOT, 'src/lf_robot/lf_robot/ir_sensor_node.py')).read()
decl = {k: eval(v) for k, v in re.findall(r"d\('(\w+)',\s*([^)]+?)\)", src)}
iq = cfg['ir_sensor_node']['ros__parameters']
for k, v in iq.items():
    if k in decl and type(decl[k]) is not type(v):
        errors.append(f'ir_sensor_node.{k}: node mengharapkan {type(decl[k]).__name__}, yaml {type(v).__name__} ({v!r})')
if iq.get('n_sensors') != len(q['sensor_y']):
    errors.append(f"n_sensors ({iq.get('n_sensors')}) != jumlah sensor_y ({len(q['sensor_y'])})")

print('\n'.join('GAGAL - ' + e for e in errors) if errors else 'OK - yaml valid, tipe & rentang parameter cocok')
sys.exit(1 if errors else 0)
