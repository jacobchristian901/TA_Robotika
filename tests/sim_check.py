#!/usr/bin/env python3
"""Uji OFFLINE (tanpa ROS/Gazebo): robot unicycle digerakkan di atas texture map memakai kode yang SAMA
dengan node (line_sensing.image_to_bit + pid.LineFollowerPID). Tiap sensor IR dirender sebagai gambar
mini 16x16 px di posisi sensornya (seperti kamera IR di Gazebo), lalu diubah jadi 1 bit.
Pakai: python3 -I tests/sim_check.py [--kp 1.5 --speed 0.3 --time 120 --seq L,S --policy straight --out hasil.png]"""
import argparse, math, os, sys
import numpy as np
from PIL import Image, ImageDraw

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'src/lf_robot'))
from lf_robot.line_sensing import image_to_bit, circle_mask, bits_to_int, weights_from_y     # noqa: E402
from lf_robot.pid import LineFollowerPID                                                     # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('--kp', type=float, default=1.5); ap.add_argument('--ki', type=float, default=0.05)
ap.add_argument('--kd', type=float, default=0.0); ap.add_argument('--speed', type=float, default=0.3)
ap.add_argument('--time', type=float, default=60.0)
ap.add_argument('--x', type=float, default=1.378); ap.add_argument('--y', type=float, default=1.508)
ap.add_argument('--yaw', type=float, default=math.pi)
ap.add_argument('--seq', default=''); ap.add_argument('--policy', default='straight')
ap.add_argument('--out', default='/tmp/sim_check.png')
a = ap.parse_args()

TEX = os.path.join(ROOT, 'maps/models/track/meshes/track.png')
tex = np.array(Image.open(TEX).convert('RGB')); TH, TW = tex.shape[:2]
MW, MH = 3.3, 4.4
# posisi sensor di base_footprint (x depan, y kiri) - SAMA dengan urdf/lf_robot.urdf.xacro
SENSOR_X = [0.105, 0.1199, 0.1347, 0.1473, 0.152, 0.152, 0.152, 0.152, 0.152, 0.152, 0.152, 0.152, 0.1473, 0.1347, 0.1199, 0.105]
SENSOR_Y = [0.052, 0.048, 0.044, 0.036, 0.028, 0.020, 0.012, 0.004, -0.004, -0.012, -0.020, -0.028, -0.036, -0.044, -0.048, -0.052]
IR_R, IR_W = 0.0025, 16
MASK = circle_mask(IR_W, IR_W)
_g = (np.arange(IR_W) - (IR_W - 1) / 2) / (IR_W / 2) * IR_R         # offset piksel gambar IR (m)
GU, GV = np.meshgrid(_g, _g)

def ground(x, y):
    px = np.clip(((x / MW + 0.5) * TW).astype(int), 0, TW - 1)
    py = np.clip(((0.5 - y / MH) * TH).astype(int), 0, TH - 1)
    return tex[py, px]

def ir_image(sx, sy, x, y, th):
    """Gambar 16x16 yang dilihat kamera IR ber-posisi (sx, sy) di robot (x, y, th)."""
    wx = x + sx * math.cos(th) - sy * math.sin(th)
    wy = y + sx * math.sin(th) + sy * math.cos(th)
    return ground(wx + GU * math.cos(th) - GV * math.sin(th), wy + GU * math.sin(th) + GV * math.cos(th))

p = dict(kp=a.kp, ki=a.ki, kd=a.kd, setpoint=0.0, base_speed=a.speed, turn_slowdown=0.05,
         max_angular=2.0, integral_limit=5.0, lost_speed=0.1, lost_angular=2.0, lost_sweep_angle=3.14,
         junction_sequence=a.seq, junction_policy=a.policy)
pid = LineFollowerPID(weights_from_y(SENSOR_Y, 0.008))
x, y, th = a.x, a.y, a.yaw
dt = 1 / 60
path, lost_frames, first_state, mode_trace = [], 0, None, []
for k in range(int(a.time / dt)):
    bits = [image_to_bit(ir_image(sx, sy, x, y, th), 85, 0.45, True, MASK) for sx, sy in zip(SENSOR_X, SENSOR_Y)]
    s = bits_to_int(bits)
    if first_state is None:
        first_state = ''.join(map(str, bits))
    lost_frames += (s == 0)
    v, w = pid.step(s, dt, p)
    while pid.events:
        print(f'  t={k*dt:6.2f}s  ({x:+.2f},{y:+.2f})  {pid.events.popleft()}')
    th += w * dt; x += v * math.cos(th) * dt; y += v * math.sin(th) * dt
    path.append((x, y, pid.mode))
    if abs(x) > MW / 2 or abs(y) > MH / 2:
        print('robot keluar map'); break

print(f'bits awal (kiri->kanan): {first_state}')
print(f'durasi {len(path)*dt:.1f}s, jarak {sum(math.dist(path[i][:2], path[i-1][:2]) for i in range(1, len(path))):.2f} m, '
      f'frame tanpa garis: {lost_frames}/{len(path)} ({100*lost_frames/len(path):.1f}%)')
im = Image.open(TEX).convert('RGB'); d = ImageDraw.Draw(im)
pts = [((px / MW + 0.5) * TW, (0.5 - py / MH) * TH, m) for px, py, m in path]
for i in range(1, len(pts)):
    d.line([pts[i-1][:2], pts[i][:2]], fill=(0, 200, 0) if pts[i][2] == 'black' else (255, 140, 0), width=6)
im.resize((TW // 3, TH // 3)).save(a.out); print('gambar:', a.out, '(hijau = mode hitam, oranye = mode putih)')
