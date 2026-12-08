#!/usr/bin/env python3
"""Uji OFFLINE (tanpa ROS/Gazebo): robot unicycle digerakkan di atas texture map memakai kode yang SAMA
dengan node (line_sensing.image_to_bit + pid.LineFollowerPID). Tiap sensor IR dibaca sebagai patch
gambar mini di posisi sensornya (seperti mode texture di node), lalu diubah jadi 1 bit.
Pakai: python3 -I tests/sim_check.py [--arena arena_test --kp 1.5 --speed 0.3 --time 120 --seq L,S --policy straight --out hasil.png]
--arena memilih map + pose awal dari config/arenas.yaml (x, y, yaw, policy bisa ditimpa lewat opsi)."""
import argparse, math, os, sys
import numpy as np
from PIL import Image, ImageDraw

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'src/lf_robot')); sys.path.insert(0, os.path.join(ROOT, 'tests'))
import _arena                                                                                 # noqa: E402
from lf_robot.line_sensing import image_to_bit, circle_mask, bits_to_int, weights_from_y, FloorTexture     # noqa: E402
from lf_robot.pid import LineFollowerPID                                                     # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('--arena', default=None, help='arena_inspire | arena_test (bawaan: default_arena di config/arenas.yaml)')
ap.add_argument('--kp', type=float, default=0.36); ap.add_argument('--ki', type=float, default=0.047)
ap.add_argument('--kd', type=float, default=0.015); ap.add_argument('--speed', type=float, default=0.3)
ap.add_argument('--time', type=float, default=60.0)
ap.add_argument('--x', type=float, default=None); ap.add_argument('--y', type=float, default=None)
ap.add_argument('--yaw', type=float, default=None)
ap.add_argument('--seq', default=None); ap.add_argument('--policy', default=None)
ap.add_argument('--out', default='/tmp/sim_check.png')
a = ap.parse_args()
AR = _arena.load(a.arena)
a.x = AR['x'] if a.x is None else a.x; a.y = AR['y'] if a.y is None else a.y; a.yaw = AR['yaw'] if a.yaw is None else a.yaw
a.seq = (AR['junction_sequence'] or '') if a.seq is None else a.seq
a.policy = (AR['junction_policy'] or 'straight') if a.policy is None else a.policy
print(f"arena {AR['name']}: map {AR['width']}x{AR['height']} m, start ({a.x:.3f}, {a.y:.3f}, yaw {a.yaw:.3f}), policy={a.policy}")

TEX = AR['png']
tex = np.array(Image.open(TEX).convert('RGB')); TH, TW = tex.shape[:2]
MW, MH = AR['width'], AR['height']
# posisi sensor di base_footprint (x depan, y kiri) - SAMA dengan urdf/lf_robot.urdf.xacro (skala S) dan
# memakai kode patch yang sama dgn ir_sensor_node mode texture (FloorTexture.patch + image_to_bit)
S = 0.8
# huruf U: 8 sensor rapat di tengah papan depan + 3 menyebar tiap sisi (sudut & lengan)
SENSOR_X = [v * S for v in [0.105, 0.126, 0.1386, 0.1504, 0.152, 0.152, 0.152, 0.152, 0.152, 0.152, 0.1504, 0.1386, 0.126, 0.105]]
SENSOR_Y = [v * S for v in [0.052, 0.0465, 0.0415, 0.034, 0.025, 0.015, 0.005, -0.005, -0.015, -0.025, -0.034, -0.0415, -0.0465, -0.052]]
PITCH = 0.007
IR_R, IR_PX = 0.0025 * S, 8
MASK = circle_mask(IR_PX, IR_PX)
FLOOR = FloorTexture(tex, MW, MH)

def ir_image(sx, sy, x, y, th):
    """Patch mini yang dilihat sensor ber-posisi (sx, sy) di robot (x, y, th)."""
    return FLOOR.patch(x + sx * math.cos(th) - sy * math.sin(th), y + sx * math.sin(th) + sy * math.cos(th), IR_R, IR_PX)

p = dict(kp=a.kp, ki=a.ki, kd=a.kd, setpoint=0.0, base_speed=a.speed, turn_slowdown=0.1,
         max_angular=2.0, integral_limit=40.0, lost_speed=0.1, lost_angular=2.0, lost_sweep_angle=3.14,
         junction_sequence=a.seq, junction_policy=a.policy, block_rear_min=2, mode_switch_time=0.12)
pid = LineFollowerPID(weights_from_y(SENSOR_Y, PITCH), front=(2, 11))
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
