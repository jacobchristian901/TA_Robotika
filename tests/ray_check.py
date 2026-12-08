#!/usr/bin/env python3
"""Uji OFFLINE sensor IR reflektif (tanpa Gazebo): meniru ray sensor di URDF terhadap mesh map yang SAMA dengan yang
dimuat Gazebo (maps/models/<arena>/meshes/track_black.stl) lalu membandingkan bit hasilnya dgn bit dari gambar track.png.
Memeriksa: (1) mesh sejajar dengan gambar (tidak terbalik/bergeser), (2) geometri sinar & ambang scan_to_bit benar,
(3) opsional --loop: robot unicycle + PID dijalankan memakai bit dari sinar.

Pakai:  pip install trimesh rtree   (sekali)   lalu   python3 -I tests/ray_check.py [--arena arena_test] [--poses 600] [--loop]
Posisi sensor & parameter sinar dibaca dari URDF (satu-satunya sumber), ambang dari config/line_follower.yaml."""
import argparse
import math
import os
import re
import sys

import numpy as np
import trimesh
import yaml
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ap = argparse.ArgumentParser()
ap.add_argument('--arena', default=None, help='arena_inspire | arena_test (bawaan: default_arena di config/arenas.yaml)')
ap.add_argument('--poses', type=int, default=600)
ap.add_argument('--loop', action='store_true', help='jalankan robot + PID dgn bit dari sinar (lambat)')
ap.add_argument('--image-loop', action='store_true', help='pembanding: loop yang sama tetapi bit dari gambar (sensor texture)')
ap.add_argument('--time', type=float, default=30.0)
ap.add_argument('--out', default='', help='simpan gambar lintasan loop (png), mis. /tmp/loop.png')
ap.add_argument('--x', type=float, default=None); ap.add_argument('--y', type=float, default=None)
ap.add_argument('--yaw', type=float, default=None)
a = ap.parse_args()
sys.path.insert(0, os.path.join(ROOT, 'src/lf_robot')); sys.path.insert(0, os.path.join(ROOT, 'tests'))
import _arena                                                                                 # noqa: E402
AR = _arena.load(a.arena)
a.x = AR['x'] if a.x is None else a.x; a.y = AR['y'] if a.y is None else a.y; a.yaw = AR['yaw'] if a.yaw is None else a.yaw
from lf_robot.line_sensing import (FloorTexture, bits_to_int, circle_mask, image_to_bit, scan_to_bit,   # noqa: E402
                                   weights_from_y)

xacro = open(os.path.join(ROOT, 'src/lf_robot/urdf/lf_robot.urdf.xacro')).read()
S = float(re.search(r'name="s"\s+value="([0-9.]+)"', xacro).group(1))
POS = [(float(x), float(y)) for x, y in re.findall(r'<xacro:ir_sensor idx="\d+" x="([-0-9.]+)" y="([-0-9.]+)"', xacro)]
N = len(POS)
IR_Z = 0.004 * S
PATCH_R = 0.0025 * S
RAYS = int(re.search(r'name="ir_ray_n"\s+value="(\d+)"', xacro).group(1))
HALF = math.atan2(PATCH_R, IR_Z)
ANG = np.linspace(-HALF, HALF, RAYS)
cfg = yaml.safe_load(open(os.path.join(ROOT, 'config/line_follower.yaml')))
ir = cfg['ir_sensor_node']['ros__parameters']
fl = cfg['line_follower_node']['ros__parameters']
WHITE, BLACK, ON, THR = ir['ir_white'], ir['ir_black'], ir['on_ratio'], ir['black_threshold']
MW, MH = AR['width'], AR['height']

mesh = trimesh.load(AR['stl'])
tex = np.array(Image.open(AR['png']).convert('RGB'))
floor = FloorTexture(tex, MW, MH)
mask = circle_mask(8, 8)
SX = np.array([p[0] * S for p in POS])
SY = np.array([p[1] * S for p in POS])


def ray_bits(x, y, th):
    """Bit tiap sensor dari sinar (meniru ray sensor Gazebo + gazebo_ros_ray_sensor LaserScan)."""
    c, s = math.cos(th), math.sin(th)
    ox = x + SX * c - SY * s
    oy = y + SX * s + SY * c
    o = np.stack([np.repeat(ox, RAYS), np.repeat(oy, RAYS), np.full(N * RAYS, IR_Z)], axis=1)
    # arah di frame robot (0, sin t, -cos t) -> dunia
    ly = np.tile(np.sin(ANG), N)
    lz = -np.tile(np.cos(ANG), N)
    d = np.stack([-ly * s, ly * c, lz], axis=1)
    hit = mesh.ray.intersects_any(o, d).reshape(N, RAYS)
    out = []
    for k in range(N):
        inten = np.where(hit[k], BLACK, WHITE)
        rng_ = np.where(hit[k], 0.0015, IR_Z / np.cos(ANG))          # jarak ke permukaan (selalu < range_max)
        out.append(scan_to_bit(rng_, inten, 0.0003, 0.02, WHITE, BLACK, ON, True))
    return out


def img_bits(x, y, th):
    c, s = math.cos(th), math.sin(th)
    return [image_to_bit(floor.patch(x + sx * c - sy * s, y + sx * s + sy * c, PATCH_R, 8), THR, ON, True, mask)
            for sx, sy in zip(SX, SY)]


rng = np.random.default_rng(3)
dark = tex.max(axis=2) < THR
vs, us = np.nonzero(dark)
H, W = dark.shape
diff = tot = 0
nonzero_img = nonzero_ray = 0
for _ in range(a.poses):
    k = rng.integers(len(vs))
    x = ((us[k] + rng.uniform(-8, 8)) / W - 0.5) * MW                # dekat garis supaya banyak bit menyala
    y = (0.5 - (vs[k] + rng.uniform(-8, 8)) / H) * MH
    th = rng.uniform(-math.pi, math.pi)
    br, bi = ray_bits(x, y, th), img_bits(x, y, th)
    diff += sum(p != q for p, q in zip(br, bi))
    tot += N
    nonzero_img += sum(bi)
    nonzero_ray += sum(br)
print(f"arena {AR['name']}: map {MW}x{MH} m")
print(f'{N} sensor, {RAYS} sinar/sensor, setengah sudut {math.degrees(HALF):.1f} deg, tinggi {IR_Z * 1000:.1f} mm')
print(f'{a.poses} pose acak dekat garis: bit sinar vs bit gambar berbeda {diff}/{tot} ({100 * diff / tot:.2f}%); '
      f'bit menyala gambar={nonzero_img} sinar={nonzero_ray}')

if a.loop:
    from lf_robot.pid import LineFollowerPID
    p = {k: v for k, v in fl.items() if not isinstance(v, (list, bool))}
    for k in ('junction_policy', 'junction_sequence'):                 # kebijakan percabangan khusus arena (arenas.yaml)
        if AR[k] is not None:
            p[k] = AR[k]
    pid = LineFollowerPID(weights_from_y([y * S for _, y in POS], fl['sensor_pitch']), int(fl.get('history_len', 15)),
                          front=fl.get('front_idx', [2, 11]))
    x, y, th = a.x, a.y, a.yaw
    x0, y0 = x, y
    dt, lost, dist = 1 / 60, 0, 0.0
    trail = [(x, y)]
    for _ in range(int(a.time / dt)):
        b = img_bits(x, y, th) if a.image_loop else ray_bits(x, y, th)
        lost += (sum(b) == 0)
        v, w = pid.step(bits_to_int(b), dt, p)
        pid.events.clear()
        th += w * dt
        nx, ny = x + v * math.cos(th) * dt, y + v * math.sin(th) * dt
        dist += math.hypot(nx - x, ny - y)
        x, y = nx, ny
        trail.append((x, y))
    print(f'loop ({"gambar" if a.image_loop else "sinar"}, mulai {x0:.2f},{y0:.2f}) {a.time:.0f}s: jarak {dist:.2f} m, frame tanpa garis {100 * lost / int(a.time / dt):.1f}%')
    if a.out:
        from PIL import ImageDraw
        im = Image.fromarray(tex).convert('RGB'); dr = ImageDraw.Draw(im); th_, tw_ = tex.shape[:2]
        pts = [((px / MW + 0.5) * tw_, (0.5 - py / MH) * th_) for px, py in trail]
        dr.line(pts, fill=(0, 170, 0), width=max(3, tw_ // 600))
        dr.ellipse([pts[0][0] - 12, pts[0][1] - 12, pts[0][0] + 12, pts[0][1] + 12], fill=(255, 0, 0))
        im.thumbnail((1400, 1400)); im.save(a.out); print('gambar lintasan:', a.out, '(titik merah = start)')
