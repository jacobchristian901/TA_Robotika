#!/usr/bin/env python3
"""track.png -> meshes/track_black.stl : bidang HITAM map sebagai mesh collision (untuk sensor IR reflektif).

Sensor IR di Gazebo = ray sensor. Nilai yang dibaca = 'laser_retro' permukaan yang kena sinar, jadi map harus punya
geometri collision, bukan cuma gambar. Lantai putih = collision bidang (retro tinggi, di world), area hitam = mesh
ini (retro rendah, di model track). Area putih di dalam area hitam (garis putih di lantai hitam) menjadi LUBANG
pada mesh, jadi di situ sinar jatuh ke lantai putih -> terbaca putih.

Piksel 'hitam' = max(R,G,B) < --threshold (sama dgn image_to_bit di node), jadi garis merah/biru tidak ikut.
Pemetaan koordinat sama dgn FloorTexture / track.dae: atas gambar = +Y, kanan = +X, pusat map = (0,0).

Butuh: numpy, pillow, opencv-python(-headless), mapbox-earcut     (pip install opencv-python-headless mapbox-earcut)
Pakai: python3 maps/make_line_mesh.py --arena arena_test      (ukuran & path dari config/arenas.yaml)
       python3 maps/make_line_mesh.py                         (opsi manual: --image --out --width --height --thickness --threshold)
Lebih lengkap (png + dae + stl sekaligus): python3 maps/build_arena.py <arena>"""
import argparse
import os
import struct

import cv2
import mapbox_earcut as earcut
import numpy as np
import yaml
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))


def build(image, width, height, thickness, threshold, up=2, eps=1.5, min_area=2.0):
    rgb = np.array(Image.open(image).convert('RGB'))
    H, W = rgb.shape[:2]
    dark = (rgb.max(axis=2) < threshold).astype(np.uint8)
    dark = cv2.resize(dark, (W * up, H * up), interpolation=cv2.INTER_NEAREST)   # kurangi bias setengah piksel
    cs, hier = cv2.findContours(dark, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    hier = hier[0]

    def to_xy(c):          # piksel (kolom, baris) -> meter. Pusat piksel + 0.5 = batas piksel sebenarnya.
        p = c.reshape(-1, 2).astype(np.float64) + 0.5
        return np.stack([(p[:, 0] / (W * up) - 0.5) * width, (0.5 - p[:, 1] / (H * up)) * height], axis=1)

    verts, tris = [], []

    def add(ring_list, top_only=False):
        pts = np.concatenate(ring_list)
        ends = np.cumsum([len(r) for r in ring_list]).astype(np.uint32)
        idx = earcut.triangulate_float64(pts, ends).reshape(-1, 3)
        base = sum(len(v) for v in verts)
        n = len(pts)
        z1 = np.full((n, 1), thickness)
        z0 = np.zeros((n, 1))
        verts.append(np.hstack([pts, z1]))                 # sisi atas
        verts.append(np.hstack([pts, z0]))                 # sisi bawah
        for t in idx:
            tris.append(base + t)                           # atas (normal +Z)
            tris.append(base + n + t[::-1])                 # bawah (normal -Z)
        start = 0
        for r in ring_list:                                 # dinding samping tiap cincin
            m = len(r)
            for k in range(m):
                a, b = start + k, start + (k + 1) % m
                tris.append(np.array([base + a, base + b, base + n + b]))
                tris.append(np.array([base + a, base + n + b, base + n + a]))
            start += m

    nouter = 0
    for i, c in enumerate(cs):
        if hier[i][3] != -1:                                # lubang diproses lewat induknya
            continue
        if cv2.contourArea(c) < min_area:
            continue
        rings = [c]
        j = hier[i][2]
        while j != -1:                                      # semua lubang milik kontur luar ini
            if cv2.contourArea(cs[j]) >= min_area:
                rings.append(cs[j])
            j = hier[j][0]
        rings = [cv2.approxPolyDP(r, eps, True) for r in rings]
        rings = [r for r in rings if len(r) >= 3]
        if not rings:
            continue
        outer = to_xy(rings[0])
        holes = [to_xy(r) for r in rings[1:]]
        # earcut: cincin luar CCW? earcut menerima orientasi apa pun; dinding samping dibuat konsisten tak peduli arah.
        add([outer] + holes)
        nouter += 1
    V = np.concatenate(verts)
    T = np.array(tris, dtype=np.int64)
    a = V[T]
    area = np.linalg.norm(np.cross(a[:, 1] - a[:, 0], a[:, 2] - a[:, 0]), axis=1) / 2
    T = T[area > 1e-10]                                     # buang segitiga degenerate (luas ~0)
    return V, T, nouter, (W, H)


def write_stl(path, V, T):
    tri = V[T]                                              # (m,3,3)
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n = np.divide(n, ln, out=np.zeros_like(n), where=ln > 0)
    with open(path, 'wb') as f:
        f.write(b'track black areas (laser_retro surface)'.ljust(80, b' '))
        f.write(struct.pack('<I', len(T)))
        rec = np.zeros(len(T), dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
        rec['n'], rec['v'] = n, tri
        f.write(rec.tobytes())


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--arena', default=None, help='nama arena di config/arenas.yaml (mengisi ukuran & path)')
    pre, _ = ap.parse_known_args()
    cfg = yaml.safe_load(open(os.path.join(HERE, '..', 'config', 'arenas.yaml')))
    arena = pre.arena or cfg['default_arena']
    d = os.path.join(HERE, 'models', arena, 'meshes')
    ap.add_argument('--image', default=os.path.join(d, 'track.png'))
    ap.add_argument('--out', default=os.path.join(d, 'track_black.stl'))
    ap.add_argument('--width', type=float, default=float(cfg[arena]['width']))
    ap.add_argument('--height', type=float, default=float(cfg[arena]['height']))
    ap.add_argument('--thickness', type=float, default=0.001, help='tebal mesh hitam (m); puncak = tinggi texture track.dae')
    ap.add_argument('--threshold', type=int, default=85)
    a = ap.parse_args()
    V, T, n, (W, H) = build(a.image, a.width, a.height, a.thickness, a.threshold)
    write_stl(a.out, V, T)
    print(f'{a.out}: {n} area hitam, {len(T)} segitiga, {os.path.getsize(a.out) / 1e6:.2f} MB (gambar {W}x{H})')
