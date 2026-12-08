#!/usr/bin/env python3
"""Uji OFFLINE arah putar saat garis hilang (tanpa ROS/Gazebo). Robot unicycle dijalankan di atas texture map
dengan kode pid yang sama dgn node. Tiap kali garis hilang total, harness mencari 'arah benar' dengan memutar robot di
tempat ke kiri/kanan pada pose itu (arah yang lebih dulu menemukan garis), lalu membandingkannya dgn keputusan pid.
Pakai: python3 -I tests/lost_check.py [--arena arena_test] [--n 14] [--time 60] [--sweep-speed 0.0]
Laporan: jumlah kejadian hilang, % arah tepat, rata-rata waktu & jarak geser sampai garis ketemu lagi."""
import argparse, math, os, sys
import numpy as np
import yaml
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ap = argparse.ArgumentParser()
ap.add_argument('--root', default=ROOT); ap.add_argument('--arena', default=None); ap.add_argument('--n', type=int, default=14)
ap.add_argument('--time', type=float, default=60.0); ap.add_argument('--sweep-speed', type=float, default=None)
ap.add_argument('--speeds', default='0.2,0.3'); ap.add_argument('--kps', default='')
ap.add_argument('--set', nargs='*', default=[], help='timpa parameter, mis. edge_weight=2 trend_weight=1')
a = ap.parse_args()
sys.path.insert(0, os.path.join(a.root, 'src/lf_robot')); sys.path.insert(0, os.path.join(a.root, 'tests'))
import _arena                                                                                    # noqa: E402
from lf_robot.line_sensing import image_to_bit, circle_mask, bits_to_int, weights_from_y, FloorTexture   # noqa: E402
from lf_robot.pid import LineFollowerPID                                                        # noqa: E402

cfg = yaml.safe_load(open(os.path.join(a.root, 'config/line_follower.yaml')))['line_follower_node']['ros__parameters']
AR = _arena.load(a.arena, a.root)
tex = np.array(Image.open(AR['png']).convert('RGB'))
MW, MH, S = AR['width'], AR['height'], 0.8
FLOOR = FloorTexture(tex, MW, MH)
if a.n == 12:
    UX = [0.105, 0.126, 0.1473] + [0.152] * 6 + [0.1473, 0.126, 0.105]
    UY = [0.052, 0.0465, 0.036, 0.0215, 0.0129, 0.0043, -0.0043, -0.0129, -0.0215, -0.036, -0.0465, -0.052]
else:
    UX = [0.105, 0.126, 0.1386, 0.1504, 0.152, 0.152, 0.152, 0.152, 0.152, 0.152, 0.1504, 0.1386, 0.126, 0.105]
    UY = [0.052, 0.0465, 0.0415, 0.034, 0.025, 0.015, 0.005, -0.005, -0.015, -0.025, -0.034, -0.0415, -0.0465, -0.052]
SX = [v * S for v in UX]; SY = [v * S for v in UY]
IR_R, IR_PX = 0.0025 * S, 8
MASK = circle_mask(IR_PX, IR_PX)

def read(x, y, th):
    return [image_to_bit(FLOOR.patch(x + sx * math.cos(th) - sy * math.sin(th),
                                      y + sx * math.sin(th) + sy * math.cos(th), IR_R, IR_PX), 85, 0.45, True, MASK)
            for sx, sy in zip(SX, SY)]

def truth(x, y, th):
    """(sudut putar kanan, sudut putar kiri) sampai ada sensor hitam (rad); 9 = tidak ketemu."""
    out = []
    for sgn in (-1, 1):                              # -1 = kanan (th berkurang)
        hit = 9.0
        for i in range(1, 160):
            if any(read(x, y, th + sgn * i * 0.02)):
                hit = i * 0.02; break
        out.append(hit)
    return out

keys = {k: v for k, v in cfg.items() if not isinstance(v, (list, bool))}
if a.sweep_speed is not None:
    keys['lost_sweep_speed'] = a.sweep_speed
for kv in a.set:
    k_, v_ = kv.split('='); keys[k_] = float(v_)
front = cfg.get('front_idx', [2, 9]) if a.n == 12 else [2, 11]
dt = 1 / 60
def _off(d, dth):                                    # geser sisi kiri robot sejauh d (m) + putar dth (rad) dari pose spawn arena
    return (AR['x'] - d * math.sin(AR['yaw']), AR['y'] + d * math.cos(AR['yaw']), AR['yaw'] + dth)
starts = [_off(0, 0), _off(0.03, 0.15), _off(-0.03, -0.15)]
tot = dict(lostfr=0, frames=0, clear=0, clear_ok=0, ev=0, ok=0, extra=0.0, rec_t=0.0, drift=0.0, nofind=0)
kps = [float(v) for v in a.kps.split(',')] if a.kps else [keys['kp']]
for spd in [float(v) for v in a.speeds.split(',')]:
    for kp in kps:
        for (x0, y0, th0) in starts:
            p = dict(keys); p['base_speed'] = spd; p['kp'] = kp
            pid = LineFollowerPID(weights_from_y(SY, keys['sensor_pitch']), int(cfg.get('history_len', 15)), front=front)
            x, y, th = x0, y0, th0
            ev = None
            for k in range(int(a.time / dt)):
                bits_dbg = read(x, y, th); s = bits_to_int(bits_dbg)
                was = pid.lost
                tot['frames'] += 1; tot['lostfr'] += (s == 0)
                v, w = pid.step(s, dt, p)
                pid.events.clear()
                if pid.lost and not was and pid.mode == 'black':
                    rg, lf = truth(x, y, th)
                    ev = dict(t=0.0, pose=(x, y), d=pid.lost_dir, rg=rg, lf=lf)
                    if os.environ.get('LC_DEBUG'):
                        print(f"d={pid.lost_dir:+.0f} rg={rg:.2f} lf={lf:.2f} hist={[(round(h[0],1), round(h[1],1), h[2]) for h in list(pid.history)[-5:]]}")
                elif was and not pid.lost and ev:
                    tot['rec_t'] += ev['t']; tot['drift'] += math.dist(ev['pose'], (x, y)); ev = None
                if ev:
                    ev['t'] += dt
                    if ev['t'] > 6: ev = None
                th += w * dt; x += v * math.cos(th) * dt; y += v * math.sin(th) * dt
                if ev and ev['t'] == dt:
                    best = 1 if ev['rg'] < ev['lf'] else -1
                    if ev['rg'] == ev['lf']:
                        ev['t'] = 99
                    else:
                        tot['ev'] += 1
                        tot['ok'] += (ev['d'] == best)
                        if abs(ev['rg'] - ev['lf']) >= 0.15:
                            tot['clear'] += 1; tot['clear_ok'] += (ev['d'] == best)
                            if ev['d'] != best and os.environ.get('LC_WRONG'):
                                print(f"SALAH t={k*dt:.2f} d={ev['d']:+.0f} rg={ev['rg']:.2f} lf={ev['lf']:.2f} spd={spd} hist={[(round(h[0],1), round(h[1],1), h[2]) for h in list(pid.history)[-8:]]} bits={bits_dbg}")
                        tot['extra'] += (ev['rg'] if ev['d'] > 0 else ev['lf']) - min(ev['rg'], ev['lf']) if ev['d'] else 0
                        tot['nofind'] += min(ev['rg'], ev['lf']) >= 9
                if abs(x) > MW / 2 or abs(y) > MH / 2:
                    break
n = max(tot['ev'], 1)
print(f"frame tanpa garis={100*tot['lostfr']/max(tot['frames'],1):.1f}%", end='  ')
print(f"sensor={a.n} kejadian hilang={tot['ev']} arah tepat={tot['ok']} ({100*tot['ok']/n:.0f}%) kasus jelas(selisih>=0.15rad)={tot['clear_ok']}/{tot['clear']} ({100*tot['clear_ok']/max(tot['clear'],1):.0f}%) "
      f"ekstra putaran salah arah rata2={tot['extra']/n:.2f} rad  waktu pulih rata2={tot['rec_t']/n:.2f}s  geser rata2={100*tot['drift']/n:.1f} cm")
