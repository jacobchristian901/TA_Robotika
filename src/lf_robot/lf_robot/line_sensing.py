"""Logika murni (tanpa ROS) untuk sensor garis. Dipisah supaya bisa diuji offline (tests/sim_check.py).

Tiap sensor IR menghadap lantai. Satu bacaan -> satu bit:
  reflektif (scan_to_bit): bit = 1 jika rata-rata pantulan (laser_retro) sinar-sinar sensor cukup rendah. (mode ray)
  gambar (image_to_bit)  : bit = 1 jika >= on_ratio piksel (di dalam bintik bulat) tergolong 'hitam'. (mode texture)
Bit ke-i milik sensor ke-i; sensor 0 (LSB) = paling kiri."""
import numpy as np


def circle_mask(h, w):
    """Mask bulat di dalam gambar: meniru bintik IR yang bundar, bukan persegi."""
    yy, xx = np.mgrid[0:h, 0:w]
    cy, cx = (h - 1) / 2.0, (w - 1) / 2.0
    r = min(h, w) / 2.0
    return (yy - cy) ** 2 + (xx - cx) ** 2 <= r * r


def image_to_bit(rgb, black_threshold=85, on_ratio=0.45, line_is_black=True, mask=None):
    """rgb: HxWx3 uint8 patch lantai di bawah SATU sensor IR. Return 1 jika sensor melihat garis, selain itu 0.
    Hitam = max(R,G,B) < black_threshold, jadi merah/biru (titik & garis penanda di map) tidak terbaca."""
    if line_is_black:
        dark = rgb.max(axis=2) < black_threshold
    else:                                                   # garis putih di lantai gelap
        dark = rgb.min(axis=2) > (255 - black_threshold)
    if mask is None or mask.shape != dark.shape:
        mask = np.ones_like(dark, dtype=bool)
    return 1 if dark[mask].mean() >= on_ratio else 0


def scan_to_bit(ranges, intensities, range_min, range_max, white=255.0, black=25.0, on_ratio=0.45, line_is_black=True,
                noise=0.0, rng=None):
    """IR reflektif: satu LaserScan (beberapa sinar menghadap lantai) -> satu bit. Pasangan image_to_bit (gambar) <-> scan_to_bit (sinar).
    Tiap sinar mengembalikan 'laser_retro' permukaan yang ditabrak (lantai putih = white, area hitam = black).
    Gelap-nya sinar k = (white - I_k)/(white - black) dibatasi 0..1. Sensor = 1 jika rata-rata gelap >= on_ratio
    (sama dgn aturan 'on_ratio' pada image_to_bit). Sinar yang tidak kena apa-apa (range inf/di luar batas) diabaikan;
    bila tidak ada satu pun yang kena -> 0. noise = simpangan baku derau pada rata-rata intensitas (0 = tanpa derau)."""
    r = np.asarray(ranges, dtype=float)
    i = np.asarray(intensities, dtype=float)
    n = min(len(r), len(i))
    r, i = r[:n], i[:n]
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    if not ok.any():
        return 0
    mean_i = float(i[ok].mean())
    if noise > 0:
        mean_i += float((rng or np.random).normal(0.0, noise))
    dark = min(max((white - mean_i) / max(white - black, 1e-9), 0.0), 1.0)
    if not line_is_black:
        dark = 1.0 - dark
    return 1 if dark >= on_ratio else 0


def bits_to_int(bits):
    """bit ke-i = sensor ke-i (LSB = paling kiri)."""
    return sum(b << i for i, b in enumerate(bits))


def int_to_bits(value, n):
    return [(value >> i) & 1 for i in range(n)]


def weights_from_y(sensor_y, pitch):
    """Bobot posisi tiap sensor (satuan 'pitch'): kiri negatif, kanan positif."""
    return [-y / pitch for y in sensor_y]


def line_position(bits, weights):
    """Rata-rata bobot sensor aktif; None jika tidak ada yang aktif."""
    act = [w for b, w in zip(bits, weights) if b]
    return sum(act) / len(act) if act else None


def find_clusters(bits, weights):
    """Kelompokkan sensor aktif yang berurutan. Return list dict {pos, wmin, wmax, width, n}
    urut dari kiri ke kanan; i0..i1 = indeks sensor. width = lebar fisik dalam satuan pitch (sensor tepi sudah dihitung +1)."""
    out, i, n = [], 0, len(bits)
    while i < n:
        if bits[i]:
            j = i
            while j + 1 < n and bits[j + 1]:
                j += 1
            ws = weights[i:j + 1]
            out.append({'pos': sum(ws) / len(ws), 'wmin': min(ws), 'wmax': max(ws),
                        'width': max(ws) - min(ws) + 1.0, 'n': j - i + 1, 'i0': i, 'i1': j})
            i = j + 1
        else:
            i += 1
    return out


class FloorTexture:
    """Texture lantai (gambar track) yang dibaca langsung, tanpa render Gazebo (mode texture).
    Satu sensor = bintik bulat berjari-jari 'radius' (m) di posisi dunia (x, y); bintik dibagi grid px x px,
    tiap titik diambil dari texture -> patch RGB mini -> image_to_bit.
    Gambar: atas = +Y, kanan = +X, pusat = (cx, cy)."""

    def __init__(self, rgb, width, height, cx=0.0, cy=0.0):
        self.img = rgb
        self.th, self.tw = rgb.shape[:2]
        self.w, self.h, self.cx, self.cy = width, height, cx, cy

    def patch(self, x, y, radius, px=8):
        """Return (px x px x 3 uint8) patch di sekitar (x, y). Di luar texture = putih (lantai kosong)."""
        g = (np.arange(px) - (px - 1) / 2.0) / (px / 2.0) * radius
        gx, gy = np.meshgrid(g, g)
        u = np.floor(((x + gx - self.cx) / self.w + 0.5) * self.tw).astype(int)
        v = np.floor((0.5 - (y + gy - self.cy) / self.h) * self.th).astype(int)
        ok = (u >= 0) & (u < self.tw) & (v >= 0) & (v < self.th)
        out = np.full((px, px, 3), 255, np.uint8)
        out[ok] = self.img[v[ok], u[ok]]
        return out
