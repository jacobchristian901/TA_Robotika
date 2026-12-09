"""Pembaca gambar track.png untuk tes OFFLINE (bukan bagian node/runtime): bintik sensor -> patch RGB -> 1 bit.
Dipakai tests/ray_check.py (membandingkan bit sinar vs bit gambar) dan tests/lost_check.py."""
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


class FloorTexture:
    """Texture lantai (gambar track) yang dibaca langsung.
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
