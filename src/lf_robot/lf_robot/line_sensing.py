"""Logika murni (tanpa ROS) untuk sensor garis. Dipisah supaya bisa diuji offline (tests/sim_check.py).

Tiap sensor IR = satu kamera mini yang menghadap lantai. Satu gambar -> satu bit:
  bit = 1 jika >= on_ratio piksel (di dalam bintik bulat) tergolong 'hitam'.
Bit ke-i milik sensor ke-i; sensor 0 (LSB) = paling kiri."""
import numpy as np


def circle_mask(h, w):
    """Mask bulat di dalam gambar: meniru bintik IR yang bundar, bukan persegi."""
    yy, xx = np.mgrid[0:h, 0:w]
    cy, cx = (h - 1) / 2.0, (w - 1) / 2.0
    r = min(h, w) / 2.0
    return (yy - cy) ** 2 + (xx - cx) ** 2 <= r * r


def image_to_bit(rgb, black_threshold=85, on_ratio=0.45, line_is_black=True, mask=None):
    """rgb: HxWx3 uint8 dari SATU kamera IR. Return 1 jika sensor melihat garis, selain itu 0.
    Hitam = max(R,G,B) < black_threshold, jadi merah/biru (titik & garis penanda di map) tidak terbaca."""
    if line_is_black:
        dark = rgb.max(axis=2) < black_threshold
    else:                                                   # garis putih di lantai gelap
        dark = rgb.min(axis=2) > (255 - black_threshold)
    if mask is None or mask.shape != dark.shape:
        mask = np.ones_like(dark, dtype=bool)
    return 1 if dark[mask].mean() >= on_ratio else 0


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
