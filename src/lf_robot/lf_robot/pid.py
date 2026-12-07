"""Controller PID + penanganan situasi khusus lintasan (tanpa ROS, bisa diuji offline).

Situasi yang ditangani (semua dari bit sensor, tanpa info lain):
  1. Garis biasa        : satu kelompok sensor aktif, lebar <= line_width_max -> PID pada posisi rata-ratanya.
  2. Percabangan        : >= 2 kelompok terpisah (Y/T) atau satu kelompok yang melebar ke KEDUA sisi posisi
                          garis terakhir (persilangan/garis melintang). Kandidat jalur dikumpulkan, lalu
                          dipilih sesuai junction_sequence (urutan keputusan per percabangan, mis. "L,S,R")
                          atau junction_policy (straight|left|right) bila urutan habis. Pilihan DIKUNCI
                          selama percabangan berlangsung supaya tidak berpindah-pindah cabang.
  3. Garis putus-putus  : garis hilang sebentar (<= gap_grace_time) -> lurus terus (bukan langsung berputar).
  4. Area hitam         : banyak sensor hitam, dan bertahan >= mode_switch_time (agar garis melintang yg hanya lewat sekejap tak dihitung) -> mode 'white':
                          bit dibalik, yang dilacak adalah GARIS PUTIH di dalam area hitam.
                          Keluar area (hampir semua sensor putih) -> kembali ke mode 'black'.
  5. Garis hilang total : sapuan (ingatan arah + sapuan makin lebar) seperti sebelumnya.
Semua ambang adalah parameter (p) dan punya nilai awal bila tidak diberikan."""
from collections import deque
from lf_robot.line_sensing import int_to_bits, find_clusters

DIR_WORDS = {'l': 'left', 'left': 'left', 'kiri': 'left', 's': 'straight', 'straight': 'straight',
             'lurus': 'straight', 'r': 'right', 'right': 'right', 'kanan': 'right'}


class LineFollowerPID:
    def __init__(self, weights, history_len=15, front=None):
        self.weights = list(weights)
        self.n = len(self.weights)
        self.half = max(abs(w) for w in self.weights)
        # Baris sensor lurus & rata -> semua sensor ikut menentukan jalur. Isi front=(lo, hi) hanya bila ada sensor
        # yang posisinya lebih ke belakang (mis. ujung lengan U): kelompok yang tidak menyentuh baris depan diabaikan.
        self.front = tuple(front) if front else (0, self.n - 1)
        self.history = deque(maxlen=int(history_len))   # (posisi garis, perintah angular) terbaru di kanan
        self.events = deque(maxlen=100)                 # pesan kejadian (ganti mode, percabangan) untuk di-log node
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0
        self.last_error = 0.0
        self.last_sign = 1.0        # sisi terakhir garis terlihat (+ = kanan)
        self.last_pos = 0.0
        self.line_pos = 0.0         # posisi terakhir saat garis tunggal & bersih (jangkar untuk 'lurus')
        self.last_ang = 0.0
        self.prev_kind = 'line'
        self.history.clear()
        self.lost = False
        self.lost_t = 0.0
        self.lost_dir = 1.0
        self.mode = 'black'         # 'black' = garis hitam di lantai putih; 'white' = garis putih di area hitam
        self.armed = False          # area hitam baru dikenali setelah garis biasa pernah terlihat (bukan di blok START)
        self.t_switch = 0.0
        self.in_junction = False
        self.j_choice = 'straight'
        self.j_clear_t = 0.0
        self.j_seen_t = 0.0
        self.j_age = 99.0           # umur percabangan terakhir (s)
        self.j_count = 0

    def _log(self, msg):
        self.events.append(msg)

    # ------------------------------------------------------------------ percabangan
    def _next_choice(self, p):
        """Keputusan untuk percabangan ke-j: dari junction_sequence, bila habis pakai junction_policy."""
        seq = [DIR_WORDS.get(t.strip().lower()) for t in str(p.get('junction_sequence', '')).replace(';', ',').split(',')
               if t.strip()]
        seq = [s for s in seq if s]
        k = self.j_count
        self.j_count += 1
        if k < len(seq):
            return seq[k]
        return DIR_WORDS.get(str(p.get('junction_policy', 'straight')).strip().lower(), 'straight')

    def _choose(self, cand, choice, p):
        """Pilih satu posisi dari kandidat jalur. left = paling kiri (nilai terkecil), right = paling kanan."""
        if choice == 'left':
            return min(cand)
        if choice == 'right':
            return max(cand)
        sp = self.line_pos                               # lurus = paling dekat ke posisi garis SEBELUM percabangan
        c = sorted(cand, key=lambda x: abs(x - sp))
        if len(c) >= 2 and abs(abs(c[0] - sp) - abs(c[1] - sp)) < 0.25:    # seri -> sisi preferensi
            pref = str(p.get('fork_prefer', 'left')).strip().lower()
            return min(c[0], c[1]) if pref in ('left', 'l', 'kiri') else max(c[0], c[1])
        return c[0]

    # ------------------------------------------------------------------ analisis bit
    def _merge(self, cl, gap):
        """Gabungkan kelompok yang hanya terpisah satu sensor mati (noise), bukan cabang sungguhan."""
        out = []
        for c in cl:
            if out and c['wmin'] - out[-1]['wmax'] <= gap:
                a = out[-1]
                tot = a['n'] + c['n']
                a.update(pos=(a['pos'] * a['n'] + c['pos'] * c['n']) / tot, wmax=c['wmax'], n=tot,
                         width=c['wmax'] - a['wmin'] + 1.0, i1=c['i1'])
            else:
                out.append(dict(c))
        return out

    def _analyze(self, bits, p):
        """Return (kind, nilai): None bila tidak ada garis; ('line'|'wide'|'island', posisi);
        atau ('junction', [kandidat posisi])."""
        cl = self._merge(find_clusters(bits, self.weights), p.get('merge_gap', 2.0))
        if not cl:
            return None, None
        # Hidung berbentuk U: sensor belakang-luar (idx 0 dan n-1) melihat garis miring sebagai 'gema' terpisah.
        # Jalur sungguhan = kelompok yang menyentuh baris sensor depan (idx 1..n-2, hampir sejajar melintang).
        lo, hi = self.front
        front = [c for c in cl if any(lo <= i <= hi for i in range(c['i0'], c['i1'] + 1))]
        if front:
            cl = front
        hw = p.get('line_width_max', 4.5)
        if len(cl) == 1:
            c = cl[0]
            if c['width'] <= hw:
                return 'line', c['pos']
            m = p.get('cross_margin', 3.0)
            lp = self.line_pos
            l_ext, r_ext = lp - c['wmin'], c['wmax'] - lp
            if l_ext >= m and r_ext >= m:
                # melebar ke dua sisi: persilangan / garis melintang -> tiga jalur (ujung kiri, lurus, ujung kanan)
                return 'junction', [c['wmin'] + hw / 2, lp, c['wmax'] - hw / 2]
            if max(l_ext, r_ext) >= p.get('corner_margin', 2.5):
                return 'wide', c['pos']                  # tikungan tajam: melebar jauh ke satu sisi -> ikuti titik tengahnya
            return 'wide', p.get('setpoint', 0.0)        # melebar sedikit (cabang menyatu): BEKUKAN setir (lurus), jangan tertarik cabang
        if (self.mode == 'black' and len(cl) == 2 and sum(bits) >= p.get('island_black_min', 6)
                and cl[1]['wmin'] - cl[0]['wmax'] - 1.0 <= p.get('island_gap_max', 4.0)):
            # hitam di kiri DAN kanan celah sempit = tepi area hitam dengan garis putih di tengahnya
            return 'island', (cl[0]['wmax'] + cl[1]['wmin']) / 2
        return 'junction', [c['pos'] for c in cl]

    def _update_mode(self, raw, dt, p):
        n_on = sum(raw)
        rear = raw[0] + raw[-1]          # hanya dipakai bila block_rear_min > 0 (array berbentuk U)
        if self.mode == 'black':
            cond = self.armed and n_on >= p.get('block_enter_count', 7) and rear >= p.get('block_rear_min', 0)
        else:
            cond = n_on <= p.get('block_exit_count', 4)
        self.t_switch = self.t_switch + dt if cond else 0.0
        if self.t_switch >= p.get('mode_switch_time', 0.20):
            self.mode = 'white' if self.mode == 'black' else 'black'
            self.t_switch = 0.0
            self.history.clear()
            self.integral = 0.0
            self.lost = False
            if self.mode == 'white' and self.in_junction and self.j_age < p.get('block_refund_time', 0.8) and self.j_count > 0:
                self.j_count -= 1                        # 'percabangan' tadi ternyata tepi area hitam -> kembalikan jatahnya
                self._log('percabangan sebelumnya = tepi area hitam, jatah urutan dikembalikan')
            self.in_junction = False
            self._log('masuk area hitam -> ikuti GARIS PUTIH' if self.mode == 'white'
                      else 'keluar area hitam -> ikuti garis hitam')

    # ------------------------------------------------------------------ garis hilang
    def decide_direction(self, p):
        """Putuskan arah mencari garis dari ingatan deteksi sebelumnya.
        Return +1 = garis kemungkinan di KANAN (belok kanan), -1 = di KIRI.
        Skor (+ = kanan), semua petunjuk dinormalisasi ke kira-kira -1..+1:
          1. sisi KELUAR: sensor terluar (lengan U) yang terakhir menyala = garis keluar dari array lewat sisi itu (edge_weight)
          2. posisi garis TERAKHIR terlihat (last_weight) dan rata-rata beberapa frame terakhir (memory_decay)
          3. tren posisi: kemiringan garis lurus (regresi) pada trend_frames frame terakhir, bukan selisih ujung-ujung
             yang ikut terbawa goyangan PID (trend_weight)
          4. arah belokan yang terakhir diperintahkan (steer_memory_weight)"""
        if not self.history:
            return self.last_sign
        hist = list(self.history)
        decay = p.get('memory_decay', 0.85)
        w, den, s_pos, s_ang = 1.0, 0.0, 0.0, 0.0
        for pos, ang, _ in reversed(hist):               # terbaru dulu
            s_pos += w * pos
            s_ang += w * ang
            den += w
            w *= decay
        pos_avg = s_pos / den / self.half
        ang_avg = s_ang / den / max(p.get('max_angular', 2.0), 1e-6)
        last = hist[-1][0] / self.half
        k = max(2, min(len(hist), int(p.get('trend_frames', 5))))
        ys = [h[0] for h in hist[-k:]]
        xm, ym = (k - 1) / 2.0, sum(ys) / k
        den_x = sum((i - xm) ** 2 for i in range(k))
        slope = sum((i - xm) * (y - ym) for i, y in enumerate(ys)) / den_x if den_x else 0.0
        trend = slope * k / self.half
        edge = 0.0
        for _, _, e in reversed(hist[-int(p.get('edge_frames', 8)):]):
            if e:
                edge = float(e)
                break
        score = (p.get('edge_weight', 1.5) * edge
                 + p.get('last_weight', 1.0) * last
                 + pos_avg
                 - p.get('steer_memory_weight', 0.5) * ang_avg      # angular negatif = belok kanan
                 + p.get('trend_weight', 0.5) * trend)
        if abs(score) < 1e-3:
            return self.last_sign
        return 1.0 if score > 0 else -1.0

    def _lost_command(self, dt, p):
        """Garis hilang. Tahap 1 (garis putus-putus): lurus terus sampai gap_grace_time.
        Tahap 2: putar di tempat (lost_sweep_speed, bawaan 0) ke arah hasil ingatan; belum ketemu -> sapu bolak-balik, sudut makin lebar."""
        if not self.lost:                                # frame pertama hilang
            self.lost = True
            self.lost_t = 0.0
            self.lost_dir = self.decide_direction(p)
            self.integral = 0.0
        self.lost_t += dt
        grace = p.get('gap_grace_time', 0.25)
        if self.lost_t <= grace:
            return (max(p['lost_speed'], p['base_speed'] * p.get('gap_speed_scale', 0.6)),
                    self.last_ang * p.get('gap_steer_keep', 0.3))
        ang = max(1e-3, min(p['lost_angular'], p['max_angular']))
        T = p.get('lost_sweep_angle', 1.2) / ang
        t, d, dur = self.lost_t - grace, self.lost_dir, T
        while t > dur:
            t -= dur
            d = -d
            dur = 2.0 * T
        return p.get('lost_sweep_speed', 0.0), -d * ang      # 0 = putar DI TEMPAT, berpusat di tengah sumbu roda

    # ------------------------------------------------------------------ langkah utama
    def step(self, state, dt, p):
        """state: int bitmask. p: dict parameter. Return (linear_x, angular_z)."""
        raw = int_to_bits(state, self.n)
        self.j_age += dt
        self._update_mode(raw, dt, p)
        bits = raw if self.mode == 'black' else [1 - b for b in raw]
        kind, val = self._analyze(bits, p)
        if kind is None:
            self.last_ang = 0.0 if self.lost else self.last_ang
            return self._lost_command(dt, p)
        self.lost = False

        if kind == 'junction':
            if not self.in_junction:
                self.j_seen_t += dt                      # harus bertahan sebentar: bukan gangguan sesaat
                if self.j_seen_t >= p.get('junction_confirm_time', 0.04):
                    self.in_junction = True
                    self.j_age = 0.0
                    # urutan keputusan hanya dipakai pada garis hitam; di area hitam selalu lurus
                    self.j_choice = self._next_choice(p) if self.mode == 'black' else 'straight'
                    if self.mode == 'black':
                        self._log(f'percabangan #{self.j_count}: {len(val)} jalur -> pilih {self.j_choice}')
            else:
                self.j_clear_t = 0.0
            if self.in_junction:
                pos = self._choose(val, self.j_choice, p)
            else:
                pos = p.get('setpoint', 0.0)             # belum terkonfirmasi: setir dibekukan (lurus)
        else:
            pos = val
            if kind == 'line':                           # jangkar dihaluskan supaya tidak ikut goyang kuantisasi sensor
                self.line_pos += p.get('anchor_alpha', 0.25) * (pos - self.line_pos)
            self.j_seen_t = 0.0
            if self.in_junction and kind == 'line':
                self.j_clear_t += dt
                if self.j_clear_t >= p.get('junction_clear_time', 0.15):
                    self.in_junction = False
            if kind == 'line' and self.mode == 'black' and sum(raw) <= 5:
                self.armed = True

        e = pos - p['setpoint']                          # + = garis di kanan setpoint
        self.last_pos = pos
        self.last_error = e
        if abs(e) > 0.5:
            self.last_sign = 1.0 if e > 0 else -1.0
        if kind != self.prev_kind:                       # ganti situasi -> cegah lonjakan turunan
            self.prev_error = e
            self.prev_kind = kind
        self.integral = max(-p['integral_limit'], min(p['integral_limit'], self.integral + e * dt))
        deriv = (e - self.prev_error) / dt if dt > 1e-6 else 0.0
        self.prev_error = e
        u = p['kp'] * e + p['ki'] * self.integral + p['kd'] * deriv
        ang = self._clamp(-u, p['max_angular'])          # garis di kanan -> belok kanan (z negatif)
        self.last_ang = ang
        # sisi keluar: garis yang DILACAK menempel di tepi array (bukan sembarang sensor tepi menyala, itu bisa 'gema' cabang lain)
        edge = (1 if pos > 0 else -1) if abs(pos) >= p.get('edge_frac', 0.6) * self.half else 0
        self.history.append((pos, ang, edge))
        lin = p['base_speed'] * (1.0 - p['turn_slowdown'] * min(abs(e) / self.half, 1.0))
        if (self.in_junction and self.mode == 'black') or kind in ('wide', 'island'):
            lin *= p.get('junction_speed_scale', 0.6)
        if self.mode == 'white':
            lin *= p.get('white_speed_scale', 0.8)
        return lin, ang

    @staticmethod
    def _clamp(v, m):
        return max(-m, min(m, v))
