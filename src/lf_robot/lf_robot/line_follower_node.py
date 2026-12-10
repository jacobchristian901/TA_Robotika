#!/usr/bin/env python3
"""PID line follower. Subscribe /line_sensor/state (Int32), publish /cmd_vel (Twist).
Parameter diatur lewat config/line_follower.yaml (bersama) + config/pid/<arena>.yaml (per arena; launch memuat
keduanya berurutan), atau saat jalan:
    ros2 param set  /line_follower_node kp 0.8
    ros2 param load /line_follower_node /ws/config/pid/arena_test.yaml
Nilai di luar rentang (RANGES) ditolak dan robot tetap jalan dengan nilai lama."""
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult, ParameterDescriptor
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32
from lf_robot.pid import LineFollowerPID
from lf_robot.line_sensing import weights_from_y

DEFAULTS = {
    'kp': 0.5, 'ki': 0.0, 'kd': 0.0, 'setpoint': 0.0,
    'base_speed': 0.10, 'turn_slowdown': 0.5, 'max_angular': 2.0, 'integral_limit': 5.0,
    'lost_speed': 0.02, 'lost_sweep_speed': 0.0, 'lost_angular': 1.5, 'sensor_timeout': 0.5,
    'memory_decay': 0.85, 'steer_memory_weight': 0.5, 'trend_weight': 1.0, 'lost_sweep_angle': 1.2,
    'trend_frames': 5.0, 'edge_weight': 1.5, 'edge_frac': 0.6, 'edge_frames': 8.0, 'last_weight': 1.0,
    # percabangan / area hitam / garis putus-putus (lihat docstring pid.py)
    'line_width_max': 4.5, 'cross_margin': 3.0, 'corner_margin': 2.5, 'merge_gap': 2.0,
    'junction_confirm_time': 0.04, 'junction_clear_time': 0.15, 'junction_speed_scale': 0.6,
    'block_enter_count': 8, 'block_exit_count': 5, 'mode_switch_time': 0.20, 'white_speed_scale': 0.8,
    'island_black_min': 7, 'island_gap_max': 4.0, 'anchor_alpha': 0.25, 'block_rear_min': 0,
    'gap_grace_time': 0.25, 'gap_speed_scale': 0.6, 'gap_steer_keep': 0.3,
}
# parameter teks (tidak ada rentang angka)
STR_DEFAULTS = {'junction_policy': 'straight', 'junction_sequence': '', 'fork_prefer': 'left'}
STR_CHOICES = {'junction_policy': ('straight', 'left', 'right'), 'fork_prefer': ('left', 'right')}
# (min, maks) tiap parameter angka. Di luar rentang -> perubahan DITOLAK.
RANGES = {
    'kp': (0.0, 50.0), 'ki': (0.0, 50.0), 'kd': (0.0, 50.0), 'setpoint': (-8.0, 8.0),
    'base_speed': (0.0, 1.0), 'turn_slowdown': (0.0, 1.0),
    'max_angular': (-6.0, 6.0), 'integral_limit': (0.0, 100.0),
    'lost_speed': (0.0, 0.5), 'lost_sweep_speed': (0.0, 0.5), 'lost_angular': (0.1, 7.0), 'sensor_timeout': (0.05, 5.0),
    'memory_decay': (0.0, 1.0), 'steer_memory_weight': (0.0, 5.0),
    'trend_weight': (0.0, 5.0), 'lost_sweep_angle': (0.1, 6.3),
    'trend_frames': (2.0, 30.0), 'edge_weight': (0.0, 10.0), 'edge_frac': (0.1, 1.0), 'edge_frames': (1.0, 30.0),
    'last_weight': (0.0, 10.0),
    'line_width_max': (1.0, 16.0), 'cross_margin': (1.0, 16.0), 'corner_margin': (1.0, 16.0),
    'merge_gap': (0.5, 4.0), 'junction_confirm_time': (0.0, 1.0), 'junction_clear_time': (0.0, 2.0),
    'junction_speed_scale': (0.05, 1.0), 'block_enter_count': (3, 14), 'block_exit_count': (0, 11),
    'mode_switch_time': (0.0, 2.0), 'white_speed_scale': (0.05, 1.0), 'island_black_min': (3, 14),
    'island_gap_max': (1.0, 12.0), 'anchor_alpha': (0.01, 1.0), 'block_rear_min': (0, 2),
    'gap_grace_time': (0.0, 2.0), 'gap_speed_scale': (0.05, 1.0), 'gap_steer_keep': (0.0, 1.0),
}
STARTUP_ONLY = ('sensor_y', 'sensor_pitch', 'history_len', 'front_idx')   # hanya dibaca saat start
SENSOR_Y = [0.0416, 0.0372, 0.0332, 0.0272, 0.02, 0.012, 0.004, -0.004, -0.012, -0.02, -0.0272, -0.0332, -0.0372, -0.0416]   # cadangan; nilai asli dari yaml


class LineFollowerNode(Node):
    def __init__(self):
        super().__init__('line_follower_node')
        # dynamic_typing: yaml "kp: 1" (int) tidak lagi mematikan node; nilainya dikonversi ke float.
        dyn = ParameterDescriptor(dynamic_typing=True)
        d = lambda k, v: self.declare_parameter(k, v, dyn)
        d('state_topic', '/line_sensor/state'); d('cmd_topic', '/cmd_vel')
        d('sensor_y', SENSOR_Y); d('sensor_pitch', 0.007); d('front_idx', [2, 11]); d('history_len', 15)
        d('enabled', True)
        for k, v in DEFAULTS.items():
            d(k, v)
        for k, v in STR_DEFAULTS.items():
            d(k, v)

        # Nilai awal dari yaml: yang di luar rentang diganti default (dengan peringatan), bukan crash.
        self.p = {}
        for k in RANGES:
            v = self.get_parameter(k).value
            err = self._check(k, v)
            if err:
                self.get_logger().error(f'{err} -> dipakai default {DEFAULTS[k]}')
                v = DEFAULTS[k]
            self.p[k] = float(v)
        for k in STR_DEFAULTS:
            v = str(self.get_parameter(k).value).strip()
            if k in STR_CHOICES and v.lower() not in STR_CHOICES[k]:
                self.get_logger().error(f'{k}={v!r} tidak valid (pilih {STR_CHOICES[k]}) -> default {STR_DEFAULTS[k]}')
                v = STR_DEFAULTS[k]
            self.p[k] = v
        self.enabled = bool(self.get_parameter('enabled').value)
        self.startup = {k: self.get_parameter(k).value for k in STARTUP_ONLY}
        sensor_y = [float(v) for v in self.startup['sensor_y']]
        self.pid = LineFollowerPID(weights_from_y(sensor_y, float(self.startup['sensor_pitch'])),
                                   int(self.startup['history_len']),
                                   front=[int(v) for v in self.startup['front_idx']])

        self.add_on_set_parameters_callback(self.on_params)
        self.pub = self.create_publisher(Twist, self.get_parameter('cmd_topic').value, 10)
        self.create_subscription(Int32, self.get_parameter('state_topic').value, self.on_state, 10)
        self.last_t = None
        self.last_rx = self.get_clock().now()
        self.create_timer(0.1, self.watchdog)
        self.get_logger().info(f'PID siap: kp={self.p["kp"]} ki={self.p["ki"]} kd={self.p["kd"]} '
                               f'({len(sensor_y)} sensor)')

    @staticmethod
    def _check(name, value):
        """Return None jika valid, atau pesan alasan penolakan."""
        if name not in RANGES:
            return None
        try:
            v = float(value)
        except (TypeError, ValueError):
            return f'{name} harus angka'
        lo, hi = RANGES[name]
        if v != v or not (lo <= v <= hi):
            return f'{name}={value} di luar rentang {lo}..{hi}'
        return None

    def on_params(self, params):
        # Tahap 1: validasi SEMUA dulu. Satu saja salah -> semua ditolak, robot lanjut dengan nilai lama.
        for q in params:
            if q.name in STARTUP_ONLY:
                if list(q.value) != list(self.startup[q.name]) if isinstance(q.value, (list, tuple)) \
                        else q.value != self.startup[q.name]:
                    return SetParametersResult(
                        successful=False,
                        reason=f'{q.name} hanya dibaca saat start: ubah di yaml lalu launch ulang')
                continue
            if q.name in STR_CHOICES and str(q.value).strip().lower() not in STR_CHOICES[q.name]:
                return SetParametersResult(successful=False, reason=f'{q.name} harus salah satu {STR_CHOICES[q.name]}')
            err = self._check(q.name, q.value)
            if err:
                return SetParametersResult(successful=False, reason=err)
        # Tahap 2: terapkan.
        for q in params:
            if q.name in STR_DEFAULTS:
                self.p[q.name] = str(q.value).strip()
            elif q.name in self.p:
                self.p[q.name] = float(q.value)
                if q.name in ('kp', 'ki', 'kd'):
                    self.pid.integral = 0.0
            elif q.name == 'enabled':
                self.enabled = bool(q.value)
                if not self.enabled:
                    self.pub.publish(Twist())
        return SetParametersResult(successful=True)

    def on_state(self, msg: Int32):
        try:
            now = self.get_clock().now()
            self.last_rx = now
            dt = 0.0 if self.last_t is None else (now - self.last_t).nanoseconds * 1e-9
            self.last_t = now
            dt = min(max(dt, 0.0), 0.2)        # lompatan waktu sim (Reset Time) tidak boleh merusak I/D
            if not self.enabled:
                return
            lin, ang = self.pid.step(msg.data, dt, self.p)
            while self.pid.events:                  # ganti mode / percabangan terdeteksi
                self.get_logger().info(self.pid.events.popleft())
        except Exception as e:                  # satu error tidak boleh mematikan node
            self.get_logger().error(f'PID error: {e!r} -> berhenti sementara', throttle_duration_sec=2.0)
            self.pid.reset()
            lin, ang = 0.0, 0.0
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(lin), float(ang)
        self.pub.publish(cmd)

    def watchdog(self):
        if self.enabled and (self.get_clock().now() - self.last_rx).nanoseconds * 1e-9 > self.p['sensor_timeout']:
            self.pub.publish(Twist())           # sensor mati -> berhenti


def main():
    rclpy.init()
    node = LineFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
