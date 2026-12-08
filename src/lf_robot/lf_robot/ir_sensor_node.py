#!/usr/bin/env python3
"""Node sensor garis: 14 sensor IR virtual. Tiap sensor = satu patch gambar mini -> satu bit.

Publish : /line_sensor/state (std_msgs/Int32). Bit ke-i = 1 jika sensor ke-i melihat garis;
          sensor 0 (LSB) = paling kiri. Contoh 14 sensor, garis di tengah -> bit 6 dan 7 = 0b00000011000000 = 192.

Tiga cara membaca lantai (parameter 'mode'):
  ray     : (BAWAAN) IR REFLEKTIF. Tiap sensor = ray sensor Gazebo (beberapa sinar menghadap lantai) di
            /ir_sensors/ir_<i>/scan (LaserScan). Nilai tiap sinar = 'laser_retro' permukaan yang ditabrak: lantai putih
            = ir_white, area hitam map (mesh collision) = ir_black. Rata-rata sinar -> 1 bit (ambang on_ratio).
            Tanpa render, jadi laju stabil di Docker tanpa GPU, dan intensitas dihitung seperti IR sungguhan.
  camera  : tiap sensor = kamera mini di Gazebo (/ir_sensors/ir_<i>/image_raw). Realistis, tetapi tiap kamera
            harus di-render; 14 kamera tanpa GPU (Docker) bisa menurunkan real-time factor Gazebo drastis, sehingga
            topik sensor ikut melambat (jam simulasi lebih lambat dari jam dinding).
  texture : tanpa render. Pose asli robot dari Gazebo (/ir_sensors/ground_truth, plugin p3d) + posisi tiap sensor
            dari TF URDF -> posisi dunia tiap sensor -> patch diambil langsung dari gambar track.png. Patch lalu
            diproses oleh fungsi image_to_bit yang SAMA dengan mode kamera (ambang, rasio, mask bulat sama).
            Laju = sample_rate (100 Hz), tidak bergantung pada beban render."""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32
from lf_robot.line_sensing import circle_mask, image_to_bit, scan_to_bit, bits_to_int, FloorTexture


class IrSensorNode(Node):
    def __init__(self):
        super().__init__('ir_sensor_node')
        d = self.declare_parameter
        d('mode', 'ray'); d('n_sensors', 14); d('camera_prefix', '/ir_sensors'); d('state_topic', '/line_sensor/state')
        d('publish_rate', 60.0); d('stale_timeout', 0.25)
        d('black_threshold', 85); d('on_ratio', 0.45); d('line_is_black', True); d('log_bits', False)
        # --- khusus mode texture ---
        d('ir_white', 255.0); d('ir_black', 25.0); d('ir_noise', 0.0)   # khusus mode ray (nilai laser_retro di world/model)
        d('sample_rate', 100.0); d('track_image', ''); d('track_width', 3.3); d('track_height', 4.4)
        d('track_cx', 0.0); d('track_cy', 0.0)
        d('ground_truth_topic', '/ir_sensors/ground_truth'); d('gt_body_frame', 'base_footprint')
        d('sensor_frame_prefix', 'ir_'); d('patch_radius', 0.002); d('patch_px', 8)
        self.n = int(self.get_parameter('n_sensors').value)
        self.mode = str(self.get_parameter('mode').value).strip().lower()
        self.bits = [0] * self.n
        self.stamp = [None] * self.n
        self.masks = {}
        self.pub = self.create_publisher(Int32, self.get_parameter('state_topic').value, 10)
        if self.mode == 'texture':
            self.setup_texture()
        elif self.mode == 'ray':
            prefix = self.get_parameter('camera_prefix').value.rstrip('/')
            self.rng = np.random.default_rng()
            for i in range(self.n):                      # QoS sensor_data (best effort) cocok dgn publisher plugin ray
                self.create_subscription(LaserScan, f'{prefix}/ir_{i}/scan',
                                         lambda m, i=i: self.on_scan(i, m), qos_profile_sensor_data)
            self.create_timer(1.0 / float(self.get_parameter('publish_rate').value), self.publish_state)
            self.create_timer(3.0, self.check_alive)
            self.get_logger().info(f'IR sensor node (reflektif/ray): {self.n} sensor di {prefix}/ir_<i>/scan, '
                                   f'putih={self.prm("ir_white")} hitam={self.prm("ir_black")}')
        elif self.mode == 'camera':
            prefix = self.get_parameter('camera_prefix').value.rstrip('/')
            for i in range(self.n):                      # QoS sensor_data (best effort) = cocok dgn kamera Gazebo
                self.create_subscription(Image, f'{prefix}/ir_{i}/image_raw',
                                         lambda m, i=i: self.on_image(i, m), qos_profile_sensor_data)
            self.create_timer(1.0 / float(self.get_parameter('publish_rate').value), self.publish_state)
            self.create_timer(3.0, self.check_alive)
            self.get_logger().info(f'IR sensor node (kamera): {self.n} kamera di {prefix}/ir_<i>/image_raw')
        else:
            raise RuntimeError(f"mode '{self.mode}' tidak dikenal (ray | camera | texture)")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def prm(self, k):
        return self.get_parameter(k).value

    def to_bit(self, rgb, mask):
        return image_to_bit(rgb, self.prm('black_threshold'), self.prm('on_ratio'), self.prm('line_is_black'), mask)

    # ------------------------------------------------------------------ mode kamera
    def on_image(self, i, msg: Image):
        ch = {'rgb8': 3, 'bgr8': 3, 'mono8': 1}.get(msg.encoding)
        if ch is None:
            self.get_logger().error(f'encoding {msg.encoding} tidak didukung', throttle_duration_sec=5.0)
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
        img = img.reshape(msg.height, msg.width, ch)
        if ch == 1:
            img = np.repeat(img, 3, axis=2)
        key = (msg.height, msg.width)
        if key not in self.masks:
            self.masks[key] = circle_mask(*key)
        self.bits[i] = self.to_bit(img, self.masks[key])
        self.stamp[i] = self.now()

    # ------------------------------------------------------------------ mode ray (IR reflektif)
    def on_scan(self, i, msg: LaserScan):
        self.bits[i] = scan_to_bit(msg.ranges, msg.intensities, msg.range_min, msg.range_max,
                                   float(self.prm('ir_white')), float(self.prm('ir_black')),
                                   float(self.prm('on_ratio')), bool(self.prm('line_is_black')),
                                   float(self.prm('ir_noise')), self.rng)
        self.stamp[i] = self.now()

    def publish_state(self):
        t = self.now()
        tmo = float(self.prm('stale_timeout'))
        # sensor yang kameranya belum/berhenti mengirim dianggap 0 (tidak melihat garis), bukan nilai basi
        bits = [b if (s is not None and t - s <= tmo) else 0 for b, s in zip(self.bits, self.stamp)]
        self.emit(bits)

    def check_alive(self):
        dead = [i for i, s in enumerate(self.stamp) if s is None]
        if dead:
            self.get_logger().warn(f'Belum ada data dari sensor {dead} '
                                   f'(cek: ros2 topic list | grep ir_)', throttle_duration_sec=10.0)

    # ------------------------------------------------------------------ mode texture
    def setup_texture(self):
        from PIL import Image as PILImage
        import tf2_ros
        path = str(self.prm('track_image'))
        if not path:
            raise RuntimeError("mode texture: parameter track_image (path track.png) belum diisi")
        rgb = np.array(PILImage.open(path).convert('RGB'))
        self.floor = FloorTexture(rgb, float(self.prm('track_width')), float(self.prm('track_height')),
                                  float(self.prm('track_cx')), float(self.prm('track_cy')))
        self.px = int(self.prm('patch_px'))
        self.mask = circle_mask(self.px, self.px)
        self.tf_buf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)
        self.offsets = [None] * self.n               # posisi tiap sensor di frame body (tetap), dari TF URDF
        self.pose = None                             # (x, y, yaw) body di dunia
        self.create_subscription(Odometry, self.prm('ground_truth_topic'), self.on_pose, 10)
        self.create_timer(1.0 / float(self.prm('sample_rate')), self.sample)
        self.create_timer(3.0, self.check_texture_alive)
        self.get_logger().info(f'IR sensor node (texture, tanpa render): {self.n} sensor, {path}, '
                               f'{rgb.shape[1]}x{rgb.shape[0]} px, {self.prm("sample_rate")} Hz')

    def on_pose(self, m: Odometry):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)
        self.pose_t = self.now()

    def load_offsets(self):
        """Posisi sensor di frame body dari TF (URDF = satu-satunya sumber posisi sensor). Tetap -> sekali saja."""
        body, pre = self.prm('gt_body_frame'), self.prm('sensor_frame_prefix')
        for i in range(self.n):
            if self.offsets[i] is None:
                try:
                    tr = self.tf_buf.lookup_transform(body, f'{pre}{i}', rclpy.time.Time()).transform.translation
                    self.offsets[i] = (tr.x, tr.y)
                except Exception:
                    return False
        return True

    def sample(self):
        if self.pose is None or not self.load_offsets():
            return
        x, y, th = self.pose
        c, s = math.cos(th), math.sin(th)
        r = float(self.prm('patch_radius'))
        bits = []
        for ox, oy in self.offsets:
            bits.append(self.to_bit(self.floor.patch(x + ox * c - oy * s, y + ox * s + oy * c, r, self.px), self.mask))
        self.emit(bits)

    def check_texture_alive(self):
        if self.pose is None:
            self.get_logger().warn(f'Belum ada pose di {self.prm("ground_truth_topic")} '
                                   f'(cek plugin p3d: ros2 topic list | grep ground_truth)', throttle_duration_sec=10.0)
        elif not self.load_offsets():
            self.get_logger().warn(f'TF {self.prm("gt_body_frame")} -> {self.prm("sensor_frame_prefix")}<i> belum ada '
                                   f'(robot_state_publisher jalan? gt_body_frame benar?)', throttle_duration_sec=10.0)

    # ------------------------------------------------------------------
    def emit(self, bits):
        self.pub.publish(Int32(data=bits_to_int(bits)))
        if self.prm('log_bits'):
            self.get_logger().info(''.join(map(str, bits)), throttle_duration_sec=0.5)


def main():
    rclpy.init()
    node = IrSensorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
