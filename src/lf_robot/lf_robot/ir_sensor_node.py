#!/usr/bin/env python3
"""Node sensor garis: 16 sensor IR virtual, masing-masing = 1 kamera mini di Gazebo.

Subscribe : <camera_prefix>/ir_<i>/image_raw   (i = 0..n_sensors-1), satu topik per sensor
Publish   : /line_sensor/state (std_msgs/Int32)
            bit ke-i = 1 jika sensor ke-i melihat garis. Sensor 0 (LSB) = paling kiri.
            Contoh 16 sensor, garis di tengah -> 0b0000000110000000 = 384.
Tiap kamera menyimpan hasilnya di bit-nya sendiri; state digabung dan di-publish periodik, jadi
node PID tidak peduli dari mana bit berasal (nanti bisa diganti sensor IR asli, topik sama)."""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Int32
from lf_robot.line_sensing import circle_mask, image_to_bit, bits_to_int


class IrSensorNode(Node):
    def __init__(self):
        super().__init__('ir_sensor_node')
        d = self.declare_parameter
        d('n_sensors', 16); d('camera_prefix', '/ir_sensors'); d('state_topic', '/line_sensor/state')
        d('publish_rate', 60.0); d('stale_timeout', 0.25)
        d('black_threshold', 85); d('on_ratio', 0.45); d('line_is_black', True); d('log_bits', False)
        self.n = int(self.get_parameter('n_sensors').value)
        prefix = self.get_parameter('camera_prefix').value.rstrip('/')
        self.bits = [0] * self.n                    # bit terakhir tiap sensor
        self.stamp = [None] * self.n                # waktu (detik, jam node) gambar terakhir tiap sensor
        self.masks = {}
        self.pub = self.create_publisher(Int32, self.get_parameter('state_topic').value, 10)
        for i in range(self.n):                      # QoS sensor_data (best effort) = cocok dgn kamera Gazebo
            self.create_subscription(Image, f'{prefix}/ir_{i}/image_raw',
                                     lambda m, i=i: self.on_image(i, m), qos_profile_sensor_data)
        self.create_timer(1.0 / float(self.get_parameter('publish_rate').value), self.publish_state)
        self.create_timer(3.0, self.check_alive)
        self.get_logger().info(f'IR sensor node siap: {self.n} kamera di {prefix}/ir_<i>/image_raw')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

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
        p = lambda k: self.get_parameter(k).value    # dibaca tiap frame -> bisa diubah live
        self.bits[i] = image_to_bit(img, p('black_threshold'), p('on_ratio'), p('line_is_black'), self.masks[key])
        self.stamp[i] = self.now()

    def publish_state(self):
        t = self.now()
        tmo = float(self.get_parameter('stale_timeout').value)
        # sensor yang kameranya belum/berhenti mengirim dianggap 0 (tidak melihat garis), bukan nilai basi
        bits = [b if (s is not None and t - s <= tmo) else 0 for b, s in zip(self.bits, self.stamp)]
        self.pub.publish(Int32(data=bits_to_int(bits)))
        if self.get_parameter('log_bits').value:
            self.get_logger().info(''.join(map(str, bits)), throttle_duration_sec=0.5)

    def check_alive(self):
        dead = [i for i, s in enumerate(self.stamp) if s is None]
        if dead:
            self.get_logger().warn(f'Belum ada gambar dari sensor {dead} '
                                   f'(cek: ros2 topic list | grep ir_)', throttle_duration_sec=10.0)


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
