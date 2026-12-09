#!/usr/bin/env python3
"""Node sensor garis: 14 sensor IR reflektif virtual. Tiap sensor = satu bit.

Subscribe : <ir_prefix>/ir_<i>/scan  (sensor_msgs/LaserScan, i = 0..n_sensors-1), satu topik per sensor
Publish   : /line_sensor/state (std_msgs/Int32). Bit ke-i = 1 jika sensor ke-i melihat garis;
            sensor 0 (LSB) = paling kiri. Contoh 14 sensor, garis di tengah -> bit 6 dan 7 = 0b00000011000000 = 192.

Tiap sensor = ray sensor Gazebo (beberapa sinar menghadap lantai). Nilai tiap sinar = 'laser_retro' permukaan yang
ditabrak: lantai putih = ir_white, area hitam map (mesh collision) = ir_black. Rata-rata sinar -> 1 bit (ambang on_ratio).
Tanpa render, jadi laju stabil di Docker tanpa GPU, dan intensitas dihitung seperti IR sungguhan."""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32
from lf_robot.line_sensing import scan_to_bit, bits_to_int


class IrSensorNode(Node):
    def __init__(self):
        super().__init__('ir_sensor_node')
        d = self.declare_parameter
        d('n_sensors', 14); d('ir_prefix', '/ir_sensors'); d('state_topic', '/line_sensor/state')
        d('publish_rate', 60.0); d('stale_timeout', 0.25)
        d('on_ratio', 0.45); d('line_is_black', True); d('log_bits', False)
        d('ir_white', 255.0); d('ir_black', 25.0); d('ir_noise', 0.0)   # nilai laser_retro di world/model
        self.n = int(self.get_parameter('n_sensors').value)
        self.bits = [0] * self.n
        self.stamp = [None] * self.n
        self.rng = np.random.default_rng()
        self.pub = self.create_publisher(Int32, self.get_parameter('state_topic').value, 10)
        prefix = self.get_parameter('ir_prefix').value.rstrip('/')
        for i in range(self.n):                          # QoS sensor_data (best effort) cocok dgn publisher plugin ray
            self.create_subscription(LaserScan, f'{prefix}/ir_{i}/scan',
                                     lambda m, i=i: self.on_scan(i, m), qos_profile_sensor_data)
        self.create_timer(1.0 / float(self.get_parameter('publish_rate').value), self.publish_state)
        self.create_timer(3.0, self.check_alive)
        self.get_logger().info(f'IR sensor node (reflektif/ray): {self.n} sensor di {prefix}/ir_<i>/scan, '
                               f'putih={self.prm("ir_white")} hitam={self.prm("ir_black")}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def prm(self, k):
        return self.get_parameter(k).value

    def on_scan(self, i, msg: LaserScan):
        self.bits[i] = scan_to_bit(msg.ranges, msg.intensities, msg.range_min, msg.range_max,
                                   float(self.prm('ir_white')), float(self.prm('ir_black')),
                                   float(self.prm('on_ratio')), bool(self.prm('line_is_black')),
                                   float(self.prm('ir_noise')), self.rng)
        self.stamp[i] = self.now()

    def publish_state(self):
        t = self.now()
        tmo = float(self.prm('stale_timeout'))
        # sensor yang belum/berhenti mengirim scan dianggap 0 (tidak melihat garis), bukan nilai basi
        bits = [b if (s is not None and t - s <= tmo) else 0 for b, s in zip(self.bits, self.stamp)]
        self.pub.publish(Int32(data=bits_to_int(bits)))
        if self.prm('log_bits'):
            self.get_logger().info(''.join(map(str, bits)), throttle_duration_sec=0.5)

    def check_alive(self):
        dead = [i for i, s in enumerate(self.stamp) if s is None]
        if dead:
            self.get_logger().warn(f'Belum ada data dari sensor {dead} '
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
