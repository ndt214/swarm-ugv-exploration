#!/usr/bin/env python3
"""
scan_correct.py — hieu chinh sai so khoang cach lidar RPLIDAR A1 (Jetson)

RPLIDAR A1 do bang TAM GIAC LUONG: r = f*b / x  (b: khoang cach laser-camera, x: vi tri diem sang tren cam bien).
Mot lech hieu chuan nho cua x lam:   r_lidar = r_that / (1 - c * r_that)
  - gan: r_lidar ~ r + c*r^2  (giong mo hinh k*r^2 cu)
  - xa : sai so tang nhanh hon r^2 (dung voi phep do 2.9 m, 3.5 m)
Nghich dao (dung trong node):          r_that  = r_lidar / (1 + c * r_lidar)

Fit 7 diem do thuoc 0.5 - 3.5 m (18/11):  c = 0.02272 1/m, RMS phan du 7 mm, lon nhat 15 mm.
Mo hinh cu (13/11): r_lidar = r + k r^2, k = 0.0222 -> sai +2 cm o 2.9 m, +3.8 cm o 3.5 m.

Nhan /scan_raw (sllidar_node) -> sua tung tia -> phat /scan (SLAM, Nav2 khong doi gi).
Tham so: c (mo hinh tam giac, uu tien) | k (mo hinh bac 2 cu, chi dung khi c = 0). Ca hai = 0 -> khong sua.
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanCorrect(Node):
    def __init__(self):
        super().__init__('scan_correct')
        self.c = float(self.declare_parameter('c', 0.02272).value)
        self.k = float(self.declare_parameter('k', 0.0).value)
        self.pub = self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan_raw', self.cb, qos_profile_sensor_data)
        if self.c > 0:
            msg = f'scan_correct: tam giac r_that = r / (1 + {self.c} r)'
        elif self.k > 0:
            msg = f'scan_correct: bac 2 r_that = (-1 + sqrt(1 + 4*{self.k}*r)) / (2*{self.k})'
        else:
            msg = 'scan_correct: c = k = 0 -> khong hieu chinh'
        self.get_logger().info(msg)

    def fix(self, r):
        if not (math.isfinite(r) and r > 0):
            return r
        if self.c > 0:
            return r / (1.0 + self.c * r)
        if self.k > 0:
            return (-1.0 + math.sqrt(1.0 + 4.0 * self.k * r)) / (2.0 * self.k)
        return r

    def cb(self, m):
        m.ranges = [self.fix(r) for r in m.ranges]
        self.pub.publish(m)


def main():
    rclpy.init()
    rclpy.spin(ScanCorrect())


if __name__ == '__main__':
    main()
