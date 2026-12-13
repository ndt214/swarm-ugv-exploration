#!/usr/bin/env python3
"""
robot_scan_filter.py — XOA cac diem lidar roi vao THAN ROBOT KHAC truoc khi dua vao SLAM.

Moi scan /<r>/scan: doi tung diem sang frame 'map'; diem nao nam trong ban kinh 'radius'
quanh tam robot khac -> dat = inf. Xuat /<r>/scan_filtered.

Ban v2: KHONG BAO GIO gui scan tho.
 - Luc moi khoi dong slam chua phat TF <r>/map -> <r>/odom (slam can scan dau tien moi phat TF)
   -> ban cu gui nguyen scan -> robot kia bi ve vao ban do ngay tu scan dau.
 - Ban moi: neu thieu TF map -> ... thi ghep tay: map -> <r>/map (static, merge_maps phat tu dau)
   x <r>/odom -> frame (base_driver phat), coi <r>/map -> <r>/odom = dong nhat (dung luc xuat phat).
 - Neu van thieu TF -> BO scan do (khong gui), dem 'bo scan'.

Chay (swarm_pc.launch.py tu goi):
  python3 /maps/robot_scan_filter.py --ros-args -p robots:="['robot1','robot2']" -p radius:=0.40
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    x, y, t = a
    c, s = math.cos(t), math.sin(t)
    return x + c * b[0] - s * b[1], y + s * b[0] + c * b[1], t + b[2]


class RobotScanFilter(Node):
    def __init__(self):
        super().__init__('robot_scan_filter')
        self.declare_parameter('robots', ['robot1', 'robot2'])
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('radius', 0.40)
        self.robots = list(self.get_parameter('robots').value)
        self.frame = self.get_parameter('map_frame').value
        self.radius = float(self.get_parameter('radius').value)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.pub = {}
        self.reset_count()
        for r in self.robots:
            self.pub[r] = self.create_publisher(LaserScan, f'/{r}/scan_filtered', qos_profile_sensor_data)
            self.create_subscription(LaserScan, f'/{r}/scan', lambda m, r=r: self.cb(r, m),
                                     qos_profile_sensor_data)
        self.create_timer(10.0, self.report)
        self.get_logger().info(f'Loc than robot khac (r = {self.radius} m) cho {self.robots}: '
                               f'/<r>/scan -> /<r>/scan_filtered (v2, khong gui scan tho)')

    def reset_count(self):
        # [so scan gui, so diem bo, so scan dung TF ghep tay, so scan bi bo]
        self.count = {r: [0, 0, 0, 0] for r in self.robots}

    def lookup(self, parent, child):
        t = self.tf.lookup_transform(parent, child, rclpy.time.Time())
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_of(tr.rotation)

    def pose_in_map(self, robot, child):
        """Tra ve (x, y, yaw, fallback?) cua 'child' (frame cua 'robot') trong frame map."""
        try:
            return (*self.lookup(self.frame, child), False)
        except Exception:
            a = self.lookup(self.frame, f'{robot}/map')        # static tu merge_maps
            b = self.lookup(f'{robot}/odom', child)            # tu base_driver + static laser
            return (*compose(a, b), True)

    def cb(self, r, m):
        others, fb = [], False
        try:
            lx, ly, lth, f = self.pose_in_map(r, m.header.frame_id)
            fb |= f
            for k in self.robots:
                if k != r:
                    ox, oy, _, f = self.pose_in_map(k, f'{k}/base_link')
                    fb |= f
                    others.append((ox, oy))
        except Exception:
            self.count[r][3] += 1                   # thieu TF -> bo scan, KHONG gui tho
            return
        rg = np.asarray(m.ranges, dtype=np.float32)
        ang = m.angle_min + np.arange(len(rg)) * m.angle_increment + lth
        ok = np.isfinite(rg)
        px = lx + np.where(ok, rg, 0) * np.cos(ang)
        py = ly + np.where(ok, rg, 0) * np.sin(ang)
        mask = np.zeros(len(rg), bool)
        for ox, oy in others:
            mask |= ok & (np.hypot(px - ox, py - oy) < self.radius)
        out = LaserScan()
        out.header = m.header
        out.angle_min, out.angle_max, out.angle_increment = m.angle_min, m.angle_max, m.angle_increment
        out.time_increment, out.scan_time = m.time_increment, m.scan_time
        out.range_min, out.range_max = m.range_min, m.range_max
        rg = rg.copy()
        rg[mask] = np.inf
        out.ranges = rg.tolist()
        out.intensities = list(m.intensities)
        self.pub[r].publish(out)
        c = self.count[r]
        c[0] += 1
        c[1] += int(mask.sum())
        c[2] += int(fb)

    def report(self):
        txt = ', '.join(f'{r}: {n} scan, bo {d} diem, {g} scan TF ghep tay, {x} scan bi bo (thieu TF)'
                        for r, (n, d, g, x) in self.count.items())
        self.get_logger().info(f'10 s qua — {txt}')
        self.reset_count()


def main():
    rclpy.init()
    rclpy.spin(RobotScanFilter())


if __name__ == '__main__':
    main()
