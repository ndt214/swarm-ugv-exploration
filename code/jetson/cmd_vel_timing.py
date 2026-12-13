#!/usr/bin/env python3
"""
cmd_vel_timing.py — do DO DEU cua lenh dieu khien toi base_driver (chay TREN ROBOT, trong container).

So sanh: Nav2 tren PC (cmd_vel di qua WiFi) vs Nav2 tren robot (cmd_vel noi bo).
Moi 10 s in: so lenh, tan so, khoang cach giua 2 lenh (TB / p95 / max), so lan HO > 0.3 s va > 0.5 s
(> 0.5 s = base_driver tu dung vi cmd_timeout). Ctrl+C -> tong ket + luu /ros2_ws/cmdvel_<tag>.csv

  python3 /ros2_ws/cmd_vel_timing.py --ros-args -p robot:=robot1 -p tag:=nav2pc_1
"""
import time
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class Timing(Node):
    def __init__(self):
        super().__init__('cmd_vel_timing')
        self.declare_parameter('robot', 'robot1')
        self.declare_parameter('tag', 'test')
        self.r = self.get_parameter('robot').value
        self.tag = self.get_parameter('tag').value
        self.t = []                       # thoi diem nhan (s, dong ho may robot)
        self.v = []
        self.create_subscription(Twist, f'/{self.r}/cmd_vel', self.cb, 50)
        self.create_timer(10.0, self.report)
        self.last_n = 0
        self.get_logger().info(f'Do /{self.r}/cmd_vel ... (Ctrl+C de tong ket)')

    def cb(self, m):
        self.t.append(time.monotonic())
        self.v.append((m.linear.x, m.angular.z))

    def stats(self, t):
        if len(t) < 3:
            return None
        d = np.diff(np.asarray(t))
        d = d[d < 5.0]                    # bo khoang dung han (robot dung, khong co goal)
        if len(d) < 2:
            return None
        return dict(n=len(t), hz=1 / d.mean(), mean=d.mean() * 1000, p95=np.percentile(d, 95) * 1000,
                    mx=d.max() * 1000, g03=int((d > 0.3).sum()), g05=int((d > 0.5).sum()), std=d.std() * 1000)

    def report(self):
        s = self.stats(self.t[self.last_n:])
        self.last_n = max(0, len(self.t) - 1)
        if s:
            self.get_logger().info(f"10 s: {s['n']} lenh, {s['hz']:.1f} Hz, khoang cach TB {s['mean']:.0f} ms, "
                                   f"p95 {s['p95']:.0f} ms, max {s['mx']:.0f} ms, ho>0.3s: {s['g03']}, ho>0.5s: {s['g05']}")

    def summary(self):
        s = self.stats(self.t)
        if not s:
            print('Chua nhan du cmd_vel')
            return
        txt = (f"=== cmd_vel {self.r} [{self.tag}] ===\n"
               f"so lenh {s['n']}, tan so TB {s['hz']:.2f} Hz\n"
               f"khoang cach giua 2 lenh: TB {s['mean']:.1f} ms, do lech {s['std']:.1f} ms, "
               f"p95 {s['p95']:.1f} ms, max {s['mx']:.1f} ms\n"
               f"so lan ho > 0.3 s: {s['g03']} | > 0.5 s (base_driver tu dung): {s['g05']}\n")
        print(txt)
        t0 = self.t[0]
        with open(f'/ros2_ws/cmdvel_{self.tag}.csv', 'w') as f:
            f.write('t_s,vx,wz\n')
            for ti, (vx, wz) in zip(self.t, self.v):
                f.write(f'{ti - t0:.4f},{vx:.4f},{wz:.4f}\n')
        open(f'/ros2_ws/cmdvel_{self.tag}.txt', 'w').write(txt)
        print(f'Da luu /ros2_ws/cmdvel_{self.tag}.csv va .txt')


def main():
    rclpy.init()
    n = Timing()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.summary()


if __name__ == '__main__':
    main()
