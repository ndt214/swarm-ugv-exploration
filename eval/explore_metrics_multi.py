#!/usr/bin/env python3
"""
explore_metrics_multi.py — do chi so KHAM PHA cho NHIEU robot (chay song song SLAM + Nav2 + frontier)

Ghi lai cho TUNG robot (/<robot>/odom, /<robot>/navigate_to_pose, /<robot>/map) va cho ban do chung /map:
  - Thoi gian: tu luc robot DAU TIEN bat dau chay; thoi diem moi robot dung han lan cuoi
  - Quang duong tung robot (tich phan odom), tong quang duong
  - Thoi gian robot thuc su di chuyen (|v| > 2 cm/s)
  - So goal: thanh cong / that bai / bi huy (tu action status)
  - Dien tich da biet: ban do chung /map va ban do rieng tung robot -> ti le quet TRUNG nhau
  - Thoi diem ban do chung dat 90% / 95% / 99% dien tich cuoi cung
Ctrl+C -> in tong ket + luu explore_multi_log.csv (moi 2 s 1 dong) + explore_multi_summary.txt

Chay (PC, trong container), TRUOC khi chay frontier_allocator:
  python3 /maps/explore_metrics_multi.py --ros-args -p robots:="['robot1','robot2']" -p tag:=swarm_a1
  -> /maps/explore_multi_log_<tag>.csv, /maps/explore_multi_summary_<tag>.txt
"""
import csv, math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry, OccupancyGrid
from action_msgs.msg import GoalStatusArray

MOVE_V = 0.02      # m/s: nguong coi la dang chay


class Metrics(Node):
    def __init__(self):
        super().__init__('explore_metrics_multi')
        self.declare_parameter('robots', ['robot1', 'robot2'])
        self.declare_parameter('tag', '')
        self.declare_parameter('out_dir', '/maps')
        self.robots = list(self.get_parameter('robots').value)
        tag = self.get_parameter('tag').value
        d = self.get_parameter('out_dir').value
        sfx = f'_{tag}' if tag else ''
        self.csv_path = f'{d}/explore_multi_log{sfx}.csv'
        self.sum_path = f'{d}/explore_multi_summary{sfx}.txt'

        self.t0 = None
        self.st = {r: dict(dist=0.0, last=None, move_t=0.0, t_last_move=None, t_prev=None,
                           goals={}, known=0.0) for r in self.robots}
        self.known_all = 0.0
        self.rows = []

        qmap = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                          reliability=ReliabilityPolicy.RELIABLE)
        for r in self.robots:
            self.create_subscription(Odometry, f'/{r}/odom', lambda m, r=r: self.odom_cb(r, m), 20)
            self.create_subscription(GoalStatusArray, f'/{r}/navigate_to_pose/_action/status',
                                     lambda m, r=r: self.status_cb(r, m), 10)
            self.create_subscription(OccupancyGrid, f'/{r}/map', lambda m, r=r: self.map_cb(r, m), qmap)
        self.create_subscription(OccupancyGrid, '/map', lambda m: self.map_cb(None, m), qmap)
        self.create_timer(2.0, self.log_row)
        self.get_logger().info(f'Do chi so kham pha cho {self.robots} -> {self.csv_path}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def area(m):
        g = np.array(m.data, dtype=np.int8)
        return float((g >= 0).sum()) * m.info.resolution ** 2

    def map_cb(self, r, m):
        a = self.area(m)
        if r is None:
            self.known_all = a
        else:
            self.st[r]['known'] = a

    def odom_cb(self, r, m):
        s = self.st[r]
        p = m.pose.pose.position
        t = self.now()
        v = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)
        if s['last'] is not None:
            step = math.hypot(p.x - s['last'][0], p.y - s['last'][1])
            if step < 0.5:                      # bo nhay odom bat thuong
                s['dist'] += step
        s['last'] = (p.x, p.y)
        if v > MOVE_V:
            if self.t0 is None:
                self.t0 = t
                self.get_logger().info(f'Bat dau tinh gio ({r} chay truoc)')
            if s['t_prev'] is not None:
                s['move_t'] += min(t - s['t_prev'], 0.5)
            s['t_last_move'] = t
        s['t_prev'] = t

    def status_cb(self, r, m):
        for st in m.status_list:
            gid = bytes(st.goal_info.goal_id.uuid).hex()
            self.st[r]['goals'][gid] = st.status   # giu trang thai moi nhat

    def el(self, t=None):
        if self.t0 is None:
            return 0.0
        return (t if t is not None else self.now()) - self.t0

    def log_row(self):
        row = dict(t_s=round(self.el(), 1), known_all_m2=round(self.known_all, 3))
        for r in self.robots:
            s = self.st[r]
            row[f'dist_{r}_m'] = round(s['dist'], 3)
            row[f'known_{r}_m2'] = round(s['known'], 3)
        self.rows.append(row)
        if len(self.rows) % 5 == 0:          # tu luu moi 10 s
            self.save(quiet=True)
        txt = '  '.join(f'{r}: {self.st[r]["dist"]:.2f} m' for r in self.robots)
        self.get_logger().info(f't={self.el():6.0f}s  chung={self.known_all:5.2f} m2  {txt}')

    def summary(self):
        L = []
        T = self.el()
        L.append('=========== TONG KET KHAM PHA NHIEU ROBOT ===========')
        L.append(f'Thoi gian (tu luc robot dau tien chay): {T:.0f} s ({T / 60:.1f} phut)')
        final = self.known_all
        L.append(f'Dien tich da biet (ban do chung)      : {final:.2f} m2')
        for pct in (0.90, 0.95, 0.99):
            tt = next((rw['t_s'] for rw in self.rows if rw['known_all_m2'] >= pct * final and rw['t_s'] > 0), None)
            L.append(f'  dat {int(pct * 100)}% dien tich luc             : ' + (f'{tt:.0f} s' if tt is not None else '-'))
        tot = 0.0
        sum_known = 0.0
        for r in self.robots:
            s = self.st[r]
            g = list(s['goals'].values())
            ok, ab, ca = g.count(4), g.count(6), g.count(5)
            stop = self.el(s['t_last_move']) if s['t_last_move'] else 0.0
            tot += s['dist']
            sum_known += s['known']
            L.append(f'--- {r} ---')
            L.append(f'  Quang duong      : {s["dist"]:.2f} m')
            L.append(f'  Thoi gian di chuyen thuc: {s["move_t"]:.0f} s   (dung han lan cuoi luc {stop:.0f} s)')
            L.append(f'  Goal             : {len(g)} tong | {ok} thanh cong | {ab} that bai | {ca} huy')
            L.append(f'  Ban do rieng     : {s["known"]:.2f} m2 ({100 * s["known"] / final:.0f}% ban do chung)' if final else '')
        L.append(f'Tong quang duong   : {tot:.2f} m')
        if final:
            L.append(f'Toc do kham pha    : {final / max(T, 1e-6) * 60:.2f} m2/phut')
            L.append(f'Hieu qua quang duong: {final / max(tot, 1e-6):.2f} m2 / m')
            L.append(f'Quet trung nhau    : {100 * (sum_known - final) / final:.0f}% '
                     f'(tong ban do rieng / ban do chung - 1; 0% = khong trung)')
        return '\n'.join(L)

    def save(self, quiet=False):
        if self.rows:
            with open(self.csv_path, 'w', newline='') as f:
                w = csv.DictWriter(f, fieldnames=list(self.rows[0].keys()))
                w.writeheader()
                w.writerows(self.rows)
        s = self.summary()
        open(self.sum_path, 'w').write(s + '\n')
        if quiet:
            return
        print('\n' + s)
        print(f'\nDa luu {self.csv_path} va {self.sum_path}')


def main():
    rclpy.init()
    n = Metrics()
    try:
        rclpy.spin(n)
    except BaseException as e:   # Ctrl+C co the ra KeyboardInterrupt HOAC RuntimeError
        print(f'\nDung ({type(e).__name__})')
    finally:
        n.save()


if __name__ == '__main__':
    main()
