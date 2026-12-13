#!/usr/bin/env python3
"""
traffic_manager.py — DIEU PHOI GIAO THONG cho nhieu robot (chay tren PC, trong container), cau hinh E.

Vai tro giong "fleet manager" trong nha may: PC nhin toan cuc, robot (Nav2 tren Jetson) tu tranh vat can cuc bo.
KHONG can sua gi tren robot: chi dung 2 tinh nang Nav2 co san:
  - /<r>/speed_limit (nav2_msgs/SpeedLimit)  -> ep robot nhuong duong cho cham / dung
  - /<r>/backup      (nav2_msgs/action/BackUp) -> lui ra khi ket doi dau

1) QUYEN UU TIEN: moi 'period' giay, du doan vi tri 2 robot trong 'horizon' giay toi
   (di theo duong /<r>/plan voi toc do hien tai tu /<r>/odom). Neu 2 du doan gan nhau < conflict_dist:
     - robot UU TIEN (con it duong hon toi dich; bang nhau -> robot dung truoc trong danh sach) di tiep
     - robot kia NHUONG: speed_limit = yield_pct % (gan nhu dung; luu y 0 = "khong gioi han" trong Nav2)
   Tra lai toc do khi het xung dot 'release_time' giay, hoac da nhuong qua 'max_yield' giay
   (phai < movement_time_allowance 15 s cua progress_checker, neu khong Nav2 bao goal that bai).
2) GO KET DOI DAU: 2 robot cach nhau < deadlock_dist va CA HAI di chuyen < 5 cm trong deadlock_time giay
   (trong khi dang co duong di) -> robot uu tien thap LUI backup_dist m (Nav2 BackUp), roi di tiep.

Ghi log su kien + khoang cach nho nhat -> /maps/traffic_<tag>.csv, tong ket -> /maps/traffic_<tag>.txt (Ctrl+C).

  python3 /maps/traffic_manager.py --ros-args -p robots:="['robot1','robot2']" -p tag:=swarm_e1
  (enable:=false -> CHI DO, khong can thiep: dung de lay so lieu doi chung "khong co traffic manager")
"""
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from nav_msgs.msg import Path, Odometry
from nav2_msgs.msg import SpeedLimit
from nav2_msgs.action import BackUp
from tf2_ros import Buffer, TransformListener


class TrafficManager(Node):
    def __init__(self):
        super().__init__('traffic_manager')
        P = self.declare_parameter
        P('robots', ['robot1', 'robot2'])
        P('map_frame', 'map')
        P('tag', 'test')
        P('enable', True)            # False = chi do (doi chung)
        P('period', 0.2)
        P('horizon', 2.5)            # du doan truoc (s)
        P('conflict_dist', 0.60)     # 2 tam robot du doan gan hon -> xung dot (m)
        P('yield_pct', 3.0)          # toc do khi nhuong (% toc do toi da); 0 = khong gioi han -> khong dung 0
        P('release_time', 1.0)       # het xung dot bao lau thi tra toc do (s)
        P('max_yield', 8.0)          # nhuong toi da (s), < movement_time_allowance (15 s)
        P('cooldown', 4.0)           # sau khi nhuong het max_yield, khong ep nhuong lai trong (s)
        P('deadlock_dist', 0.90)
        P('deadlock_time', 4.0)
        P('deadlock_move', 0.05)
        P('backup', True)
        P('backup_dist', 0.30)
        P('backup_speed', 0.08)
        P('close_dist', 0.50)        # dem so lan "gap gan" < close_dist (chi so an toan)
        g = lambda n: self.get_parameter(n).value
        self.robots = list(g('robots'))
        self.frame = g('map_frame')
        self.tag = g('tag')
        self.enable = bool(g('enable'))
        self.period = float(g('period'))
        self.horizon = float(g('horizon'))
        self.cdist = float(g('conflict_dist'))
        self.ypct = float(g('yield_pct'))
        self.release_time = float(g('release_time'))
        self.max_yield = float(g('max_yield'))
        self.cooldown = float(g('cooldown'))
        self.dl_dist = float(g('deadlock_dist'))
        self.dl_time = float(g('deadlock_time'))
        self.dl_move = float(g('deadlock_move'))
        self.do_backup = bool(g('backup'))
        self.bk_dist = float(g('backup_dist'))
        self.bk_speed = float(g('backup_speed'))
        self.close_dist = float(g('close_dist'))

        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.plan = {r: None for r in self.robots}        # (t_nhan, Nx2 array)
        self.speed = {r: 0.0 for r in self.robots}
        self.hist = {r: [] for r in self.robots}           # [(t, x, y)] de phat hien dung yen
        self.yielding = {}                                 # r -> {'since', 'last_conflict', 'for'}
        self.cool_until = {r: 0.0 for r in self.robots}
        self.backing = {r: False for r in self.robots}
        self.pub_sl, self.bk_cli = {}, {}
        for r in self.robots:
            self.create_subscription(Path, f'/{r}/plan', lambda m, r=r: self.on_plan(r, m), 10)
            self.create_subscription(Odometry, f'/{r}/odom', lambda m, r=r: self.on_odom(r, m), 20)
            self.pub_sl[r] = self.create_publisher(SpeedLimit, f'/{r}/speed_limit', 10)
            self.bk_cli[r] = ActionClient(self, BackUp, f'/{r}/backup')

        # thong ke
        self.t0 = time.monotonic()
        self.events = []                 # (t, su kien, robot, chi tiet)
        self.min_d = float('inf')
        self.n_close = 0
        self.was_close = False
        self.yield_time = {r: 0.0 for r in self.robots}
        self.n_yield = 0
        self.n_deadlock = 0
        self.n_backup = 0
        self.dlog = []                   # (t, khoang cach) moi chu ky
        self.create_timer(self.period, self.step)
        self.create_timer(1.0, self.refresh_limits)
        self.get_logger().info(
            f'Traffic manager {self.robots} | {"DIEU PHOI" if self.enable else "CHI DO (khong can thiep)"} | '
            f'xung dot < {self.cdist} m trong {self.horizon} s, nhuong {self.ypct}% toi da {self.max_yield} s, '
            f'ket doi dau < {self.dl_dist} m dung {self.dl_time} s -> lui {self.bk_dist} m')

    # ---------------- du lieu ----------------
    def now(self):
        return time.monotonic() - self.t0

    def on_plan(self, r, m):
        if m.poses:
            self.plan[r] = (self.now(), np.array([[p.pose.position.x, p.pose.position.y] for p in m.poses]))
        else:
            self.plan[r] = None

    def on_odom(self, r, m):
        self.speed[r] = abs(m.twist.twist.linear.x)

    def pose(self, r):
        try:
            t = self.tf.lookup_transform(self.frame, f'{r}/base_link', rclpy.time.Time())
            return t.transform.translation.x, t.transform.translation.y
        except Exception:
            return None

    def has_plan(self, r):
        p = self.plan[r]
        return p is not None and self.now() - p[0] < 3.0 and len(p[1]) >= 2

    def remaining(self, r, xy):
        """Chieu dai duong con lai toi dich (m); khong co duong -> 0."""
        if not self.has_plan(r):
            return 0.0
        pts = self.plan[r][1]
        i = int(np.argmin(np.hypot(*(pts - xy).T)))
        seg = np.hypot(*np.diff(pts[i:], axis=0).T)
        return float(seg.sum())

    def predict(self, r, xy, ts):
        """Vi tri du doan tai cac thoi diem ts: di theo /plan voi toc do hien tai; khong co duong -> dung yen."""
        xy = np.asarray(xy, float)
        if r in self.yielding or not self.has_plan(r):
            return np.repeat(xy[None], len(ts), axis=0)
        pts = self.plan[r][1]
        i = int(np.argmin(np.hypot(*(pts - xy).T)))
        path = np.vstack([xy, pts[i:]])
        cum = np.r_[0, np.cumsum(np.hypot(*np.diff(path, axis=0).T))]
        v = max(self.speed[r], 0.08)
        s = np.minimum(v * np.asarray(ts), cum[-1])
        return np.c_[np.interp(s, cum, path[:, 0]), np.interp(s, cum, path[:, 1])]

    # ---------------- dieu khien ----------------
    def set_limit(self, r, pct):
        m = SpeedLimit()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.frame
        m.percentage = True
        m.speed_limit = float(pct)               # 0.0 = khong gioi han (Nav2)
        self.pub_sl[r].publish(m)

    def refresh_limits(self):
        """Phat lai gioi han moi 1 s (phong khi mat goi qua WiFi)."""
        if not self.enable:
            return
        for r in self.robots:
            if r in self.yielding and not self.backing[r]:
                self.set_limit(r, self.ypct)

    def start_yield(self, r, other, d):
        self.yielding[r] = {'since': self.now(), 'last_conflict': self.now(), 'for': other}
        self.n_yield += 1
        self.event('nhuong', r, f'cho {other}, du doan cach {d:.2f} m')
        if self.enable:
            self.set_limit(r, self.ypct)

    def stop_yield(self, r, why):
        y = self.yielding.pop(r, None)
        if y is None:
            return
        self.yield_time[r] += self.now() - y['since']
        self.event('tra toc do', r, f'{why}, da nhuong {self.now() - y["since"]:.1f} s')
        if self.enable:
            self.set_limit(r, 0.0)

    def event(self, what, r, detail):
        self.events.append((self.now(), what, r, detail))
        self.get_logger().info(f'[{r}] {what}: {detail}')

    def backup(self, r):
        cli = self.bk_cli[r]
        if not cli.server_is_ready():
            self.event('lui that bai', r, 'action backup chua san sang')
            return
        g = BackUp.Goal()
        g.target.x = self.bk_dist
        g.speed = self.bk_speed
        g.time_allowance = Duration(seconds=10).to_msg()
        self.backing[r] = True
        self.n_backup += 1
        self.event('lui', r, f'{self.bk_dist} m de go ket')
        # trong luc lui: ep DWB gan dung han (0.5%) de lenh cua controller khong chen lenh lui
        self.set_limit(r, 0.5)
        fut = cli.send_goal_async(g)
        fut.add_done_callback(lambda f, r=r: self.on_bk_accept(f, r))

    def on_bk_accept(self, fut, r):
        h = fut.result()
        if not h.accepted:
            self.backing[r] = False
            self.event('lui that bai', r, 'bi tu choi')
            return
        h.get_result_async().add_done_callback(lambda f, r=r: self.on_bk_done(f, r))

    def on_bk_done(self, fut, r):
        self.backing[r] = False
        self.event('lui xong', r, f'status {fut.result().status}')
        if r not in self.yielding:
            self.set_limit(r, 0.0)

    # ---------------- vong chinh ----------------
    def step(self):
        t = self.now()
        P = {r: self.pose(r) for r in self.robots}
        for r, p in P.items():
            if p is not None:
                h = self.hist[r]
                h.append((t, p[0], p[1]))
                while h and t - h[0][0] > self.dl_time + 1.0:
                    h.pop(0)
        ts = np.arange(0.0, self.horizon + 1e-6, 0.25)
        conflict_pairs = set()
        for i, a in enumerate(self.robots):
            for b in self.robots[i + 1:]:
                pa, pb = P[a], P[b]
                if pa is None or pb is None:
                    continue
                d_now = math.hypot(pa[0] - pb[0], pa[1] - pb[1])
                self.min_d = min(self.min_d, d_now)
                self.dlog.append((t, d_now))
                close = d_now < self.close_dist
                if close and not self.was_close:
                    self.n_close += 1
                    self.event('gap gan', f'{a}-{b}', f'{d_now:.2f} m')
                self.was_close = close

                # 1) du doan xung dot
                fa, fb = self.predict(a, pa, ts), self.predict(b, pb, ts)
                dmin = float(np.min(np.hypot(*(fa - fb).T)))
                if dmin < self.cdist and self.has_plan(a) and self.has_plan(b):
                    conflict_pairs.add((a, b))
                    # chi ep nhuong khi CA HAI dang di (robot dung yen la vat can binh thuong, Nav2 tu tranh)
                    if (a not in self.yielding and b not in self.yielding
                            and self.has_plan(a) and self.has_plan(b)):
                        ra, rb = self.remaining(a, pa), self.remaining(b, pb)
                        # uu tien: robot con it duong hon (qua nhanh hon); gan bang nhau -> robot dung truoc
                        loser = b if (abs(ra - rb) < 0.2 or ra < rb) else a
                        if t >= self.cool_until[loser]:
                            self.start_yield(loser, a if loser == b else b, dmin)
                    for r in (a, b):
                        if r in self.yielding:
                            self.yielding[r]['last_conflict'] = t

                # 2) ket doi dau
                if (d_now < self.dl_dist and self.has_plan(a) and self.has_plan(b)
                        and self.still(a, t) and self.still(b, t)
                        and not self.backing[a] and not self.backing[b]):
                    self.n_deadlock += 1
                    ra, rb = self.remaining(a, pa), self.remaining(b, pb)
                    loser = b if ra <= rb else a
                    self.event('ket doi dau', f'{a}-{b}', f'cach {d_now:.2f} m, {loser} lui')
                    self.stop_yield(a, 'ket doi dau')
                    self.stop_yield(b, 'ket doi dau')
                    if self.enable and self.do_backup:
                        self.backup(loser)
                    self.hist[a].clear()
                    self.hist[b].clear()

        # tra toc do
        for r, y in list(self.yielding.items()):
            if t - y['last_conflict'] > self.release_time:
                self.stop_yield(r, 'het xung dot')
            elif t - y['since'] > self.max_yield:
                self.cool_until[r] = t + self.cooldown
                self.stop_yield(r, f'qua {self.max_yield:.0f} s')

    def still(self, r, t):
        h = self.hist[r]
        if not h or t - h[0][0] < self.dl_time:
            return False
        old = [p for p in h if t - p[0] >= self.dl_time]
        if not old:
            return False
        _, x0, y0 = old[-1]
        _, x1, y1 = h[-1]
        return math.hypot(x1 - x0, y1 - y0) < self.dl_move

    # ---------------- tong ket ----------------
    def summary(self):
        for r in list(self.yielding):
            self.stop_yield(r, 'ket thuc')
        T = self.now()
        d = np.array([x[1] for x in self.dlog]) if self.dlog else np.array([np.nan])
        txt = (f'=== TRAFFIC [{self.tag}] {"dieu phoi" if self.enable else "chi do"} ===\n'
               f'thoi gian {T:.0f} s\n'
               f'khoang cach 2 robot: nho nhat {self.min_d:.2f} m, p5 {np.nanpercentile(d, 5):.2f} m\n'
               f'so lan gap gan < {self.close_dist} m: {self.n_close}\n'
               f'so lan nhuong: {self.n_yield} | tong thoi gian nhuong: '
               + ', '.join(f'{r} {v:.1f} s' for r, v in self.yield_time.items()) + '\n'
               f'so lan ket doi dau: {self.n_deadlock} | so lan lui: {self.n_backup}\n')
        print(txt)
        base = f'/maps/traffic_{self.tag}'
        with open(base + '.csv', 'w') as f:
            f.write('t_s,su_kien,robot,chi_tiet\n')
            for e in self.events:
                f.write(f'{e[0]:.2f},{e[1]},{e[2]},"{e[3]}"\n')
        with open(base + '_dist.csv', 'w') as f:
            f.write('t_s,khoang_cach_m\n')
            for t, x in self.dlog:
                f.write(f'{t:.2f},{x:.3f}\n')
        open(base + '.txt', 'w').write(txt)
        print(f'Da luu {base}.txt, {base}.csv, {base}_dist.csv')


def main():
    rclpy.init()
    n = TrafficManager()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.summary()


if __name__ == '__main__':
    main()
