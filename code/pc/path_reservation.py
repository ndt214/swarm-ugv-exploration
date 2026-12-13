#!/usr/bin/env python3
"""
path_reservation.py — "DAT CHO DUONG DI" giua cac robot (chay tren PC, trong container). Cai tien 3.

Moi 0.5 s, voi moi robot B: lay doan ~reserve_len m SAP TOI tren duong di (/<A>/plan) cua MOI robot A khac,
ve thanh 1 dai rong reserve_width m vao mat na (OccupancyGrid, frame map, gia tri reserve_value 0..100)
-> /<B>/reserve_mask. Nav2 cua B doc mat na qua KeepoutFilter (global costmap) -> planner NavFn cua B
thay dai do la vung "dat" (chi phi cao, KHONG cam han) -> chu dong chon duong khac ngay tu dau,
thay vi di thang roi moi tranh khi lidar thay robot A.

  - Mat na thay MOI lan gui (khong de lai vet cu, khac voi them diem vao obstacle_layer).
  - Bo vung quanh chinh robot B (exclude_radius) de B khong bi "ket" trong vung dat cua A.
  - reserve_value 70 -> cost ~178 (< 253 inscribed): dat nhung van di qua duoc neu khong con duong khac.

Can trong nav2_params.yaml (global_costmap):
    filters: ["reserve_filter"]
    reserve_filter:
      plugin: "nav2_costmap_2d::KeepoutFilter"
      enabled: True
      filter_info_topic: "reserve_filter_info"     # launch tu doi thanh /<robot>/reserve_filter_info
Khong chay node nay -> filter khong nhan mat na -> Nav2 chay nhu cu.

  python3 /maps/path_reservation.py --ros-args -p robots:="['robot1','robot2']"
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Path, OccupancyGrid
from nav2_msgs.msg import CostmapFilterInfo
from tf2_ros import Buffer, TransformListener


class PathReservation(Node):
    def __init__(self):
        super().__init__('path_reservation')
        P = self.declare_parameter
        P('robots', ['robot1', 'robot2'])
        P('map_frame', 'map')
        P('period', 0.5)
        P('reserve_len', 1.2)        # m dat truoc tren duong cua robot khac
        P('reserve_width', 0.25)     # nua be rong dai dat (m), ~ nua chieu rong xe + du phong
        P('reserve_value', 70)       # 0..100 trong mat na (100 = cam han)
        P('exclude_radius', 0.45)    # bo vung quanh chinh robot nhan mat na (m)
        P('resolution', 0.05)
        P('plan_max_age', 3.0)       # bo duong cu hon (s)
        g = lambda n: self.get_parameter(n).value
        self.robots = list(g('robots'))
        self.frame = g('map_frame')
        self.period = float(g('period'))
        self.rlen = float(g('reserve_len'))
        self.rw = float(g('reserve_width'))
        self.rval = int(g('reserve_value'))
        self.excl = float(g('exclude_radius'))
        self.res = float(g('resolution'))
        self.max_age = float(g('plan_max_age'))

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.plan = {r: None for r in self.robots}
        self.pub_mask, self.pub_info = {}, {}
        for r in self.robots:
            self.create_subscription(Path, f'/{r}/plan', lambda m, r=r: self.on_plan(r, m), 10)
            self.pub_mask[r] = self.create_publisher(OccupancyGrid, f'/{r}/reserve_mask', latched)
            self.pub_info[r] = self.create_publisher(CostmapFilterInfo, f'/{r}/reserve_filter_info', latched)
        self.n_cells = {r: 0 for r in self.robots}
        self.publish_info()
        self.create_timer(5.0, self.publish_info)
        self.create_timer(self.period, self.step)
        self.create_timer(10.0, self.report)
        self.get_logger().info(f'Dat cho duong di {self.robots}: {self.rlen} m phia truoc, rong +-{self.rw} m, '
                               f'gia tri {self.rval}/100 -> /<robot>/reserve_mask (KeepoutFilter)')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_plan(self, r, m):
        pts = np.array([[p.pose.position.x, p.pose.position.y] for p in m.poses]) if m.poses else None
        self.plan[r] = (self.now(), pts)

    def pose(self, r):
        try:
            t = self.tf.lookup_transform(self.frame, f'{r}/base_link', rclpy.time.Time())
            return np.array([t.transform.translation.x, t.transform.translation.y])
        except Exception:
            return None

    def publish_info(self):
        for r in self.robots:
            m = CostmapFilterInfo()
            m.header.frame_id = self.frame
            m.header.stamp = self.get_clock().now().to_msg()
            m.type = 0                        # keepout
            m.filter_mask_topic = f'/{r}/reserve_mask'
            m.base = 0.0
            m.multiplier = 1.0
            self.pub_info[r].publish(m)

    def ahead(self, r, xy):
        """Doan duong reserve_len m phia truoc robot r (tu diem gan robot nhat), lay mau 0.05 m."""
        p = self.plan[r]
        if p is None or p[1] is None or len(p[1]) < 2 or self.now() - p[0] > self.max_age:
            return None
        pts = p[1]
        i = int(np.argmin(np.hypot(*(pts - xy).T)))
        path = np.vstack([xy, pts[i:]])
        cum = np.r_[0, np.cumsum(np.hypot(*np.diff(path, axis=0).T))]
        s = np.arange(0.0, min(self.rlen, cum[-1]) + 1e-6, self.res)
        return np.c_[np.interp(s, cum, path[:, 0]), np.interp(s, cum, path[:, 1])]

    def step(self):
        poses = {r: self.pose(r) for r in self.robots}
        segs = {r: (self.ahead(r, poses[r]) if poses[r] is not None else None) for r in self.robots}
        for b in self.robots:
            pts = [segs[a] for a in self.robots if a != b and segs[a] is not None]
            pb = poses[b]
            self.pub_mask[b].publish(self.make_mask(pts, pb, b))

    def make_mask(self, segs, pb, b):
        res, w = self.res, self.rw
        m = OccupancyGrid()
        m.header.frame_id = self.frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = res
        m.info.origin.orientation.w = 1.0
        if not segs:
            # mat na rong (1 o, gia tri 0) -> khong anh huong costmap
            c = pb if pb is not None else np.zeros(2)
            m.info.width = m.info.height = 1
            m.info.origin.position.x, m.info.origin.position.y = float(c[0]), float(c[1])
            m.data = [0]
            self.n_cells[b] = 0
            return m
        allp = np.vstack(segs)
        lo = np.floor((allp.min(0) - w - res) / res) * res
        hi = np.ceil((allp.max(0) + w + res) / res) * res
        W, H = int(round((hi[0] - lo[0]) / res)), int(round((hi[1] - lo[1]) / res))
        xs = lo[0] + (np.arange(W) + 0.5) * res
        ys = lo[1] + (np.arange(H) + 0.5) * res
        X, Y = np.meshgrid(xs, ys)
        cells = np.c_[X.ravel(), Y.ravel()]
        d = np.full(len(cells), np.inf)
        for p in allp:                                  # khoang cach toi duong da lay mau 0.05 m
            d = np.minimum(d, np.hypot(cells[:, 0] - p[0], cells[:, 1] - p[1]))
        grid = np.where(d <= w, self.rval, 0)
        if pb is not None:
            grid[np.hypot(cells[:, 0] - pb[0], cells[:, 1] - pb[1]) < self.excl] = 0
        m.info.width, m.info.height = W, H
        m.info.origin.position.x, m.info.origin.position.y = float(lo[0]), float(lo[1])
        m.data = grid.astype(np.int8).tolist()
        self.n_cells[b] = int((grid > 0).sum())
        return m

    def report(self):
        self.get_logger().info('10 s: o dat cho ' + ', '.join(f'{r}: {n}' for r, n in self.n_cells.items()))


def main():
    rclpy.init()
    rclpy.spin(PathReservation())


if __name__ == '__main__':
    main()
