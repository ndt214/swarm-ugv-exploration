#!/usr/bin/env python3
"""
merge_maps.py — GHEP ban do cua nhieu robot thanh 1 ban do chung /map (frame 'map').

Moi robot co 1 slam_toolbox rieng -> /<robot>/map trong frame <robot>/map.
Node nay TU PHAT TF map -> <robot>/map (dang static, /tf_static):
  - gia tri ban dau = vi tri xuat phat (tham so 'poses' = [x1,y1,yaw1, x2,y2,yaw2, ...], do bang thuoc)
  - refine:=true -> moi 'refine_period' giay, can ban do robot 2.. vao ban do robot 1 bang ICP va chinh dan
    TF (moi lan toi da 5 cm / 1.5 do, chi khi du diem trung) -> het tuong kep do do thuoc lech vai chuc cm.

Quy tac ghep tung o: co robot nao thay VAT CAN -> vat can (100); khong, co robot nao thay TRONG -> trong (0);
con lai -> chua biet (-1).

Chay (PC, trong container; thuong duoc swarm_pc.launch.py goi):
  python3 /maps/merge_maps.py --ros-args -p robots:="['robot1','robot2']" -p poses:="[0.0,0.0,0.0, 0.0,1.535,0.0]"
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import TransformStamped
from scipy.spatial import cKDTree
from tf2_ros import StaticTransformBroadcaster


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class MergeMaps(Node):
    def __init__(self):
        super().__init__('merge_maps')
        self.declare_parameter('robots', ['robot1', 'robot2'])
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('resolution', 0.05)
        self.declare_parameter('period', 1.0)
        self.declare_parameter('poses', [0.0, 0.0, 0.0, 0.0, 1.0, 0.0])
        self.declare_parameter('refine', True)
        self.declare_parameter('refine_period', 5.0)
        self.declare_parameter('min_inlier', 0.6)
        self.robots = list(self.get_parameter('robots').value)
        pv = list(self.get_parameter('poses').value)
        if len(pv) != 3 * len(self.robots):
            raise SystemExit(f'poses can {3 * len(self.robots)} so (x,y,yaw moi robot), dang co {len(pv)}')
        self.pose = {r: np.array(pv[3 * i:3 * i + 3], float) for i, r in enumerate(self.robots)}
        self.refine = bool(self.get_parameter('refine').value)
        self.min_inl = float(self.get_parameter('min_inlier').value)
        self.frame = self.get_parameter('map_frame').value
        self.res = float(self.get_parameter('resolution').value)

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.maps = {}
        for r in self.robots:
            self.create_subscription(OccupancyGrid, f'/{r}/map',
                                     lambda m, r=r: self.maps.__setitem__(r, m), qos)
        self.pub = self.create_publisher(OccupancyGrid, '/map', qos)
        # TF map -> <robot>/map phat dang STATIC (/tf_static): khong phu thuoc thoi gian -> Nav2/costmap
        # khong bi loi 'Unable to transform' / 'earlier than all the data' khi node nay ban tinh ICP
        # hoac dong ho robot lech PC. Phat lai moi khi ICP chinh pose (va moi 5 s cho chac).
        self.tfb = StaticTransformBroadcaster(self)
        self.publish_tf()
        self.create_timer(5.0, self.publish_tf)
        self.create_timer(float(self.get_parameter('period').value), self.step)
        if self.refine and len(self.robots) > 1:
            self.create_timer(float(self.get_parameter('refine_period').value), self.refine_step)
        self.get_logger().info(f'Ghep ban do {self.robots} -> /map (frame {self.frame})')

    def pose_of(self, r):
        """TF map -> <r>/map : (tx, ty, yaw)"""
        return tuple(self.pose[r])

    def publish_tf(self):
        now = self.get_clock().now().to_msg()
        out = []
        for r in self.robots:
            x, y, th = self.pose[r]
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id, t.child_frame_id = self.frame, f'{r}/map'
            t.transform.translation.x, t.transform.translation.y = float(x), float(y)
            t.transform.rotation.z, t.transform.rotation.w = math.sin(th / 2), math.cos(th / 2)
            out.append(t)
        self.tfb.sendTransform(out)

    @staticmethod
    def occ_points(m):
        """O vat can cua ban do m, toa do trong frame cua chinh ban do do."""
        g = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
        rc = np.argwhere(g >= 65)
        o = m.info.origin
        oyaw = yaw_of(o.orientation)
        u = (rc[:, 1] + 0.5) * m.info.resolution
        v = (rc[:, 0] + 0.5) * m.info.resolution
        c, s = math.cos(oyaw), math.sin(oyaw)
        return np.c_[o.position.x + c * u - s * v, o.position.y + s * u + c * v]

    def refine_step(self):
        """Can ban do robot k (k >= 2) vao ban do robot 1 bang ICP, chinh dan pose[k]."""
        r0 = self.robots[0]
        if r0 not in self.maps:
            return
        x0, y0, t0 = self.pose[r0]
        P0 = self.occ_points(self.maps[r0])
        if len(P0) < 150:
            return
        c0, s0 = math.cos(t0), math.sin(t0)
        ref = P0 @ np.array([[c0, -s0], [s0, c0]]).T + [x0, y0]
        tree = cKDTree(ref)
        for r in self.robots[1:]:
            if r not in self.maps:
                continue
            src = self.occ_points(self.maps[r])
            if len(src) < 150:
                continue
            x, y, th = self.pose[r]
            R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
            t = np.array([x, y])
            for cut in (0.30,) * 4 + (0.20,) * 4 + (0.12,) * 12:
                q = src @ R.T + t
                d, idx = tree.query(q)
                m = d < cut
                if m.sum() < 100:
                    break
                A, B = src[m], ref[idx[m]]
                ca, cb = A.mean(0), B.mean(0)
                U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
                D = np.diag([1, np.sign(np.linalg.det(Vt.T @ U.T))])
                R = Vt.T @ D @ U.T
                t = cb - R @ ca
            # ICP diem-diem de ket o luoi 5 cm -> do tim them quanh nghiem (+-5 cm, +-1.5 do)
            nth = math.atan2(R[1, 0], R[0, 0])
            best = None
            for a in np.radians(np.arange(-1.5, 1.51, 0.25)):
                Ra = np.array([[math.cos(nth + a), -math.sin(nth + a)], [math.sin(nth + a), math.cos(nth + a)]])
                base = src @ Ra.T
                for ex in np.arange(-0.05, 0.051, 0.01):
                    for ey in np.arange(-0.05, 0.051, 0.01):
                        dd, _ = tree.query(base + t + [ex, ey])
                        sc = np.minimum(dd, 0.10).mean()
                        if best is None or sc < best[0]:
                            best = (sc, nth + a, t + [ex, ey])
            _, nth, t = best
            R = np.array([[math.cos(nth), -math.sin(nth)], [math.sin(nth), math.cos(nth)]])
            d, _ = tree.query(src @ R.T + t)
            inl = float((d < 0.10).mean())
            dx, dy = t[0] - x, t[1] - y
            dth = (nth - th + math.pi) % (2 * math.pi) - math.pi
            if inl < self.min_inl or math.hypot(dx, dy) > 0.6 or abs(dth) > math.radians(15):
                self.get_logger().info(f'{r}: ICP chua tin cay (trung {100 * inl:.0f}%, '
                                       f'lech {100 * math.hypot(dx, dy):.0f} cm / {math.degrees(dth):.1f} do) -> giu nguyen',
                                       throttle_duration_sec=15.0)
                continue
            k = min(1.0, 0.05 / max(math.hypot(dx, dy), 1e-9), math.radians(1.5) / max(abs(dth), 1e-9))
            self.pose[r] = np.array([x + k * dx, y + k * dy, th + k * dth])
            self.publish_tf()
            if math.hypot(dx, dy) > 0.01 or abs(dth) > math.radians(0.3):
                px, py, pth = self.pose[r]
                self.get_logger().info(f'{r}: chinh TF -> x={px:.3f} y={py:.3f} yaw={math.degrees(pth):.2f} do '
                                       f'(trung {100 * inl:.0f}%, con lech {100 * math.hypot(dx, dy) * (1 - k):.1f} cm)')

    def step(self):
        parts = []
        for r in self.robots:
            m = self.maps.get(r)
            p = self.pose_of(r)
            if m is None:
                self.get_logger().warn(f'{r}: chua co /{r}/map', throttle_duration_sec=10.0)
                continue
            # pose cua ban do con trong he map = TF(map->r/map) * origin(r/map->grid)
            tx, ty, th = p
            o = m.info.origin
            oyaw = yaw_of(o.orientation)
            c, s = math.cos(th), math.sin(th)
            gx = tx + c * o.position.x - s * o.position.y
            gy = ty + s * o.position.x + c * o.position.y
            grid = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
            parts.append((grid, m.info.resolution, gx, gy, th + oyaw))
        if not parts:
            return

        # khung bao chung
        pts = []
        for g, res, gx, gy, gth in parts:
            h, w = g.shape
            c, s = math.cos(gth), math.sin(gth)
            for u, v in ((0, 0), (w * res, 0), (0, h * res), (w * res, h * res)):
                pts.append((gx + c * u - s * v, gy + s * u + c * v))
        pts = np.array(pts)
        res = self.res
        x0, y0 = np.floor(pts.min(0) / res) * res
        x1, y1 = np.ceil(pts.max(0) / res) * res
        W, H = int(round((x1 - x0) / res)), int(round((y1 - y0) / res))
        xs = x0 + (np.arange(W) + 0.5) * res
        ys = y0 + (np.arange(H) + 0.5) * res
        X, Y = np.meshgrid(xs, ys)

        occ = np.zeros((H, W), bool)
        free = np.zeros((H, W), bool)
        for g, gres, gx, gy, gth in parts:
            c, s = math.cos(gth), math.sin(gth)
            dx, dy = X - gx, Y - gy
            u = (c * dx + s * dy) / gres          # toa do o trong ban do con
            v = (-s * dx + c * dy) / gres
            iu, iv = np.floor(u).astype(int), np.floor(v).astype(int)
            h, w = g.shape
            inside = (iu >= 0) & (iu < w) & (iv >= 0) & (iv < h)
            val = np.full((H, W), -1, np.int16)
            val[inside] = g[iv[inside], iu[inside]]
            occ |= val >= 65
            free |= (val >= 0) & (val < 25)

        out = np.full((H, W), -1, np.int8)
        out[free] = 0
        out[occ] = 100

        msg = OccupancyGrid()
        msg.header.frame_id = self.frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = res
        msg.info.width, msg.info.height = W, H
        msg.info.origin.position.x, msg.info.origin.position.y = float(x0), float(y0)
        msg.info.origin.orientation.w = 1.0
        msg.data = out.ravel().tolist()
        self.pub.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(MergeMaps())


if __name__ == '__main__':
    main()
