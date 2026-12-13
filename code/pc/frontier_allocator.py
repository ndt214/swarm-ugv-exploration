import math
import numpy as np
from scipy import ndimage
from scipy.optimize import linear_sum_assignment

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid, Path
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from nav2_msgs.srv import ClearEntireCostmap
from tf2_ros import Buffer, TransformListener

# 25/11/2026: them 'min_hole' — lap cac LO unknown nho nam giua cac tia lidar.
# Ban 2 (25/11): diem dai dien chon trong cac o cach robot > 0.5 m; log chan doan.
# Ban 3 (25/11): goal_timeout huy goal bi ket; log robot dang di toi dau.
# 26/11: split_size, return_home, cho 2 s truoc khi ve, goal_sep.
# Ban 5 (07/12/2026) — CHIA VIEC CO TINH DEN GIAO THONG (cai tien 4):
#   - path_cost: chi phi = CHIEU DAI DUONG DI THAT (goi /<r>/compute_path_to_pose cua Nav2, NavFn) thay cho
#     khoang cach duong thang; chi tinh cho k_cand frontier gan nhat moi robot (giam tai), ket qua duoc nho
#     (cache) path_fresh s; frontier ma planner khong tim duoc duong -> chi phi rat lon.
#   - cross_penalty: cong them (m) neu duong toi frontier CAT duong cua robot kia (duong dang di /<k>/plan,
#     hoac duong du kien neu ca 2 cung dang ranh). 2 robot cung ranh -> xet moi cap (j1, j2) chinh xac
#     (= Hungarian + so hang phat theo cap); > 2 robot ranh -> Hungarian, chi phat theo duong robot dang di.
#   - Log moi lan giao viec: duong that / duong thang, co cat duong khong; dem so lan con phai giao duong cat.
# Ban 4c (01/12): diem ve nha = vi tri robot luc bat dau chay script (khong dung goc <r>/map = goc odom).
# Ban 4b (01/12): ve nha: cach diem xuat phat < home_tol (0.30 m) = da ve (khong bat Nav2 xoay/loay hoay);
#   home_yaw False = giu huong hien tai (khong xoay tai cho sat tuong). stall_time mac dinh 60 s.
# Ban 4 (01/12/2026) — sua "doan cuoi rat cham, khong ve nha":
#   - clearance (0.20 m): chi chon diem frontier cach vat can >= clearance. Frontier sat tuong / trong khe
#     hep / sau vat can (vung robot khong bao gio nhin thay duoc) truoc day van duoc chon -> robot cham cham
#     len sat tuong, goal timeout, roi lai chon frontier ben canh -> keo dai hang phut.
#   - max_visits (1): toi 1 frontier 1 lan ma no van con -> bo qua (truoc: 2 lan).
#   - DIEU KIEN DUNG theo dien tich: neu dien tich ban do da biet khong tang them > stall_gain (0.2 m2)
#     trong stall_time (ban 4: 30 s; ban 4b: 60 s) -> coi nhu kham pha xong: huy cac goal, bao 'Ket thuc kham pha', ve nha.
#     (truoc: chi dung khi HET HAN frontier -> co frontier nho lien tuc xuat hien thi khong bao gio ve).


class FrontierAllocator(Node):
    def __init__(self):
        super().__init__('frontier_allocator')
        self.declare_parameter('robots', [''])          # [''] = 1 robot không namespace
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('min_frontier_size', 8)
        self.declare_parameter('min_hole', 30)          # lo unknown < 30 o (0.075 m2) coi nhu da biet
        self.declare_parameter('gain_weight', 0.05)
        self.declare_parameter('period', 3.0)
        self.declare_parameter('split_size', 40)       # cum frontier > 40 o (~2 m) -> chia nho
        self.declare_parameter('goal_sep', 0.6)        # frontier phai cach goal robot khac > goal_sep (m)
        self.declare_parameter('return_home', True)    # kham pha xong -> moi robot ve vi tri xuat phat
        self.declare_parameter('goal_timeout', 60.0)   # goal qua lau -> huy, bo qua
        self.declare_parameter('clearance', 0.20)      # diem frontier phai cach vat can >= clearance (m); 0 = tat
        self.declare_parameter('max_visits', 1)        # toi 1 frontier bao nhieu lan ma van con thi bo qua
        self.declare_parameter('stall_time', 60.0)     # dien tich khong tang trong stall_time (s) -> xong; 0 = tat
        self.declare_parameter('stall_gain', 0.20)     # "tang" = tang > stall_gain (m2)
        self.declare_parameter('home_tol', 0.30)       # cach vi tri xuat phat < home_tol (m) = da ve toi
        self.declare_parameter('home_yaw', False)      # True = ve dung huong luc xuat phat; False = giu huong hien tai
        self.declare_parameter('path_cost', True)      # chi phi = chieu dai duong di that (ComputePathToPose)
        self.declare_parameter('k_cand', 4)            # so frontier gan nhat moi robot duoc tinh duong that
        self.declare_parameter('path_fresh', 8.0)      # nho ket qua duong (s); robot di > 0.3 m -> tinh lai
        self.declare_parameter('path_wait', 1)         # so chu ky toi da cho ket qua duong truoc khi giao viec
        self.declare_parameter('cross_penalty', 2.0)   # phat (m) neu duong cat duong robot kia; 0 = tat

        self.robots = self.get_parameter('robots').value
        self.map_frame = self.get_parameter('map_frame').value
        self.min_size = self.get_parameter('min_frontier_size').value
        self.min_hole = self.get_parameter('min_hole').value
        self.w_gain = self.get_parameter('gain_weight').value
        self.goal_timeout = float(self.get_parameter('goal_timeout').value)
        self.goal_sep = float(self.get_parameter('goal_sep').value)
        self.split_size = int(self.get_parameter('split_size').value)
        self.return_home = bool(self.get_parameter('return_home').value)
        self.clearance = float(self.get_parameter('clearance').value)
        self.max_visits = int(self.get_parameter('max_visits').value)
        self.stall_time = float(self.get_parameter('stall_time').value)
        self.stall_gain = float(self.get_parameter('stall_gain').value)
        self.home_tol = float(self.get_parameter('home_tol').value)
        self.home_yaw = bool(self.get_parameter('home_yaw').value)
        self.path_cost = bool(self.get_parameter('path_cost').value)
        self.k_cand = int(self.get_parameter('k_cand').value)
        self.path_fresh = float(self.get_parameter('path_fresh').value)
        self.path_wait = int(self.get_parameter('path_wait').value)
        self.cross_pen = float(self.get_parameter('cross_penalty').value)
        self.pcache = {}             # (r, fx, fy) -> dict(t, frm, L, pts)
        self.pending = set()
        self.wait_count = 0
        self.cur_plan = {}           # r -> (t, pts) duong robot dang di (/<r>/plan)
        self.stats = dict(assign=0, assign_cross=0, path_ok=0, path_fail=0)
        self.homing = None               # None = dang kham pha; dict r -> trang thai khi dang ve
        self.goal_t = {}
        self.handles = {}
        self.t_start = None              # luc gui goal dau tien
        self.best_area = 0.0             # dien tich da biet lon nhat tinh tu lan tang gan nhat
        self.t_gain = None               # luc dien tich tang lan gan nhat

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map = None
        self.create_subscription(OccupancyGrid, 'map', self.map_cb, qos)

        self.tf_buf = Buffer()
        self.tf_lis = TransformListener(self.tf_buf, self)

        self.nav_clients = {}
        self.busy = {}
        for r in self.robots:
            ns = f'/{r}' if r else ''
            self.nav_clients[r] = ActionClient(self, NavigateToPose, f'{ns}/navigate_to_pose')
            self.busy[r] = None
        self.plan_clients = {}
        for r in self.robots:
            ns = f'/{r}' if r else ''
            self.plan_clients[r] = ActionClient(self, ComputePathToPose, f'{ns}/compute_path_to_pose')
            self.create_subscription(Path, f'{ns}/plan', lambda m, r=r: self.on_plan(r, m), 10)
        self.blacklist = []
        self.start = {}              # vi tri robot luc frontier_allocator bat dau (= diem ve nha)
        self.reached = {}            # so lan da toi tung diem (lam tron 0.5 m)

        self.get_logger().info(f'Frontier ban 5: robots={self.robots}, chi phi='
                               f'{"duong that (NavFn)" if self.path_cost else "duong thang"}, '
                               f'phat cat duong {self.cross_pen} m, clearance={self.clearance} m, '
                               f'max_visits={self.max_visits}, dung khi dien tich khong tang '
                               f'>{self.stall_gain} m2 trong {self.stall_time:.0f} s')
        self.create_timer(self.get_parameter('period').value, self.step)

    def map_cb(self, msg):
        self.map = msg

    def known_area(self):
        m = self.map
        g = np.asarray(m.data, dtype=np.int8)
        return float((g >= 0).sum()) * m.info.resolution ** 2

    def find_frontiers(self):
        m = self.map
        w, h, res = m.info.width, m.info.height, m.info.resolution
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        grid = np.array(m.data, dtype=np.int8).reshape(h, w)

        free = grid == 0
        unknown = grid == -1
        if self.min_hole > 0:
            lab_u, nu = ndimage.label(unknown)
            if nu:
                sizes = ndimage.sum(unknown, lab_u, np.arange(1, nu + 1))
                small = np.isin(lab_u, np.nonzero(sizes < self.min_hole)[0] + 1)
                unknown &= ~small
                free |= small
        unknown_nb = ndimage.binary_dilation(unknown, structure=np.ones((3, 3)))
        frontier = free & unknown_nb
        # khoang cach tu moi o toi vat can gan nhat (m)
        if self.clearance > 0:
            dist = ndimage.distance_transform_edt(grid < 65) * res
        else:
            dist = None

        labels, n = ndimage.label(frontier, structure=np.ones((3, 3)))
        result = []                      # moi cum: (o dung duoc (k,2), kich thuoc cum)
        self.n_tight = 0                 # so cum bi bo vi qua sat vat can
        for i in range(1, n + 1):
            cells = np.argwhere(labels == i)
            if len(cells) < self.min_size:
                continue
            xy = np.c_[ox + (cells[:, 1] + 0.5) * res, oy + (cells[:, 0] + 0.5) * res]
            ok = dist[cells[:, 0], cells[:, 1]] >= self.clearance if dist is not None else np.ones(len(xy), bool)
            k = int(math.ceil(len(xy) / self.split_size)) if self.split_size > 0 else 1
            if k <= 1:
                parts = [(xy, ok)]
            else:
                cent = xy[np.linspace(0, len(xy) - 1, k).astype(int)]
                for _ in range(10):
                    lab = np.argmin(((xy[:, None, :] - cent[None]) ** 2).sum(-1), axis=1)
                    cent = np.array([xy[lab == j].mean(0) if (lab == j).any() else cent[j] for j in range(k)])
                parts = [(xy[lab == j], ok[lab == j]) for j in range(k)]
            for pxy, pok in parts:
                if len(pxy) < self.min_size:
                    continue
                if not pok.any():
                    self.n_tight += 1
                    continue
                result.append((pxy[pok], len(pxy)))
        return result

    def pick_point(self, xy, robots_xy):
        """Diem dai dien: o gan TAM cum nhat trong cac o cach moi robot > 0.5 m va khong bi blacklist."""
        ok = np.ones(len(xy), bool)
        for rx, ry in robots_xy:
            ok &= np.hypot(xy[:, 0] - rx, xy[:, 1] - ry) > 0.5
        for bx, by in self.blacklist:
            ok &= np.hypot(xy[:, 0] - bx, xy[:, 1] - by) > 0.5
        if not ok.any():
            return None
        c = xy.mean(axis=0)
        cand = xy[ok]
        p = cand[np.argmin(np.sum((cand - c) ** 2, axis=1))]
        return float(p[0]), float(p[1])

    def robot_xy(self, r):
        base = f'{r}/base_link' if r else 'base_link'
        try:
            t = self.tf_buf.lookup_transform(self.map_frame, base, rclpy.time.Time())
            return t.transform.translation.x, t.transform.translation.y
        except Exception:
            return None

    def robot_pose(self, r):
        base = f'{r}/base_link' if r else 'base_link'
        try:
            t = self.tf_buf.lookup_transform(self.map_frame, base, rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        return t.transform.translation.x, t.transform.translation.y, q.z, q.w

    def home_dist(self, r):
        hp, rp = self.home_pose(r), self.robot_pose(r)
        if hp is None or rp is None:
            return None
        return math.hypot(hp[0] - rp[0], hp[1] - rp[1])

    def finish(self, why):
        """Ket thuc kham pha: huy cac goal dang di, roi ve nha (neu bat)."""
        self.get_logger().info(f'Hết frontier — khám phá xong ({why}).')
        st = self.stats
        self.get_logger().info(f"Thong ke chia viec: {st['assign']} lan giao, {st['assign_cross']} lan con cat duong | "
                               f"tinh duong: {st['path_ok']} ok, {st['path_fail']} that bai")
        for r, g in self.busy.items():
            h = self.handles.get(r)
            if g is not None and h is not None:
                h.cancel_goal_async()
            self.busy[r] = None
        self.homing = {}
        if self.return_home:
            self.home_at = self.get_clock().now().nanoseconds * 1e-9 + 2.0
        else:
            self.home_at = None

    def step(self):
        if self.homing is not None:
            if getattr(self, 'home_at', None) is not None:
                if self.get_clock().now().nanoseconds * 1e-9 >= self.home_at:
                    self.home_at = None
                    self.start_home()
                return
            self.check_home()
            return
        if self.map is None:
            self.get_logger().info('Chua nhan /map', throttle_duration_sec=10.0)
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        for r in self.robots:                    # ghi vi tri xuat phat THAT (TF map -> base_link luc bat dau)
            if r not in self.start:
                rp = self.robot_pose(r)
                if rp is not None:
                    self.start[r] = rp
                    self.get_logger().info(f'[{r or "robot"}] vi tri xuat phat ghi nhan: ({rp[0]:.2f}, {rp[1]:.2f})')

        # dieu kien dung theo dien tich
        area = self.known_area()
        if self.t_gain is None or area > self.best_area + self.stall_gain:
            self.best_area, self.t_gain = area, now
        if (self.stall_time > 0 and self.t_start is not None
                and now - self.t_gain > self.stall_time):
            self.finish(f'dien tich {area:.2f} m2 khong tang them > {self.stall_gain} m2 '
                        f'trong {self.stall_time:.0f} s')
            return

        for r, g in self.busy.items():          # huy goal qua thoi gian
            if g is not None and now - self.goal_t.get(r, now) > self.goal_timeout:
                self.get_logger().warn(f'[{r or "robot"}] goal ({g[0]:.2f}, {g[1]:.2f}) qua {self.goal_timeout:.0f} s -> huy, bo qua')
                h = self.handles.get(r)
                if h is not None:
                    h.cancel_goal_async()
                self.blacklist.append(g)
                self.busy[r] = None
        idle = [r for r in self.robots if self.busy[r] is None]
        if not idle:
            return
        poses = {r: self.robot_xy(r) for r in idle}
        missing = [r or 'robot' for r in idle if poses[r] is None]
        if missing:
            self.get_logger().warn(f'Khong lay duoc TF {self.map_frame} -> base_link cua {missing}',
                                   throttle_duration_sec=5.0)
        idle = [r for r in idle if poses[r] is not None]
        if not idle:
            return
        taken = [g for g in self.busy.values() if g is not None]
        all_xy = [poses[r] for r in idle] + taken
        clusters = self.find_frontiers()
        frontiers = []
        for xy, size in clusters:
            p = self.pick_point(xy, all_xy)
            if p is not None and all(math.hypot(p[0] - g[0], p[1] - g[1]) > self.goal_sep for g in taken):
                frontiers.append((p[0], p[1], size))
        busy_txt = ', '.join(f'{r or "robot"}->({g[0]:.2f},{g[1]:.2f}) {now - self.goal_t.get(r, now):.0f}s'
                             for r, g in self.busy.items() if g is not None) or 'khong'
        self.get_logger().info(f'{len(clusters)} cum frontier (+{self.n_tight} sat vat can bo qua), '
                               f'{len(frontiers)} diem dung duoc | {area:.1f} m2 | dang di: {busy_txt}',
                               throttle_duration_sec=10.0)
        if not frontiers:
            if not taken:
                self.finish('het diem frontier')
            return

        plan = self.assign(idle, poses, frontiers, now)
        if plan is None:                     # dang cho ket qua tinh duong
            return
        for r, j, info in plan:
            self.stats['assign'] += 1
            if info['cross']:
                self.stats['assign_cross'] += 1
            self.get_logger().info(
                f"[{r or 'robot'}] giao ({frontiers[j][0]:.2f}, {frontiers[j][1]:.2f}): duong "
                f"{info['L']:.2f} m (thang {info['E']:.2f} m){' [uoc luong]' if info['est'] else ''}"
                f"{' | CAT DUONG robot kia' if info['cross'] else ''}")
            self.send_goal(r, frontiers[j][0], frontiers[j][1])

    # ---------------- chia viec co tinh giao thong (ban 5) ----------------
    def on_plan(self, r, m):
        pts = np.array([[p.pose.position.x, p.pose.position.y] for p in m.poses]) if m.poses else None
        self.cur_plan[r] = (self.get_clock().now().nanoseconds * 1e-9, pts)

    def fkey(self, r, f):
        return (r, round(f[0], 1), round(f[1], 1))

    def request_path(self, r, f, key, frm):
        cli = self.plan_clients[r]
        if not cli.server_is_ready():
            return False
        g = ComputePathToPose.Goal()
        g.goal.header.frame_id = self.map_frame
        g.goal.header.stamp = self.get_clock().now().to_msg()
        g.goal.pose.position.x, g.goal.pose.position.y = float(f[0]), float(f[1])
        g.goal.pose.orientation.w = 1.0
        g.use_start = False
        self.pending.add(key)
        fut = cli.send_goal_async(g)
        fut.add_done_callback(lambda fu, key=key, frm=frm: self.on_path_accept(fu, key, frm))
        return True

    def on_path_accept(self, fut, key, frm):
        h = fut.result()
        if not h.accepted:
            self.pending.discard(key)
            return
        h.get_result_async().add_done_callback(lambda fu, key=key, frm=frm: self.on_path_result(fu, key, frm))

    def on_path_result(self, fut, key, frm):
        self.pending.discard(key)
        res = fut.result()
        t = self.get_clock().now().nanoseconds * 1e-9
        if res.status == 4 and res.result.path.poses:
            pts = np.array([[p.pose.position.x, p.pose.position.y] for p in res.result.path.poses])
            L = float(np.hypot(*np.diff(pts, axis=0).T).sum())
            self.pcache[key] = dict(t=t, frm=frm, L=L, pts=pts)
            self.stats['path_ok'] += 1
        else:
            self.pcache[key] = dict(t=t, frm=frm, L=float('inf'), pts=None)
            self.stats['path_fail'] += 1

    def cached(self, r, f, pos, now):
        c = self.pcache.get(self.fkey(r, f))
        if c is None or now - c['t'] > self.path_fresh or math.hypot(c['frm'][0] - pos[0], c['frm'][1] - pos[1]) > 0.3:
            return None
        return c

    @staticmethod
    def crosses(A, B, step=3):
        """Hai duong gap khuc A, B co cat nhau khong (lay 1/step diem cho nhanh)."""
        if A is None or B is None or len(A) < 2 or len(B) < 2:
            return False
        A, B = A[::step] if len(A) > 2 * step else A, B[::step] if len(B) > 2 * step else B
        p, r = A[:-1][:, None, :], (A[1:] - A[:-1])[:, None, :]
        q, s = B[:-1][None, :, :], (B[1:] - B[:-1])[None, :, :]
        rxs = r[..., 0] * s[..., 1] - r[..., 1] * s[..., 0]
        qp = q - p
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (qp[..., 0] * s[..., 1] - qp[..., 1] * s[..., 0]) / rxs
            u = (qp[..., 0] * r[..., 1] - qp[..., 1] * r[..., 0]) / rxs
        ok = (np.abs(rxs) > 1e-9) & (t >= 0) & (t <= 1) & (u >= 0) & (u <= 1)
        return bool(ok.any())

    def assign(self, idle, poses, frontiers, now):
        E = {(r, j): math.hypot(f[0] - poses[r][0], f[1] - poses[r][1]) for r in idle for j, f in enumerate(frontiers)}
        cand = {r: sorted(range(len(frontiers)), key=lambda j: E[(r, j)])[:self.k_cand] for r in idle}
        if self.path_cost:
            waiting = False
            for r in idle:
                for j in cand[r]:
                    f = frontiers[j]
                    if self.cached(r, f, poses[r], now) is None:
                        key = self.fkey(r, f)
                        if key not in self.pending:
                            self.request_path(r, f, key, poses[r])
                        waiting = True
            if waiting and self.wait_count < self.path_wait:
                self.wait_count += 1
                return None
            self.wait_count = 0
        busy_paths = {k: p[1] for k, p in self.cur_plan.items()
                      if self.busy.get(k) is not None and p[1] is not None and now - p[0] < 5.0}

        def info(r, j):
            c = self.cached(r, frontiers[j], poses[r], now) if self.path_cost else None
            if c is not None:
                L, pts, est = (c['L'] if math.isfinite(c['L']) else 1e3), c['pts'], False
            else:
                L, pts, est = (1.3 * E[(r, j)] if self.path_cost else E[(r, j)]), None, True
            cross = any(self.crosses(pts, bp) for k, bp in busy_paths.items() if k != r)
            cost = L - self.w_gain * frontiers[j][2] + (self.cross_pen if cross else 0.0)
            return dict(L=L, E=E[(r, j)], pts=pts, est=est, cross=cross, cost=cost)

        I = {(r, j): info(r, j) for r in idle for j in range(len(frontiers))}
        if len(idle) == 2 and len(frontiers) >= 2:
            a, b = idle
            best = None
            for ja in range(len(frontiers)):
                for jb in range(len(frontiers)):
                    if ja == jb:
                        continue
                    fa, fb = frontiers[ja], frontiers[jb]
                    if math.hypot(fa[0] - fb[0], fa[1] - fb[1]) <= self.goal_sep:
                        continue
                    ia, ib = I[(a, ja)], I[(b, jb)]
                    x = self.crosses(ia['pts'], ib['pts'])
                    c = ia['cost'] + ib['cost'] + (self.cross_pen if x else 0.0)
                    if best is None or c < best[0]:
                        best = (c, ja, jb, x)
            if best is not None:
                _, ja, jb, x = best
                ia, ib = dict(I[(a, ja)]), dict(I[(b, jb)])
                ia['cross'] = ia['cross'] or x
                ib['cross'] = ib['cross'] or x
                return [(a, ja, ia), (b, jb, ib)]
        C = np.array([[I[(r, j)]['cost'] for j in range(len(frontiers))] for r in idle])
        rows, cols = linear_sum_assignment(C)
        return [(idle[i], j, I[(idle[i], j)]) for i, j in zip(rows, cols)]

    def send_goal(self, r, x, y):
        client = self.nav_clients[r]
        if not client.server_is_ready():
            self.get_logger().warn(f'Action server {r or ""}/navigate_to_pose chua san sang (Nav2 da chay?)',
                                   throttle_duration_sec=5.0)
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.w = 1.0
        self.busy[r] = (x, y)
        now = self.get_clock().now().nanoseconds * 1e-9
        self.goal_t[r] = now
        if self.t_start is None:
            self.t_start = now
            self.t_gain = now
        self.handles[r] = None
        self.get_logger().info(f'[{r or "robot"}] -> ({x:.2f}, {y:.2f})')
        fut = client.send_goal_async(goal)
        fut.add_done_callback(lambda f, r=r, g=(x, y): self.on_accept(f, r, g))

    def on_accept(self, fut, r, g):
        handle = fut.result()
        if self.busy.get(r) != g:          # goal da bi huy/thay the truoc khi duoc nhan
            if handle.accepted:            # Nav2 nhan tre -> huy luon, khong de robot chay toi goal cu
                handle.cancel_goal_async()
            return
        self.handles[r] = handle
        if not handle.accepted:
            self.blacklist.append(g)
            self.busy[r] = None
            return
        handle.get_result_async().add_done_callback(
            lambda f, r=r, g=g: self.on_result(f, r, g))

    def on_result(self, fut, r, g):
        if self.busy.get(r) != g:          # ket qua cua goal cu (da huy) -> bo qua
            return
        status = fut.result().status     # 4 = SUCCEEDED
        if status != 4:
            self.get_logger().info(f'[{r or "robot"}] khong toi duoc ({g[0]:.2f}, {g[1]:.2f}), status {status} -> bo qua')
            self.blacklist.append(g)
        else:
            key = (round(g[0] * 2) / 2, round(g[1] * 2) / 2)
            self.reached[key] = self.reached.get(key, 0) + 1
            if self.reached[key] >= self.max_visits:
                self.blacklist.append(g)
        self.busy[r] = None

    # ---------------- ve vi tri xuat phat ----------------
    def home_pose(self, r):
        """Vi tri xuat phat = vi tri robot luc frontier_allocator bat dau (ban 4c).
        (Ban cu dung goc frame <r>/map = goc odom = noi base_driver duoc bat -> SAI neu khong khoi dong lai
        robot giua cac lan chay: odom cong don, goc nam ngoai ban do -> 'goal off the global costmap'.)"""
        if r in self.start:
            return self.start[r]
        src = f'{r}/map' if r else 'odom'
        try:
            t = self.tf_buf.lookup_transform(self.map_frame, src, rclpy.time.Time())
        except Exception:
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, tr.rotation.z, tr.rotation.w

    def start_home(self):
        self.homing = {}
        self.home_handles = {}
        self.home_try = {r: 0 for r in self.robots}
        for r in self.robots:
            self.clear_costmaps(r)
            self.send_home(r)

    def clear_costmaps(self, r):
        """Xoa costmap truoc khi ve: bo vet vat can cu (vd robot kia dung o vi tri xuat phat luc dau)."""
        ns = f'/{r}' if r else ''
        for name in ('global_costmap/clear_entirely_global_costmap', 'local_costmap/clear_entirely_local_costmap'):
            cli = self.create_client(ClearEntireCostmap, f'{ns}/{name}')
            if cli.service_is_ready() or cli.wait_for_service(timeout_sec=0.5):
                cli.call_async(ClearEntireCostmap.Request())

    def send_home(self, r):
        hp = self.home_pose(r)
        client = self.nav_clients[r]
        d = self.home_dist(r)
        if d is not None and d < self.home_tol:
            self.homing[r] = f've toi (cach {100 * d:.0f} cm)'
            self.get_logger().info(f'[{r or "robot"}] da o vi tri xuat phat (cach {100 * d:.0f} cm < {100 * self.home_tol:.0f} cm)')
            return
        if hp is None or not client.server_is_ready():
            self.get_logger().warn(f'[{r or "robot"}] khong ve duoc: thieu TF {r}/map hoac Nav2 chua san sang')
            self.homing[r] = 'loi'
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = hp[0], hp[1]
        if self.home_yaw:
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = hp[2], hp[3]
        else:                                    # giu huong hien tai -> khong phai xoay tai cho sat tuong
            rp = self.robot_pose(r)
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = (rp[2], rp[3]) if rp else (hp[2], hp[3])
        self.homing[r] = 'dang ve'
        self.home_try[r] += 1
        self.get_logger().info(f'[{r or "robot"}] ve vi tri xuat phat ({hp[0]:.2f}, {hp[1]:.2f}), lan {self.home_try[r]}')
        fut = client.send_goal_async(goal)
        fut.add_done_callback(lambda f, r=r: self.home_accept(f, r))

    def home_accept(self, fut, r):
        h = fut.result()
        self.home_handles[r] = h
        if not h.accepted:
            self.homing[r] = 'bi tu choi'
            return
        h.get_result_async().add_done_callback(lambda f, r=r: self.home_result(f, r))

    def home_result(self, fut, r):
        if self.homing.get(r) != 'dang ve':      # da danh dau ve toi (huy goal) -> bo qua ket qua
            return
        st = fut.result().status
        d = self.home_dist(r)
        if st == 4:
            self.homing[r] = 've toi' + (f' (cach {100 * d:.0f} cm)' if d is not None else '')
        elif d is not None and d < self.home_tol:   # Nav2 bao that bai nhung xe da o sat diem xuat phat
            self.homing[r] = f've toi (cach {100 * d:.0f} cm, Nav2 status {st})'
        elif self.home_try[r] < 3:              # thu lai toi 2 lan sau khi xoa costmap
            self.get_logger().warn(f'[{r or "robot"}] ve that bai (status {st}) -> xoa costmap, thu lai')
            self.clear_costmaps(r)
            self.send_home(r)
        else:
            self.homing[r] = f'that bai (status {st})'

    def check_home(self):
        # dang ve ma da vao trong home_tol -> coi nhu toi, huy goal (khong de Nav2 xoay / di lai quanh day)
        for r, v in list(self.homing.items()):
            if v == 'dang ve':
                d = self.home_dist(r)
                if d is not None and d < self.home_tol:
                    self.homing[r] = f've toi (cach {100 * d:.0f} cm)'
                    h = getattr(self, 'home_handles', {}).get(r)
                    if h is not None:
                        h.cancel_goal_async()
                    self.get_logger().info(f'[{r or "robot"}] da ve trong {100 * self.home_tol:.0f} cm -> dung')
        if self.homing and all(v != 'dang ve' for v in self.homing.values()):
            txt = ', '.join(f'{r or "robot"}: {v}' for r, v in self.homing.items())
            self.get_logger().info(f'Ket thuc — {txt}')
            self.homing = {}             # chi bao 1 lan


def main():
    rclpy.init()
    rclpy.spin(FrontierAllocator())


if __name__ == '__main__':
    main()
