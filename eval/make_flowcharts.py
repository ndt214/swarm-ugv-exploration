#!/usr/bin/env python3
"""
make_flowcharts.py — sinh cac luu do / so do khoi cua bao cao thanh file draw.io (.drawio) sua duoc.

  python3 scripts/make_flowcharts.py --out diagrams
  -> diagrams/<ten>.drawio : mo bang draw.io (app.diagrams.net hoac draw.io Desktop), sua, roi
     File > Export as > PNG/SVG/PDF de dua vao slide / quyen bao cao.
     Xuat hang loat bang draw.io Desktop:  drawio -x -f png -s 2 -o diagrams/ diagrams/*.drawio

Noi dung moi khoi lay dung theo ma nguon: base_firmware.ino, slam_params.yaml (slam_toolbox),
frontier_allocator.py, nav2_params.yaml, merge_maps.py, robot_scan_filter.py, traffic_manager.py.
Toa do theo inch nhu slide (1 inch = 96 px). Ky hieu: oval = bat dau/chu ky, chu nhat = xu ly,
thoi = re nhanh, hinh binh hanh = du lieu vao/ra, do = dung/bo qua, xanh la = phan cung.
"""
import argparse
from pathlib import Path
from xml.sax.saxutils import escape

PX = 96
STYLE = {
    'term': 'rounded=1;arcSize=50;whiteSpace=wrap;html=1;fillColor=#1F4E5F;strokeColor=#1F4E5F;fontColor=#FFFFFF;fontStyle=1;',
    'proc': 'rounded=0;whiteSpace=wrap;html=1;fillColor=#EAF2F5;strokeColor=#1F4E5F;fontColor=#1A1A1A;',
    'dec': 'rhombus;whiteSpace=wrap;html=1;fillColor=#FFF4D6;strokeColor=#B7791F;fontColor=#1A1A1A;',
    'data': 'shape=parallelogram;perimeter=parallelogramPerimeter;whiteSpace=wrap;html=1;size=0.08;fillColor=#F2F2F2;strokeColor=#555555;',
    'stop': 'rounded=1;whiteSpace=wrap;html=1;fillColor=#F8DEDA;strokeColor=#B03A2E;fontColor=#1A1A1A;',
    'hw': 'rounded=1;arcSize=12;whiteSpace=wrap;html=1;fillColor=#E3EEDC;strokeColor=#4F7A3A;fontColor=#1A1A1A;fontStyle=1;',
    'group': 'rounded=1;arcSize=3;whiteSpace=wrap;html=1;fillColor=none;dashed=1;strokeColor=#7A8B99;verticalAlign=top;align=left;spacingLeft=8;fontStyle=1;fontColor=#4A5A66;',
}
SIDE = {'t': (0.5, 0), 'b': (0.5, 1), 'l': (0, 0.5), 'r': (1, 0.5)}

# Moi so do: nodes = [(id, kieu, x, y, w, h, chu)],
#           edges = [(tu, den, nhan, canh_ra, canh_vao, hai_chieu[, [diem gay (x, y) inch]])]
D = {}

D['01_khoi_phan_cung'] = dict(title='Sơ đồ khối phần cứng của một robot', nodes=[
    ('bat', 'data', 0.4, 1.15, 1.9, 0.65, 'Pin 18650 × 6\n12.6 V'),
    ('buck', 'data', 0.4, 2.3, 1.9, 0.65, 'Buck XL4016\n12.6 V → 5 V'),
    ('l298', 'proc', 0.4, 3.55, 1.9, 0.65, 'Driver L298N\n2 kênh H-bridge'),
    ('mot', 'data', 0.4, 4.45, 1.9, 0.62, '2× JGB37-520 + encoder\n110 rpm, 2024 xung/vòng'),
    ('lidar', 'proc', 3.4, 1.15, 2.4, 0.6, 'RPLIDAR A1\n360°, cao 184 mm'),
    ('jet', 'hw', 3.4, 2.2, 2.4, 1.0, 'Jetson Nano\nROS2 Humble (Docker): driver, lidar'),
    ('ard', 'proc', 3.4, 3.55, 2.4, 0.65, 'Arduino Uno\nPID bánh xe 20 Hz'),
    ('pc', 'hw', 7.2, 2.2, 2.4, 1.0, 'PC (Ubuntu 20.04)\nSLAM, Nav2, frontier, ghép bản đồ'),
], edges=[
    ('bat', 'buck', '', 'b', 't', 0), ('bat', 'l298', '12.6 V', 'l', 'l', 0), ('buck', 'jet', '5 V', 'r', 'l', 0),
    ('lidar', 'jet', 'USB', 'b', 't', 0), ('jet', 'ard', 'USB serial 115200', 'b', 't', 1),
    ('ard', 'l298', 'PWM + DIR', 'l', 'r', 0), ('l298', 'mot', '', 'b', 't', 0),
    ('mot', 'ard', 'xung A/B (ngắt)', 'r', 'b', 0), ('jet', 'pc', 'WiFi · CycloneDDS', 'r', 'l', 1),
])

D['02_khoi_phan_mem_1_robot'] = dict(title='Sơ đồ khối phần mềm: các node ROS2 của một robot', groups=[
    ('ROBOT (Jetson Nano + Arduino)', 0.4, 1.1, 4.3, 4.0), ('PC (Docker pc:humble)', 5.0, 1.1, 4.6, 4.0)], nodes=[
    ('sll', 'proc', 0.6, 1.55, 1.7, 0.55, 'sllidar_node\nđọc RPLIDAR A1'),
    ('sc', 'proc', 2.75, 1.55, 1.75, 0.55, 'scan_correct.py\nr = r_L / (1 + c·r_L)'),
    ('bd', 'proc', 0.6, 2.85, 1.7, 0.65, 'base_driver.py\nv, ω → rpm; encoder → odom'),
    ('ard', 'hw', 0.6, 4.3, 1.7, 0.6, 'Arduino Uno\nPID + bù vị trí'),
    ('slam', 'proc', 5.2, 1.55, 1.9, 0.6, 'slam_toolbox\nscan matching + pose graph'),
    ('fa', 'proc', 7.5, 1.55, 1.9, 0.6, 'frontier_allocator\nfrontier + Hungarian'),
    ('nav', 'proc', 7.5, 3.0, 1.9, 0.7, 'Nav2\nNavFn (Dijkstra) + DWB'),
    ('rviz', 'data', 5.2, 3.95, 1.9, 0.5, 'RViz · map_saver\nxem / lưu .pgm + .yaml'),
], edges=[
    ('sll', 'sc', '/scan_raw', 'r', 'l', 0), ('bd', 'ard', 'rpm / xung', 'b', 't', 1), ('sc', 'slam', '/scan', 'r', 'l', 0),
    ('bd', 'slam', '/odom, TF odom→base', 'r', 'b', 0), ('slam', 'fa', '/map', 'r', 'l', 0),
    ('fa', 'nav', 'goal (x, y)', 'b', 't', 0), ('slam', 'nav', '/map, TF map→odom', 'b', 'l', 0),
    ('nav', 'bd', '/cmd_vel (v, ω)', 'b', 'r', 0), ('slam', 'rviz', '', 'b', 't', 0),
])

PT = ['robot_scan_filter\nxoá tia trúng robot kia (r 0.40 m)', 'slam_toolbox ×2\nmỗi robot 1 bản đồ riêng',
      'merge_maps\nTF static + ICP, ghép từng ô', 'frontier_allocator\nfrontier + Hungarian', 'Nav2 ×2\nNavFn + DWB mỗi robot']
PXS = [2.6, 4.02, 5.44, 6.86, 8.28]
D['03_khoi_he_2_robot'] = dict(title='Sơ đồ khối hệ 2 robot: chia sẻ bản đồ và chia việc', groups=[
    ('PC · swarm_pc.launch.py (namespace /robot1, /robot2)', 2.45, 1.1, 7.15, 3.0)], nodes=[
    ('r1', 'hw', 0.4, 1.3, 1.8, 1.0, 'Robot 1\nlidar c = 0.02272; R 0.0425, L 0.242'),
    ('r2', 'hw', 0.4, 2.95, 1.8, 1.0, 'Robot 2\nlidar c = 0; R 0.0418, L 0.2369'),
] + [(f'p{i}', 'proc', x, 2.0, 1.2, 1.3, t) for i, (x, t) in enumerate(zip(PXS, PT))], edges=[
    ('r1', 'p0', '/robot1/scan', 'r', 'l', 0), ('r2', 'p0', '/robot2/scan', 'r', 'l', 0),
    ('p0', 'p1', 'scan_filtered', 'r', 'l', 0), ('p1', 'p2', '/robotN/map', 'r', 'l', 0),
    ('p2', 'p3', '/map chung', 'r', 'l', 0), ('p3', 'p4', 'goal ×2', 'r', 'l', 0),
])

D['04_dieu_khien_banh_xe'] = dict(title='Lưu đồ điều khiển bánh xe (Arduino, base_firmware.ino)', nodes=[
    ('s', 'term', 1.5, 1.1, 2.8, 0.36, 'Bắt đầu chu kỳ 50 ms (20 Hz)'),
    ('a', 'proc', 0.6, 1.62, 4.6, 0.38, 'Đọc lệnh rpmL, rpmR từ Jetson (serial)'),
    ('d', 'dec', 1.5, 2.15, 2.8, 0.62, 'Quá 0.5 s không có lệnh?'),
    ('x', 'stop', 5.55, 2.2, 1.5, 0.52, 'Dừng động cơ\n(an toàn)'),
    ('b', 'proc', 0.6, 2.95, 4.6, 0.38, 'Đọc Δxung encoder mỗi bánh → rpm đo'),
    ('c', 'proc', 0.6, 3.48, 4.6, 0.42, 'e = rpm_đặt − rpm_đo ;  e_pos = Σxung_đặt − Σxung_đo'),
    ('e', 'proc', 0.6, 4.05, 4.6, 0.42, 'PWM = FF + Kp·e + Ki·∫e dt + Kpos·e_pos  (giới hạn ±255)'),
    ('f', 'proc', 0.6, 4.62, 4.6, 0.4, 'Xuất PWM + DIR ra L298N; gửi xung về Jetson'),
], edges=[
    ('s', 'a', '', 'b', 't', 0), ('a', 'd', '', 'b', 't', 0), ('d', 'x', 'Có', 'r', 'l', 0), ('d', 'b', 'Không', 'b', 't', 0),
    ('b', 'c', '', 'b', 't', 0), ('c', 'e', '', 'b', 't', 0), ('e', 'f', '', 'b', 't', 0), ('f', 's', '', 'l', 'l', 0),
])

D['05_slam'] = dict(title='Lưu đồ SLAM (slam_toolbox, chế độ mapping)', nodes=[
    ('n1', 'proc', 0.5, 1.3, 3.6, 0.4, '1. Nhận scan mới + tư thế odometry'),
    ('n2', 'dec', 1.0, 1.85, 2.6, 0.7, '2. Đủ mới? Δt ≥ 0.1 s,\nđi ≥ 0.15 m hoặc quay ≥ 0.05 rad'),
    ('n3', 'proc', 0.5, 2.75, 3.6, 0.4, '3. Dự đoán tư thế từ odometry (tâm cửa sổ)'),
    ('n4', 'proc', 0.5, 3.3, 3.6, 0.5, '4. Scan matching tương quan: thử ±0.25 m, ±20°, chọn tư thế khớp nhất'),
    ('n5', 'proc', 0.5, 3.95, 3.6, 0.45, '5. Thêm nút + cạnh vào pose graph (độ tin cậy Ω)'),
    ('n6', 'dec', 5.4, 1.3, 2.8, 0.8, '6. Có vòng kín?\n(nút cũ ≤ 3 m, điểm khớp > 0.45)'),
    ('n7', 'proc', 5.0, 2.3, 3.6, 0.45, '7. Tối ưu đồ thị: Levenberg–Marquardt (Ceres)'),
    ('n8', 'proc', 5.0, 2.95, 3.6, 0.45, '8. Cập nhật TF map → odom (vị trí robot trên bản đồ)'),
    ('n9', 'proc', 5.0, 3.6, 3.6, 0.5, '9. Mỗi 2 s dựng lưới ô 5 cm bằng dò tia Bresenham → /map'),
], edges=[
    ('n1', 'n2', '', 'b', 't', 0), ('n2', 'n3', 'Có', 'b', 't', 0), ('n2', 'n1', 'Không', 'l', 'l', 0),
    ('n3', 'n4', '', 'b', 't', 0), ('n4', 'n5', '', 'b', 't', 0), ('n5', 'n6', '', 'r', 'l', 0),
    ('n6', 'n7', 'Có', 'b', 't', 0), ('n6', 'n8', 'Không', 'r', 'r', 0, [(8.85, 1.7), (8.85, 3.175)]), ('n7', 'n8', '', 'b', 't', 0),
    ('n8', 'n9', '', 'b', 't', 0), ('n9', 'n1', 'lặp lại với scan tiếp theo', 'r', 't', 0, [(9.2, 3.85), (9.2, 1.13), (2.3, 1.13)]),
])

D['06_tim_frontier'] = dict(title='Lưu đồ tìm frontier (frontier_allocator.py)', nodes=[
    ('s', 'term', 1.3, 1.1, 2.4, 0.34, 'Nhận /map (mỗi 3 s)'),
    ('a', 'proc', 0.5, 1.57, 4.0, 0.38, 'Lấp lỗ chưa biết < 30 ô (lọt giữa các tia lidar)'),
    ('b', 'proc', 0.5, 2.07, 4.0, 0.38, 'Giãn vùng chưa biết 3×3, giao ô trống → ô frontier'),
    ('c', 'proc', 0.5, 2.57, 4.0, 0.38, 'Gán nhãn liên thông 8 hướng → các cụm'),
    ('d1', 'dec', 1.25, 3.05, 2.5, 0.55, 'Cụm ≥ 8 ô?'),
    ('d2', 'dec', 1.25, 3.72, 2.5, 0.55, 'Cụm > 40 ô?'),
    ('e', 'proc', 0.5, 4.4, 4.0, 0.62, 'Chọn điểm: gần tâm cụm, cách robot > 0.5 m, cách vật cản ≥ 0.20 m, không trong danh sách đen'),
    ('x', 'stop', 4.75, 3.08, 1.25, 0.48, 'Bỏ cụm\n(nhiễu, khe hẹp)'),
    ('k', 'proc', 4.75, 3.75, 1.25, 0.48, 'k-means\nchia ⌈n/40⌉ đoạn'),
], edges=[
    ('s', 'a', '', 'b', 't', 0), ('a', 'b', '', 'b', 't', 0), ('b', 'c', '', 'b', 't', 0), ('c', 'd1', '', 'b', 't', 0),
    ('d1', 'd2', 'Có', 'b', 't', 0), ('d1', 'x', 'Không', 'r', 'l', 0), ('d2', 'e', 'Không', 'b', 't', 0),
    ('d2', 'k', 'Có', 'r', 'l', 0), ('k', 'e', '', 'b', 'r', 0),
])

D['07_phan_cong_hungarian'] = dict(title='Lưu đồ phân công Hungarian và điều kiện dừng', nodes=[
    ('s', 'term', 1.4, 1.1, 2.4, 0.34, 'Chu kỳ 3 s'),
    ('a', 'proc', 0.5, 1.56, 4.2, 0.36, 'Huỷ goal chạy quá 60 s → danh sách đen'),
    ('b', 'proc', 0.5, 2.04, 4.2, 0.36, 'Lấy robot rảnh và vị trí (TF map → robotN/base_link)'),
    ('c', 'proc', 0.5, 2.52, 4.2, 0.42, 'Tìm frontier; bỏ điểm cách goal robot khác < 0.6 m'),
    ('d', 'dec', 1.1, 3.06, 3.0, 0.62, 'Còn frontier và\ndiện tích còn tăng?'),
    ('e', 'proc', 0.5, 3.8, 4.2, 0.42, 'C_ij = d(robot_i, F_j) − 0.05·size_j → Hungarian'),
    ('f', 'proc', 0.5, 4.34, 4.2, 0.42, 'Gửi goal cho Nav2; thất bại hoặc tới 2 lần → danh sách đen'),
    ('x', 'stop', 4.95, 3.1, 1.6, 0.55, 'Kết thúc\nmọi robot về điểm xuất phát'),
], edges=[
    ('s', 'a', '', 'b', 't', 0), ('a', 'b', '', 'b', 't', 0), ('b', 'c', '', 'b', 't', 0), ('c', 'd', '', 'b', 't', 0),
    ('d', 'e', 'Có', 'b', 't', 0), ('d', 'x', 'Không', 'r', 'l', 0), ('e', 'f', '', 'b', 't', 0), ('f', 's', '', 'l', 'l', 0),
])

D['08_khoi_nav2'] = dict(title='Sơ đồ khối Nav2: lập đường và bám đường', nodes=[
    ('fa', 'proc', 0.4, 2.4, 1.6, 0.75, 'frontier_allocator\ngửi goal (x, y)'),
    ('bt', 'hw', 2.4, 2.4, 1.6, 0.75, 'BT Navigator\ncây hành vi điều phối'),
    ('pl', 'proc', 4.4, 1.15, 2.6, 0.95, 'Planner: NavFn (Dijkstra)\nglobal costmap từ /map; inflation 0.40 m; robot_radius 0.20 m'),
    ('ct', 'proc', 4.4, 2.35, 2.6, 1.05, 'Controller: DWB 10 Hz\n~400 cặp (v, ω), mô phỏng 1.7 s; local costmap 3×3 m từ /robotN/scan'),
    ('bh', 'stop', 4.4, 3.65, 2.6, 0.65, 'Behavior: quay, lùi, chờ\nkhi 15 s không đi được 0.3 m'),
    ('vs', 'proc', 7.35, 2.45, 1.0, 0.85, 'velocity\nsmoother'),
    ('bd', 'hw', 8.65, 2.45, 0.95, 0.85, 'base\ndriver'),
], edges=[
    ('fa', 'bt', 'goal ↔ kết quả', 'r', 'l', 1), ('bt', 'pl', '', 'r', 'l', 0), ('bt', 'ct', '', 'r', 'l', 0),
    ('bt', 'bh', '', 'r', 'l', 0), ('pl', 'ct', 'đường đi', 'b', 't', 0), ('ct', 'vs', 'cmd_vel', 'r', 'l', 0),
    ('vs', 'bd', '', 'r', 'l', 0),
])

D['09_ghep_ban_do'] = dict(title='Lưu đồ ghép bản đồ 2 robot (merge_maps.py)', nodes=[
    ('s', 'term', 1.5, 1.1, 7.0, 0.42, 'Khởi động: TF map → robotN/map = vị trí xuất phát đo thước (phát dạng static)'),
    ('l1', 'proc', 0.6, 1.85, 4.0, 0.42, 'Mỗi 1 s: nhận /robot1/map, /robot2/map'),
    ('l2', 'proc', 0.6, 2.42, 4.0, 0.42, 'Đổi mỗi ô về khung chung: p = R(θ)·p_r + t'),
    ('l3', 'proc', 0.6, 2.99, 4.0, 0.48, 'Ghép ô: vật cản (≥ 65) > trống (< 25) > chưa biết'),
    ('l4', 'data', 0.6, 3.62, 4.0, 0.42, 'Phát /map → frontier, Nav2 global, RViz'),
    ('r1', 'proc', 5.4, 1.85, 4.0, 0.42, 'Mỗi 5 s: ICP ô tường map 2 → map 1 (30 → 20 → 12 cm)'),
    ('r2', 'proc', 5.4, 2.42, 4.0, 0.36, 'Dò thêm quanh nghiệm: ±5 cm, ±1.5°'),
    ('rd', 'dec', 5.6, 2.9, 2.8, 0.66, 'Trùng ≥ 60 %,\nlệch < 0.6 m, < 15°?'),
    ('rx', 'stop', 8.5, 2.97, 1.1, 0.52, 'Giữ nguyên TF\n(chờ lần sau)'),
    ('r4', 'proc', 5.4, 3.7, 4.0, 0.45, 'Chỉnh TF tối đa 5 cm / 1.5° mỗi lần, phát lại /tf_static'),
], edges=[
    ('s', 'l1', '', 'b', 't', 0), ('s', 'r1', '', 'b', 't', 0), ('l1', 'l2', '', 'b', 't', 0), ('l2', 'l3', '', 'b', 't', 0),
    ('l3', 'l4', '', 'b', 't', 0), ('l4', 'l1', '', 'l', 'l', 0), ('r1', 'r2', '', 'b', 't', 0), ('r2', 'rd', '', 'b', 't', 0),
    ('rd', 'r4', 'Có', 'b', 't', 0), ('rd', 'rx', 'Không', 'r', 'l', 0), ('r4', 'r1', '', 'l', 'l', 0),
])

D['10_loc_robot_khoi_scan'] = dict(title='Lưu đồ lọc robot khỏi scan (robot_scan_filter.py)', nodes=[
    ('s', 'term', 1.1, 1.1, 2.4, 0.34, 'Nhận /robotN/scan'),
    ('d1', 'dec', 1.0, 1.58, 2.6, 0.58, 'Có TF map → laser?'),
    ('x', 'stop', 4.35, 1.6, 1.95, 0.55, 'Ghép tay TF lúc khởi động;\nvẫn thiếu → bỏ scan'),
    ('a', 'proc', 0.5, 2.32, 3.6, 0.42, 'Lấy tâm robot khác (x_o, y_o) trong map'),
    ('b', 'proc', 0.5, 2.88, 3.6, 0.48, 'Mỗi tia i: x_i = x_L + r_i·cos(θ_L + φ_i), y_i tương tự'),
    ('d2', 'dec', 0.9, 3.5, 2.8, 0.62, 'Cách robot khác < 0.40 m?'),
    ('c', 'proc', 4.35, 3.56, 1.95, 0.5, 'r_i = ∞ (xoá tia)'),
    ('o', 'data', 0.5, 4.3, 3.6, 0.42, 'Phát /robotN/scan_filtered → slam_toolbox'),
], edges=[
    ('s', 'd1', '', 'b', 't', 0), ('d1', 'a', 'Có', 'b', 't', 0), ('d1', 'x', 'Không', 'r', 'l', 0),
    ('x', 'a', 'ghép được', 'b', 'r', 0), ('a', 'b', '', 'b', 't', 0), ('b', 'd2', '', 'b', 't', 0),
    ('d2', 'c', 'Có', 'r', 'l', 0), ('d2', 'o', 'Không', 'b', 't', 0), ('c', 'o', '', 'b', 'r', 0),
])

D['11_traffic_manager'] = dict(title='Lưu đồ nhường đường và gỡ kẹt (traffic_manager.py, PC)', nodes=[
    ('s', 'term', 1.5, 1.08, 2.2, 0.32, 'Chu kỳ 0.2 s'),
    ('a', 'proc', 0.5, 1.52, 4.2, 0.42, 'Đọc vị trí 2 robot (TF), đường /robotN/plan, tốc độ /robotN/odom'),
    ('b', 'proc', 0.5, 2.06, 4.2, 0.42, 'Dự đoán vị trí mỗi 0.25 s trong 2.5 s tới, dọc theo đường đi'),
    ('d1', 'dec', 1.05, 2.6, 3.1, 0.58, 'Dự đoán gần nhau < 0.60 m?'),
    ('d2', 'dec', 1.05, 3.3, 3.1, 0.62, 'Cách < 0.90 m, cả hai đứng yên 4 s?'),
    ('c', 'proc', 0.5, 4.04, 4.2, 0.42, 'Trả tốc độ khi hết xung đột 1 s, hoặc đã nhường 8 s'),
    ('o', 'data', 0.5, 4.58, 4.2, 0.4, 'Ghi log: khoảng cách nhỏ nhất, số lần nhường, kẹt, lùi'),
    ('y', 'proc', 5.0, 2.62, 2.0, 0.54, 'Robot còn nhiều đường hơn\nnhường: speed_limit 3 %'),
    ('k', 'stop', 5.0, 3.34, 2.0, 0.54, 'Robot ưu tiên thấp\nlùi 0.30 m (action backup)'),
], edges=[
    ('s', 'a', '', 'b', 't', 0), ('a', 'b', '', 'b', 't', 0), ('b', 'd1', '', 'b', 't', 0),
    ('d1', 'd2', 'Không', 'b', 't', 0), ('d1', 'y', 'Có', 'r', 'l', 0), ('d2', 'c', 'Không', 'b', 't', 0),
    ('d2', 'k', 'Có', 'r', 'l', 0), ('y', 'c', '', 'r', 'r', 0), ('k', 'c', '', 'r', 'r', 0),
    ('c', 'o', '', 'b', 't', 0), ('o', 's', '', 'l', 'l', 0),
])


def cell_text(t):
    return escape(t, {'"': '&quot;'}).replace('\n', '&lt;br&gt;')


def to_drawio(name, spec):
    cells = ['<mxCell id="0"/>', '<mxCell id="1" parent="0"/>']
    title = spec.get('title', name)
    cells.append(f'<mxCell id="title" value="{cell_text(title)}" style="text;html=1;fontSize=18;fontStyle=1;align=left;'
                 f'verticalAlign=middle;" vertex="1" parent="1"><mxGeometry x="{0.4*PX:.0f}" y="{0.35*PX:.0f}" '
                 f'width="{9.2*PX:.0f}" height="{0.5*PX:.0f}" as="geometry"/></mxCell>')
    for i, (lab, x, y, w, h) in enumerate(spec.get('groups', [])):
        cells.append(f'<mxCell id="g{i}" value="{cell_text(lab)}" style="{STYLE["group"]}fontSize=12;" vertex="1" parent="1">'
                     f'<mxGeometry x="{x*PX:.0f}" y="{y*PX:.0f}" width="{w*PX:.0f}" height="{h*PX:.0f}" as="geometry"/></mxCell>')
    for nid, kind, x, y, w, h, text in spec['nodes']:
        cells.append(f'<mxCell id="{nid}" value="{cell_text(text)}" style="{STYLE[kind]}fontSize=12;" vertex="1" parent="1">'
                     f'<mxGeometry x="{x*PX:.0f}" y="{y*PX:.0f}" width="{w*PX:.0f}" height="{h*PX:.0f}" as="geometry"/></mxCell>')
    for i, (a, b, lab, so, si, both, *wp) in enumerate(spec['edges']):
        ex, ey = SIDE[so]
        nx, ny = SIDE[si]
        st = (f'edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;endArrow=block;endFill=1;strokeColor=#333333;fontSize=11;'
              f'labelBackgroundColor=#FFFFFF;exitX={ex};exitY={ey};exitDx=0;exitDy=0;entryX={nx};entryY={ny};entryDx=0;entryDy=0;'
              + ('startArrow=block;startFill=1;' if both else ''))
        cells.append(f'<mxCell id="e{i}" value="{cell_text(lab)}" style="{st}" edge="1" parent="1" source="{a}" target="{b}">'
                     '<mxGeometry relative="1" as="geometry">' + (
                         '<Array as="points">' + ''.join(f'<mxPoint x="{x*PX:.0f}" y="{y*PX:.0f}"/>' for x, y in wp[0])
                         + '</Array>' if wp else '') + '</mxGeometry></mxCell>')
    body = '\n        '.join(cells)
    return (f'<mxfile host="make_flowcharts.py">\n  <diagram id="{name}" name="{name}">\n'
            f'    <mxGraphModel dx="1000" dy="600" grid="1" gridSize="10" guides="1" page="1" pageWidth="{int(10*PX)}" '
            f'pageHeight="{int(5.625*PX)}" math="0" shadow="0">\n      <root>\n        {body}\n      </root>\n'
            f'    </mxGraphModel>\n  </diagram>\n</mxfile>\n')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='diagrams')
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    for name, spec in D.items():
        (out / f'{name}.drawio').write_text(to_drawio(name, spec), encoding='utf-8')
        print(f'  {out / name}.drawio  ({len(spec["nodes"])} khoi, {len(spec["edges"])} mui ten)')


if __name__ == '__main__':
    main()
