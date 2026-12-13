#!/usr/bin/env python3
"""
bag_export.py — XUAT du lieu tu ros2 bag ra CSV de phan tich (Excel / Python / MATLAB).

Tu nhan dien topic theo kieu:
  sensor_msgs/LaserScan   -> scan__<topic>.csv   : t_s, angle_min, angle_increment, range_min, range_max, r0..rN
  nav_msgs/Odometry       -> odom__<topic>.csv   : t_s, x, y, yaw_rad, vx, wz
  geometry_msgs/Twist     -> cmdvel__<topic>.csv : t_s, vx, wz
  nav_msgs/Path           -> path__<topic>.csv   : t_s, n_diem, x_dau, y_dau, x_cuoi, y_cuoi, dai_m
  (cac topic khac: chi dem so ban tin)
t_s = thoi gian (giay) tinh tu ban tin dau tien cua bag (theo dong ho luc ghi).

Chay (container PC, hoac container robot):
  python3 /maps/bag_export.py /maps/bags/single_e1            # thu muc bag
  python3 /maps/bag_export.py /maps/bags/single_e1 --out /maps/csv_single_e1
"""
import argparse
import csv
import math
import os
from collections import Counter

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def open_reader(path):
    r = rosbag2_py.SequentialReader()
    meta = os.path.join(path, 'metadata.yaml')
    storage = 'sqlite3'
    if os.path.exists(meta) and 'mcap' in open(meta).read():
        storage = 'mcap'
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--out', default=None, help='thu muc CSV (mac dinh <bag>_csv)')
    a = ap.parse_args()
    out = a.out or a.bag.rstrip('/') + '_csv'
    os.makedirs(out, exist_ok=True)

    r = open_reader(a.bag)
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    cls = {n: get_message(t) for n, t in types.items()}
    files, writers, count = {}, {}, Counter()
    t0 = None

    def writer(kind, topic, header):
        key = (kind, topic)
        if key not in writers:
            fn = os.path.join(out, f'{kind}__{topic.strip("/").replace("/", "_")}.csv')
            f = open(fn, 'w', newline='')
            w = csv.writer(f)
            w.writerow(header)
            files[key], writers[key] = f, w
        return writers[key]

    while r.has_next():
        topic, data, t_ns = r.read_next()
        count[topic] += 1
        if t0 is None:
            t0 = t_ns
        t = (t_ns - t0) * 1e-9
        typ = types[topic]
        if typ not in ('sensor_msgs/msg/LaserScan', 'nav_msgs/msg/Odometry',
                       'geometry_msgs/msg/Twist', 'nav_msgs/msg/Path'):
            continue
        m = deserialize_message(data, cls[topic])
        if typ == 'sensor_msgs/msg/LaserScan':
            n = len(m.ranges)
            w = writer('scan', topic, ['t_s', 'angle_min', 'angle_increment', 'range_min', 'range_max']
                       + [f'r{i}' for i in range(n)])
            w.writerow([f'{t:.4f}', f'{m.angle_min:.6f}', f'{m.angle_increment:.8f}',
                        f'{m.range_min:.3f}', f'{m.range_max:.3f}']
                       + ['' if not math.isfinite(x) else f'{x:.4f}' for x in m.ranges])
        elif typ == 'nav_msgs/msg/Odometry':
            p, tw = m.pose.pose, m.twist.twist
            w = writer('odom', topic, ['t_s', 'x', 'y', 'yaw_rad', 'vx', 'wz'])
            w.writerow([f'{t:.4f}', f'{p.position.x:.4f}', f'{p.position.y:.4f}',
                        f'{yaw_of(p.orientation):.5f}', f'{tw.linear.x:.4f}', f'{tw.angular.z:.4f}'])
        elif typ == 'geometry_msgs/msg/Twist':
            w = writer('cmdvel', topic, ['t_s', 'vx', 'wz'])
            w.writerow([f'{t:.4f}', f'{m.linear.x:.4f}', f'{m.angular.z:.4f}'])
        elif typ == 'nav_msgs/msg/Path':
            pts = [(q.pose.position.x, q.pose.position.y) for q in m.poses]
            L = sum(math.hypot(x2 - x1, y2 - y1) for (x1, y1), (x2, y2) in zip(pts, pts[1:]))
            w = writer('path', topic, ['t_s', 'n_diem', 'x_dau', 'y_dau', 'x_cuoi', 'y_cuoi', 'dai_m'])
            if pts:
                w.writerow([f'{t:.4f}', len(pts), f'{pts[0][0]:.3f}', f'{pts[0][1]:.3f}',
                            f'{pts[-1][0]:.3f}', f'{pts[-1][1]:.3f}', f'{L:.3f}'])
    for f in files.values():
        f.close()

    dur = 0.0 if t0 is None else t
    print(f'Bag {a.bag}: {dur:.1f} s')
    for topic, n in sorted(count.items()):
        hz = n / dur if dur > 0 else 0
        print(f'  {topic:40s} {types[topic]:32s} {n:7d} ban tin  ~{hz:5.1f} Hz')
    print(f'CSV -> {out}/')
    for (kind, topic) in sorted(writers):
        print(f'  {kind}__{topic.strip("/").replace("/", "_")}.csv')


if __name__ == '__main__':
    main()
