#!/usr/bin/env python3
"""
map_align.py — tim vi tri tuong doi giua 2 ban do (robot2/map so voi robot1/map) bang ICP,
roi in ra lenh static_transform_publisher map -> robot2/map cho dung.

1) Luu 2 ban do dang chay (trong container PC):
     ros2 run nav2_map_server map_saver_cli -t /robot1/map -f /maps/swarm_r1
     ros2 run nav2_map_server map_saver_cli -t /robot2/map -f /maps/swarm_r2
2) Chay:
     python3 /maps/map_align.py /maps/swarm_r1.yaml /maps/swarm_r2.yaml --guess 0 1.0 0
   --guess x y yaw_do : vi tri robot 2 so voi robot 1 luc xuat phat (uoc luong, de tim nhanh hon)
Ket qua: x, y, yaw cua robot2/map trong he robot1/map (= map), sai so trung binh sau can chinh.
"""
import argparse, math, os
import numpy as np
import cv2
from scipy.spatial import cKDTree


def load_pts(yaml_path):
    info = {}
    for line in open(yaml_path):
        k, _, v = line.partition(':')
        info[k.strip()] = v.strip()
    res = float(info['resolution'])
    ox, oy = [float(s) for s in info['origin'].strip('[]').split(',')[:2]]
    img = cv2.imread(os.path.join(os.path.dirname(os.path.abspath(yaml_path)), info['image']),
                     cv2.IMREAD_GRAYSCALE)
    h = img.shape[0]
    occ = np.argwhere(img < 50)
    return np.c_[ox + (occ[:, 1] + 0.5) * res, oy + (h - 1 - occ[:, 0] + 0.5) * res]


def R2(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s], [s, c]])


def icp(src, tree, ref, R, t, cut, iters=80):
    for _ in range(iters):
        q = src @ R.T + t
        d, idx = tree.query(q)
        m = d < cut
        if m.sum() < 20:
            break
        A, B = src[m], ref[idx[m]]
        ca, cb = A.mean(0), B.mean(0)
        U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
        D = np.diag([1, np.sign(np.linalg.det(Vt.T @ U.T))])
        Rn = Vt.T @ D @ U.T
        tn = cb - Rn @ ca
        if np.allclose(Rn, R, atol=1e-8) and np.allclose(tn, t, atol=1e-8):
            break
        R, t = Rn, tn
    return R, t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('map1'); ap.add_argument('map2')
    ap.add_argument('--guess', nargs=3, type=float, default=[0, 1.0, 0], metavar=('X', 'Y', 'YAW_DEG'))
    ap.add_argument('--search', type=float, default=1.0, help='tim tinh tien +- m quanh guess')
    ap.add_argument('--yaw_search', type=float, default=20.0, help='tim goc +- do quanh guess')
    a = ap.parse_args()

    ref, src = load_pts(a.map1), load_pts(a.map2)
    tree = cKDTree(ref)
    gx, gy, gyaw = a.guess
    best = None
    for dyaw in np.arange(-a.yaw_search, a.yaw_search + 0.1, 1.0):
        R = R2(math.radians(gyaw + dyaw))
        for dx in np.arange(-a.search, a.search + 1e-6, 0.1):
            for dy in np.arange(-a.search, a.search + 1e-6, 0.1):
                t = np.array([gx + dx, gy + dy])
                d, _ = tree.query(src @ R.T + t)
                sc = np.mean(np.minimum(d, 0.3))
                if best is None or sc < best[0]:
                    best = (sc, R, t)
    R, t = best[1], best[2]
    R, t = icp(src, tree, ref, R, t, 0.30)
    R, t = icp(src, tree, ref, R, t, 0.15)
    d, _ = tree.query(src @ R.T + t)
    yaw = math.atan2(R[1, 0], R[0, 0])
    inl = d < 0.15
    print('robot2/map trong he robot1/map (= map):')
    print('  x = %+.3f m   y = %+.3f m   yaw = %+.2f do' % (t[0], t[1], math.degrees(yaw)))
    print('  diem trung (< 15 cm): %.0f%%   sai so TB: %.1f cm   RMS: %.1f cm'
          % (100 * inl.mean(), 100 * d[inl].mean(), 100 * np.sqrt((d[inl] ** 2).mean())))
    print('\nLenh TF (thay cho lenh map -> robot2/map dang chay):')
    print('  ros2 run tf2_ros static_transform_publisher --x %.3f --y %.3f --yaw %.4f '
          '--frame-id map --child-frame-id robot2/map' % (t[0], t[1], yaw))


if __name__ == '__main__':
    main()
