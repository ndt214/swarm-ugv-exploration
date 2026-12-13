#!/usr/bin/env python3
"""
Danh gia dinh luong chat luong ban do 2D (occupancy grid .pgm + .yaml) cho phong hinh chu nhat.

Chi so tinh cho tung ban do:
  - Kich thuoc phong (rong x dai, m)       -> so voi do thuc te bang thuoc (--truth)
  - Do day tuong (cm)                      -> cang mong cang net; 1-2 o (5-10 cm) la tot
  - Do thang cua tuong: RMS lech khoi duong thang (cm)
  - Do vuong goc: sai lech goc giua 2 tuong ke nhau so voi 90 do
Chi so giua cac ban do (do lap lai):
  - Do lech kich thuoc giua cac lan quet (cm)
  - Chamfer distance: khoang cach trung binh giua tuong cua 2 ban do sau khi can chinh (cm)

Cach dung (PC, can python3 + numpy + scipy + opencv):
  python3 map_quality.py ~/maps/my_map.yaml ~/maps/my_map1.yaml ~/maps/my_map2.yaml
  python3 map_quality.py ~/maps/*.yaml --truth 3.20 3.90     # rong, dai do bang thuoc (m)
"""
import argparse
import itertools
import math
import os

import cv2
import numpy as np
from scipy.spatial import cKDTree


def load_map(yaml_path):
    res, image = 0.05, None
    with open(yaml_path) as f:
        for line in f:
            k, _, v = line.partition(':')
            k, v = k.strip(), v.strip()
            if k == 'resolution':
                res = float(v)
            elif k == 'image':
                image = v
    img_path = os.path.join(os.path.dirname(yaml_path), image)
    img = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise SystemExit('Khong doc duoc anh: ' + img_path)
    occ = np.argwhere(img < 50)[:, ::-1].astype(float)   # (x, y) theo pixel
    occ[:, 1] = img.shape[0] - occ[:, 1]                  # y huong len
    return occ * res, res


def rot(pts, deg):
    t = math.radians(deg)
    c, s = math.cos(t), math.sin(t)
    return pts @ np.array([[c, -s], [s, c]]).T


def best_angle(pts, res):
    """Goc xoay lam tuong song song truc nhat (histogram nhon nhat)."""
    best, best_score = 0.0, -1
    for a in np.arange(0, 90, 0.25):
        p = rot(pts, a)
        score = 0
        for k in (0, 1):
            h, _ = np.histogram(p[:, k], bins=np.arange(p[:, k].min(), p[:, k].max() + res, res))
            score += float((h.astype(float) ** 2).sum())
        if score > best_score:
            best, best_score = a, score
    return best


def two_walls(coord, res, min_gap=1.0):
    """Tim 2 dinh histogram lon nhat cach nhau > min_gap (2 tuong doi dien)."""
    bins = np.arange(coord.min() - res, coord.max() + 2 * res, res)
    h, e = np.histogram(coord, bins=bins)
    centers = (e[:-1] + e[1:]) / 2
    order = np.argsort(h)[::-1]
    first = centers[order[0]]
    for i in order[1:]:
        if abs(centers[i] - first) > min_gap:
            return sorted([first, centers[i]])
    raise ValueError('Khong tim thay 2 tuong doi dien')


def fit_line(pts):
    """Fit duong thang (total least squares). Tra ve tam, vector huong, phan du vuong goc."""
    c = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts - c)
    d = vt[0]
    n = np.array([-d[1], d[0]])
    return c, d, (pts - c) @ n


def analyse(pts, res, band=0.15):
    a = best_angle(pts, res)
    p = rot(pts, a)
    x0, x1 = two_walls(p[:, 0], res)
    y0, y1 = two_walls(p[:, 1], res)
    m = 0.10  # bo 10 cm o goc de khong lan sang tuong ke ben
    walls = {
        'trai':  p[(abs(p[:, 0] - x0) < band) & (p[:, 1] > y0 + m) & (p[:, 1] < y1 - m)],
        'phai':  p[(abs(p[:, 0] - x1) < band) & (p[:, 1] > y0 + m) & (p[:, 1] < y1 - m)],
        'duoi':  p[(abs(p[:, 1] - y0) < band) & (p[:, 0] > x0 + m) & (p[:, 0] < x1 - m)],
        'tren':  p[(abs(p[:, 1] - y1) < band) & (p[:, 0] > x0 + m) & (p[:, 0] < x1 - m)],
    }
    out = {'angle': a, 'walls': {}, 'aligned': p, 'box': (x0, x1, y0, y1)}
    for name, w in walls.items():
        c, d, r = fit_line(w)
        # do day CUC BO: tai moi vi tri doc tuong (moi o), be ngang cua dai diem chiem
        along = (w - c) @ d
        idx = np.round(along / res).astype(int)
        th, mid = [], []
        for k in np.unique(idx):
            rr = r[idx == k]
            th.append(rr.max() - rr.min() + res)
            mid.append((rr.max() + rr.min()) / 2)
        mid = np.array(mid)
        out['walls'][name] = dict(c=c, d=d, n=len(w),
                                  rms=float(np.sqrt((mid ** 2).mean())),
                                  thick=float(np.median(th)), thick95=float(np.percentile(th, 95)))
    W = out['walls']
    # kich thuoc: khoang cach giua 2 duong fit tai tam phong
    out['width'] = abs((W['phai']['c'] - W['trai']['c'])[0])
    out['height'] = abs((W['tren']['c'] - W['duoi']['c'])[1])

    def ang(u, v):
        return math.degrees(math.acos(min(1.0, abs(float(u @ v)))))
    out['ortho'] = [abs(90 - ang(W[a_]['d'], W[b]['d']))
                    for a_, b in (('trai', 'duoi'), ('duoi', 'phai'), ('phai', 'tren'), ('tren', 'trai'))]
    out['parallel'] = [ang(W['trai']['d'], W['phai']['d']), ang(W['tren']['d'], W['duoi']['d'])]
    return out


def wall_points(r):
    x0, x1, y0, y1 = r['box']
    p = r['aligned']
    keep = (p[:, 0] > x0 - 0.3) & (p[:, 0] < x1 + 0.3) & (p[:, 1] > y0 - 0.3) & (p[:, 1] < y1 + 0.3)
    q = p[keep]
    return q - np.array([(x0 + x1) / 2, (y0 + y1) / 2])


def chamfer(a, b):
    """Can chinh b theo a (thu 4 goc 0/90/180/270 + ICP tinh tien/xoay nho), tra ve chamfer (m)."""
    best = None
    for k in range(4):
        bb = rot(b, 90 * k)
        for _ in range(20):  # ICP 2D don gian
            tree = cKDTree(a)
            _, idx = tree.query(bb)
            src, dst = bb, a[idx]
            cs, cd = src.mean(0), dst.mean(0)
            u, _, vt = np.linalg.svd((src - cs).T @ (dst - cd))
            R = (u @ vt).T
            if np.linalg.det(R) < 0:
                vt[-1] *= -1
                R = (u @ vt).T
            bb = (bb - cs) @ R.T + cd
        d1, _ = cKDTree(a).query(bb)
        d2, _ = cKDTree(bb).query(a)
        val = (d1.mean() + d2.mean()) / 2
        if best is None or val < best:
            best = val
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('yaml', nargs='+')
    ap.add_argument('--truth', nargs=2, type=float, metavar=('RONG', 'DAI'),
                    help='kich thuoc phong do bang thuoc (m)')
    a = ap.parse_args()

    results = {}
    for y in a.yaml:
        pts, res = load_map(y)
        r = analyse(pts, res)
        if r['width'] > r['height']:   # quy uoc: rong <= dai
            r['width'], r['height'] = r['height'], r['width']
        results[os.path.basename(y)] = r

    print('\n=========== CHAT LUONG TUNG BAN DO ===========')
    hdr = '{:<16}{:>9}{:>9}{:>12}{:>12}{:>12}{:>12}'
    print(hdr.format('Ban do', 'Rong(m)', 'Dai(m)', 'Day(cm)', 'Day p95', 'Thang(cm)', 'Vuong(do)'))
    for name, r in results.items():
        W = r['walls'].values()
        print(hdr.format(name, '%.3f' % r['width'], '%.3f' % r['height'],
                         '%.1f' % (100 * np.mean([w['thick'] for w in W])),
                         '%.1f' % (100 * max(w['thick95'] for w in W)),
                         '%.2f' % (100 * np.mean([w['rms'] for w in W])),
                         '%.2f' % max(r['ortho'])))
    print('  Day = do day tuong cuc bo (trung vi; p95 = 5% doan day nhat). Thang = RMS tam tuong lech khoi duong thang.')
    print('  Vuong = sai lech lon nhat so voi 90 do giua 2 tuong ke nhau.')

    if a.truth:
        tw, th = sorted(a.truth)
        print('\n=========== SO VOI DO THUC TE (%.2f x %.2f m) ===========' % (tw, th))
        for name, r in results.items():
            ew, eh = r['width'] - tw, r['height'] - th
            print('{:<16} rong {:+.1f} cm ({:+.1f}%)   dai {:+.1f} cm ({:+.1f}%)'.format(
                name, 100 * ew, 100 * ew / tw, 100 * eh, 100 * eh / th))

    if len(results) > 1:
        print('\n=========== DO LAP LAI GIUA CAC LAN QUET ===========')
        ws = [r['width'] for r in results.values()]
        hs = [r['height'] for r in results.values()]
        print('Rong: TB %.3f m, do lech chuan %.1f cm | Dai: TB %.3f m, do lech chuan %.1f cm'
              % (np.mean(ws), 100 * np.std(ws), np.mean(hs), 100 * np.std(hs)))
        pts = {n: wall_points(r) for n, r in results.items()}
        for n1, n2 in itertools.combinations(pts, 2):
            print('Chamfer {} <-> {}: {:.1f} cm'.format(n1, n2, 100 * chamfer(pts[n1], pts[n2])))
        print('  Chamfer = khoang cach trung binh giua tuong cua 2 ban do sau khi can chinh.')

    print('\nNguong tham khao (lidar A1, o 5 cm): day tuong <= 10 cm, thang <= 2 cm, vuong <= 2 do,')
    print('kich thuoc lech <= 2-3%, chamfer giua cac lan quet <= 5 cm.')


if __name__ == '__main__':
    main()
