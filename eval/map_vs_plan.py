#!/usr/bin/env python3
"""
map_vs_plan.py — so ban do SLAM (.yaml/.pgm) voi MAT BANG THAT do bang thuoc (planN.json)

Phuong phap:
  1. Mat bang: cac dinh da BINH SAI Bowditch + doan vach tu do + VAT CAN hinh chu nhat -> lay mau day (5 mm).
  2. Diem tuong cua map = tam cac o occupied (pixel < 50).
  3. Can chinh: do tim goc 0..360 (buoc 2 do) + tinh tien, roi ICP cung (xoay + tinh tien).
     - "ICP cat 30 cm": chi dung cac cap diem cach < 30 cm  -> RMSE, MAE, p95
     - "can 15 cm"    : ICP voi nguong 15 cm                 -> do day du (<=5 cm), ti le diem la (>15 cm)
  4. Ti le xich: ICP dong dang tren cap < 30 cm; in 1/s - 1 (>0 = map to hon thuc te).
  5. Kich thuoc ngang: tuong phai nhat - trai nhat cua mat bang, do tren map.
  6. Vung trong: so o free * dien tich o.

plan.json co the them:
  "obstacles": [ {"name": "hop", "x0": .., "y0": .., "x1": .., "y1": ..}, ... ]   (chu nhat, he toa do mat bang)

Cach dung:
  python3 map_vs_plan.py plan5.json map_a.yaml [map_b.yaml ...] [--png]
"""
import argparse, json, math, os
import numpy as np
from scipy.spatial import cKDTree
import cv2


def load_plan(path):
    P = json.load(open(path))
    legs = P['legs']
    pts = [np.zeros(2)]
    for dx, dy in legs:
        pts.append(pts[-1] + np.array([dx, dy], float))
    pts = np.array(pts)
    mis = pts[-1] - pts[0]
    L = np.r_[0, np.cumsum(np.hypot(*np.array(legs, float).T))]
    adj = pts - np.outer(L / L[-1], mis)
    adj = adj[:-1]
    segs = [(adj[i], adj[(i + 1) % len(adj)]) for i in range(len(adj))]
    for fv in P.get('free_walls', []):
        a = adj[fv['from']]
        segs.append((a, a + np.array(fv['vec'], float)))
    obs = []
    for o in P.get('obstacles', []):
        c = [np.array(p, float) for p in ((o['x0'], o['y0']), (o['x1'], o['y0']), (o['x1'], o['y1']), (o['x0'], o['y1']))]
        obs += [(c[i], c[(i + 1) % 4]) for i in range(4)]
    return dict(verts=adj, segs=segs, obs=obs, misclosure=mis, perimeter=L[-1], raw=pts,
                n_obs=len(P.get('obstacles', [])))


def sample_segs(segs, step=0.005):
    out = []
    for a, b in segs:
        n = max(2, int(np.linalg.norm(b - a) / step) + 1)
        out.append(a + np.linspace(0, 1, n)[:, None] * (b - a))
    return np.vstack(out)


def load_map(yaml_path):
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
    xy = np.c_[ox + (occ[:, 1] + 0.5) * res, oy + (h - 1 - occ[:, 0] + 0.5) * res]
    free_area = float((img > 250).sum()) * res * res
    return xy, res, free_area


def rot(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s], [s, c]])


def icp(src, tree, ref, R, t, cut, iters=60, scale=False):
    s = 1.0
    for _ in range(iters):
        q = s * src @ R.T + t
        d, idx = tree.query(q)
        m = d < cut
        if m.sum() < 10:
            break
        A, B = src[m], ref[idx[m]]
        ca, cb = A.mean(0), B.mean(0)
        H = (A - ca).T @ (B - cb)
        U, S, Vt = np.linalg.svd(H)
        D = np.diag([1, np.sign(np.linalg.det(Vt.T @ U.T))])
        Rn = Vt.T @ D @ U.T
        sn = (S * np.diag(D)).sum() / ((A - ca) ** 2).sum() if scale else 1.0
        tn = cb - sn * Rn @ ca
        done = np.allclose(Rn, R, atol=1e-7) and np.allclose(tn, t, atol=1e-7) and abs(sn - s) < 1e-7
        R, t, s = Rn, tn, sn
        if done:
            break
    return R, t, s


def coarse(src, tree, ref):
    best = None
    c_src, c_ref = src.mean(0), ref.mean(0)
    for deg in np.arange(0, 360, 2):
        R = rot(math.radians(deg))
        for dx in np.arange(-0.6, 0.61, 0.1):
            for dy in np.arange(-0.6, 0.61, 0.1):
                t = c_ref - R @ c_src + np.array([dx, dy])
                d, _ = tree.query(src @ R.T + t)
                sc = np.mean(np.minimum(d, 0.3))
                if best is None or sc < best[0]:
                    best = (sc, R, t)
    return best[1], best[2]


def evaluate(plan, yaml_path):
    ref = sample_segs(plan['segs'] + plan['obs'])
    tree = cKDTree(ref)
    src, res, free_area = load_map(yaml_path)
    R0, t0 = coarse(src, tree, ref)
    R0, t0, _ = icp(src, tree, ref, R0, t0, cut=0.5)

    R30, t30, _ = icp(src, tree, ref, R0, t0, cut=0.30)
    q30 = src @ R30.T + t30
    d30, _ = tree.query(q30)
    m = d30 < 0.30
    e = d30[m]
    out = dict(n_occ=len(src), rmse=np.sqrt((e ** 2).mean()), mae=e.mean(), p95=np.percentile(e, 95),
               inlier30=m.mean(), yaw=math.degrees(math.atan2(R30[1, 0], R30[0, 0])))

    R15, t15, _ = icp(src, tree, ref, R30, t30, cut=0.15)
    q15 = src @ R15.T + t15
    d15, _ = tree.query(q15)
    dref, _ = cKDTree(q15).query(ref)
    out['complete5'] = (dref <= 0.05).mean()
    out['outlier15'] = (d15 > 0.15).mean()

    _, _, s = icp(src, tree, ref, R30, t30, cut=0.30, scale=True)
    out['scale'] = s

    vert = [(a, b) for a, b in plan['segs'] if abs(b[0] - a[0]) < 0.02 and abs(b[1] - a[1]) > 0.5]
    left = min(vert, key=lambda s_: s_[0][0])
    right = max(vert, key=lambda s_: s_[0][0])

    def wall_x(seg):
        a, b = seg
        y0, y1 = sorted([a[1], b[1]])
        sel = (np.abs(q30[:, 0] - a[0]) < 0.15) & (q30[:, 1] > y0 + 0.1) & (q30[:, 1] < y1 - 0.1)
        return np.median(q30[sel, 0]) if sel.sum() >= 3 else float('nan')
    out['width_truth'] = right[0][0] - left[0][0]
    out['width_map'] = wall_x(right) - wall_x(left)
    out['free_area'] = free_area
    out['aligned'] = q30
    out['d30'] = d30
    return out


def save_png(plan, r, path):
    pts = np.vstack([r['aligned'], sample_segs(plan['segs'])])
    lo, hi = pts.min(0) - 0.2, pts.max(0) + 0.2
    S = 200
    W, H = ((hi - lo) * S).astype(int) + 1
    img = np.full((H, W, 3), 255, np.uint8)
    tp = lambda p: (int((p[0] - lo[0]) * S), int(H - 1 - (p[1] - lo[1]) * S))
    for a, b in plan['segs']:
        cv2.line(img, tp(a), tp(b), (200, 120, 0), 2)
    for a, b in plan['obs']:
        cv2.line(img, tp(a), tp(b), (0, 160, 0), 2)
    for p, d in zip(r['aligned'], r['d30']):
        cv2.circle(img, tp(p), 3, (0, 0, 220) if d < 0.15 else (0, 140, 255), -1)
    cv2.imwrite(path, img)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('plan')
    ap.add_argument('maps', nargs='+')
    ap.add_argument('--png', action='store_true', help='luu <map>_vs_plan.png (xanh duong = tuong, xanh la = vat can, do = map, cam = diem la)')
    a = ap.parse_args()
    plan = load_plan(a.plan)
    mx, my = plan['misclosure']
    print('Mat bang: %d dinh, %d vat can, chu vi %.3f m, sai so khep kin dx %+.1f cm, dy %+.1f cm (da binh sai Bowditch)'
          % (len(plan['verts']), plan['n_obs'], plan['perimeter'], 100 * mx, 100 * my))
    hdr = '{:<16}{:>7}{:>7}{:>7}{:>9}{:>9}{:>10}{:>10}{:>9}{:>9}'
    print('\n' + hdr.format('ban do', 'RMSE', 'MAE', 'p95', 'day du', 'diem la', 'ngang', '(that)', 'ti le', 'trong'))
    print(hdr.format('', 'cm', 'cm', 'cm', '<=5cm', '>15cm', 'm', 'm', '%', 'm2'))
    for mp in a.maps:
        r = evaluate(plan, mp)
        name = os.path.splitext(os.path.basename(mp))[0]
        print(hdr.format(name, '%.2f' % (100 * r['rmse']), '%.2f' % (100 * r['mae']), '%.2f' % (100 * r['p95']),
                         '%.1f%%' % (100 * r['complete5']), '%.1f%%' % (100 * r['outlier15']),
                         '%.3f' % r['width_map'], '%.3f' % r['width_truth'],
                         '%+.2f' % (100 * (1 / r['scale'] - 1)), '%.2f' % r['free_area']))
        if a.png:
            save_png(plan, r, os.path.splitext(mp)[0] + '_vs_plan.png')
    print('\n  RMSE/MAE/p95: ICP cat 30 cm, tinh tren diem < 30 cm | day du, diem la: can 15 cm')
    print('  ngang: tuong phai nhat - tuong trai nhat cua mat bang, do tren map | ti le: ICP dong dang, >0 = map to hon thuc te')


if __name__ == '__main__':
    main()
