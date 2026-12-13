#!/usr/bin/env python3
"""
maps_on_plan.py — draw SLAM maps side by side, each placed on the tape-measured floor plan
(the figure example/maps/maps_1_vs_2_robots.png in the README).

Each map is aligned to the plan exactly as in map_vs_plan.py (coarse search over rotation and offset,
then ICP with rotation and translation only), then resampled into the plan frame.

  python3 eval/maps_on_plan.py eval/plan5.json \
      ~/maps/map_single_r1_c3.yaml "1 robot (configuration D, run c3)" \
      ~/maps/map_swarm_et4.yaml   "2 robots, merged map (configuration E, run et4)" \
      --out example/maps/maps_1_vs_2_robots.png
"""
import argparse, os, sys, textwrap
import numpy as np
import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import map_vs_plan as mvp


def read_yaml(path):
    info = {}
    for line in open(path):
        k, _, v = line.partition(':')
        info[k.strip()] = v.strip()
    res = float(info['resolution'])
    ox, oy = [float(s) for s in info['origin'].strip('[]').split(',')[:2]]
    img = cv2.imread(os.path.join(os.path.dirname(os.path.abspath(path)), info['image']), cv2.IMREAD_GRAYSCALE)
    return img, res, ox, oy


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('plan')
    ap.add_argument('maps', nargs='+', help='pairs: map.yaml "title"')
    ap.add_argument('--out', default='maps_on_plan.png')
    ap.add_argument('--step', type=float, default=0.01, help='output pixel size (m)')
    a = ap.parse_args()
    pairs = list(zip(a.maps[0::2], a.maps[1::2]))

    plan = mvp.load_plan(a.plan)
    ref = mvp.sample_segs(plan['segs'] + plan['obs'])
    tree = mvp.cKDTree(ref)
    lo = plan['verts'].min(0) - 0.25
    hi = plan['verts'].max(0) + 0.25
    xs = np.arange(lo[0], hi[0], a.step)
    ys = np.arange(lo[1], hi[1], a.step)
    X, Y = np.meshgrid(xs, ys)

    plt.rcParams.update({'font.size': 9, 'axes.titlesize': 9})
    fig, axes = plt.subplots(1, len(pairs), figsize=(3.6 * len(pairs), 5.4))
    axes = np.atleast_1d(axes)
    for ax, (yaml_path, title) in zip(axes, pairs):
        src, _, _ = mvp.load_map(yaml_path)
        R, t = mvp.coarse(src, tree, ref)
        R, t, _ = mvp.icp(src, tree, ref, R, t, cut=0.5)
        R, t, _ = mvp.icp(src, tree, ref, R, t, cut=0.30)
        img, res, ox, oy = read_yaml(yaml_path)
        h = img.shape[0]
        Q = (np.stack([X.ravel(), Y.ravel()], 1) - t) @ R          # plan frame -> map frame
        col = ((Q[:, 0] - ox) / res - 0.5).reshape(X.shape).astype(np.float32)
        row = ((h - 1) - ((Q[:, 1] - oy) / res - 0.5)).reshape(X.shape).astype(np.float32)
        occ = cv2.remap((img < 50).astype(np.float32), col, row, cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        free = cv2.remap((img > 250).astype(np.float32), col, row, cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        disp = np.full(X.shape, 0.82)
        disp[free > 0.5] = 1.0
        disp[occ > 0.35] = 0.0
        ax.imshow(disp, cmap='gray', vmin=0, vmax=1, origin='lower',
                  extent=[xs[0], xs[-1], ys[0], ys[-1]], interpolation='antialiased')
        for p, q in plan['segs'] + plan['obs']:
            ax.plot([p[0], q[0]], [p[1], q[1]], color='#2b6cb0', lw=0.9, alpha=0.9)
        ax.set_title(title, loc='left')
        ax.set_aspect('equal')
        ax.set_xticks([])
        ax.set_yticks([])
        for s in ax.spines.values():
            s.set_visible(False)
        print(f'{os.path.basename(yaml_path)}: rotation {np.degrees(np.arctan2(R[1, 0], R[0, 0])):.1f} deg')
    # thanh ti le 1 m dat BEN DUOI ban do (ngoai vung anh), khong de len map
    for ax in axes:
        ax.set_ylim(ys[0] - 0.45, ys[-1])
        ax.set_xlim(xs[0], xs[-1])
    yb = ys[0] - 0.30
    axes[0].plot([xs[0], xs[0] + 1.0], [yb, yb], color='k', lw=2, solid_capstyle='butt')
    axes[0].text(xs[0] + 1.05, yb, '1 m', ha='left', va='center', fontsize=8)
    note = ('Black: walls in the SLAM map. Blue: tape-measured floor plan. '
            'Maps placed on the plan by ICP (rotation and translation only).')
    note = textwrap.fill(note, width=int(fig.get_figwidth() * 17))
    fig.text(0.01, 0.01, note, fontsize=7, color='#555555', va='bottom')
    fig.tight_layout(rect=(0, 0.03 * (note.count('\n') + 1), 1, 1))
    fig.savefig(a.out, dpi=200, bbox_inches='tight', pad_inches=0.05)
    print('saved', a.out)


if __name__ == '__main__':
    main()
