#!/usr/bin/env python3
"""
plot_results.py — tao lai TOAN BO hinh va bang ket qua cua bao cao tu file do goc.

Nguon du lieu (do cac script cua de tai ghi ra trong /maps):
  explore_multi_log_<tag>.csv   (explore_metrics_multi.py / explore_metrics.py) -> dien tich theo thoi gian
  traffic_<tag>.txt, traffic_<tag>_dist.csv  (traffic_manager.py)             -> khoang cach 2 robot, nhuong, ket
  <map>.yaml + <map>.pgm + plan5.json         (map_saver + do thuoc)          -> sai so ban do (map_vs_plan.py)

Cach dung:
  python3 scripts/plot_results.py --data data --out figures
  python3 scripts/plot_results.py --data data --out figures --plan data/plan5.json --maps "data/maps/*.yaml"
  python3 scripts/plot_results.py --group "1 robot (D)=*single*" --group "2 robot (D)=swarm_d*"

Nhom mac dinh theo tag: *single* (vd single_r1_c1) = 1 robot cau hinh D; swarm_d* = 2 robot cau hinh D;
swarm_e* (vd swarm_et4) = 2 robot cau hinh E.
File nao thieu thi bo qua va bao ra man hinh, khong dung chuong trinh.

Ket qua trong --out:
  F1_dien_tich_theo_thoi_gian.png   dien tich da biet theo thoi gian, moi lan chay 1 duong mo + duong trung binh
  F2_thoi_gian_dat_nguong.png       thoi gian dat cac nguong dien tich, tung lan chay + trung vi
  F3_khoang_cach_2_robot_<tag>.png  khoang cach 2 robot theo thoi gian (tu traffic_<tag>_dist.csv)
  F4_<map>_vs_plan.png              ban do chong len mat bang that (neu co --plan, --maps)
  T1_tung_lan_chay.csv, T2_theo_nhom.csv, T3_traffic.csv, T4_ban_do.csv  + bao_cao_so_lieu.md (moi bang dang Markdown)
"""
import argparse, csv, fnmatch, glob, math, os, re, sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
DEFAULT_GROUPS = ['1 robot (D)=*single*', '2 robot (D)=*swarm_d*', '2 robot (E)=*swarm_e*']
COLORS = ['#7A8B99', '#1F6F8B', '#D9822B', '#6A4C93', '#2E8B57']   # khong dung cap do/xanh la

_rc = {
    'font.size': 11, 'axes.labelsize': 11, 'axes.titlesize': 11, 'legend.fontsize': 10,
    'xtick.labelsize': 10, 'ytick.labelsize': 10, 'axes.spines.top': False, 'axes.spines.right': False,
    'axes.titlelocation': 'left', 'legend.frameon': False, 'savefig.dpi': 300, 'savefig.bbox': 'tight',
}
# matplotlib cu (Ubuntu 20.04 apt = 3.1) khong co mot so khoa -> bo qua khoa khong ho tro
plt.rcParams.update({k: v for k, v in _rc.items() if k in plt.rcParams})


# ------------------------------------------------------------------ doc du lieu
def read_csv(path):
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        return {}
    cols = {}
    for k in rows[0]:
        try:
            cols[k] = np.array([float(r[k]) for r in rows])
        except (TypeError, ValueError):
            pass
    return cols


def tag_of(path):
    m = re.search(r'log_(.+)\.csv$', os.path.basename(path))
    return m.group(1) if m else Path(path).stem


def load_run(path):
    c = read_csv(path)
    tcol = 't_s' if 't_s' in c else next((k for k in c if k.lower().startswith('t')), None)
    acol = 'known_all_m2' if 'known_all_m2' in c else next((k for k in c if 'known' in k or 'area' in k), None)
    if tcol is None or acol is None:
        print(f'  ! bo qua {path}: khong thay cot thoi gian / dien tich ({list(c)})')
        return None
    t, a = c[tcol], c[acol]
    keep = t > 0                      # truoc khi robot dau tien chay, t = 0
    t, a = np.r_[0.0, t[keep]], np.r_[a[~keep][-1] if (~keep).any() else a[0], a[keep]]
    dist_cols = [k for k in c if k.startswith('dist')]
    dist = sum(c[k][-1] for k in dist_cols) if dist_cols else float('nan')
    return dict(tag=tag_of(path), file=os.path.basename(path), t=t, a=a, dist=dist, n_robot=max(len(dist_cols), 1))


def first_time(t, a, level):
    i = np.nonzero(a >= level)[0]
    return float(t[i[0]]) if len(i) else float('nan')


# ------------------------------------------------------------------ bang
def fmt(x, nd=1):
    return '-' if x is None or (isinstance(x, float) and math.isnan(x)) else f'{x:.{nd}f}'


def mean_sd(v, nd=1):
    v = np.array([x for x in v if not math.isnan(x)])
    if len(v) == 0:
        return '-'
    if len(v) == 1:
        return f'{v[0]:.{nd}f} (n = 1)'
    return f'{v.mean():.{nd}f} ± {v.std(ddof=1):.{nd}f} (n = {len(v)})'


def write_table(path, header, rows):
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


def md_table(header, rows):
    s = '| ' + ' | '.join(header) + ' |\n|' + '---|' * len(header) + '\n'
    return s + ''.join('| ' + ' | '.join(str(x) for x in r) + ' |\n' for r in rows)


# ------------------------------------------------------------------ hinh
def fig_area(groups, out):
    fig, ax = plt.subplots(figsize=(7.0, 3.6))
    tmax = max(r['t'][-1] for runs in groups.values() for r in runs)
    grid = np.arange(0, tmax + 2, 2.0)
    ends = []
    for (name, runs), col in zip(groups.items(), COLORS):
        for r in runs:
            ax.plot(r['t'], r['a'], color=col, lw=0.8, alpha=0.35)
        # trung binh tren luoi chung; sau khi 1 lan chay ket thuc giu gia tri cuoi
        M = np.array([np.interp(grid, r['t'], r['a']) for r in runs])
        ax.plot(grid, M.mean(0), color=col, lw=2.2)
        ends.append([M.mean(0)[-1], f'{name}, n = {len(runs)}', col])
    # nhan cuoi duong: gian cach toi thieu 6 % truc y de khong chong nhau
    ends.sort(reverse=True)           # tu tren xuong, day nhan duoi xuong
    ymax = max(e[0] for e in ends)
    for i in range(1, len(ends)):
        ends[i][0] = min(ends[i][0], ends[i - 1][0] - 0.06 * ymax)
    for y, lab, col in ends:
        ax.text(grid[-1] + tmax * 0.01, y, lab, color=col, va='center')
    ax.set_xlabel('Thời gian từ lúc robot đầu tiên chạy (s)')
    ax.set_ylabel('Diện tích đã biết (m²)')
    ax.set_title('Diện tích bản đồ chung theo thời gian\n(đường đậm = trung bình, đường mờ = từng lần chạy)', loc='left')
    ax.set_ylim(bottom=0)
    ax.margins(x=0.02)
    fig.savefig(out)
    plt.close(fig)


def fig_thresholds(groups, levels, out):
    fig, axes = plt.subplots(1, len(levels), figsize=(2.4 * len(levels) + 0.8, 3.2), sharey=True)
    axes = np.atleast_1d(axes)
    names = list(groups)
    rng = np.random.default_rng(0)
    for ax, lv in zip(axes, levels):
        for i, (name, col) in enumerate(zip(names, COLORS)):
            v = np.array([first_time(r['t'], r['a'], lv) for r in groups[name]])
            ok = v[~np.isnan(v)]
            if len(ok) == 0:
                ax.text(i, 0, 'không đạt', ha='center', va='bottom', color=col, fontsize=9)
                continue
            ax.scatter(i + rng.uniform(-0.08, 0.08, len(ok)), ok, s=22, color=col, alpha=0.7, zorder=3)
            ax.hlines(np.median(ok), i - 0.25, i + 0.25, color=col, lw=2.5, zorder=4)
        ax.set_xticks(range(len(names)))
        ax.set_xticklabels([n.replace(' (', '\n(') for n in names])
        ax.set_title(f'Đạt {lv:g} m²', loc='left')
        ax.set_xlim(-0.6, len(names) - 0.4)
    axes[0].set_ylabel('Thời gian (s), thấp hơn = tốt hơn')
    axes[0].set_ylim(bottom=0)
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def fig_traffic(dist_csv, out, conflict=0.60, close=0.50):
    c = read_csv(dist_csv)
    if 't_s' not in c:
        return False
    fig, ax = plt.subplots(figsize=(7.0, 3.0))
    ax.plot(c['t_s'], c['khoang_cach_m'], color=COLORS[1], lw=1.2)
    ax.axhline(conflict, color='0.4', ls='--', lw=0.9)
    ax.axhline(close, color='0.4', ls=':', lw=0.9)
    ax.text(c['t_s'][0], conflict, f'ngưỡng xung đột {conflict} m', va='bottom', ha='left', color='0.3', fontsize=9)
    ax.text(c['t_s'][0], close, f'gặp gần {close} m', va='top', ha='left', color='0.3', fontsize=9)
    i = int(np.argmin(c['khoang_cach_m']))
    ax.plot(c['t_s'][i], c['khoang_cach_m'][i], 'o', color=COLORS[2])
    ax.annotate(f'nhỏ nhất {c["khoang_cach_m"][i]:.2f} m', (c['t_s'][i], c['khoang_cach_m'][i]),
                xytext=(10, -4), va='top', textcoords='offset points', color=COLORS[2], fontsize=9)
    ax.set_xlabel('Thời gian (s)')
    ax.set_ylabel('Khoảng cách tâm 2 robot (m)')
    ax.set_title(f'Khoảng cách 2 robot ({Path(dist_csv).stem.replace("traffic_", "").replace("_dist", "")})', loc='left')
    ax.set_ylim(bottom=0)
    fig.savefig(out)
    plt.close(fig)
    return True


def parse_traffic(txt):
    s = open(txt, encoding='utf-8', errors='replace').read()
    g = lambda pat: (re.search(pat, s).group(1) if re.search(pat, s) else '-')
    return dict(tag=Path(txt).stem.replace('traffic_', ''), mode=g(r'\] (.+?) ==='),
                T=g(r'thoi gian (\d+) s'), dmin=g(r'nho nhat ([\d.]+) m'), p5=g(r'p5 ([\d.]+) m'),
                close=g(r'gap gan < [\d.]+ m: (\d+)'), n_yield=g(r'so lan nhuong: (\d+)'),
                t_yield=g(r'tong thoi gian nhuong: ([^\n]*)'), deadlock=g(r'ket doi dau: (\d+)'),
                backup=g(r'so lan lui: (\d+)'))


# ------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--data', default='data', help='thu muc chua csv/txt (tim ca thu muc con)')
    ap.add_argument('--out', default='figures')
    ap.add_argument('--group', action='append', help='"Ten nhom=mau_ten_tag" (lap lai duoc)')
    ap.add_argument('--levels', default='20,21,22', help='cac nguong dien tich (m2) de tinh thoi gian dat')
    ap.add_argument('--exclude', default='', help='tag bo ra, cach nhau dau phay (vd swarm_et3: SLAM robot 2 nhay)')
    ap.add_argument('--plan', help='planN.json (mat bang do thuoc) de cham ban do')
    ap.add_argument('--maps', help='mau file ban do .yaml, vd "data/maps/*.yaml"')
    a = ap.parse_args()

    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    levels = [float(x) for x in a.levels.split(',') if x]
    excl = {x.strip() for x in a.exclude.split(',') if x.strip()}
    md = ['# Số liệu kết quả (tạo bởi scripts/plot_results.py)\n']

    # ---- 1. kham pha
    files = sorted(glob.glob(os.path.join(a.data, '**', 'explore*log*.csv'), recursive=True))
    print(f'Tim thay {len(files)} file log kham pha trong {a.data}')
    runs = [r for r in (load_run(f) for f in files) if r and r['tag'] not in excl]
    groups = {}
    for spec in (a.group or DEFAULT_GROUPS):
        name, _, pat = spec.partition('=')
        sel = [r for r in runs if fnmatch.fnmatch(r['tag'], pat)]
        if sel:
            groups[name] = sel
        else:
            print(f'  - nhom "{name}" ({pat}): chua co file')
    if groups:
        rows = []
        for name, rs in groups.items():
            for r in rs:
                fin = r['a'][-1]
                rows.append([name, r['tag'], fmt(fin, 2)] + [fmt(first_time(r['t'], r['a'], lv), 0) for lv in levels]
                            + [fmt(first_time(r['t'], r['a'], p * fin), 0) for p in (0.90, 0.95, 0.99)]
                            + [fmt(r['t'][-1], 0), fmt(r['dist'], 2), r['file']])
        h1 = ['nhóm', 'tag', 'diện tích cuối (m²)'] + [f't đạt {lv:g} m² (s)' for lv in levels] + \
             ['t 90 % (s)', 't 95 % (s)', 't 99 % (s)', 'thời gian log (s)', 'tổng quãng đường (m)', 'file nguồn']
        write_table(out / 'T1_tung_lan_chay.csv', h1, rows)
        rows2 = []
        for name, rs in groups.items():
            rows2.append([name, mean_sd([r['a'][-1] for r in rs], 2)]
                         + [mean_sd([first_time(r['t'], r['a'], lv) for r in rs]) for lv in levels]
                         + [mean_sd([r['dist'] for r in rs], 2)])
        h2 = ['nhóm', 'diện tích cuối (m²)'] + [f't đạt {lv:g} m² (s)' for lv in levels] + ['tổng quãng đường (m)']
        write_table(out / 'T2_theo_nhom.csv', h2, rows2)
        md += ['## T1. Từng lần chạy\n', md_table(h1, rows), '\n## T2. Theo nhóm (trung bình ± độ lệch chuẩn)\n',
               md_table(h2, rows2)]
        fig_area(groups, out / 'F1_dien_tich_theo_thoi_gian.png')
        fig_thresholds(groups, levels, out / 'F2_thoi_gian_dat_nguong.png')
        print('  -> F1, F2, T1, T2')

    # ---- 2. traffic
    tx = sorted(glob.glob(os.path.join(a.data, '**', 'traffic_*.txt'), recursive=True))
    if tx:
        tr = [parse_traffic(f) for f in tx]
        h3 = ['tag', 'chế độ', 'thời gian (s)', 'k/c nhỏ nhất (m)', 'p5 (m)', 'số lần < 0.5 m', 'số lần nhường',
              'thời gian nhường', 'kẹt đối đầu', 'lùi']
        r3 = [[t['tag'], t['mode'], t['T'], t['dmin'], t['p5'], t['close'], t['n_yield'], t['t_yield'],
               t['deadlock'], t['backup']] for t in tr]
        write_table(out / 'T3_traffic.csv', h3, r3)
        md += ['\n## T3. traffic_manager\n', md_table(h3, r3)]
        print(f'  -> T3 ({len(tr)} file traffic)')
    for d in sorted(glob.glob(os.path.join(a.data, '**', 'traffic_*_dist.csv'), recursive=True)):
        tag = Path(d).stem.replace('traffic_', '').replace('_dist', '')
        if fig_traffic(d, out / f'F3_khoang_cach_2_robot_{tag}.png'):
            print(f'  -> F3 {tag}')

    # ---- 3. ban do so voi mat bang
    if a.plan and a.maps:
        sys.path.insert(0, str(HERE))
        import map_vs_plan as mvp     # cung thu muc scripts/
        plan = mvp.load_plan(a.plan)
        h4 = ['bản đồ', 'RMSE (cm)', 'MAE (cm)', 'p95 (cm)', 'đầy đủ ≤ 5 cm', 'điểm lạ > 15 cm',
              'ngang map (m)', 'ngang thật (m)', 'tỉ lệ (%)']
        r4 = []
        for mp in sorted(glob.glob(a.maps)):
            if 'image:' not in open(mp).read():      # bo qua yaml khong phai ban do (nav2_params...)
                continue
            r = mvp.evaluate(plan, mp)
            name = Path(mp).stem
            r4.append([name, f'{100 * r["rmse"]:.2f}', f'{100 * r["mae"]:.2f}', f'{100 * r["p95"]:.2f}',
                       f'{100 * r["complete5"]:.1f} %', f'{100 * r["outlier15"]:.1f} %', f'{r["width_map"]:.3f}',
                       f'{r["width_truth"]:.3f}', f'{100 * (1 / r["scale"] - 1):+.2f}'])
            mvp.save_png(plan, r, str(out / f'F4_{name}_vs_plan.png'))
            print(f'  -> F4 {name}')
        if r4:
            write_table(out / 'T4_ban_do.csv', h4, r4)
            md += ['\n## T4. Bản đồ so với mặt bằng đo thước\n', md_table(h4, r4)]

    (out / 'bao_cao_so_lieu.md').write_text('\n'.join(md), encoding='utf-8')
    print(f'Xong. Ket qua trong {out}/')


if __name__ == '__main__':
    main()
