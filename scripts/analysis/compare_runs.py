#!/usr/bin/env python3
"""Compare many runs: one table (CSV + LaTeX) and summary figures (PDF).

Runs are grouped by bag prefix (the launch's bag_prefix, e.g. calm_sea / rough_sea),
so name experiment conditions with bag_prefix:=... when recording.

    python3 scripts/analysis/compare_runs.py ~/marea_bags -o ~/thesis_figs
    python3 scripts/analysis/compare_runs.py ~/marea_bags/calm_* ~/marea_bags/rough_* -o out

Each bag is analysed first (analyze_run.py) unless <bag>_analysis/metrics.json
already exists (use --redo to force).
"""

import argparse
import csv
import glob
import json
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import plots  # noqa: E402,F401  (rcParams for consistent figure style)

STAMP = re.compile(r'_\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}$')

# Columns of the LaTeX summary table: (metric, header, format).
TABLE = [
    ('pad_heave_std_m', 'Pad heave std [cm]', 'cm'),
    ('landed', 'Success [\\%]', '{:.0f}'),
    ('landing_time_s', 'Landing time [s]', '{:.1f}'),
    ('touch_xy_error_m', 'Touchdown $|e_{xy}|$ [cm]', 'cm'),
    ('touch_rel_vz_mps', 'Touchdown $v_{z,rel}$ [m/s]', '{:.2f}'),
    ('comp_gap_std_m', 'COMP gap std [cm]', 'cm'),
    ('vision_xy_err_rms_m', 'Vision RMS [cm]', 'cm'),
    ('sonar_noise_std_m', 'Sonar std [cm]', 'cm'),
]


# Metrics in the statistics table (stats_table.tex): (metric, label, scale, unit).
STATS = [
    ('landing_time_s', 'Landing time', 1, 's'),
    ('touch_xy_error_m', 'Touchdown horizontal error', 100, 'cm'),
    ('touch_rel_vz_mps', 'Relative $v_z$ at contact', 1, 'm/s'),
    ('go_to_touch_s', 'GO to touchdown', 1, 's'),
    ('comp_gap_std_m', 'COMP gap std', 100, 'cm'),
    ('track_xy_rms_comp_m', 'COMP horizontal tracking RMS', 100, 'cm'),
    ('track_z_rms_comp_m', 'COMP vertical tracking RMS', 100, 'cm'),
    ('vision_xy_err_rms_m', 'Vision horizontal RMS', 100, 'cm'),
    ('pad_seen_fraction', 'Pad seen (frames)', 100, '\\%'),
    ('sonar_noise_std_m', 'Sonar noise std', 100, 'cm'),
    ('heave_vel_pred_rms_mps', 'Heave velocity prediction RMS', 100, 'cm/s'),
    ('spa_roll_pred_rms_deg', 'SPA roll prediction RMS', 1, 'deg'),
    ('spa_pitch_pred_rms_deg', 'SPA pitch prediction RMS', 1, 'deg'),
    ('spa_roll_rate_pred_rms_degps', 'SPA roll rate prediction RMS', 1, 'deg/s'),
    ('spa_pitch_rate_pred_rms_degps', 'SPA pitch rate prediction RMS', 1, 'deg/s'),
    ('pad_heave_std_m', 'Pad heave std (sea state)', 100, 'cm'),
    ('pad_roll_std_deg', 'Pad roll std (sea state)', 1, 'deg'),
]
STAT_NAMES = ['n', 'mean', 'std', 'median', 'min', 'max']


def stats(vals):
    v = np.array([x for x in vals if isinstance(x, (int, float)) and not math.isnan(x)], dtype=float)
    if len(v) == 0:
        return dict(n=0, mean=np.nan, std=np.nan, median=np.nan, min=np.nan, max=np.nan)
    return dict(n=len(v), mean=float(v.mean()), std=float(v.std(ddof=1)) if len(v) > 1 else 0.0,
                median=float(np.median(v)), min=float(v.min()), max=float(v.max()))


def write_stats(runs, by, groups, out):
    """stats_by_condition.csv: n/mean/std/median/min/max of EVERY numeric metric per condition
    (and 'all'); stats_table.tex: the same for the STATS metrics, as a booktabs table."""
    numeric = [k for k in runs[0] if k != 'group' and isinstance(runs[0].get(k), (int, float))]
    cols = groups + (['all'] if len(groups) > 1 else [])
    sets = dict(by, all=runs)
    with open(os.path.join(out, 'stats_by_condition.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['metric', 'condition'] + STAT_NAMES)
        for k in numeric:
            for g in cols:
                st = stats([r.get(k) for r in sets[g]])
                w.writerow([k, g] + [st[n] for n in STAT_NAMES])
    f1 = lambda x: '--' if np.isnan(x) else f'{x:.2f}' if abs(x) < 10 else f'{x:.1f}'
    lines = ['\\begin{tabular}{llrcccc}', '\\toprule',
             'Metric & Condition & $n$ & Mean $\\pm$ SD & Median & Min & Max \\\\', '\\midrule']
    for key, label, k, unit in STATS:
        rows = [(g, stats([r.get(key) for r in sets[g]])) for g in cols]
        rows = [(g, st) for g, st in rows if st['n'] > 0]
        for i, (g, st) in enumerate(rows):
            name = f'{label} [{unit}]' if i == 0 else ''
            lines.append(f"{name} & {g.replace('_', chr(92) + '_')} & {st['n']} & "
                         f"{f1(st['mean'] * k)} $\\pm$ {f1(st['std'] * k)} & {f1(st['median'] * k)} & "
                         f"{f1(st['min'] * k)} & {f1(st['max'] * k)} \\\\")
        if rows:
            lines.append('\\addlinespace')
    lines += ['\\bottomrule', '\\end{tabular}']
    with open(os.path.join(out, 'stats_table.tex'), 'w') as f:
        f.write('\n'.join(lines) + '\n')


def find_bags(paths):
    bags = []
    for p in paths:
        p = os.path.expanduser(p)
        if os.path.isfile(os.path.join(p, 'metadata.yaml')):
            bags.append(p)
        else:
            bags += sorted(os.path.dirname(m) for m in glob.glob(os.path.join(p, '*', 'metadata.yaml')))
    return [b for b in bags if not b.endswith('_analysis')]


def group_of(bag):
    return STAMP.sub('', os.path.basename(os.path.normpath(bag)))


def load_metrics(bag, redo):
    path = os.path.normpath(bag) + '_analysis'
    js = os.path.join(path, 'metrics.json')
    if redo or not os.path.isfile(js):
        from analyze_run import analyze
        m, _, _ = analyze(bag)
        return m
    with open(js) as f:
        return json.load(f)


def fmt(vals, f, key):
    v = np.array([x for x in vals if x is not None and not math.isnan(x)], dtype=float)
    if len(v) == 0:
        return '--'
    if key == 'landed':
        return f'{100 * v.mean():.0f} ({len(v)})'
    if f == 'cm':
        v = v * 100.0; f = '{:.1f}'
    return (f.format(v.mean()) + ' $\\pm$ ' + f.format(v.std())) if len(v) > 1 else f.format(v.mean())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('paths', nargs='+', help='bag folders, or folders containing bags')
    ap.add_argument('-o', '--out', default='comparison', help='output folder')
    ap.add_argument('--redo', action='store_true', help='re-analyse bags even if metrics exist')
    ap.add_argument('--pad-size', type=float, help='pad side length [m]: draws the pad outline in compare_touchdown.pdf')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    runs = []
    for bag in find_bags(a.paths):
        m = load_metrics(bag, a.redo)
        m['group'] = group_of(bag)
        runs.append(m)
    if not runs:
        sys.exit('no bags found')

    keys = ['group'] + [k for k in runs[0] if k != 'group']
    with open(os.path.join(a.out, 'all_runs.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction='ignore'); w.writeheader(); w.writerows(runs)

    groups = sorted({r['group'] for r in runs})
    by = {g: [r for r in runs if r['group'] == g] for g in groups}
    write_stats(runs, by, groups, a.out)

    # LaTeX table: mean +/- std per group (\usepackage{booktabs}).
    lines = ['\\begin{tabular}{l' + 'c' * len(TABLE) + '}', '\\toprule',
             'Condition & ' + ' & '.join(h for _, h, _ in TABLE) + ' \\\\', '\\midrule']
    for g in groups:
        cells = [fmt([r.get(k) for r in by[g]], f, k) for k, _, f in TABLE]
        lines.append(g.replace('_', '\\_') + ' & ' + ' & '.join(cells) + ' \\\\')
    lines += ['\\bottomrule', '\\end{tabular}']
    with open(os.path.join(a.out, 'summary_table.tex'), 'w') as f:
        f.write('\n'.join(lines) + '\n')

    # Box plots of the main error metrics per group.
    for key, label in [('touch_xy_error_m', 'Touchdown horizontal error [m]'),
                       ('touch_rel_vz_mps', 'Touchdown relative vertical speed [m/s]'),
                       ('vision_xy_err_rms_m', 'Vision horizontal RMS error [m]'),
                       ('landing_time_s', 'Landing time [s]')]:
        data = [[r[key] for r in by[g] if r.get(key) is not None and not math.isnan(r[key])] for g in groups]
        if not any(data):
            continue
        fig, ax = plt.subplots(figsize=(plots.W * 0.7, 2.6))
        ax.boxplot([d if d else [np.nan] for d in data])
        ax.set_xticks(range(1, len(groups) + 1))
        ax.set_xticklabels(groups)   # (works on old and new matplotlib)
        ax.set_ylabel(label)
        fig.savefig(os.path.join(a.out, f'compare_{key}.pdf'))
        plt.close(fig)

    # Performance against the disturbance (sea state): one point per run, one colour per condition.
    pairs = [('touch_xy_error_m', 'Touchdown $|e_{xy}|$ [cm]', 100), ('touch_rel_vz_mps', 'Relative $v_z$ at contact [m/s]', 1),
             ('landing_time_s', 'Landing time [s]', 1), ('track_z_rms_comp_m', 'COMP height tracking RMS [cm]', 100)]
    xs = {g: np.array([r.get('pad_heave_std_m', np.nan) for r in by[g]], float) * 100 for g in groups}
    if any(np.any(np.isfinite(v)) for v in xs.values()):
        fig, axes = plt.subplots(2, 2, figsize=(plots.W, plots.W * 0.62))
        for ax, (key, label, k) in zip(axes.flat, pairs):
            for i, g in enumerate(groups):
                y = np.array([r.get(key, np.nan) for r in by[g]], float) * k
                ax.plot(xs[g], y, 'os^Dv'[i % 5], ms=4, alpha=0.85, label=g)
            ax.set_ylabel(label, fontsize=8)
        for ax in axes[-1]:
            ax.set_xlabel('pad heave std [cm]')
        axes[0, 0].legend(fontsize=7)
        fig.tight_layout()
        fig.savefig(os.path.join(a.out, 'compare_vs_sea_state.pdf'))
        plt.close(fig)

    # Touchdown positions of all runs on one pad-centred plot, one colour per condition.
    pts = {g: ([r.get('touch_dx_m', np.nan) for r in by[g]], [r.get('touch_dy_m', np.nan) for r in by[g]]) for g in groups}
    if any(np.any(~np.isnan(np.asarray(dx, float))) for dx, _ in pts.values()):
        fig, ax = plt.subplots(figsize=(plots.W * 0.6, plots.W * 0.6))
        plots.touchdown_points(ax, pts, a.pad_size / 2 if a.pad_size else None)
        fig.savefig(os.path.join(a.out, 'compare_touchdown.pdf'))
        plt.close(fig)

    print(f'{len(runs)} runs in {len(groups)} groups -> {a.out}/ (all_runs.csv, stats_by_condition.csv, stats_table.tex, summary_table.tex, compare_*.pdf incl. compare_touchdown.pdf, compare_vs_sea_state.pdf)')


if __name__ == '__main__':
    main()
