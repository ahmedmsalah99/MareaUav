#!/usr/bin/env python3
"""Ultrasonic bench test: what the HC-SR04 really does (no flight needed).

Record (on the Pi), one bag per condition:
    ros2 run ultrasonic_sensor ultrasonic_sensor_node_Mocap2mav --ros-args -r __ns:=/splash &
    ros2 bag record -o ~/marea_bags/sonar_<condition> \\
        /splash/UltrasonicSensor/raw /splash/UltrasonicSensor/platform

Analyse (on the PC, ROS + workspace sourced):
    python3 scripts/analysis/sonar_bench.py ~/marea_bags/sonar_*        # one report per bag
    -> <bag>_sonar_bench/{sonar_bench.pdf, sonar_bench.json}

Reports: measurement rate and the gaps between measurements (freezes / delays),
valid fraction, the longest run of invalid readings (how long is_valid stays
false), the range actually measured, and raw vs filtered height over time.
"""

import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import plots  # noqa: E402  (figure style)

NS = '/splash'


def longest_true_run(t, flags):
    """Longest time span of consecutive True flags [s]."""
    best, start = 0.0, None
    for ti, f in zip(t, flags):
        if f and start is None:
            start = ti
        elif not f and start is not None:
            best, start = max(best, ti - start), None
    if start is not None:
        best = max(best, t[-1] - start)
    return float(best)


def analyse(bag):
    from bag_io import read_bag
    b = read_bag(bag, [NS + '/UltrasonicSensor/raw', NS + '/UltrasonicSensor/platform'])
    raw, filt = b.get(NS + '/UltrasonicSensor/raw', []), b.get(NS + '/UltrasonicSensor/platform', [])
    if not raw:
        sys.exit(f'{bag}: no {NS}/UltrasonicSensor/raw messages (rebuild ultrasonic_sensor with the raw topic)')

    t = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in raw])
    r = np.array([m.range for _, m in raw], dtype=float)
    valid = np.isfinite(r)
    tf = np.array([tt for tt, _ in filt]); zf = np.array([m.z_position for _, m in filt]); vf = np.array([m.is_valid for _, m in filt])
    t0 = t[0]
    gaps = np.diff(t)

    rep = {
        'bag': os.path.basename(os.path.normpath(bag)),
        'duration_s': float(t[-1] - t0),
        'measurements': int(len(t)),
        'rate_hz': float(len(t) / (t[-1] - t0)) if len(t) > 1 else float('nan'),
        'gap_median_ms': float(np.median(gaps) * 1e3) if len(gaps) else float('nan'),
        'gap_p99_ms': float(np.percentile(gaps, 99) * 1e3) if len(gaps) else float('nan'),
        'gap_max_ms': float(np.max(gaps) * 1e3) if len(gaps) else float('nan'),
        'gaps_over_100ms': int(np.sum(gaps > 0.1)),
        'valid_fraction': float(np.mean(valid)),
        'longest_invalid_s': longest_true_run(t, ~valid),
        'range_min_m': float(np.nanmin(r)) if np.any(valid) else float('nan'),
        'range_max_m': float(np.nanmax(r)) if np.any(valid) else float('nan'),
        'range_median_m': float(np.nanmedian(r)) if np.any(valid) else float('nan'),
        'filtered_valid_fraction': float(np.mean(vf)) if len(vf) else float('nan'),
        'filtered_longest_invalid_s': longest_true_run(tf, ~vf.astype(bool)) if len(vf) else float('nan'),
    }

    out = os.path.normpath(bag) + '_sonar_bench'
    os.makedirs(out, exist_ok=True)
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(plots.W, 4.0), gridspec_kw={'height_ratios': [2, 1]})
    a1.plot(t[valid] - t0, r[valid], '.', ms=2, label='raw (valid)')
    if np.any(~valid):
        lo = np.nanmin(r) if np.any(valid) else 0.0
        a1.plot(t[~valid] - t0, np.full(np.sum(~valid), lo), 'x', ms=3, color='C3', label='no valid echo')
    if len(tf):
        a1.plot(tf - t0, zf, lw=1, color='k', label='filtered')
        if np.any(~vf):
            a1.plot(tf[~vf] - t0, zf[~vf], '.', ms=2, color='C1', label='filtered, is_valid false')
    a1.set_ylabel('distance [m]'); a1.set_xlabel('time [s]'); a1.legend(ncol=2, fontsize=7)
    a2.hist(gaps * 1e3, bins=60, color='C0')
    a2.set_yscale('log'); a2.set_xlabel('time between measurements [ms]'); a2.set_ylabel('count')
    a2.set_title(f"rate {rep['rate_hz']:.1f} Hz, max gap {rep['gap_max_ms']:.0f} ms, "
                 f"valid {100 * rep['valid_fraction']:.0f} %", fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'sonar_bench.pdf')); plt.close(fig)
    with open(os.path.join(out, 'sonar_bench.json'), 'w') as f:
        json.dump(rep, f, indent=2)
    return rep, out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bags', nargs='+')
    for bag in ap.parse_args().bags:
        if bag.rstrip('/').endswith('_sonar_bench') or bag.rstrip('/').endswith('_analysis'):
            continue
        rep, out = analyse(bag)
        print(f"\n== {rep['bag']}  ->  {out}")
        for k, v in rep.items():
            if k != 'bag':
                print(f'  {k:28s} {v:.3f}' if isinstance(v, float) else f'  {k:28s} {v}')


if __name__ == '__main__':
    main()
