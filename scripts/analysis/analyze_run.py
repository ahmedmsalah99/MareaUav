#!/usr/bin/env python3
"""Analyse one recorded run: PDF figures + metrics (JSON and CSV).

    source /opt/ros/humble/setup.bash && source vision_dashing_ws/install/setup.bash
    python3 scripts/analysis/analyze_run.py ~/marea_bags/mocap_2026-11-30_10-57-56
    # -> ~/marea_bags/mocap_2026-11-30_10-57-56_analysis/{*.pdf, metrics.json, metrics.csv}
"""

import argparse
import csv
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import plots  # noqa: E402
import research_plots  # noqa: E402
import series  # noqa: E402
from metrics import run_metrics  # noqa: E402

REPO = os.path.realpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..'))
DEFAULT_BOUNDARIES = os.path.join(REPO, 'vision_dashing_ws', 'src', 'mocap_boundaries_check',
                                  'config', 'mocap_boundaries.yaml')
DEFAULT_WORLD = os.path.join(REPO, 'Firmware', 'worlds', 'iris.world')


def spawn_from_world(path):
    """(x, y, z) of the active (not commented) iris <pose> in a Gazebo world file, or None."""
    import re
    try:
        text = re.sub(r'<!--.*?-->', '', open(path).read(), flags=re.S)
        m = re.search(r'<uri>\s*model://iris\s*</uri>\s*<pose>([^<]+)</pose>', text)
        return tuple(float(v) for v in m.group(1).split()[:3]) if m else None
    except OSError:
        return None


def load_polygon(path):
    """Lab polygon (ENU, [m]) from mocap_boundaries_check's config, or None."""
    try:
        import numpy as np
        import yaml
        with open(path) as f:
            root = yaml.safe_load(f)
        # key is '/**/mocap_boundaries_check_handler' (or without the namespace pattern)
        p = next(v for k, v in root.items()
                 if k.split('/')[-1] == 'mocap_boundaries_check_handler')['ros__parameters']
        v = p['vertices_xy']
        return np.array(v, dtype=float).reshape(-1, 2)
    except Exception:
        return None


def _safe(fig_fn, s, out_dir):
    """A figure whose data is missing or odd is skipped (with a note), not fatal."""
    try:
        return fig_fn(s, out_dir)
    except Exception as e:  # noqa: BLE001
        print(f'  skipped {fig_fn.__name__}: {e}')
        return None


def analyze(bag_path, out_dir=None, boundaries=DEFAULT_BOUNDARIES, pad_size=None, sim_origin=None):
    from bag_io import read_bag
    bag_path = os.path.normpath(os.path.expanduser(bag_path))
    out_dir = out_dir or bag_path + '_analysis'
    os.makedirs(out_dir, exist_ok=True)

    if sim_origin is None:
        sim_origin = spawn_from_world(DEFAULT_WORLD)
    s = series.build(read_bag(bag_path), sim_origin)
    m = run_metrics(s)
    m = {'run': os.path.basename(bag_path), 'truth': s.get('truth', 'none'), **m}

    polygon = load_polygon(boundaries) if s.get('truth') == 'mocap' else None
    # Figures show the flight only: take-off to 2 s after touchdown (metrics use everything).
    sf = plots.crop(s, plots.flight_window(s))
    figs = [plots.trajectory_top(sf, out_dir, polygon), plots.touchdown(s, out_dir, pad_size / 2 if pad_size else None)] + \
        [_safe(f, sf, out_dir) for f in plots.ALL] + [_safe(f, sf, out_dir) for f in research_plots.ALL]

    with open(os.path.join(out_dir, 'metrics.json'), 'w') as f:
        json.dump(m, f, indent=2)
    with open(os.path.join(out_dir, 'metrics.csv'), 'w', newline='') as f:
        w = csv.writer(f); w.writerow(m.keys()); w.writerow(m.values())
    flat = []
    for p in figs:                      # a figure function may save several files
        flat.extend(p if isinstance(p, (list, tuple)) else [p])
    return m, [p for p in flat if p], out_dir


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', help='bag folder')
    ap.add_argument('-o', '--out', help='output folder (default: <bag>_analysis)')
    ap.add_argument('--boundaries', default=DEFAULT_BOUNDARIES, help='mocap_boundaries.yaml (lab polygon)')
    ap.add_argument('--pad-size', type=float, help='pad side length [m]: draws the pad outline in touchdown.pdf')
    ap.add_argument('--sim-origin', type=float, nargs=3, metavar=('X', 'Y', 'Z'),
                    help='plain sim: Gazebo world position where the drone spawned (default: the iris '
                         '<pose> in Firmware/worlds/iris.world)')
    a = ap.parse_args()
    m, figs, out = analyze(a.bag, a.out, a.boundaries, a.pad_size, tuple(a.sim_origin) if a.sim_origin else None)
    for k, v in m.items():
        print(f'{k:28s} {v}')
    print(f'\n{len(figs)} figures in {out}')


if __name__ == '__main__':
    main()
