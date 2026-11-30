"""Thesis figures (PDF, vector) from the series built by series.build(). No ROS needed.

Sized for a single LaTeX column (\\linewidth ~ 6.3 in) with serif fonts, so they
can be included at width=\\linewidth without rescaling the text.
"""

import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from metrics import state_segments  # noqa: E402
from series import interp  # noqa: E402

plt.rcParams.update({
    'font.family': 'serif', 'font.size': 9, 'axes.labelsize': 9, 'legend.fontsize': 8,
    'xtick.labelsize': 8, 'ytick.labelsize': 8, 'axes.grid': True, 'grid.alpha': 0.3,
    'savefig.bbox': 'tight', 'pdf.fonttype': 42,
})
W = 6.3
STATE_COLORS = {'INIT': '#dddddd', 'HOLD': '#cfe2f3', 'DESC': '#d9ead3', 'ASCE': '#fff2cc',
                'COMP': '#f4cccc', 'LAND': '#d9d2e9', 'LANDING_DONE': '#b6d7a8', 'ABORT': '#ea9999'}


def _t0(s):
    ts = [v['t'][0] for v in s.values() if isinstance(v, dict) and len(v.get('t', [])) > 0]
    return min(ts) if ts else 0.0


def _shade_states(ax, s, t0):
    seen = set()
    for name, b, e in state_segments(s.get('diag')):
        c = STATE_COLORS.get(name)
        if c:
            ax.axvspan(b - t0, e - t0, color=c, alpha=0.6, lw=0, label=name if name not in seen else None)
            seen.add(name)


def _save(fig, out_dir, name):
    path = os.path.join(out_dir, name + '.pdf')
    fig.savefig(path)
    plt.close(fig)
    return path


def trajectory_top(s, out_dir, polygon=None):
    d, p = s.get('drone'), s.get('pad')
    if d is None:
        return None
    fig, ax = plt.subplots(figsize=(W * 0.6, W * 0.6))
    if polygon is not None:
        poly = np.vstack([polygon, polygon[:1]])
        ax.plot(poly[:, 0], poly[:, 1], 'k--', lw=1, label='Mocap area')
    ax.plot(d['x'], d['y'], lw=1.2, label='Drone')
    if p is not None:
        ax.plot(p['x'], p['y'], lw=1.2, label='Pad')
    ax.plot(d['x'][:1], d['y'][:1], 'o', ms=4, color='C0')
    ax.set_xlabel('x (east) [m]'); ax.set_ylabel('y (north) [m]'); ax.set_aspect('equal'); ax.legend()
    return _save(fig, out_dir, 'trajectory_top')


def height_states(s, out_dir):
    d, p = s.get('drone'), s.get('pad')
    if d is None:
        return None
    t0 = _t0(s)
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(W, 3.8), sharex=True)
    _shade_states(a1, s, t0)
    a1.plot(d['t'] - t0, d['z'], lw=1.1, label='Drone')
    if p is not None:
        a1.plot(p['t'] - t0, p['z'], lw=1.1, label='Pad')
    a1.set_ylabel('z [m]'); a1.legend(ncol=4, loc='upper right')
    if p is not None:
        gap = d['z'] - interp(p, 'z', d['t'])
        _shade_states(a2, s, t0)
        a2.plot(d['t'] - t0, gap, lw=1.1, color='C3')
        a2.set_ylabel('drone - pad [m]')
    a2.set_xlabel('time [s]')
    return _save(fig, out_dir, 'height_states')


def vision_error(s, out_dir):
    vis, d, p = s.get('vision'), s.get('drone'), s.get('pad')
    if vis is None or len(vis['t']) == 0:
        return None
    t0 = _t0(s)
    if p is not None and d is not None:
        tx = interp(p, 'x', vis['t']) - interp(d, 'x', vis['t'])
        ty = interp(p, 'y', vis['t']) - interp(d, 'y', vis['t'])
        ref = 'mocap'
    elif s.get('vision_gt') is not None:
        tx, ty = interp(s['vision_gt'], 'x', vis['t']), interp(s['vision_gt'], 'y', vis['t'])
        ref = 'sim ground truth'
    else:
        return None
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(W, 3.6), sharex=True)
    a1.plot(vis['t'] - t0, vis['x'], '.', ms=2, label='AprilTag x'); a1.plot(vis['t'] - t0, tx, lw=1, label=f'{ref} x')
    a1.plot(vis['t'] - t0, vis['y'], '.', ms=2, label='AprilTag y'); a1.plot(vis['t'] - t0, ty, lw=1, label=f'{ref} y')
    a1.set_ylabel('drone to pad [m]'); a1.legend(ncol=2)
    a2.plot(vis['t'] - t0, np.hypot(vis['x'] - tx, vis['y'] - ty), '.', ms=2, color='C3')
    a2.set_ylabel('horizontal error [m]'); a2.set_xlabel('time [s]')
    return _save(fig, out_dir, 'vision_error')


def sonar_vs_truth(s, out_dir):
    son, d, p = s.get('sonar'), s.get('drone'), s.get('pad')
    if son is None or len(son['t']) == 0:
        return None
    t0 = _t0(s)
    fig, ax = plt.subplots(figsize=(W, 2.4))
    ok = son['valid'] > 0.5
    ax.plot(son['t'][ok] - t0, son['z'][ok], '.', ms=2, label='Sonar (valid)')
    ax.plot(son['t'][~ok] - t0, son['z'][~ok], 'x', ms=3, color='C3', label='Sonar (invalid)')
    if p is not None and d is not None:
        ax.plot(d['t'] - t0, d['z'] - interp(p, 'z', d['t']), lw=1, color='k', label='Truth (drone - pad)')
    ax.set_ylabel('height [m]'); ax.set_xlabel('time [s]'); ax.legend(ncol=3)
    return _save(fig, out_dir, 'sonar_vs_truth')


def heave(s, out_dir):
    hp = s.get('heave/position')
    if hp is None or len(hp['t']) == 0:
        return None
    t0 = _t0(s)
    fig, ax = plt.subplots(figsize=(W, 2.4))
    if s.get('pad') is not None:
        pz = s['pad']['z']
        ax.plot(s['pad']['t'] - t0, pz - np.nanmean(pz), lw=1, color='k', label='Pad truth (mean removed)')
    ax.plot(hp['t'] - t0, hp['v'], lw=1, label='Heave estimate')
    if s.get('heave/prediction_position') is not None:
        pr = s['heave/prediction_position']
        ax.plot(pr['t'] - t0, pr['v'], lw=1, ls='--', label='Heave prediction')
    ax.set_ylabel('heave [m]'); ax.set_xlabel('time [s]'); ax.legend(ncol=3)
    return _save(fig, out_dir, 'heave')


def go_nogo(s, out_dir):
    diag = s.get('diag')
    if not diag or 'raw_go' not in diag:
        return None
    t0 = _t0(s)
    fig, ax = plt.subplots(figsize=(W, 2.2))
    _shade_states(ax, s, t0)
    t = diag['t'] - t0
    ax.step(t, diag['raw_go'], where='post', lw=0.8, label='raw GO')
    if 'vote_fraction' in diag:
        ax.plot(t, diag['vote_fraction'], lw=1, label='vote fraction')
    ax.step(t, diag.get('landing_go', np.zeros_like(t)), where='post', lw=1.4, label='GO (latched)')
    ax.set_ylim(-0.05, 1.05); ax.set_xlabel('time [s]'); ax.legend(ncol=4, loc='upper left')
    return _save(fig, out_dir, 'go_nogo')


ALL = [height_states, vision_error, sonar_vs_truth, heave, go_nogo]
