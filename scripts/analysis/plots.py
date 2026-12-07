"""Thesis figures (PDF, vector) from the series built by series.build(). No ROS needed.

Sized for a single LaTeX column (\\linewidth ~ 6.3 in) with serif fonts, so they
can be included at width=\\linewidth without rescaling the text.
"""

import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from metrics import detect_touchdown, sonar_fit, sonar_samples, sonar_timing, state_segments  # noqa: E402
from series import interp  # noqa: E402

plt.rcParams.update({
    'font.family': 'serif', 'font.size': 9, 'axes.labelsize': 9, 'legend.fontsize': 8,
    'xtick.labelsize': 8, 'ytick.labelsize': 8, 'axes.grid': True, 'grid.alpha': 0.3,
    'savefig.bbox': 'tight', 'pdf.fonttype': 42,
})
W = 6.3
# One research style for every figure (single run and comparisons): colour-blind-safe
# Okabe-Ito palette, and distinct line styles so the figures also read in black and white.
OKABE = ['#0072B2', '#D55E00', '#009E73', '#CC79A7', '#E69F00', '#56B4E9', '#000000', '#F0E442']
plt.rcParams.update({'axes.prop_cycle': plt.cycler(color=OKABE), 'lines.linewidth': 1.1,
                     'axes.spines.top': False, 'axes.spines.right': False})
EST = dict(color=OKABE[0], lw=1.2)                 # drone / estimate
SP = dict(color=OKABE[1], lw=1.0, ls='--')          # setpoint / prediction
TRUTH = dict(color='k', lw=1.0, ls='-')             # ground truth
PAD = dict(color=OKABE[2], lw=1.1, ls='-.')         # pad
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


def legend_above(fig):
    """One legend for the whole figure, above the plots (never over the data): every
    labelled line and landing-state shading of all axes, each label once."""
    seen = {}
    for ax in fig.axes:
        h, l = ax.get_legend_handles_labels()
        for hh, ll in zip(h, l):
            if ll and not ll.startswith('_') and ll not in seen:
                seen[ll] = hh
        if ax.get_legend() is not None:
            ax.get_legend().remove()
    try:
        fig.tight_layout()     # again, now without the per-axes legends that shaped the layout
    except Exception:  # noqa: BLE001  (e.g. 3-D axes)
        pass
    if seen:
        # above everything drawn in the axes area (titles, tick labels), not just the frames
        fig.canvas.draw()
        r = fig.canvas.get_renderer()
        inv = fig.transFigure.inverted()
        top = max(inv.transform(ax.get_tightbbox(r).corners())[:, 1].max() for ax in fig.axes)
        fig.legend(list(seen.values()), list(seen.keys()), loc='lower left',
                   bbox_to_anchor=(0.02, top + 0.01), ncol=min(5, len(seen)), fontsize=6.5,
                   frameon=False, columnspacing=1.0, handlelength=1.8)


def flight_window(s, post=2.0):
    """(start, end) of the flight: first offboard setpoint (take-off) to touchdown + post
    (or the end of the landing log). None if unknown."""
    sp, diag = s.get('sp'), s.get('diag')
    starts = [float(sp['t'][0])] if sp is not None and len(sp['t']) else []
    if not starts and diag is not None and len(diag['t']):
        starts = [float(diag['t'][0])]
    if not starts:
        return None
    t_touch, _ = detect_touchdown(s)
    if not np.isnan(t_touch):
        end = t_touch + post
    elif diag is not None and len(diag['t']):
        end = float(diag['t'][-1]) + post
    else:
        return None
    return starts[0], end


def crop(s, win):
    """Copy of the series dict with every time series cut to win = (start, end)."""
    if win is None:
        return s
    out = {}
    for name, v in s.items():
        if isinstance(v, dict) and 't' in v and len(np.shape(v['t'])) == 1:
            t = np.asarray(v['t'])
            m = (t >= win[0]) & (t <= win[1])
            out[name] = {k: (np.asarray(a)[m] if np.shape(a) == t.shape else a) for k, a in v.items()}
        else:
            out[name] = v
    return out


def _save(fig, out_dir, name):
    legend_above(fig)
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
    ax.plot(d['x'], d['y'], label='Drone', **EST)
    if p is not None:
        ax.plot(p['x'], p['y'], label='Pad', **PAD)
    ax.plot(d['x'][:1], d['y'][:1], 'o', ms=4, color=EST['color'])
    ax.set_xlabel('x (east) [m]'); ax.set_ylabel('y (north) [m]'); ax.set_aspect('equal'); ax.legend()
    return _save(fig, out_dir, 'trajectory_top')


def height_states(s, out_dir):
    d, p = s.get('drone'), s.get('pad')
    if d is None:
        return None
    t0 = _t0(s)
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(W, 3.8), sharex=True)
    _shade_states(a1, s, t0)
    a1.plot(d['t'] - t0, d['z'], label='Drone', **EST)
    if p is not None:
        a1.plot(p['t'] - t0, p['z'], label='Pad', **PAD)
    a1.set_ylabel('z [m]'); a1.legend(ncol=6, fontsize=6.5, loc='lower left', bbox_to_anchor=(0, 1.02))
    if p is not None:
        gap = d['z'] - interp(p, 'z', d['t'])
        _shade_states(a2, s, t0)
        a2.plot(d['t'] - t0, gap, **EST)
        a2.set_ylabel('drone - pad [m]')
    t_touch, method = detect_touchdown(s)
    if not np.isnan(t_touch):
        for ax in (a1, a2):
            ax.axvline(t_touch - t0, color='k', ls='--', lw=0.8)
        a2.annotate(' touchdown', (t_touch - t0, a2.get_ylim()[0]), fontsize=7, ha='left', va='bottom')
    a2.set_xlabel('time [s]')
    return _save(fig, out_dir, 'height_states')


def vision_error(s, out_dir):
    vis, d, p = s.get('vision'), s.get('drone'), s.get('pad')
    if vis is None or len(vis['t']) == 0:
        return None
    t0 = _t0(s)
    tz = None
    if p is not None and d is not None:
        tx = interp(p, 'x', vis['t']) - interp(d, 'x', vis['t'])
        ty = interp(p, 'y', vis['t']) - interp(d, 'y', vis['t'])
        tz = interp(d, 'z', vis['t']) - interp(p, 'z', vis['t'])
        ref = 'sim truth' if str(s.get('truth', '')).startswith('sim') else 'mocap truth'
    elif s.get('vision_gt') is not None:
        tx, ty = interp(s['vision_gt'], 'x', vis['t']), interp(s['vision_gt'], 'y', vis['t'])
        ref = 'sim ground truth'
    else:
        return None
    rows = 4 if tz is not None else 2
    fig, axes = plt.subplots(rows, 1, figsize=(W, 1.5 * rows + 0.4), sharex=True)
    a1, a2 = axes[0], axes[1]
    a1.plot(vis['t'] - t0, vis['x'], '.', ms=2, color=OKABE[0], label='AprilTag x')
    a1.plot(vis['t'] - t0, tx, color=OKABE[0], lw=1, ls='-', label=f'{ref} x')
    a1.plot(vis['t'] - t0, vis['y'], '^', ms=1.5, color=OKABE[1], label='AprilTag y')
    a1.plot(vis['t'] - t0, ty, color=OKABE[1], lw=1, ls='--', label=f'{ref} y')
    a1.set_ylabel('drone to pad [m]'); a1.legend(ncol=2)
    a2.plot(vis['t'] - t0, np.hypot(vis['x'] - tx, vis['y'] - ty), '.', ms=2, color=OKABE[1])
    a2.set_ylabel('horizontal error [m]')
    if tz is not None:
        a3, a4 = axes[2], axes[3]
        a3.plot(vis['t'] - t0, np.abs(vis['z']), '.', ms=2, color=OKABE[2], label='AprilTag height')
        a3.plot(vis['t'] - t0, tz, color=OKABE[2], lw=1, label=f'{ref} height (centre - pad)')
        a3.set_ylabel('height [m]')
        a4.plot(vis['t'] - t0, np.abs(vis['z']) - tz, '.', ms=2, color=OKABE[1])
        a4.axhline(0, color='0.5', lw=0.6)
        a4.set_ylabel('vertical error [m]')
    axes[-1].set_xlabel('time [s]')
    return _save(fig, out_dir, 'vision_error')


def sonar_vs_truth(s, out_dir):
    son, d, p = s.get('sonar'), s.get('drone'), s.get('pad')
    if son is None or len(son['t']) == 0:
        return None
    t0 = _t0(s)
    sm = sonar_samples(s)
    valid = son['valid'] > 0.5
    sat = valid & (son['z'] >= sm['max_reading'] - 0.01) if sm and sm['saturated_fraction'] > 0 else np.zeros_like(valid)
    fig, ax = plt.subplots(figsize=(W, 2.4))
    if p is not None and d is not None:
        ax.plot(d['t'] - t0, d['z'] - interp(p, 'z', d['t']), label='Truth (drone - pad)', **TRUTH)
    ax.plot(son['t'][valid & ~sat] - t0, son['z'][valid & ~sat], '.', ms=2, label='Sonar')
    if np.any(sat):
        ax.plot(son['t'][sat] - t0, son['z'][sat], '.', ms=2, color='C1', label='Sonar (saturated)')
    if np.any(~valid):
        ax.plot(son['t'][~valid] - t0, son['z'][~valid], 'x', ms=3, color='C3', label='Sonar (invalid)')
    ax.set_ylabel('height [m]'); ax.set_xlabel('time [s]'); ax.legend(ncol=4, loc='upper left')
    return _save(fig, out_dir, 'sonar_vs_truth')


def sonar_calibration(s, out_dir):
    """Sonar vs truth (airborne, in range, not saturated): scatter with linear fit, residual histogram."""
    sm = sonar_samples(s)
    if sm is None or 'sonar' not in sm or len(sm['sonar']) < 10:
        return None
    scale, offset, noise = sonar_fit(sm)
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(W, 2.8), gridspec_kw={'width_ratios': [1.2, 1]})
    a1.plot(sm['truth'], sm['sonar'], '.', ms=2, alpha=0.5, label='samples')
    lo, hi = float(np.min(sm['truth'])), float(np.max(sm['truth']))
    xs = np.array([lo, hi])
    a1.plot(xs, xs, 'k--', lw=1, label='ideal')
    a1.plot(xs, scale * xs + offset, label=f'fit: {scale:.3f} h {offset:+.3f}', **SP)
    a1.set_xlabel('truth height [m]'); a1.set_ylabel('sonar [m]'); a1.legend(loc='upper left')
    resid = sm['sonar'] - (scale * sm['truth'] + offset)
    a2.hist(resid * 100, bins=40, color='C0')
    a2.set_xlabel('residual [cm]'); a2.set_ylabel('samples')
    a2.set_title(f'std {noise * 100:.1f} cm, n = {len(resid)}', fontsize=8)
    return _save(fig, out_dir, 'sonar_calibration')


def sonar_timing_fig(s, out_dir):
    """Raw sonar over time (no-echo marked) and the time between measurements (freezes / delays)."""
    raw = s.get('sonar_raw')
    if raw is None or len(raw['t']) < 2:
        return None
    t0, t, r = _t0(s), raw['t'], raw['range']
    ok = np.isfinite(r)
    tm = sonar_timing(s)
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(W, 3.8), gridspec_kw={'height_ratios': [2, 1]})
    a1.plot(t[ok] - t0, r[ok], '.', ms=2, label='raw (valid)')
    if np.any(~ok):
        a1.plot(t[~ok] - t0, np.zeros(np.sum(~ok)), 'x', ms=3, color='C3', label='no valid echo')
    son = s.get('sonar')
    if son is not None and len(son['t']):
        a1.plot(son['t'] - t0, son['z'], label='filtered', **TRUTH)
    a1.set_ylabel('distance [m]'); a1.set_xlabel('time [s]'); a1.legend(ncol=3, fontsize=7)
    a2.hist(np.diff(t) * 1e3, bins=60, color='C0')
    a2.set_yscale('log'); a2.set_xlabel('time between measurements [ms]'); a2.set_ylabel('count')
    a2.set_title(f"rate {tm['sonar_raw_rate_hz']:.1f} Hz, max gap {tm['sonar_gap_max_ms']:.0f} ms, "
                 f"valid {100 * tm['sonar_raw_valid_fraction']:.0f} %, longest no-echo {tm['sonar_longest_no_echo_s']:.2f} s",
                 fontsize=8)
    fig.tight_layout()
    return _save(fig, out_dir, 'sonar_timing')


def touchdown_points(ax, points, pad_half_size=None):
    """Pad-centred touchdown plot. points: {label: (dx_array, dy_array)} in metres."""
    for r in (0.05, 0.10, 0.20):
        ax.add_patch(plt.Circle((0, 0), r * 100, fill=False, ls=':', lw=0.8, color='0.5'))
        ax.annotate(f'{int(r * 100)} cm', (r * 100 * 0.71, r * 100 * 0.71), fontsize=7, color='0.4')
    if pad_half_size:
        h = pad_half_size * 100
        ax.add_patch(plt.Rectangle((-h, -h), 2 * h, 2 * h, fill=False, lw=1, color='k'))
    ax.axhline(0, color='0.6', lw=0.6); ax.axvline(0, color='0.6', lw=0.6)
    ax.plot(0, 0, '+', color='k', ms=10, mew=1.5, label='Pad centre')
    lim = max(22.0, pad_half_size * 100 * 1.1) if pad_half_size else 22.0
    for i, (label, (dx, dy)) in enumerate(points.items()):
        dx, dy = np.asarray(dx, float) * 100, np.asarray(dy, float) * 100
        ok = ~np.isnan(dx) & ~np.isnan(dy)
        if not np.any(ok):
            continue
        ax.plot(dx[ok], dy[ok], 'o', ms=5, color=f'C{i}', alpha=0.8, label=f'{label} (n={ok.sum()})')
        if ok.sum() > 1:
            ax.plot(np.mean(dx[ok]), np.mean(dy[ok]), 'x', ms=8, mew=2, color=f'C{i}')
        lim = max(lim, float(np.max(np.abs(np.r_[dx[ok], dy[ok]]))) * 1.15)
    ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim); ax.set_aspect('equal')
    ax.set_xlabel('x (east) offset [cm]'); ax.set_ylabel('y (north) offset [cm]')
    ax.legend(loc='upper right', fontsize=7)


def touchdown(s, out_dir, pad_half_size=None):
    d, p = s.get('drone'), s.get('pad')
    t, _ = detect_touchdown(s)
    if d is None or p is None or np.isnan(t):
        return None
    dx = interp(d, 'x', t) - interp(p, 'x', t)
    dy = interp(d, 'y', t) - interp(p, 'y', t)
    fig, ax = plt.subplots(figsize=(W * 0.55, W * 0.55))
    touchdown_points(ax, {'Touchdown': ([dx], [dy])}, pad_half_size)
    return _save(fig, out_dir, 'touchdown')


def heave(s, out_dir):
    hp = s.get('heave/position')
    if hp is None or len(hp['t']) == 0:
        return None
    t0 = _t0(s)
    pr0 = s.get('heave/prediction_position')
    if pr0 is not None and len(pr0['t']):
        s = crop(s, (float(pr0['t'][0]), float(pr0['t'][-1])))   # only where there is a prediction
        hp = s['heave/position']
    fig, ax = plt.subplots(figsize=(W, 2.4))
    _shade_states(ax, s, t0)
    if s.get('pad') is not None:
        pz = s['pad']['z']
        ax.plot(s['pad']['t'] - t0, pz - np.nanmean(pz), label='Pad truth (mean removed)', **TRUTH)
    ax.plot(hp['t'] - t0, hp['v'], label='Heave estimate', **EST)
    if s.get('heave/prediction_position') is not None:
        pr = s['heave/prediction_position']
        ax.plot(pr['t'] - t0, pr['v'], label='Heave prediction', **SP)
    ax.set_ylabel('heave [m]'); ax.set_xlabel('time [s]'); ax.legend(ncol=3)
    return _save(fig, out_dir, 'heave')


def go_nogo(s, out_dir):
    diag = s.get('diag')
    if not diag or 'raw_go' not in diag:
        return None
    t0 = _t0(s)
    comp = [(b, e) for n, b, e in state_segments(diag) if n == 'COMP']
    if not comp:
        return None
    t_touch, _ = detect_touchdown(s)
    end = t_touch if not np.isnan(t_touch) else comp[-1][1]
    s = crop(s, (comp[0][0], end))        # the GO decision is only taken in COMP
    diag = s['diag']
    fig, ax = plt.subplots(figsize=(W, 2.2))
    _shade_states(ax, s, t0)
    t = diag['t'] - t0
    ax.step(t, diag['raw_go'], where='post', lw=0.8, ls=':', color=OKABE[6], label='raw GO')
    if 'vote_fraction' in diag:
        ax.plot(t, diag['vote_fraction'], label='vote fraction', **SP)
    ax.step(t, diag.get('landing_go', np.zeros_like(t)), where='post', lw=1.4, color=OKABE[0], label='GO (latched)')
    ax.set_ylim(-0.05, 1.05); ax.set_xlabel('time [s]'); ax.legend(ncol=4, loc='upper left')
    return _save(fig, out_dir, 'go_nogo')


ALL = [height_states, vision_error, sonar_vs_truth, sonar_calibration, sonar_timing_fig, heave, go_nogo]   # + trajectory_top, touchdown (extra args)
