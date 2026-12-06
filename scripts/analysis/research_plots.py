"""Research-grade flight figures (PDF, vector): tracking, attitude, 3-D path, vision quality,
height sources, sea-state disturbance (pad motion, heave/SPA prediction), relative motion at
landing and link quality. Built from series.build(); no ROS needed.

Style: serif, sized for a LaTeX page (W = 6.3 in), colour-blind-safe palette (Okabe-Ito) and
distinct line styles, so every figure also reads in black and white. Landing states are shaded
and the main events (takeoff, HOLD, COMP, GO, touchdown) are marked with numbers that match
the 3-D path.
"""

import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401  (registers the 3-D projection)

import plots
from metrics import detect_touchdown, first_time, state_segments
from series import horizon_at, interp

W, OKABE, EST, SP, TRUTH, PAD = plots.W, plots.OKABE, plots.EST, plots.SP, plots.TRUTH, plots.PAD


# --------------------------------------------------------------------------- helpers

def events(s):
    """Mission events [(label, t)]: take-off, HOLD, COMP, GO (first GO inside COMP: the GO
    flag can toggle earlier, but only the decision in COMP counts) and touchdown."""
    ev = []
    sp = s.get('sp')
    if sp is not None and len(sp['t']):
        ev.append(('take-off', float(sp['t'][0])))
    segs = state_segments(s.get('diag'))
    for name in ('HOLD', 'COMP'):
        starts = [b for n, b, _ in segs if n == name]
        if starts:
            ev.append((name, min(starts)))
    diag = s.get('diag')
    if diag is not None and 'landing_go' in diag:
        comp = [(b, e) for n, b, e in segs if n == 'COMP']
        t, go = diag['t'], diag['landing_go']
        in_comp = np.zeros_like(t, bool)
        for b, e in comp:
            in_comp |= (t >= b) & (t <= e)
        idx = np.nonzero(in_comp & (go > 0.5))[0]
        if len(idx):
            ev.append(('GO', float(t[idx[0]])))
    t_touch, _ = detect_touchdown(s)
    if not np.isnan(t_touch):
        ev.append(('touchdown', t_touch))
    return sorted(ev, key=lambda e: e[1])


def _mark_events(ax, s, t0, y=None):
    """Dotted lines at the mission events (no text: the phase shading and legend say it)."""
    for _, t in events(s):
        ax.axvline(t - t0, color='0.35', lw=0.6, ls=':')


def _landing_window(s, pre=5.0, post=2.0):
    segs = state_segments(s.get('diag'))
    starts = [b for n, b, _ in segs if n in ('R2LA', 'COMP')]
    t_touch, _ = detect_touchdown(s)
    if not starts:
        return None
    end = t_touch + post if not np.isnan(t_touch) else max(e for _, _, e in segs)
    return min(starts) - pre, end


def _crop(series, win, keys):
    if series is None or win is None:
        return series
    m = (series['t'] >= win[0]) & (series['t'] <= win[1])
    return {k: (series[k][m] if k in keys or k == 't' else series[k]) for k in series}


def _psd(x, fs):
    """Welch PSD (scipy if available, else a plain periodogram)."""
    x = np.asarray(x, float)
    x = x[np.isfinite(x)] - np.nanmean(x)
    if len(x) < 16:
        return None, None
    try:
        from scipy.signal import welch
        return welch(x, fs=fs, nperseg=min(len(x), int(fs * 20)))
    except ImportError:
        f = np.fft.rfftfreq(len(x), 1 / fs)
        return f, (np.abs(np.fft.rfft(x)) ** 2) / (fs * len(x))


def _rate(t):
    t = np.asarray(t, float)
    return len(t) / (t[-1] - t[0]) if len(t) > 1 else np.nan


# --------------------------------------------------------------------------- figures

def trajectory_3d(s, out_dir):
    """3-D path: PX4 estimate, setpoint and pad, with numbered events (as the old paper)."""
    od, sp, pad = s.get('odom') or s.get('drone'), s.get('sp'), s.get('pad')
    if od is None:
        return None
    fig = plt.figure(figsize=(W, W * 0.55))
    a3 = fig.add_subplot(1, 2, 2, projection='3d')
    a2 = fig.add_subplot(1, 2, 1)
    for ax, three in ((a2, False), (a3, True)):
        args = (lambda d: (d['x'], d['y'], d['z'])) if three else (lambda d: (d['x'], d['y']))
        if pad is not None:
            ax.plot(*args(pad), label='Pad (truth)', **PAD)
        if sp is not None:
            ok = np.isfinite(sp['x'])
            ax.plot(*args({k: sp[k][ok] for k in ('x', 'y', 'z')}), label='Setpoint', **SP)
        ax.plot(*args(od), label='Estimate', **EST)
        for label, t in events(s):
            p = [float(interp(od, k, t)) for k in (('x', 'y', 'z') if three else ('x', 'y'))]
            if np.all(np.isfinite(p)):
                ax.scatter(*p, s=12, color='k', zorder=5)
                if three:
                    ax.text(p[0], p[1], p[2], f' {label}', fontsize=6)
                else:
                    ax.annotate(f' {label}', (p[0], p[1]), fontsize=6)
    a2.set_xlabel('x (east) [m]'); a2.set_ylabel('y (north) [m]'); a2.set_aspect('equal', 'datalim')
    a2.legend(loc='best', fontsize=7)
    a3.set_xlabel('x [m]'); a3.set_ylabel('y [m]'); a3.set_zlabel('z [m]')
    a3.tick_params(labelsize=7)
    fig.tight_layout()
    return plots._save(fig, out_dir, 'trajectory_3d')


def _tracking(s, out_dir, name, keys, labels, unit, win=None, est_key='odom', sp_key='sp'):
    od, sp = s.get(est_key), s.get(sp_key)
    if od is None:
        return None
    if win is not None:
        od, sp = _crop(od, win, keys), _crop(sp, win, keys)
    t0 = plots._t0(s)
    fig, axes = plt.subplots(len(keys), 1, figsize=(W, 1.35 * len(keys) + 0.4), sharex=True)
    for ax, k, lbl in zip(axes, keys, labels):
        plots._shade_states(ax, s, t0)
        if sp is not None and k in sp and np.any(np.isfinite(sp[k])):
            ax.plot(sp['t'] - t0, sp[k], label='Setpoint', **SP)
        ax.plot(od['t'] - t0, od[k], label='Estimate', **EST)
        ax.set_ylabel(f'{lbl} [{unit}]')
        if win is not None:
            ax.set_xlim(win[0] - t0, win[1] - t0)
    _mark_events(axes[0], s, t0)
    h, l = axes[0].get_legend_handles_labels()
    axes[0].legend(h, l, ncol=6, fontsize=6.5, loc='lower left', bbox_to_anchor=(0, 1.08))
    axes[-1].set_xlabel('time [s]')
    fig.tight_layout()
    return plots._save(fig, out_dir, name)


def position_tracking(s, out_dir):
    return _tracking(s, out_dir, 'position_tracking', ['x', 'y', 'z'], ['x', 'y', 'z'], 'm')


def velocity_tracking(s, out_dir):
    return _tracking(s, out_dir, 'velocity_tracking', ['vx', 'vy', 'vz'], ['$v_x$', '$v_y$', '$v_z$'], 'm/s')


def attitude(s, out_dir):
    """Drone roll/pitch/yaw (PX4 estimate, from vehicle_odometry) [deg]."""
    od = s.get('odom')
    if od is None:
        return None
    s2 = dict(s)
    s2['_att'] = {k: np.degrees(v) if k in ('roll', 'pitch', 'yaw') else v for k, v in od.items()}
    return _tracking(s2, out_dir, 'attitude', ['roll', 'pitch', 'yaw'], ['roll', 'pitch', 'yaw'],
                     'deg', est_key='_att', sp_key='_none')


def tracking_error(s, out_dir):
    """Position tracking error |setpoint - estimate| over time and its RMS per landing state."""
    od, sp = s.get('odom'), s.get('sp')
    if od is None or sp is None:
        return None
    t0 = plots._t0(s)
    t = sp['t']
    exy = np.hypot(sp['x'] - interp(od, 'x', t), sp['y'] - interp(od, 'y', t))
    ez = np.abs(sp['z'] - interp(od, 'z', t))
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(W, 2.6), gridspec_kw={'width_ratios': [2, 1]})
    plots._shade_states(a1, s, t0)
    a1.plot(t - t0, exy * 100, label='horizontal', **EST)
    a1.plot(t - t0, ez * 100, label='vertical', color=OKABE[1], lw=1.0, ls='--')
    a1.set_xlabel('time [s]'); a1.set_ylabel('tracking error [cm]'); a1.legend(fontsize=7)
    names, xy, zz = [], [], []
    for name in ('HOLD', 'DESC', 'ASCE', 'R2LA', 'COMP'):
        m = np.zeros_like(t, bool)
        for n, b, e in state_segments(s.get('diag')):
            if n == name:
                m |= (t >= b) & (t <= e)
        if m.sum() > 3:
            names.append(name)
            xy.append(np.sqrt(np.nanmean(exy[m] ** 2)) * 100)
            zz.append(np.sqrt(np.nanmean(ez[m] ** 2)) * 100)
    if names:
        x = np.arange(len(names))
        a2.bar(x - 0.2, xy, 0.4, color=OKABE[0], label='horiz.')
        a2.bar(x + 0.2, zz, 0.4, color=OKABE[1], hatch='//', label='vert.')
        a2.set_xticks(x); a2.set_xticklabels(names, fontsize=7); a2.set_ylabel('RMS [cm]')
        a2.legend(fontsize=7)
    fig.tight_layout()
    return plots._save(fig, out_dir, 'tracking_error')


def vision_quality(s, out_dir):
    """(a) number of detected tags, (b) horizontal and (c) vertical drone-to-pad distance from
    vision, against the truth (as the old paper, plus the truth for comparison)."""
    vis = s.get('vision')
    if vis is None or len(vis['t']) == 0:
        return None
    segs = state_segments(s.get('diag'))
    if segs:
        s = plots.crop(s, (segs[0][1], float('inf')))       # from INIT on
        vis = s['vision']
    d, p, nt = s.get('drone'), s.get('pad'), s.get('n_tags')
    t0 = plots._t0(s)
    rows = 3 if nt is not None else 2
    fig, axes = plt.subplots(rows, 1, figsize=(W, 1.5 * rows + 0.4), sharex=True)
    i = 0
    if nt is not None:
        axes[0].step(nt['t'] - t0, nt['v'], where='post', color=OKABE[0], lw=0.9)
        axes[0].set_ylabel('detected tags'); i = 1
    ah, av = axes[i], axes[i + 1]
    ah.plot(vis['t'] - t0, np.hypot(vis['x'], vis['y']), '.', ms=2, color=OKABE[0], label='Vision')
    av.plot(vis['t'] - t0, np.abs(vis['z']), '.', ms=2, color=OKABE[0], label='Vision')
    if d is not None and p is not None:
        ah.plot(d['t'] - t0, np.hypot(interp(p, 'x', d['t']) - d['x'], interp(p, 'y', d['t']) - d['y']),
                label='Truth', **TRUTH)
        av.plot(d['t'] - t0, d['z'] - interp(p, 'z', d['t']), label='Truth', **TRUTH)
    ah.set_ylabel('horiz. distance [m]'); av.set_ylabel('vert. distance [m]')
    ah.legend(fontsize=7, loc='upper right'); av.set_xlabel('time [s]')
    for ax in axes:
        plots._shade_states(ax, s, t0)
    fig.tight_layout()
    return plots._save(fig, out_dir, 'vision_quality')


def height_sources(s, out_dir, switch_m=0.38):
    """Height above the pad: camera, sonar and truth, with the camera/sonar handover height."""
    vis, son, d, p = s.get('vision'), s.get('sonar'), s.get('drone'), s.get('pad')
    win = _landing_window(s, pre=3.0)
    if vis is None and son is None:
        return None
    t0 = plots._t0(s)
    fig, ax = plt.subplots(figsize=(W, 2.6))
    plots._shade_states(ax, s, t0)
    if d is not None and p is not None:
        ax.plot(d['t'] - t0, d['z'] - interp(p, 'z', d['t']), label='Truth (centre - pad)', **TRUTH)
    if vis is not None:
        ax.plot(vis['t'] - t0, np.abs(vis['z']), '.', ms=2, color=OKABE[0], label='Camera')
    if son is not None:
        ok = son['valid'] > 0.5
        ax.plot(son['t'][ok] - t0, son['z'][ok], 'x', ms=2.5, color=OKABE[1], label='Sonar (valid)')
    ax.axhline(switch_m, color='0.3', lw=0.8, ls=':', label=f'handover {switch_m:.2f} m')
    if win is not None:
        ax.set_xlim(win[0] - t0, win[1] - t0); ax.set_ylim(0, 2.0)
    ax.set_xlabel('time [s]'); ax.set_ylabel('height above pad [m]'); ax.legend(ncol=4, fontsize=7)
    return plots._save(fig, out_dir, 'height_sources')


def pad_motion(s, out_dir):
    """Sea-state disturbance: pad heave, roll, pitch over time and their power spectra."""
    p, pa = s.get('pad'), s.get('pad_att')
    if p is None:
        return None
    t0 = plots._t0(s)
    fs = _rate(p['t'])
    sigs = [('heave', p['z'] - np.nanmean(p['z']), 'm')]
    if pa is not None:
        sigs += [('roll', np.degrees(pa['roll']), 'deg'), ('pitch', np.degrees(pa['pitch']), 'deg')]
    fig, axes = plt.subplots(len(sigs), 2, figsize=(W, 1.35 * len(sigs) + 0.4),
                             gridspec_kw={'width_ratios': [2.2, 1]}, squeeze=False)
    for (name, x, unit), (at, af) in zip(sigs, axes):
        tt = p['t'] if name == 'heave' else pa['t']
        at.plot(tt - t0, x, color=OKABE[2], lw=0.9)
        at.set_ylabel(f'{name} [{unit}]')
        at.set_title(f'std {np.nanstd(x):.3g} {unit}', fontsize=7, loc='right')
        f, pxx = _psd(x, _rate(tt))
        if f is not None:
            af.semilogy(f, pxx, color=OKABE[2], lw=0.9)
            k = int(np.argmax(pxx[1:])) + 1
            af.axvline(f[k], color='0.3', ls=':', lw=0.8)
            af.set_title(f'peak {f[k]:.2f} Hz', fontsize=7)
            af.set_xlim(0, min(3.0, f[-1]))
        af.set_ylabel(f'PSD [{unit}$^2$/Hz]', fontsize=7)
    axes[-1, 0].set_xlabel('time [s]'); axes[-1, 1].set_xlabel('frequency [Hz]')
    fig.tight_layout()
    return plots._save(fig, out_dir, 'pad_motion')


def heave_prediction(s, out_dir):
    """Heave estimate and prediction vs pad truth; prediction error against the truth at the
    predicted time (t + horizon, horizon from spa/prediction_horizon when recorded)."""
    hp, pr, p = s.get('heave/position'), s.get('heave/prediction_position'), s.get('pad')
    if hp is None or p is None:
        return None
    if pr is not None and len(pr['t']):
        s = plots.crop(s, (float(pr['t'][0]), float(pr['t'][-1])))
        hp, pr, p = s['heave/position'], s['heave/prediction_position'], s['pad']
    t0 = plots._t0(s)
    truth = {'t': p['t'], 'v': p['z'] - np.nanmean(p['z'])}
    hz = s.get('spa/prediction_horizon')
    horizon = float(np.nanmedian(hz['v'])) if hz is not None and len(hz['t']) else 0.0   # for the label
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(W, 3.6), sharex=True)
    a1.plot(truth['t'] - t0, truth['v'], label='Pad truth', **TRUTH)
    a1.plot(hp['t'] - t0, hp['v'], label='Estimate', **EST)
    if pr is not None:
        tp = pr['t'] + horizon_at(s, pr['t'])       # the time each prediction is for
        a1.plot(tp - t0, pr['v'], label=f'Prediction, at the predicted time (horizon ~{horizon:.2f} s)', **SP)
        err = pr['v'] - interp(truth, 'v', tp)
        a2.plot(tp - t0, err * 100, color=OKABE[1], lw=0.9, label='_nolegend_')
    a2.plot(hp['t'] - t0, (hp['v'] - interp(truth, 'v', hp['t'])) * 100, color=OKABE[0], lw=0.9,
            label='_nolegend_')
    a1.set_ylabel('heave [m]'); a1.legend(ncol=3, fontsize=7)
    a2.set_ylabel('error [cm]'); a2.set_xlabel('time [s]')
    for ax in (a1, a2):
        plots._shade_states(ax, s, t0)
    fig.tight_layout()
    return plots._save(fig, out_dir, 'heave_prediction')


def spa_prediction(s, out_dir):
    """Pad roll/pitch: SPA estimate and prediction vs truth (left), and their errors (right);
    the prediction is compared with the truth at t + horizon."""
    est, pa = s.get('spa/estimate'), s.get('pad_att')
    if est is None:
        return None
    pr = s.get('spa/prediction')
    h = spa_horizon(s)
    t0 = plots._t0(s)
    fig, axes = plt.subplots(2, 2 if pa is not None else 1, figsize=(W, 3.6), sharex=True, squeeze=False,
                             gridspec_kw={'width_ratios': [1.6, 1]} if pa is not None else None)
    for row, (k, tk) in enumerate((('x', 'roll'), ('y', 'pitch'))):
        ax = axes[row, 0]
        if pa is not None:
            ax.plot(pa['t'] - t0, np.degrees(pa[tk]), label='Truth', **TRUTH)
        ax.plot(est['t'] - t0, np.degrees(est[k]), label='SPA estimate', **EST)
        if pr is not None:
            tp = pr['t'] + horizon_at(s, pr['t'])   # the time each prediction is for
            ax.plot(tp - t0, np.degrees(pr[k]), label=f'SPA prediction, at the predicted time (horizon ~{h:.2f} s)', **SP)
        ax.set_ylabel(f'pad {tk} [deg]')
        if pa is not None:
            ae = axes[row, 1]
            tr = {'t': pa['t'], 'v': np.degrees(pa[tk])}
            ae.plot(est['t'] - t0, np.degrees(est[k]) - interp(tr, 'v', est['t']), color=OKABE[0], lw=0.9,
                    label='_nolegend_')
            if pr is not None:
                tp = pr['t'] + horizon_at(s, pr['t'])
                ae.plot(tp - t0, np.degrees(pr[k]) - interp(tr, 'v', tp), color=OKABE[1],
                        lw=0.9, ls='--', label='_nolegend_')
            ae.axhline(0, color='0.5', lw=0.6)
            ae.set_ylabel(f'{tk} error [deg]')
    axes[0, 0].legend(ncol=3, fontsize=6.5, loc='lower left', bbox_to_anchor=(0, 1.02))
    if pa is not None:
        pass
        axes[-1, 1].set_xlabel('time [s]')
    axes[-1, 0].set_xlabel('time [s]')
    fig.tight_layout()
    return plots._save(fig, out_dir, 'spa_prediction')


def spa_horizon(s):
    hz = s.get('spa/prediction_horizon')
    return float(np.nanmedian(hz['v'])) if hz is not None and len(hz['t']) else 0.0


def relative_motion(s, out_dir):
    """Drone-pad relative height and vertical speed over the landing, with GO and touchdown."""
    d, p = s.get('drone'), s.get('pad')
    comp = [b for n, b, _ in state_segments(s.get('diag')) if n == 'COMP']
    if d is None or p is None or not comp:
        return None
    t_touch, _ = detect_touchdown(s)
    win = (min(comp) - 1.0, (t_touch if not np.isnan(t_touch) else d['t'][-1]) + 2.0)
    t0 = plots._t0(s)
    m = (d['t'] >= win[0]) & (d['t'] <= win[1])
    t = d['t'][m]
    gap = d['z'][m] - interp(p, 'z', t)
    rvz = d['vz'][m] - interp(p, 'vz', t)
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(W, 3.4), sharex=True)
    for ax in (a1, a2):
        plots._shade_states(ax, s, t0)
    a1.plot(t - t0, gap, **EST); a1.set_ylabel('drone - pad [m]')
    a2.plot(t - t0, rvz, color=OKABE[1], lw=1.0); a2.axhline(0, color='0.5', lw=0.6)
    a2.set_ylabel('relative $v_z$ [m/s]'); a2.set_xlabel('time [s]')
    t_touch, _ = detect_touchdown(s)
    t_go = first_time(s.get('diag'), 'landing_go')
    for tt, lbl in ((t_go, 'GO'), (t_touch, 'touchdown')):
        if not np.isnan(tt):
            for ax in (a1, a2):
                ax.axvline(tt - t0, color='k', lw=0.8, ls='--')
            a1.annotate(' ' + lbl, (tt - t0, a1.get_ylim()[1]), fontsize=7, va='top')
    a1.set_xlim(win[0] - t0, win[1] - t0)
    fig.tight_layout()
    return plots._save(fig, out_dir, 'relative_motion')


def link_quality(s, out_dir):
    """Time between messages of the main streams (rate, gaps): vision, sonar, PX4, mocap."""
    streams = [('PX4 odometry', s.get('odom')), ('vision', s.get('vision')),
               ('sonar', s.get('sonar')), ('mocap', s.get('drone') if s.get('truth') == 'mocap' else None)]
    streams = [(n, v) for n, v in streams if v is not None and len(v['t']) > 2]
    if not streams:
        return None
    fig, ax = plt.subplots(figsize=(W, 2.4))
    for i, (n, v) in enumerate(streams):
        dt = np.diff(v['t']) * 1e3
        ax.hist(dt, bins=np.logspace(0, 4, 60), histtype='step', lw=1.1, color=OKABE[i],
                label=f'{n}: {_rate(v["t"]):.0f} Hz, p99 {np.percentile(dt, 99):.0f} ms, max {dt.max():.0f} ms')
    ax.set_xscale('log'); ax.set_yscale('log')
    ax.set_xlabel('time between messages [ms]'); ax.set_ylabel('count'); ax.legend(fontsize=6.5)
    return plots._save(fig, out_dir, 'link_quality')


ALL = [trajectory_3d, position_tracking, velocity_tracking,
       attitude, tracking_error, vision_quality, height_sources, pad_motion,
       heave_prediction, spa_prediction, relative_motion, link_quality]
