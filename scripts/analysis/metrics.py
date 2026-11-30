"""Per-run metrics from the series built by series.build(). Pure numpy (no ROS).

All distances in metres, times in seconds, speeds in m/s. A metric is NaN when
the run has no data for it (e.g. no pad ground truth outside mocap).
"""

import numpy as np

from series import LAND_STATES, interp

NAN = float('nan')


def state_segments(diag):
    """[(state_name, t_start, t_end)] from diag['land_state']."""
    if not diag or 'land_state' not in diag or len(diag['t']) == 0:
        return []
    t, st = diag['t'], diag['land_state'].astype(int)
    segs, start = [], 0
    for i in range(1, len(st) + 1):
        if i == len(st) or st[i] != st[start]:
            name = LAND_STATES[st[start]] if 0 <= st[start] < len(LAND_STATES) else str(st[start])
            end = t[i] if i < len(st) else t[-1]
            segs.append((name, t[start], end))
            start = i
    return segs


def first_time(diag, key, value=1.0):
    if not diag or key not in diag:
        return NAN
    idx = np.nonzero(diag[key] >= value - 1e-9)[0]
    return float(diag['t'][idx[0]]) if len(idx) else NAN


def run_metrics(s):
    m = {}
    diag = s.get('diag')
    drone, pad = s.get('drone'), s.get('pad')

    # Run outline.
    t_all = np.concatenate([v['t'] for v in s.values() if isinstance(v, dict) and len(v.get('t', [])) > 0]) \
        if any(isinstance(v, dict) for v in s.values()) else np.array([])
    m['duration_s'] = float(t_all.max() - t_all.min()) if len(t_all) else NAN
    segs = state_segments(diag)
    for name in LAND_STATES:
        m[f'time_in_{name}_s'] = float(sum(e - b for n, b, e in segs if n == name))
    m['aborted'] = float(any(n == 'ABORT' for n, _, _ in segs))
    m['boundary_breach'] = float(len(s.get('breach', {}).get('t', [])) > 0)

    # Landing.
    t_land_start = float(diag['t'][0]) if diag and len(diag['t']) else NAN
    t_touch = first_time(diag, 'touched_down')
    t_go = first_time(diag, 'landing_go')
    m['landed'] = float(not np.isnan(t_touch))
    m['landing_time_s'] = t_touch - t_land_start if not np.isnan(t_touch) else NAN
    m['go_to_touch_s'] = t_touch - t_go if not (np.isnan(t_touch) or np.isnan(t_go)) else NAN

    # Touchdown accuracy (needs pad truth).
    if pad is not None and drone is not None and not np.isnan(t_touch):
        dx = interp(drone, 'x', t_touch) - interp(pad, 'x', t_touch)
        dy = interp(drone, 'y', t_touch) - interp(pad, 'y', t_touch)
        m['touch_xy_error_m'] = float(np.hypot(dx, dy))
        m['touch_rel_vz_mps'] = float(interp(drone, 'vz', t_touch) - interp(pad, 'vz', t_touch))
    else:
        m['touch_xy_error_m'] = m['touch_rel_vz_mps'] = NAN

    # COMP: how well the drone kept its height above the heaving pad.
    comp = [(b, e) for n, b, e in segs if n == 'COMP']
    if comp and pad is not None and drone is not None:
        ts = np.concatenate([drone['t'][(drone['t'] >= b) & (drone['t'] <= e)] for b, e in comp])
        gap = interp(drone, 'z', ts) - interp(pad, 'z', ts)
        gap = gap[~np.isnan(gap)]
        m['comp_gap_mean_m'] = float(np.mean(gap)) if len(gap) else NAN
        m['comp_gap_std_m'] = float(np.std(gap)) if len(gap) else NAN
        m['comp_gap_min_m'] = float(np.min(gap)) if len(gap) else NAN
    else:
        m['comp_gap_mean_m'] = m['comp_gap_std_m'] = m['comp_gap_min_m'] = NAN

    # Vision (AprilTag) pad estimate vs truth: horizontal drone->pad vector.
    vis = s.get('vision')
    err = None
    if vis is not None and len(vis['t']):
        if pad is not None and drone is not None:
            tx = interp(pad, 'x', vis['t']) - interp(drone, 'x', vis['t'])
            ty = interp(pad, 'y', vis['t']) - interp(drone, 'y', vis['t'])
            err = np.hypot(vis['x'] - tx, vis['y'] - ty)
        elif s.get('vision_gt') is not None and len(s['vision_gt']['t']):
            gt = s['vision_gt']
            err = np.hypot(vis['x'] - interp(gt, 'x', vis['t']), vis['y'] - interp(gt, 'y', vis['t']))
    if err is not None and np.any(~np.isnan(err)):
        err = err[~np.isnan(err)]
        m['vision_xy_err_mean_m'] = float(np.mean(err))
        m['vision_xy_err_rms_m'] = float(np.sqrt(np.mean(err ** 2)))
        m['vision_xy_err_max_m'] = float(np.max(err))
    else:
        m['vision_xy_err_mean_m'] = m['vision_xy_err_rms_m'] = m['vision_xy_err_max_m'] = NAN
    m['vision_rate_hz'] = float(len(vis['t']) / (vis['t'][-1] - vis['t'][0])) \
        if vis is not None and len(vis['t']) > 1 else NAN

    # Sonar vs truth height (drone - pad, centre to pad truth; compare offsets separately).
    son = s.get('sonar')
    if son is not None and len(son['t']) > 1:
        m['sonar_rate_hz'] = float(len(son['t']) / (son['t'][-1] - son['t'][0]))
        m['sonar_valid_fraction'] = float(np.mean(son['valid']))
        if pad is not None and drone is not None:
            ok = son['valid'] > 0.5
            truth = interp(drone, 'z', son['t'][ok]) - interp(pad, 'z', son['t'][ok])
            d = son['z'][ok] - truth
            d = d[~np.isnan(d)]
            m['sonar_bias_m'] = float(np.mean(d)) if len(d) else NAN
            m['sonar_noise_std_m'] = float(np.std(d)) if len(d) else NAN
        else:
            m['sonar_bias_m'] = m['sonar_noise_std_m'] = NAN
    else:
        m['sonar_rate_hz'] = m['sonar_valid_fraction'] = m['sonar_bias_m'] = m['sonar_noise_std_m'] = NAN
    return m
