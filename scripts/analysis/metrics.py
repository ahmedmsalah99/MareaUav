"""Per-run metrics from the series built by series.build(). Pure numpy (no ROS).

All distances in metres, times in seconds, speeds in m/s. A metric is NaN when
the run has no data for it (e.g. no pad ground truth outside mocap).
"""

import numpy as np

from series import LAND_STATES, horizon_at, interp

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


def longest_comp(s):
    """(start, end) of the longest COMP segment (where the predictions matter), or None."""
    segs = [(b, e) for n, b, e in state_segments(s.get('diag')) if n == 'COMP']
    return max(segs, key=lambda be: be[1] - be[0]) if segs else None


def first_time(diag, key, value=1.0):
    if not diag or key not in diag:
        return NAN
    idx = np.nonzero(diag[key] >= value - 1e-9)[0]
    return float(diag['t'][idx[0]]) if len(idx) else NAN


# Touchdown: the drone-pad height "goes flat at the pad level" after the landing starts.
TOUCH_BAND_M = 0.015    # the height must stay within +-this of the plateau start...
TOUCH_HOLD_S = 0.5      # ...for at least this long
TOUCH_LEVEL_M = 0.05    # and the plateau must be within this of the lowest height after the landing start
TOUCH_LOW_PCT = 2.0     # 'lowest height' = this percentile (robust to single-sample spikes)


def relative_height(drone, pad):
    """(t, drone z - pad z) on the drone's timestamps."""
    t = drone['t']
    gap = drone['z'] - interp(pad, 'z', t)
    ok = ~np.isnan(gap)
    return t[ok], gap[ok]


def detect_touchdown(s):
    """(t_touch, method). From ground truth: the start of the first flat stretch of the
    drone-pad height at the pad level after the landing starts. Without pad truth:
    the guidance's touched_down flag, else entering LANDING_DONE (approximate)."""
    diag, drone, pad = s.get('diag'), s.get('drone'), s.get('pad')
    t_start = float(diag['t'][0]) if diag and len(diag['t']) else NAN
    if drone is not None and pad is not None and not np.isnan(t_start):
        t, gap = relative_height(drone, pad)
        sel = t >= t_start
        t, gap = t[sel], gap[sel]
        if len(t) > 2:
            level = np.percentile(gap, TOUCH_LOW_PCT) + TOUCH_LEVEL_M
            for i in range(len(t)):
                if gap[i] > level:
                    continue
                j = np.searchsorted(t, t[i] + TOUCH_HOLD_S)
                if j >= len(t):
                    break
                if np.all(np.abs(gap[i:j + 1] - gap[i]) <= TOUCH_BAND_M):
                    return float(t[i]), 'truth_plateau'
    t_flag = first_time(diag, 'touched_down')
    if not np.isnan(t_flag):
        return t_flag, 'touched_down_flag'
    for name, b, _ in state_segments(diag):
        if name == 'LANDING_DONE':
            return float(b), 'landing_done_state'
    return NAN, 'none'


# Sonar characterisation: compare only where it means something.
SONAR_MIN_TRUTH_M = 0.05   # drone airborne: truth height above this
SONAR_SAT_TOL_M = 0.01     # readings within this of the max reading count as saturated


def sonar_samples(s):
    """Sonar (raw if recorded, else filtered) vs truth over the samples that can be compared.
    Returns dict(sonar, truth, t, saturated_fraction, valid_fraction) or None."""
    drone, pad = s.get('drone'), s.get('pad')
    raw = s.get('sonar_raw')
    if raw is not None and len(raw['t']) >= 2:
        # the raw readings describe the sensor itself (the filtered one lags when moving)
        son = {'t': raw['t'], 'z': np.nan_to_num(raw['range'], nan=0.0), 'valid': np.isfinite(raw['range']).astype(float)}
    else:
        son = s.get('sonar')
    if son is None or len(son['t']) < 2:
        return None
    valid = son['valid'] > 0.5
    zmax = np.max(son['z'][valid]) if np.any(valid) else np.nan
    saturated = valid & (son['z'] >= zmax - SONAR_SAT_TOL_M)
    # only call it saturation if the max is a ceiling the sensor sits on, not a single sample
    if np.mean(saturated) < 0.02:
        saturated[:] = False
    out = {'valid_fraction': float(np.mean(valid)), 'saturated_fraction': float(np.mean(saturated[valid])) if np.any(valid) else NAN,
           'max_reading': float(zmax)}
    if drone is None or pad is None:
        return out
    truth = interp(drone, 'z', son['t']) - interp(pad, 'z', son['t'])
    use = valid & ~saturated & ~np.isnan(truth) & (truth > SONAR_MIN_TRUTH_M)
    if np.any(~saturated & valid):
        use &= truth < np.max(son['z'][valid & ~saturated]) + 0.2
    out.update(t=son['t'][use], sonar=son['z'][use], truth=truth[use])
    return out


def sonar_fit(sm):
    """Linear calibration sonar = scale * truth + offset; residual noise."""
    if sm is None or 'sonar' not in sm or len(sm['sonar']) < 10:
        return NAN, NAN, NAN
    scale, offset = np.polyfit(sm['truth'], sm['sonar'], 1)
    resid = sm['sonar'] - (scale * sm['truth'] + offset)
    return float(scale), float(offset), float(np.std(resid))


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


SONAR_OUTLIER_M = 0.10    # a raw reading this far from its neighbours' median is an outlier (false echo)


def sonar_outliers(r, window=5):
    """Count valid raw readings that jump far from the median of their neighbours."""
    v = r[np.isfinite(r)]
    if len(v) < window:
        return 0
    h = window // 2
    count = 0
    for i in range(len(v)):
        nb = np.r_[v[max(0, i - h):i], v[i + 1:i + 1 + h]]
        if len(nb) and abs(v[i] - np.median(nb)) > SONAR_OUTLIER_M:
            count += 1
    return count


def sonar_timing(s):
    """Raw-sonar timing and reliability (freezes, delays, dropouts), and the range measured:
    1st / 99th percentiles (robust to single false echoes) of the raw readings (the sensor)
    and of the filtered height (what the guidance saw), plus the outlier count."""
    raw, filt = s.get('sonar_raw'), s.get('sonar')
    keys = ['sonar_raw_rate_hz', 'sonar_gap_median_ms', 'sonar_gap_p99_ms', 'sonar_gap_max_ms',
            'sonar_gaps_over_100ms', 'sonar_raw_valid_fraction', 'sonar_longest_no_echo_s',
            'sonar_range_min_m', 'sonar_range_max_m', 'sonar_outliers', 'sonar_outlier_fraction',
            'sonar_filtered_min_m', 'sonar_filtered_max_m']
    out = {k: NAN for k in keys}
    if filt is not None and len(filt['t']):
        fv = filt['z'][filt['valid'] > 0.5]
        if len(fv):
            out['sonar_filtered_min_m'] = float(np.percentile(fv, 1))
            out['sonar_filtered_max_m'] = float(np.percentile(fv, 99))
    if raw is None or len(raw['t']) < 2:
        return out
    t, r = raw['t'], raw['range']
    gaps = np.diff(t)
    ok = np.isfinite(r)
    n_out = sonar_outliers(r)
    out.update({
        'sonar_raw_rate_hz': float(len(t) / (t[-1] - t[0])),
        'sonar_gap_median_ms': float(np.median(gaps) * 1e3),
        'sonar_gap_p99_ms': float(np.percentile(gaps, 99) * 1e3),
        'sonar_gap_max_ms': float(np.max(gaps) * 1e3),
        'sonar_gaps_over_100ms': float(np.sum(gaps > 0.1)),
        'sonar_raw_valid_fraction': float(np.mean(ok)),
        'sonar_longest_no_echo_s': longest_true_run(t, ~ok),
        'sonar_range_min_m': float(np.percentile(r[ok], 1)) if np.any(ok) else NAN,
        'sonar_range_max_m': float(np.percentile(r[ok], 99)) if np.any(ok) else NAN,
        'sonar_outliers': float(n_out),
        'sonar_outlier_fraction': float(n_out / max(1, np.sum(ok))),
    })
    return out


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
    t_touch, method = detect_touchdown(s)
    t_go = first_time(diag, 'landing_go')
    m['touchdown_method'] = method
    m['landed'] = float(not np.isnan(t_touch))
    m['landing_time_s'] = t_touch - t_land_start if not np.isnan(t_touch) else NAN
    m['go_to_touch_s'] = t_touch - t_go if not (np.isnan(t_touch) or np.isnan(t_go)) else NAN

    # Touchdown accuracy (needs pad truth): drone - pad at contact, and the relative
    # vertical speed just before it (mean over the last 0.1 s).
    if pad is not None and drone is not None and not np.isnan(t_touch):
        dx = interp(drone, 'x', t_touch) - interp(pad, 'x', t_touch)
        dy = interp(drone, 'y', t_touch) - interp(pad, 'y', t_touch)
        m['touch_dx_m'], m['touch_dy_m'] = float(dx), float(dy)
        m['touch_xy_error_m'] = float(np.hypot(dx, dy))
        tb = np.linspace(t_touch - 0.1, t_touch, 6)
        m['touch_rel_vz_mps'] = float(np.nanmean(interp(drone, 'vz', tb) - interp(pad, 'vz', tb)))
    else:
        m['touch_dx_m'] = m['touch_dy_m'] = m['touch_xy_error_m'] = m['touch_rel_vz_mps'] = NAN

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

    # Sonar vs truth: only airborne, in range, not saturated; linear calibration fit.
    son = s.get('sonar')
    sm = sonar_samples(s)
    m['sonar_rate_hz'] = float(len(son['t']) / (son['t'][-1] - son['t'][0])) if son is not None and len(son['t']) > 1 else NAN
    m['sonar_valid_fraction'] = sm['valid_fraction'] if sm else NAN
    m['sonar_saturated_fraction'] = sm['saturated_fraction'] if sm else NAN
    m['sonar_max_reading_m'] = sm['max_reading'] if sm else NAN
    m['sonar_compared_samples'] = float(len(sm['sonar'])) if sm and 'sonar' in sm else 0.0
    m['sonar_scale'], m['sonar_offset_m'], m['sonar_noise_std_m'] = sonar_fit(sm)
    m.update(sonar_timing(s))
    m.update(disturbance_and_tracking(s))
    return m


def disturbance_and_tracking(s):
    """Sea state (pad motion), position tracking, vision quality and prediction accuracy."""
    out = {}
    pad, pa = s.get('pad'), s.get('pad_att')
    out['pad_heave_std_m'] = float(np.nanstd(pad['z'])) if pad is not None else NAN
    out['pad_roll_std_deg'] = float(np.degrees(np.nanstd(pa['roll']))) if pa is not None else NAN
    out['pad_pitch_std_deg'] = float(np.degrees(np.nanstd(pa['pitch']))) if pa is not None else NAN
    out['pad_heave_peak_hz'] = NAN
    if pad is not None and len(pad['t']) > 64:
        z = pad['z'] - np.nanmean(pad['z'])
        fs = len(pad['t']) / (pad['t'][-1] - pad['t'][0])
        spec = np.abs(np.fft.rfft(np.nan_to_num(z))) ** 2
        f = np.fft.rfftfreq(len(z), 1 / fs)
        out['pad_heave_peak_hz'] = float(f[1:][np.argmax(spec[1:])])

    od, sp = s.get('odom'), s.get('sp')
    segs = state_segments(s.get('diag'))
    for tag, names in (('all', None), ('comp', ('COMP',)), ('hold', ('HOLD',))):
        out[f'track_xy_rms_{tag}_m'] = out[f'track_z_rms_{tag}_m'] = NAN
        if od is None or sp is None or not len(sp['t']):
            continue
        t = sp['t']
        mask = np.ones_like(t, bool) if names is None else np.zeros_like(t, bool)
        if names is not None:
            for n, b, e in segs:
                if n in names:
                    mask |= (t >= b) & (t <= e)
        if mask.sum() < 3:
            continue
        exy = np.hypot(sp['x'] - interp(od, 'x', t), sp['y'] - interp(od, 'y', t))[mask]
        ez = (sp['z'] - interp(od, 'z', t))[mask]
        out[f'track_xy_rms_{tag}_m'] = float(np.sqrt(np.nanmean(exy ** 2)))
        out[f'track_z_rms_{tag}_m'] = float(np.sqrt(np.nanmean(ez ** 2)))

    nt = s.get('n_tags')
    out['tags_mean'] = float(np.mean(nt['v'])) if nt is not None and len(nt['t']) else NAN
    out['pad_seen_fraction'] = float(np.mean(nt['v'] > 0)) if nt is not None and len(nt['t']) else NAN

    def _rate(t, x, win=0.2):
        if len(t) < 3:
            return np.full(len(t), np.nan)
        d = np.gradient(np.asarray(x, float), t)
        n = max(1, int(round(win / max(np.median(np.diff(t)), 1e-6))))
        return (np.convolve(d, np.ones(n), mode='same') / np.convolve(np.ones_like(d), np.ones(n), mode='same')) if n > 1 else d

    # Prediction metrics over the LONGEST COMP segment only: that is where the landing
    # uses them (samples taken in the segment; predictions compared at t + horizon).
    cw = longest_comp(s)
    out['comp_longest_s'] = float(cw[1] - cw[0]) if cw else NAN

    def _err(src_t, src_v, truth, shift):
        src_t = np.asarray(src_t)
        e = np.asarray(src_v) - interp(truth, 'v', src_t + shift)
        tt = src_t + shift                      # estimates: sample time; predictions: target time
        e = e[np.isfinite(e) & (tt >= cw[0]) & (tt <= cw[1])] if cw else e[:0]
        return (float(np.sqrt(np.mean(e ** 2))), float(np.max(np.abs(e)))) if len(e) else (NAN, NAN)

    # Heave VELOCITY (what the landing uses) vs the pad's true vertical velocity [m/s].
    hv, pv = s.get('heave/velocity'), s.get('heave/prediction_velocity')
    for key in ('heave_vel_est_rms_mps', 'heave_vel_est_max_mps', 'heave_vel_pred_rms_mps', 'heave_vel_pred_max_mps'):
        out[key] = NAN
    if pad is not None and hv is not None and len(hv['t']):
        truth = {'t': pad['t'], 'v': _rate(pad['t'], pad['z'])}
        out['heave_vel_est_rms_mps'], out['heave_vel_est_max_mps'] = _err(hv['t'], hv['v'], truth, 0.0)
        if pv is not None and len(pv['t']):
            out['heave_vel_pred_rms_mps'], out['heave_vel_pred_max_mps'] = _err(
                pv['t'], pv['v'], truth, horizon_at(s, pv['t']))

    # SPA: roll/pitch angle [deg] and rate [deg/s], estimate and prediction (at t + horizon).
    est, pr = s.get('spa/estimate'), s.get('spa/prediction')
    hz = s.get('spa/prediction_horizon')
    out['spa_horizon_s'] = float(np.nanmedian(hz['v'])) if est is not None and hz is not None and len(hz['t']) else NAN
    for ang, k in (('roll', 'x'), ('pitch', 'y')):
        for quantity, unit in (('', 'deg'), ('_rate', 'degps')):
            for kind, src in (('est', est), ('pred', pr)):
                key = f'spa_{ang}{quantity}_{kind}'
                out[f'{key}_rms_{unit}'] = out[f'{key}_max_{unit}'] = NAN
                if src is None or pa is None or not len(src['t']):
                    continue
                f = (lambda t, v: np.degrees(v)) if not quantity else (lambda t, v: np.degrees(_rate(t, v)))
                truth = {'t': pa['t'], 'v': f(pa['t'], pa[ang])}
                sr = s.get('spa/estimate_rate')
                if quantity and kind == 'est' and sr is not None and len(sr['t']):
                    # SPA's own model rate (what the guidance uses), not a derivative
                    out[f'{key}_rms_{unit}'], out[f'{key}_max_{unit}'] = _err(
                        sr['t'], np.degrees(np.asarray(sr[k])), truth, 0.0)
                    continue
                shift = horizon_at(s, src['t']) if kind == 'pred' else 0.0
                # A prediction's rate is taken along the time it predicts for (t + horizon),
                # otherwise a change of horizon shows up as a fake rate.
                tb = src['t'] + shift
                keep = tb > np.r_[-np.inf, np.maximum.accumulate(tb)[:-1]]   # strictly forward in target time
                out[f'{key}_rms_{unit}'], out[f'{key}_max_{unit}'] = _err(
                    src['t'][keep], f(tb[keep], np.asarray(src[k])[keep]), truth, np.asarray(shift if np.ndim(shift) == 0 else shift[keep]))
    return out
