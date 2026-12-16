#!/usr/bin/env python3
"""Vision (AprilTag) accuracy check against mocap truth, from one bag.

    python3 scripts/analysis/vision_check.py ~/marea_bags/mocap_<date-time>

No planned positions are needed: hold the drone still at a few places over the
pad (any heights/offsets), and move it around between them; mocap is the truth.

1. Still segments (bias): periods where mocap says the drone is still for at
   least --min-still seconds. For each one: vision - truth error in x, y and
   height (mean and std), the true height and horizontal offset, and the
   drone's tilt (from PX4). Then two fits over all segments:
     height error vs height  -> a scale error (camera intrinsics fx/fy)
     xy error vs xy offset   -> a scale error in xy, plus a constant offset
                                (camera_mount x/y or a pad-layout entry)
2. Latency: the delay that best lines vision up with the truth during motion,
   for the height and the horizontal position, plus the processing delay on
   the Pi (bag receive time - camera capture stamp of the vision message).
   The delay is relative to the mocap truth, which itself arrives with a small
   delay (Motive -> Wi-Fi -> Pi), so it is a slight underestimate.
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import series  # noqa: E402
from bag_io import read_bag  # noqa: E402


def _interp(d, k, t):
    return np.interp(t, d['t'], d[k], left=np.nan, right=np.nan)


def _speed(d, smooth_s=0.5):
    """3-D speed of a pose series [m/s], derivatives over about smooth_s."""
    t = np.asarray(d['t'], float)
    if len(t) < 3:
        return np.zeros_like(t)
    dt = np.median(np.diff(t))
    n = max(1, int(round(smooth_s / max(dt, 1e-3))))
    kern = np.ones(n) / n
    v2 = 0.0
    for k in ('x', 'y', 'z'):
        p = np.convolve(np.asarray(d[k], float), kern, mode='same')
        v2 = v2 + np.gradient(p, t) ** 2
    return np.sqrt(v2)


def still_segments(t, speed, max_speed, min_len):
    still = speed < max_speed
    segs, start = [], None
    for i, s in enumerate(still):
        if s and start is None:
            start = i
        if (not s or i == len(still) - 1) and start is not None:
            end = i if not s else i + 1
            if t[end - 1] - t[start] >= min_len:
                segs.append((t[start], t[end - 1]))
            start = None
    return segs


def best_delay(t_vis, v_vis, truth_t, truth_v, delays):
    """Delay tau minimising RMS(vision(t) - truth(t - tau)); NaN if too few samples."""
    rms = []
    for tau in delays:
        ref = np.interp(t_vis - tau, truth_t, truth_v, left=np.nan, right=np.nan)
        e = v_vis - ref
        e = e[np.isfinite(e)]
        rms.append(np.sqrt(np.mean(e ** 2)) if len(e) > 20 else np.nan)
    rms = np.array(rms)
    if not np.any(np.isfinite(rms)):
        return np.nan, np.nan, np.nan
    i = int(np.nanargmin(rms))
    zero = rms[int(np.argmin(np.abs(delays)))]
    return delays[i], rms[i], zero


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--still-speed', type=float, default=0.05, help='mocap speed below this = still [m/s]')
    ap.add_argument('--min-still', type=float, default=2.0, help='shortest still segment [s]')
    a = ap.parse_args()

    raw = read_bag(a.bag)
    s = series.build(raw)
    vis, d, p, od = s.get('vision'), s.get('drone'), s.get('pad'), s.get('odom')
    if vis is None or d is None or p is None:
        sys.exit('need the vision estimate (platform_center) and mocap truth (drone/pose, pad/pose) in the bag')

    # Accuracy is judged at the camera CAPTURE time (header stamp), so the
    # processing delay does not count as position error; the latency part
    # below still uses the receive time.
    pc = next((v for k, v in raw.items() if k.endswith('/platform_center')), None)
    t_cap = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in pc]) if pc else None
    if t_cap is not None and len(t_cap) == len(vis['t']) and np.all(np.abs(t_cap - vis['t']) < 10):
        t = t_cap
        tbase = 'camera capture time'
    else:
        t = vis['t']
        tbase = 'bag receive time (no usable capture stamps)'
    tx = _interp(p, 'x', t) - _interp(d, 'x', t)
    ty = _interp(p, 'y', t) - _interp(d, 'y', t)
    tz = _interp(d, 'z', t) - _interp(p, 'z', t)
    vz = np.abs(vis['z'])
    ex, ey, ez = vis['x'] - tx, vis['y'] - ty, vz - tz
    t0 = min(d['t'][0], t[0])

    # ---------------------------------------------------------------- 1. still segments
    segs = still_segments(np.asarray(d['t']), _speed(d), a.still_speed, a.min_still)
    print(f'\n1. STILL SEGMENTS (mocap speed < {a.still_speed} m/s for >= {a.min_still} s): {len(segs)}')
    hdr = (f"{'from':>6} {'to':>6} {'n':>4} | {'height':>6} {'off_x':>6} {'off_y':>6} | "
           f"{'err_x':>6} {'err_y':>6} {'err_h':>6} | {'std_x':>5} {'std_y':>5} {'std_h':>5} | {'tilt':>5}")
    print(hdr + '\n' + '-' * len(hdr))
    rows = []
    for b, e in segs:
        m = (t >= b) & (t <= e) & np.isfinite(ex)
        if m.sum() < 5:
            print(f"{b - t0:6.1f} {e - t0:6.1f} {int(m.sum()):4d} | too few vision readings in this still period (pad not seen?)")
            continue
        tilt = np.nan
        if od is not None and 'roll' in od:
            mo = (od['t'] >= b) & (od['t'] <= e)
            if mo.any():
                tilt = np.degrees(np.hypot(np.mean(od['roll'][mo]), np.mean(od['pitch'][mo])))
        r = dict(b=b - t0, e=e - t0, n=int(m.sum()), h=np.mean(tz[m]), ox=np.mean(tx[m]), oy=np.mean(ty[m]),
                 ex=np.mean(ex[m]), ey=np.mean(ey[m]), eh=np.mean(ez[m]),
                 sx=np.std(ex[m]), sy=np.std(ey[m]), sh=np.std(ez[m]), tilt=tilt)
        rows.append(r)
        print(f"{r['b']:6.1f} {r['e']:6.1f} {r['n']:4d} | {r['h']:6.2f} {r['ox']:+6.2f} {r['oy']:+6.2f} | "
              f"{r['ex']:+6.3f} {r['ey']:+6.3f} {r['eh']:+6.3f} | {r['sx']:5.3f} {r['sy']:5.3f} {r['sh']:5.3f} | "
              f"{r['tilt']:5.1f}")
    print('  height = true camera-to-pad height [m]; off = true drone->pad offset; err = vision - truth [m];'
          ' tilt = drone roll/pitch [deg]')
    print(f'  (vision compared with the truth at the {tbase})')
    ok = np.isfinite(ex) & np.isfinite(ey) & np.isfinite(ez)
    if ok.sum() > 10:
        print(f'\n  WHOLE RUN ({int(ok.sum())} readings, moving and still): error RMS x {1e3 * np.sqrt(np.mean(ex[ok] ** 2)):.0f} mm,'
              f' y {1e3 * np.sqrt(np.mean(ey[ok] ** 2)):.0f} mm, height {1e3 * np.sqrt(np.mean(ez[ok] ** 2)):.0f} mm;'
              f' mean x {1e3 * np.mean(ex[ok]):+.0f} mm, y {1e3 * np.mean(ey[ok]):+.0f} mm, height {1e3 * np.mean(ez[ok]):+.0f} mm')

    if len(rows) >= 2:
        h = np.array([r['h'] for r in rows]); eh = np.array([r['eh'] for r in rows])
        kh, ch = np.polyfit(h, eh, 1)
        print(f'\n  height error = {kh:+.3f} * height {ch:+.3f} m   -> height scale {1 + kh:.3f}'
              f' (1.000 = correct; off by more than ~0.02 points to the camera intrinsics fx/fy)')
        o = np.concatenate([[r['ox'] for r in rows], [r['oy'] for r in rows]])
        e = np.concatenate([[r['ex'] for r in rows], [r['ey'] for r in rows]])
        if np.ptp(o) > 0.1:
            kxy, cxy = np.polyfit(o, e, 1)
            print(f'  xy error     = {kxy:+.3f} * offset {cxy:+.3f} m   -> xy scale {1 + kxy:.3f}')
        else:
            print('  xy scale: not estimated (all still segments had about the same offset; hold some off-centre)')
        print(f"  mean constant offset: x {np.mean([r['ex'] for r in rows]):+.3f} m, "
              f"y {np.mean([r['ey'] for r in rows]):+.3f} m (camera_mount x/y or a pad-layout entry if not ~0)")

    # ---------------------------------------------------------------- 2. latency
    print('\n2. LATENCY')
    if pc:
        dl = np.array([tt - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9) for tt, m in pc])
        dl = dl[(dl > -1) & (dl < 5)]
        if len(dl):
            print(f'  processing on the Pi (bag receive - camera capture stamp): median {1e3 * np.median(dl):.0f} ms,'
                  f' p90 {1e3 * np.percentile(dl, 90):.0f} ms, max {1e3 * dl.max():.0f} ms')
    delays = np.arange(-0.3, 4.0001, 0.01)
    t = vis['t']   # receive time: the delay is what is measured here
    moving = np.interp(t, d['t'], _speed(d)) > 0.05
    for name, v, truth in (('height', vz, (d['t'], _interp(d, 'z', d['t']) - _interp(p, 'z', d['t']))),
                           ('x', vis['x'], (d['t'], _interp(p, 'x', d['t']) - d['x'])),
                           ('y', vis['y'], (d['t'], _interp(p, 'y', d['t']) - d['y']))):
        m = moving & np.isfinite(v)
        if m.sum() < 30:
            print(f'  {name:6s}: not enough samples while moving')
            continue
        tau, rms, rms0 = best_delay(t[m], v[m], truth[0], truth[1], delays)
        print(f'  {name:6s}: vision lags the truth by {1e3 * tau:4.0f} ms '
              f'(RMS error {1e3 * rms0:.0f} mm without the delay, {1e3 * rms:.0f} mm with it removed)')
    print('  (relative to the mocap truth, which also arrives slightly late: a small underestimate)')


if __name__ == '__main__':
    main()
