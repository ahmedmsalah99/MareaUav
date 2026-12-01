# Experiment recording and analysis

## Recording (automatic)
Every experiment launch records a bag by default:

```bash
ros2 launch load_nodes ros2_mocap.launch.py                      # records
ros2 launch load_nodes ros2_mocap.launch.py record:=false        # no bag
ros2 launch load_nodes ros2_mocap.launch.py bag_prefix:=calm_sea # name the condition
ros2 launch load_nodes ros2_mocap.launch.py bag_dir:=/media/usb/bags
```

Bags go to `<bag_dir>/<bag_prefix>_<YYYY-MM-DD_HH-MM-SS>` (default `~/marea_bags`,
prefix = mode: `sim`, `sim_mocap`, `mocap`, `sea`), uncompressed. No camera
images are recorded, so a run is a few MB per minute and fits on the Pi.
Stop with Ctrl+C once and wait for the recorder to close: it writes
`metadata.yaml` last. A bag without it can be rebuilt with `ros2 bag reindex <bag>`.
The topic list is in `vision_dashing_ws/src/load_nodes/launch/recording.launch.py` (included by every experiment launch; the mode comes from `M2M_MODE`).
In the mocap lab the mocap ground truth (`/splash/drone/pose`, `/splash/pad/pose`)
is recorded too.

Use `bag_prefix` to label the experiment condition (e.g. `calm_sea`, `rough_sea`,
`no_spa`): `compare_runs.py` groups runs by it.

## Analysis (on the PC)
Needs ROS 2 (to read bags) and the workspace sourced (for our message types),
plus numpy, matplotlib, PyYAML.

```bash
source /opt/ros/humble/setup.bash && source vision_dashing_ws/install/setup.bash

# one run -> <bag>_analysis/{*.pdf, metrics.json, metrics.csv}
python3 scripts/analysis/analyze_run.py ~/marea_bags/calm_sea_2026-12-01_10-00-00

# many runs -> table + summary figures, grouped by bag_prefix
python3 scripts/analysis/compare_runs.py ~/marea_bags -o ~/thesis/figures
```

### Figures (PDF, vector, sized for `\includegraphics[width=\linewidth]`)
| File | Content |
|---|---|
| `trajectory_top.pdf` | top view of drone and pad paths (+ lab polygon in mocap) |
| `height_states.pdf` | drone/pad height and drone-pad gap, landing states shaded |
| `vision_error.pdf` | AprilTag drone-to-pad estimate vs ground truth, and its error |
| `sonar_vs_truth.pdf` | sonar height (valid / saturated / invalid) vs ground-truth drone-pad height |
| `sonar_calibration.pdf` | sonar vs truth (airborne, in range, not saturated) with linear fit, and residual histogram |
| `touchdown.pdf` | pad-centred top view of where the drone touched down (`--pad-size` draws the pad) |
| `heave.pdf` | heave estimate and prediction vs pad truth |
| `go_nogo.pdf` | raw GO, vote fraction and latched GO over the landing |
| `compare_*.pdf` | box plots per condition (compare_runs.py) |
| `compare_touchdown.pdf` | all runs' touchdown points on one pad-centred plot, one colour per condition, x = mean |

`summary_table.tex` is a `booktabs` table (mean ± std per condition): add
`\usepackage{booktabs}` and `\input{summary_table.tex}`.

### Touchdown time
From the recorded data: the start of the first stretch, after the landing starts,
where the drone-pad height is flat (within +-1.5 cm for 0.5 s) at the pad level
(within 5 cm of its lowest value). So it is the moment of contact, not the GO /
disarm before it, and not affected by the drone being moved afterwards.
Without pad truth (sea) it falls back to the guidance's `touched_down` flag, then
to entering LANDING_DONE; `touchdown_method` in the metrics says which was used.

### Metrics (`metrics.json` / `all_runs.csv`)
Success (`landed`), `aborted`, `boundary_breach`, time in each landing state,
`landing_time_s`, `go_to_touch_s`, `touchdown_method`, touchdown offset
(`touch_dx_m`, `touch_dy_m`), horizontal error and relative vertical speed over
the last 0.1 s before contact (needs pad truth), COMP gap mean/std/min, vision
error mean/RMS/max and rate, sonar rate, valid / saturated fraction, max reading,
and the calibration fit sonar = scale x truth + offset with the residual noise.

Ground truth: mocap rigid bodies in the lab and in mocap sim (converted like
`mocap_px4_bridge`, so the same frame as PX4 and the lab polygon). Plain sim has
no pad truth topic: vision error uses `platform_center_gt` instead, and the
touchdown/COMP/sonar-vs-truth metrics are NaN.

## Ultrasonic without flying
Nothing special to run: launch as usual (it records), don't arm, move the drone
by hand (props off) over the pad or at known distances, stop, then run
`analyze_run.py` on the bag. Besides the normal figures you get:

* `sonar_timing.pdf`: every raw reading over time (no-echo marked) and the time
  between readings (freezes / delays);
* `sonar_calibration.pdf` / `sonar_vs_truth.pdf` (need mocap truth): the raw
  readings against the true height, with offset, scale and noise;
* metrics: `sonar_raw_rate_hz`, `sonar_gap_median/p99/max_ms`,
  `sonar_gaps_over_100ms`, `sonar_raw_valid_fraction`, `sonar_longest_no_echo_s`,
  `sonar_range_min/max_m` (1st / 99th percentile of the raw readings: the sensor),
  `sonar_filtered_min/max_m` (same for the filtered height the guidance used),
  `sonar_outliers` / `sonar_outlier_fraction` (raw readings > 10 cm from their
  neighbours' median: false echoes), plus the calibration values.

Landing metrics are simply NaN for such a run.
