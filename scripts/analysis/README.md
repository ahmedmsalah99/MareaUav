# Experiment recording and analysis

## Recording (automatic)
Every experiment launch records a bag by default:

```bash
ros2 launch load_nodes ros2_mocap.launch.py                      # records
ros2 launch load_nodes ros2_mocap.launch.py record:=false        # no bag
ros2 launch load_nodes ros2_mocap.launch.py bag_prefix:=calm_sea # name the condition
ros2 launch load_nodes ros2_mocap.launch.py bag_dir:=/media/usb/bags
```

* **Where:** `<bag_dir>/<bag_prefix>_<YYYY-MM-DD_HH-MM-SS>`.
  * `bag_dir` default: `~/marea_bags`.
  * `bag_prefix` default: the mode (`sim`, `sim_mocap`, `mocap`, `sea`, from `M2M_MODE`).
* **Size:** uncompressed, no camera images: a few MB per minute, fits on the Pi.
* **Stopping:** Ctrl+C **once** and wait for the recorder to close; it writes
  `metadata.yaml` last. A bag without it can be rebuilt with `ros2 bag reindex <bag>`.
* **What is recorded:** the topic list in
  `vision_dashing_ws/src/load_nodes/launch/recording.launch.py` (included by every
  experiment launch). In the mocap lab also the mocap ground truth
  (`/splash/drone/pose`, `/splash/pad/pose`).

Use `bag_prefix` to label the experiment condition (e.g. `calm_sea`, `rough_sea`,
`no_spa`): `compare_runs.py` groups runs by it.

## Analysis (on the PC)
Needs ROS 2 (to read bags) and the workspace sourced (for our message types),
plus numpy, matplotlib, PyYAML (scipy optional, for Welch spectra).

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
| `vision_error.pdf` | AprilTag drone-to-pad estimate vs ground truth: horizontal and vertical, with their errors |
| `sonar_vs_truth.pdf` | sonar height (valid / saturated / invalid) vs ground-truth drone-pad height |
| `sonar_calibration.pdf` | sonar vs truth (airborne, in range, not saturated) with linear fit, and residual histogram |
| `touchdown.pdf` | pad-centred top view of where the drone touched down (`--pad-size` draws the pad) |
| `heave.pdf` | heave estimate and prediction vs pad truth |
| `go_nogo.pdf` | raw GO, vote fraction and latched GO over the landing |
| `compare_*.pdf` | box plots per condition (compare_runs.py) |
| `compare_touchdown.pdf` | all runs' touchdown points on one pad-centred plot, one colour per condition, x = mean |

#### Research figures (`research_plots.py`)
Made by the same `analyze_run.py` command (no separate script); all figures, old and new,
share one research style.
Colour-blind-safe palette with distinct line styles (readable in black and white),
landing states shaded, mission events labelled (take-off, HOLD, COMP, GO = the decision in
COMP, touchdown), one legend above each figure. Figures show the flight only, from take-off
to 2 s after touchdown (metrics use the whole bag); GO/no-go is drawn in COMP only, relative
motion in COMP and touchdown, heave/SPA only where a prediction exists, vision quality from
INIT.

| File | Content |
|---|---|
| `trajectory_3d.pdf` | top view + 3-D path: PX4 estimate, setpoint, pad truth, numbered events |
| `position_tracking.pdf` | x, y, z setpoint vs estimate |
| `velocity_tracking.pdf` | v_x, v_y, v_z setpoint vs estimate |
| `attitude.pdf` | drone roll, pitch, yaw (PX4 estimate) [deg] |
| `tracking_error.pdf` | horizontal / vertical tracking error over time and RMS per landing state |
| `vision_quality.pdf` | number of detected tags, horizontal and vertical drone-pad distance from vision vs truth |
| `height_sources.pdf` | height above the pad: camera, sonar (valid), truth, camera/sonar handover height |
| `pad_motion.pdf` | sea state: pad heave, roll, pitch over time with their power spectra (peak frequency) |
| `heave_prediction.pdf` | heave **velocity** over the **longest COMP phase**: pad truth, estimate, prediction (drawn at the time it predicts for) |
| `heave_prediction_error.pdf` | their errors vs the truth over time (left) and RMS over the COMP phase (right) |
| `spa_angles.pdf` | pad roll and pitch over the longest COMP phase: truth, SPA estimate, SPA prediction, SPA's input (nav filter) |
| `spa_angles_error.pdf` | errors vs the truth over time and RMS over COMP; the input's error is the part that is not SPA's |
| `spa_rates.pdf` / `spa_rates_error.pdf` | the same for roll and pitch RATES: SPA estimate = its model rate (`spa/estimate_rate`, what the guidance uses; older bags: derivative of `spa/estimate`), truth/input/prediction = smoothed time derivatives |
| `relative_motion.pdf` | drone-pad relative height and vertical speed over the landing, GO and touchdown marked |
| `link_quality.pdf` | time between messages (rate, p99, max gap) of PX4 odometry, vision, sonar, mocap |
| `compare_vs_sea_state.pdf` | (compare_runs) touchdown error, relative v_z, landing time, COMP tracking vs pad heave std |

They need these recorded topics (all in `recording.launch.py`): `fmu/out/vehicle_odometry`,
`fmu/in/trajectory_setpoint`, `platform_center/n_tags` (AprilTag node), the heave/SPA topics and, for truth, the mocap poses.
A figure whose data is missing is skipped.

Extra metrics: `pad_heave_std_m`, `pad_roll_std_deg`, `pad_pitch_std_deg`, `pad_heave_peak_hz`
(sea state), `track_xy/z_rms_{all,comp,hold}_m` (setpoint tracking), `tags_mean`,
`pad_seen_fraction`, heave velocity `heave_vel_{est,pred}_{rms,max}_mps`, and for SPA
`spa_{roll,pitch}_{est,pred}_{rms,max}_deg` and rates `spa_{roll,pitch}_rate_{est,pred}_{rms,max}_degps`
(predictions compared with the truth at t + the horizon published at that time). All heave/SPA
errors are over the longest COMP phase only (`comp_longest_s`), where the landing uses them. The LaTeX table also shows the pad heave std per condition.

#### Multi-run statistics (`compare_runs.py`)
* `stats_by_condition.csv`: n, mean, std, median, min, max of **every** numeric metric,
  per condition and over all runs.
* `stats_table.tex`: the same for the main metrics (landing time, touchdown error, relative
  v_z, COMP tracking, vision, sonar, heave and SPA prediction, sea state), as a `booktabs`
  table: Mean ± SD, Median, Min, Max per condition (`\usepackage{booktabs}`).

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

Ground truth, by run type:
* **Mocap lab / mocap sim:** the mocap rigid bodies (converted like `mocap_px4_bridge`, so
  the same frame as PX4 and the lab polygon).
* **Plain sim:** the exact Gazebo poses of the drone and the pad, published by the
  `landingplat` plugin on `/splash/mocap/iris/pose` and `/splash/mocap/Landing_Site/pose` in
  every mode (rebuild `landingplat` once). Truth vs truth (gap, touchdown) needs nothing else;
  to overlay the truth on PX4's estimate/setpoints it is shifted by the drone's spawn position
  (PX4's origin): by default the active iris `<pose>` in `Firmware/worlds/iris.world`, or
  `analyze_run.py <bag> --sim-origin -2 2 0.05`. Older plain-sim bags without these topics:
  pad from `/splash/Landing_Site/pose`, drone from PX4's estimate (`truth` = `sim (pad only)`).
`metrics.json` says which was used (`truth`: `mocap`, `sim`, `sim (pad only)` or `px4` = no pad truth).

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
