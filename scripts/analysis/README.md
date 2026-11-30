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
prefix = mode: `sim`, `sim_mocap`, `mocap`, `sea`), zstd-compressed. No camera
images are recorded, so a run is a few MB per minute and fits on the Pi.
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
| `sonar_vs_truth.pdf` | sonar height (valid/invalid) vs ground-truth drone-pad height |
| `heave.pdf` | heave estimate and prediction vs pad truth |
| `go_nogo.pdf` | raw GO, vote fraction and latched GO over the landing |
| `compare_*.pdf` | box plots per condition (compare_runs.py) |

`summary_table.tex` is a `booktabs` table (mean ± std per condition): add
`\usepackage{booktabs}` and `\input{summary_table.tex}`.

### Metrics (`metrics.json` / `all_runs.csv`)
Success (`landed`), `aborted`, `boundary_breach`, time in each landing state,
`landing_time_s`, `go_to_touch_s`, touchdown horizontal error and relative
vertical speed (needs pad truth), COMP gap mean/std/min, vision error
mean/RMS/max and rate, sonar rate, valid fraction, bias and noise vs truth.

Ground truth: mocap rigid bodies in the lab and in mocap sim (converted like
`mocap_px4_bridge`, so the same frame as PX4 and the lab polygon). Plain sim has
no pad truth topic: vision error uses `platform_center_gt` instead, and the
touchdown/COMP/sonar-vs-truth metrics are NaN.
