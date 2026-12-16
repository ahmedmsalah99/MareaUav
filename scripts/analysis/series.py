"""Turn bag messages into time series (dicts of numpy arrays), all in world ENU [m].

Ground truth, best first:
  * mocap lab / mocap sim: the drone and pad rigid bodies from mocap
    (/splash/drone/pose + /splash/pad/pose, or /splash/mocap/<model>/pose),
    converted the same way mocap_px4_bridge feeds PX4 (so they share PX4's
    local frame and the lab polygon);
  * otherwise the drone from PX4's estimate (vision_position_estimate, ENU) and
    no pad truth (sim: the vision-vs-gt topic platform_center_gt is used instead).
"""

import numpy as np

NS = '/splash'

# AbstractLandState::states (guidance_system), published as land_state in landing/diagnostics.
LAND_STATES = ['INIT', 'INSPE', 'HOVERING', 'HOLD', 'DESC', 'ASCE', 'R2LA', 'COMP', 'LAND',
               'LANDING_DONE', 'ABORT']


def _arr(rows, n):
    a = np.array(rows, dtype=float) if rows else np.empty((0, n))
    return a.reshape(-1, n)


# PX4 needs a moment after the first mocap sample before its estimate is valid [s].
EST_AFTER_MOCAP_S = 3.0


def mocap_pose_to_enu(p):
    """mocap_optitrack pose -> PX4 local NED (as mocap_px4_bridge) -> ENU."""
    return (-p.position.x, -p.position.z, -p.position.y)


def pose_series(msgs, convert):
    rows = [(t,) + convert(m.pose) for t, m in msgs]
    a = _arr(rows, 4)
    return {'t': a[:, 0], 'x': a[:, 1], 'y': a[:, 2], 'z': a[:, 3]}


def odom_px4_enu_series(msgs):
    """vision_position_estimate: px4 VehicleOdometry already swapped to ENU by px4_bridge."""
    a = _arr([(t, m.position[0], m.position[1], m.position[2], m.velocity[2]) for t, m in msgs], 5)
    return {'t': a[:, 0], 'x': a[:, 1], 'y': a[:, 2], 'z': a[:, 3], 'vz': a[:, 4]}


def with_velocity(s):
    """Add vz by differentiating z (for mocap poses)."""
    if len(s['t']) > 2 and 'vz' not in s:
        s['vz'] = np.gradient(s['z'], s['t'])
    elif 'vz' not in s:
        s['vz'] = np.zeros_like(s['t'])
    return s


def transform_series(msgs):
    a = _arr([(t, m.transform.translation.x, m.transform.translation.y, m.transform.translation.z)
              for t, m in msgs], 4)
    return {'t': a[:, 0], 'x': a[:, 1], 'y': a[:, 2], 'z': a[:, 3]}


def diagnostics_series(msgs):
    """landing/diagnostics: {key: array} plus 't' (numeric values only)."""
    out = {'t': []}
    for t, m in msgs:
        if not m.status:
            continue
        out['t'].append(t)
        for kv in m.status[0].values:
            try:
                v = float(kv.value)
            except ValueError:
                continue
            out.setdefault(kv.key, []).append(v)
    n = len(out['t'])
    return {k: np.array(v, dtype=float) for k, v in out.items() if len(v) == n}


def sonar_series(msgs):
    a = _arr([(t, m.z_position, m.z_velocity, float(m.is_valid)) for t, m in msgs], 4)
    return {'t': a[:, 0], 'z': a[:, 1], 'vz': a[:, 2], 'valid': a[:, 3]}


def scalar_series(msgs, field='data'):
    a = _arr([(t, float(getattr(m, field))) for t, m in msgs], 2)
    return {'t': a[:, 0], 'v': a[:, 1]}


def ned_to_enu(a):
    """[n, e, d] arrays -> (x east, y north, z up)."""
    return a[:, 1], a[:, 0], -a[:, 2]


def quat_to_euler(q):
    """q = [[w, x, y, z], ...] (PX4: body FRD -> NED) -> roll, pitch, yaw [rad]."""
    q = np.asarray(q, dtype=float).reshape(-1, 4)
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def mocap_quat_to_px4(o):
    """mocap_optitrack orientation -> PX4 body FRD -> NED quaternion (as mocap_px4_bridge)."""
    return (o.w, -o.z, -o.x, o.y)


def px4_odometry_series(msgs):
    """fmu/out/vehicle_odometry (NED) -> ENU position/velocity + roll/pitch/yaw (PX4 convention)."""
    if not msgs:
        return None
    t = np.array([tt for tt, _ in msgs])
    pos = np.array([m.position for _, m in msgs], dtype=float)
    vel = np.array([m.velocity for _, m in msgs], dtype=float)
    out = {'t': t}
    out['x'], out['y'], out['z'] = ned_to_enu(pos)
    out['vx'], out['vy'], out['vz'] = ned_to_enu(vel)
    out['roll'], out['pitch'], out['yaw'] = quat_to_euler([m.q for _, m in msgs])
    return out


def setpoint_series(msgs):
    """fmu/in/trajectory_setpoint (NED; NaN = not controlled) -> ENU position/velocity + yaw."""
    if not msgs:
        return None
    t = np.array([tt for tt, _ in msgs])
    pos = np.array([m.position for _, m in msgs], dtype=float)
    vel = np.array([m.velocity for _, m in msgs], dtype=float)
    out = {'t': t, 'yaw': np.array([m.yaw for _, m in msgs], dtype=float)}
    out['x'], out['y'], out['z'] = ned_to_enu(pos)
    out['vx'], out['vy'], out['vz'] = ned_to_enu(vel)
    return out


def pose_attitude_series(msgs):
    """mocap pose -> roll/pitch/yaw [rad] in the PX4 convention (pad or drone truth)."""
    if not msgs:
        return None
    t = np.array([tt for tt, _ in msgs])
    r, p, y = quat_to_euler([mocap_quat_to_px4(m.pose.orientation) for _, m in msgs])
    return {'t': t, 'roll': r, 'pitch': p, 'yaw': y}


def vector3_series(msgs):
    a = _arr([(t, m.vector.x, m.vector.y, m.vector.z) for t, m in msgs], 4)
    return {'t': a[:, 0], 'x': a[:, 1], 'y': a[:, 2], 'z': a[:, 3]}


def gazebo_odom_series(msgs, origin):
    """Gazebo plugin pose (nav_msgs/Odometry, Gazebo world ENU) -> PX4-local ENU, by
    subtracting the drone's spawn position (PX4's local origin is where the drone spawned;
    Gazebo and PX4 local axes are aligned)."""
    ox, oy, oz = origin
    a = _arr([(t, m.pose.pose.position.x - ox, m.pose.pose.position.y - oy, m.pose.pose.position.z - oz)
              for t, m in msgs], 4)
    return {'t': a[:, 0], 'x': a[:, 1], 'y': a[:, 2], 'z': a[:, 3]}


def gazebo_attitude_series(msgs):
    """Gazebo plugin pose orientation (ENU, body FLU) -> roll, pitch, yaw [rad]."""
    if not msgs:
        return None
    t = np.array([tt for tt, _ in msgs])
    r, p, y = quat_to_euler([(m.pose.pose.orientation.w, m.pose.pose.orientation.x,
                              m.pose.pose.orientation.y, m.pose.pose.orientation.z) for _, m in msgs])
    return {'t': t, 'roll': r, 'pitch': p, 'yaw': y}


def build(bag, sim_origin=None):
    """sim_origin: Gazebo world (x, y, z) of the drone's spawn, used to put the plain-sim pad
    truth (Landing_Site/pose) in PX4's local frame. None: no plain-sim pad truth."""
    """bag: {topic: [(t, msg)]} -> dict of series (missing topics are left out)."""
    g = lambda name: bag.get(NS + '/' + name, [])
    s = {}

    # Drone and pad truth.
    if g('drone/pose'):
        s['drone'] = with_velocity(pose_series(g('drone/pose'), mocap_pose_to_enu)); s['truth'] = 'mocap'
    elif g('mocap/iris/pose'):
        s['drone'] = with_velocity(pose_series(g('mocap/iris/pose'), mocap_pose_to_enu)); s['truth'] = 'mocap'
    elif g('vision_position_estimate'):
        s['drone'] = odom_px4_enu_series(g('vision_position_estimate')); s['truth'] = 'px4'
    for topic in ('pad/pose', 'mocap/Landing_Site/pose'):
        if g(topic):
            s['pad'] = with_velocity(pose_series(g(topic), mocap_pose_to_enu))
            break
    plain_sim = g('mocap/iris/pose') and not g('fmu/in/vehicle_visual_odometry')
    if plain_sim:
        # Plain sim: Gazebo truth (landingplat plugin) for drone and pad, in Gazebo's world.
        # PX4's local origin is where the drone spawned (axes aligned), so shift both by the
        # spawn to overlay them on PX4's estimate/setpoints. Truth-vs-truth (gap, touchdown)
        # doesn't depend on it.
        s['truth'] = 'sim'
        if sim_origin is not None:
            for key in ('drone', 'pad'):
                if key in s:
                    for k, o in zip(('x', 'y', 'z'), sim_origin):
                        s[key][k] = s[key][k] - o
    if 'pad' not in s and sim_origin is not None and g('Landing_Site/pose'):
        # Older plain-sim bags (no Gazebo truth topics): pad from the plugin's own pose,
        # drone from PX4's estimate.
        s['pad'] = with_velocity(gazebo_odom_series(g('Landing_Site/pose'), sim_origin))
        s['truth'] = 'sim (pad only)'
    if g('vision_position_estimate'):
        s['drone_est'] = odom_px4_enu_series(g('vision_position_estimate'))

    if g('landing/diagnostics'):
        s['diag'] = diagnostics_series(g('landing/diagnostics'))
    if g('platform_center'):
        s['vision'] = transform_series(g('platform_center'))
    if g('platform_center_gt'):
        s['vision_gt'] = transform_series(g('platform_center_gt'))
    if g('UltrasonicSensor/platform'):
        s['sonar'] = sonar_series(g('UltrasonicSensor/platform'))
    if g('UltrasonicSensor/raw'):
        # every raw measurement, stamped when it was taken (range NaN = no valid echo)
        raw = g('UltrasonicSensor/raw')
        a = _arr([(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, float(m.range)) for _, m in raw], 2)
        s['sonar_raw'] = {'t': a[:, 0], 'range': a[:, 1]}
    for name in ('heave/position', 'heave/velocity', 'heave/prediction_position', 'heave/prediction_velocity'):
        if g(name):
            s[name] = scalar_series(g(name))
    # PX4 estimate and commands (full state), vision quality, pad attitude, SPA.
    s['odom'] = px4_odometry_series(g('fmu/out/vehicle_odometry'))
    s['sp'] = setpoint_series(g('fmu/in/trajectory_setpoint'))
    for topic in ('pad/pose', 'mocap/Landing_Site/pose'):
        if g(topic):
            s['pad_att'] = pose_attitude_series(g(topic))
            break
    if 'pad_att' not in s and str(s.get('truth', '')).startswith('sim'):
        s['pad_att'] = gazebo_attitude_series(g('Landing_Site/pose'))
    if g('platform_center/n_tags'):
        s['n_tags'] = scalar_series(g('platform_center/n_tags'))
    for name in ('spa/estimate', 'spa/prediction'):
        if g(name):
            s[name] = vector3_series(g(name))
    # SPA's own input: the boat's angles from the nav filter (same frame as spa/estimate).
    nav = bag.get('/ulisse/nav_filter/data', [])
    if nav:
        a = _arr([(t, m.bodyframe_angular_position.roll, m.bodyframe_angular_position.pitch)
                  for t, m in nav], 3)
        s['spa_input'] = {'t': a[:, 0], 'x': a[:, 1], 'y': a[:, 2]}
    if g('spa/prediction_horizon'):
        s['spa/prediction_horizon'] = scalar_series(g('spa/prediction_horizon'))
    s = {k: v for k, v in s.items() if v is not None}
    if g('mocap_boundaries/input_setpoint'):
        s['breach'] = {'t': np.array([t for t, m in g('mocap_boundaries/input_setpoint') if m.out_of_mocap])}
    # Before PX4 fuses mocap its local position is meaningless (it can read
    # kilometres away), and plots drew it as a long line to nowhere. In mocap runs
    # keep the PX4 estimate only from shortly after the first mocap drone pose.
    if s.get('truth') == 'mocap' and s.get('drone') is not None and len(s['drone']['t']):
        t_fused = float(s['drone']['t'][0]) + EST_AFTER_MOCAP_S
        for key in ('odom', 'drone_est'):
            v = s.get(key)
            if isinstance(v, dict) and 't' in v and len(v['t']):
                keep = np.asarray(v['t']) >= t_fused
                s[key] = {k: (np.asarray(a)[keep] if np.ndim(a) >= 1 and len(a) == len(v['t']) else a) for k, a in v.items()}

    return s


def interp(series, key, t):
    """Value of series[key] at times t (linear; NaN outside the data)."""
    if series is None or len(series['t']) == 0:
        return np.full(np.shape(t), np.nan)
    return np.interp(t, series['t'], series[key], left=np.nan, right=np.nan)


def horizon_at(s, t):
    """Prediction horizon [s] in use at times t: the last spa/prediction_horizon published
    before each t (T = l/v from the guidance, used by SPA and the heave estimator; it changes
    during a run). 0 where nothing was published yet or the topic wasn't recorded."""
    t = np.asarray(t, float)
    hz = s.get('spa/prediction_horizon')
    if hz is None or len(hz['t']) == 0:
        return np.zeros_like(t)
    i = np.searchsorted(hz['t'], t, side='right') - 1
    return np.where(i >= 0, np.asarray(hz['v'])[np.clip(i, 0, None)], 0.0)
