"""Read a rosbag2 folder (mcap or sqlite3, optionally zstd-compressed) into Python messages.

The only module that needs ROS 2: source /opt/ros/humble/setup.bash and the
workspace (for px4_msgs, ulisse_msgs, ultrasonic_sensor, mocap_boundaries_check).
"""

from collections import defaultdict


def read_bag(path, topics=None):
    """Return {topic: [(t_sec, msg), ...]} with t_sec = bag receive time [s]."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    # Storage format from the data files themselves (.mcap / .db3): a metadata.yaml
    # rebuilt by `ros2 bag reindex` without -s can wrongly say sqlite3.
    import glob, os
    files = glob.glob(os.path.join(path, '*'))
    if any(f.endswith('.mcap') for f in files):
        storage = 'mcap'
    elif any(f.endswith(('.db3', '.db3.zstd')) for f in files):
        storage = 'sqlite3'
    else:
        storage = ''
    try:
        meta = rosbag2_py.Info().read_metadata(path, storage)
    except Exception as e:
        raise RuntimeError(f'{path}: cannot read the bag metadata ({e}). '
                           f'Rebuild it: ros2 bag reindex -s {storage or "mcap"} {path}')
    storage = storage or getattr(meta, 'storage_identifier', '') or 'sqlite3'
    compressed = bool(getattr(meta, 'compression_format', ''))
    reader = rosbag2_py.SequentialCompressionReader() if compressed else rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))

    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = set(types) if topics is None else set(topics) & set(types)
    if topics is not None:
        reader.set_filter(rosbag2_py.StorageFilter(topics=sorted(wanted)))

    classes = {}
    out = defaultdict(list)
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic not in wanted:
            continue
        cls = classes.get(topic)
        if cls is None:
            try:
                cls = classes[topic] = get_message(types[topic])
            except (ModuleNotFoundError, AttributeError, ValueError):
                classes[topic] = cls = False        # message package not sourced: skip
        if cls is False:
            continue
        out[topic].append((t_ns * 1e-9, deserialize_message(data, cls)))
    return dict(out)
