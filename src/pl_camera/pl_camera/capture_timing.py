"""Map a live GStreamer buffer's running-time PTS into the ROS clock."""


def capture_stamp_ns(ros_now_ns, pipeline_now_ns, base_time_ns, running_pts_ns):
    age_ns = pipeline_now_ns - base_time_ns - running_pts_ns
    if age_ns < 0 or age_ns > 2_000_000_000 or ros_now_ns < age_ns:
        raise ValueError('Missing, future, or stale camera PTS')
    return ros_now_ns - age_ns
