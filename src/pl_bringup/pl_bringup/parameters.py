def control_parameters(control):
    """Translate grouped profile settings into controller parameters."""
    align = control['align']
    approach = control['approach']
    tracking = control['horizontal_tracking']
    target = control['target_estimation']
    legacy = dict(p_gain=tracking.get('velocity_p_gain', 1.5),
                  i_gain=tracking.get('velocity_i_gain', 0.0),
                  d_gain=tracking.get('velocity_d_gain', 0.0))
    gains = {axis + '_vel_' + term: float(tracking.get(axis, legacy)[term])
             for axis in ('pitch', 'roll') for term in ('p_gain', 'i_gain', 'd_gain')}
    extrinsic = control['camera_extrinsic']
    sample_clock = target.get('px4_sample_clock', 'system')
    if sample_clock not in ('system', 'ros'):
        raise ValueError('control.target_estimation.px4_sample_clock must be system or ros')
    if extrinsic['position'] is None or extrinsic['rotation'] is None:
        raise RuntimeError('Set control.camera_extrinsic.position and rotation in the bringup YAML.')

    return {
        'delta_position': align['position_tolerance_m'],
        'delta_velocity': align['relative_speed_tolerance_mps'],
        'align_stable_duration_s': float(align.get('stable_duration_s', 0.8)),
        'align_max_tilt_deg': float(align.get('max_tilt_deg', 15.0)),
        'descent_vel': approach['descent_speed_mps'],
        **gains,
        'max_velocity': tracking['max_speed_mps'],
        'target_timeout': target['timeout_s'],
        'target_accel_noise': target['acceleration_noise_mps2'],
        'target_pos_noise': target['position_noise_m'],
        'target_history_s': float(target.get('history_s', 2.0)),
        'target_delayed_update': target.get('delayed_update', True),
        'px4_sample_clock': sample_clock,
        'camera_position_body': [float(value) for value in extrinsic['position']],
        'camera_orientation_body': [float(value) for value in extrinsic['rotation']],
    }


def real_mpc_parameters(config):
    """Require airframe-specific calibration before starting the CTBR controller."""
    from math import isfinite

    mpc = config.get('mpc') or {}
    values = {}
    for key in ('hover_thrust', 'px4_thrust_model_factor', 'measured_motor_thrust_model_factor',
                'land_detector_z_velocity_max', 'approach_descent_speed'):
        value = mpc.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not isfinite(value):
            raise RuntimeError(f'Set mpc.{key} to a measured or configured value in the real profile.')
        values[key] = float(value)
    if not 0. < values['hover_thrust'] < 1.:
        raise RuntimeError('mpc.hover_thrust must be between 0 and 1.')
    for key in ('px4_thrust_model_factor', 'measured_motor_thrust_model_factor'):
        if not 0. <= values[key] <= 1.:
            raise RuntimeError(f'mpc.{key} must be between 0 and 1.')
    for key in ('land_detector_z_velocity_max', 'approach_descent_speed'):
        if values[key] <= 0.:
            raise RuntimeError(f'mpc.{key} must be positive.')
    marker_size = float(config['detection']['marker_size'])
    if not isfinite(marker_size) or marker_size <= 0.:
        raise RuntimeError('Set detection.marker_size to the measured marker side length in meters.')
    return dict(values, marker_size=marker_size)
