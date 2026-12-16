# Rules from control_debug_gui.schema.relevant.
def relevant(kind, name, values):
    """Use selected/actual mode plus enable switches to hide unrelated controls."""
    mode = values.get('control_mode', 'mit')
    if kind == 'control_start':
        if name == 'ik_backend':
            return False
        if name in ('cartesian_solver', 'cartesian_response_mode', 'cartesian_nonconverged_policy'):
            return values.get('execution') in ('unified', 'cartesian_rt')
        if name in ('enable_forward_effort', 'feedforward_scale', 'left_feedforward_scale',
                    'right_feedforward_scale'):
            if name.startswith(('left_', 'right_')) and values.get('arm_selection', 'both') not in ('both', name.split('_')[0]):
                return False
            return mode == 'mit'
        if name == 'trajectory_retime_enable':
            return mode == 'mit' and values.get('execution') == 'trajectory'
        if name == 'csp_speed_limit':
            return mode == 'csp'
        if name in ('speed_acceleration', 'speed_kout', 'forward_controller_name'):
            return mode == 'speed'
        if name == 'speed_limit':
            return mode in ('csp', 'speed')
        if name in ('left_can_interface', 'right_can_interface', 'can_fd'):
            if name.startswith(('left_', 'right_')) and values.get('arm_selection', 'both') not in ('both', name.split('_')[0]):
                return False
            return not values.get('use_fake_hardware', True)
        if name == 'fake_sensor_commands':
            return values.get('use_fake_hardware', True)
        if name in ('gripper_control_mode', 'gripper_control'):
            return values.get('hand', True)
        return name != 'namespace'  # Shared namespace lives in the main toolbar.
    if kind == 'fpc':
        if name.startswith(('kp_', 'kd_')) or name == 'rnea_enable':
            return mode == 'mit'
        if name in ('feedforward_scale', 'gravity'):
            return mode == 'mit' and values.get('rnea_enable', True)
        if name.startswith(('feedforward_effort_', 'feedforward_slew_')):
            if mode != 'mit' or not values.get('rnea_enable', True):
                return False
            gate = {'feedforward_effort_limit': 'feedforward_effort_limit_enable',
                    'feedforward_slew_rate': 'feedforward_slew_rate_enable'}
            return values.get(gate[name], True) if name in gate else True
        if name == 'speed_kout':
            return mode == 'speed' and values.get('velocity_law') == 'reference_plus_position_error'
        if name in ('acceleration_limit_enable', 'max_acceleration'):
            if mode != 'mit':
                return False
        if name == 'max_velocity':
            return values.get('velocity_limit_enable', True)
        if name == 'max_acceleration':
            return values.get('acceleration_limit_enable', False)
        if name in ('feedforward_scale', 'gravity'):
            return values.get('rnea_enable', True)
        return True
    if kind == 'bridge':
        if name == 'source_max_age_s':
            return values.get('stamp_mode') == 'source_ros'
        if name in ('left_child_frame_id', 'right_child_frame_id'):
            return values.get('publish_tf', False)
        return True
    if kind == 'ik':
        fast = values.get('algorithm_mode') == 'fast'
        if name.startswith('button_motion') or name == 'fast_iterations':
            return fast
        precision = (name.startswith(('prediction', 'one_euro', 'shaping', 'cartesian_', 'max_cartesian_'))
                     or name in ('ik_damping', 'ik_iterations', 'ik_nonconverged_policy',
                       'nonconverged_policy', 'max_fallback_cycles',
                       'max_position_residual', 'max_rotation_residual', 'velocity_estimation_mode',
                       'velocity_cutoff_hz', 'soft_start_s', 'velocity_limit_enable',
                       'acceleration_limit_enable', 'jerk_limit_enable', 'max_velocity',
                       'max_acceleration', 'max_jerk'))
        if fast and precision:
            return False
        if name.startswith('one_euro'):
            return values.get('velocity_estimation_mode', 0) == 1
        gate = {'max_velocity': 'velocity_limit_enable', 'max_acceleration': 'acceleration_limit_enable',
                'max_jerk': 'jerk_limit_enable', 'max_step_deg': 'step_limit_enable',
                'fast_max_step_deg': 'step_limit_enable', 'step_limit_threshold_deg': 'step_limit_enable',
                'prediction_lead_s': 'prediction_enable', 'prediction_max_horizon_s': 'prediction_enable',
                'max_cartesian_linear_velocity': 'cartesian_velocity_limit_enable',
                'max_cartesian_angular_velocity': 'cartesian_velocity_limit_enable',
                'max_cartesian_linear_step': 'cartesian_step_limit_enable',
                'max_cartesian_angular_step': 'cartesian_step_limit_enable',
                'button_motion_step_deg': 'button_motion_enable',
                'button_motion_done_tolerance_deg': 'button_motion_enable',
                'button_motion_timeout_s': 'button_motion_enable',
                'gripper_smoothing_enable': 'gripper_enable'}
        if name in ('gripper_cutoff_hz', 'gripper_deadband', 'gripper_max_speed'):
            return values.get('gripper_enable', True) and values.get('gripper_smoothing_enable', False)
        if name in gate:
            return values.get(gate[name], True)
    return True
