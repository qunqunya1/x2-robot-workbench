"""Project the Dashboard's existing feedback into the gravity test payload."""


JOINT = 'left_shoulder_pitch_joint'
STATE_FIELDS = (
    'instance_id', 'backend', 'connection', 'control_owner', 'control_state',
    'control_available', 'can_arm', 'active_control_mode', 'selected_control_mode',
    'fault', 'error', 'arm_blocked', 'emergency_stop', 'feedback_timeout_ms',
    'feedback_stream_age_ms', 'joint_limit_violations', 'startup_checks',
    'arm_feedback_recovery', 'joint_names', 'q_rad', 'lower_rad', 'upper_rad',
    'trajectory_rad', 'goal_rad', 'velocity_limit_rad_s', 'gripper_payload',
    'gripper_commands_sent', 'body_zero', 'waist_feedback', 'base_imu', 'gravity_sample',
)


def gravity_sample(sample, gravity, joint_names, applied):
    if sample is None or gravity is None:
        return None
    index = joint_names.index(JOINT)
    stamp = int(sample.source_ns)
    return dict(source_ns=str(stamp), joint=JOINT,
                position_rad=float(sample.q[index]), velocity_rad_s=float(sample.dq[index]),
                effort_Nm=float(sample.torque[index]), model_gravity_Nm=float(gravity[index]),
                applied_extra_Nm=applied[1] if applied is not None and applied[0] == stamp else None)


def applied_extra(sample, plan, joint_names, control_state, control_mode):
    if sample is not None and control_state == 'armed' and control_mode == 'joint':
        return int(sample.source_ns), float(plan.extra[joint_names.index(JOINT)])
    return None


def gravity_state(snapshot):
    return {key: snapshot[key] for key in STATE_FIELDS if key in snapshot}
