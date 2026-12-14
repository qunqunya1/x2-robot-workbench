"""A read-only, common-timestamp snapshot of all arm joints."""


def joint_capture_sample(sample, gravity):
    if sample is None or gravity is None:
        return None
    return dict(source_ns=str(int(sample.source_ns)), velocity_rad_s=sample.dq.tolist(),
                effort_Nm=sample.torque.tolist())


def joint_capture_state(snapshot):
    return dict(
        instance_id=snapshot.get('instance_id'), backend=snapshot.get('backend'),
        connection=snapshot.get('connection'), control_state=snapshot.get('control_state'),
        fault=snapshot.get('fault'), feedback_age_ms=snapshot.get('feedback_age_ms'),
        feedback_timeout_ms=snapshot.get('feedback_timeout_ms'),
        drag_enabled=bool(((snapshot.get('cartesian') or {}).get('live') or {}).get('drag_enabled')),
        joint_names=snapshot.get('joint_names'), position_rad=snapshot.get('q_rad'),
        model_gravity_Nm=snapshot.get('gravity_Nm'), sample=snapshot.get('joint_capture_sample'))
