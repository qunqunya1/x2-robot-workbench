"""Read-only discovery of camera factory calibration and TF; no command imports.

Run in the project's ROS container. Topic names are discovered by message type,
not guessed from the RGB image topic. This does not perform hand-eye calibration.
"""
import argparse
from collections import deque
import json
from pathlib import Path
import time

import numpy as np


def stamp(message):
    return int(message.header.stamp.sec)*1_000_000_000+int(message.header.stamp.nanosec)


def camera_info(message):
    width, height = int(message.width), int(message.height)
    K = np.asarray(message.k, float).reshape(3, 3)
    P = np.asarray(message.p, float).reshape(3, 4)
    D = np.asarray(message.d, float)
    R = np.asarray(message.r, float).reshape(3, 3)
    if width <= 0 or height <= 0 or not np.isfinite(np.r_[K.ravel(), P.ravel(), D, R.ravel()]).all():
        raise ValueError('Invalid CameraInfo dimensions or nonfinite calibration')
    if K[0, 0] <= 0 or K[1, 1] <= 0 or not np.allclose(K[2], [0, 0, 1]):
        raise ValueError('Uncalibrated or invalid CameraInfo K')
    return dict(width=width, height=height, K=K.tolist(), D=D.tolist(),
                R=R.tolist(), P=P.tolist(), distortion_model=str(message.distortion_model),
                binning_x=int(message.binning_x), binning_y=int(message.binning_y),
                roi=dict(x_offset=int(message.roi.x_offset), y_offset=int(message.roi.y_offset),
                         width=int(message.roi.width), height=int(message.roi.height),
                         do_rectify=bool(message.roi.do_rectify)),
                frame_id=str(message.header.frame_id), source_ns=stamp(message))


class CalibrationListener:
    """Discover and subscribe to factory calibration without command interfaces."""

    def __init__(self):
        self.result = dict(camera_info={}, transforms={}, stream_extrinsics={}, discovered_topics={}, errors={},
                           robot_commands_sent=0, camera_to_robot_measured=False,
                           note='Factory intrinsics and published TF only; not measured hand-eye calibration.')
        self.subscriptions = {}
        self.transform_history = {}

    def info(self, message, topic):
        try:
            self.result['camera_info'][topic] = camera_info(message)
            self.result['errors'].pop(topic, None)
        except ValueError as error:
            self.result['errors'][topic] = str(error)

    def transforms(self, message, topic):
        for t in message.transforms:
            p, q = t.transform.translation, t.transform.rotation
            key = t.header.frame_id+' -> '+t.child_frame_id
            row = dict(
                parent=t.header.frame_id, child=t.child_frame_id, topic=topic,
                source_ns=stamp(t), xyz_m=[p.x, p.y, p.z], quaternion_xyzw=[q.x, q.y, q.z, q.w],
                provenance='published TF; accuracy and optical-frame convention unverified')
            self.result['transforms'][key] = row
            static = topic.endswith('/tf_static')
            self.transform_history.setdefault((topic, key), deque(maxlen=1 if static else 256)).append(row)

    def stream_extrinsic(self, message, topic):
        def plain(value):
            if hasattr(value, 'get_fields_and_field_types'):
                return {name:plain(getattr(value, name)) for name in value.get_fields_and_field_types()}
            if isinstance(value, dict):
                return {str(k):plain(v) for k, v in value.items()}
            if isinstance(value, np.generic):
                return value.item()
            if isinstance(value, (str, int, float, bool)) or value is None:
                return value
            return [plain(x) for x in value]
        self.result['stream_extrinsics'][topic] = dict(message=plain(message),
            provenance='Driver stream-to-stream extrinsic. Check translation units and direction before use.')

    def poll(self, node):
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from sensor_msgs.msg import CameraInfo
        from tf2_msgs.msg import TFMessage
        camera_type, tf_type, extrinsics_type = ('sensor_msgs/msg/CameraInfo', 'tf2_msgs/msg/TFMessage',
                                                  'orbbec_camera_msgs/msg/Extrinsics')
        for topic, types in node.get_topic_names_and_types():
            joint_state = topic in tuple(f'/aima/hal/joint/{k}/state' for k in ('head', 'waist', 'arm'))
            image = bool({'sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage'} & set(types))
            if joint_state or image or any(kind in types for kind in (camera_type, tf_type, extrinsics_type)):
                self.result['discovered_topics'][topic] = types
            if topic in self.subscriptions:
                continue
            if camera_type in types:
                endpoints = node.get_publishers_info_by_topic(topic)
                latched = endpoints and all(e.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for e in endpoints)
                qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)
                self.subscriptions[topic] = node.create_subscription(CameraInfo, topic, lambda m, t=topic: self.info(m, t), qos)
            elif tf_type in types:
                static = topic.endswith('/tf_static')
                qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE if static else ReliabilityPolicy.BEST_EFFORT,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL if static else DurabilityPolicy.VOLATILE)
                self.subscriptions[topic] = node.create_subscription(TFMessage, topic, lambda m, t=topic: self.transforms(m, t), qos)
            elif extrinsics_type in types and topic not in self.result['errors']:
                try:
                    from importlib import import_module
                    kind = getattr(import_module('orbbec_camera_msgs.msg'), 'Extrinsics')
                    endpoints = node.get_publishers_info_by_topic(topic)
                    latched = endpoints and all(e.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for e in endpoints)
                    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                     durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)
                    self.subscriptions[topic] = node.create_subscription(kind, topic, lambda m, t=topic: self.stream_extrinsic(m, t), qos)
                except (ImportError, AttributeError, RuntimeError) as error:
                    self.result['errors'][topic] = 'Could not load optional driver message: '+str(error)

    def snapshot(self, source_ns=None):
        samples = []
        for (topic, _), history in self.transform_history.items():
            if source_ns is not None and not topic.endswith('/tf_static'):
                row = min(history, key=lambda value: abs(value['source_ns']-source_ns))
            else:
                row = history[-1]
            samples.append(row)
        return dict(self.result, transform_samples=samples, tf_reference_source_ns=source_ns,
                    received_at_unix_ns=time.time_ns())


def probe(duration_s=8.):
    import rclpy
    from rclpy.node import Node
    if not 1 <= duration_s <= 60:
        raise ValueError('Probe duration must be 1..60 seconds')
    rclpy.init(args=[])
    node = Node('xlq_camera_calibration_readonly', enable_rosout=False, start_parameter_services=False)
    listener = CalibrationListener()
    try:
        started = time.monotonic()
        while time.monotonic()-started < duration_s:
            listener.poll(node)
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return listener.snapshot()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--duration-s', type=float, default=8.)
    args = parser.parse_args()
    stdout_only = str(args.output) == '-'
    if not stdout_only and args.output.exists():
        raise FileExistsError('Refusing to overwrite previous probe')
    result = probe(args.duration_s)
    if stdout_only:
        print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
        return
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
    print(json.dumps(dict(camera_info_topics=list(result['camera_info']), output=str(args.output),
                          robot_commands_sent=0), ensure_ascii=False))


if __name__ == '__main__':
    main()
