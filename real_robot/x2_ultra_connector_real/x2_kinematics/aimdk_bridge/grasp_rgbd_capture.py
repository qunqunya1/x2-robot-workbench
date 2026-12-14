"""Capture one timestamp-matched native RGB/depth pair and both CameraInfo.

Only subscriptions are created. RGB-D extrinsics must be supplied separately;
equal image dimensions never imply that depth is registered to colour.
"""
import argparse
from collections import deque
from contextlib import contextmanager
from io import BytesIO
import json
from pathlib import Path
import time

import numpy as np

from .camera_calibration_probe import camera_info, stamp
from .camera_stream import image_array


def validate_info(info, shape, frame):
    if (info['height'], info['width']) != tuple(shape) or info['frame_id'] != frame:
        raise ValueError('Image/CameraInfo dimensions or optical frame differ')
    if info['binning_x'] not in (0, 1) or info['binning_y'] not in (0, 1):
        raise ValueError('Binned CameraInfo needs an explicitly adjusted calibration')
    roi = info['roi']
    if roi['x_offset'] or roi['y_offset'] or roi['width'] not in (0, shape[1]) or roi['height'] not in (0, shape[0]):
        raise ValueError('Cropped CameraInfo needs an explicitly adjusted calibration')


def decode_depth(message):
    if message.encoding == '16UC1':
        return image_array(message, 1, 'u2')[:, :, 0].astype(np.float32)*.001
    if message.encoding == '32FC1':
        return image_array(message, 1, 'f4')[:, :, 0].astype(np.float32)
    raise ValueError('Depth encoding must be 16UC1 (mm) or 32FC1 (m)')


def nearest_pair(rgb, depth, max_skew_s=.04):
    if not rgb or not depth:
        return None
    r, d = min(((r, d) for r in rgb for d in depth), key=lambda p: abs(p[0][0]-p[1][0]))
    if abs(r[0]-d[0]) > max_skew_s*1e9:
        return None
    return r, d


def nearest_joint_snapshot(histories, source_ns, max_skew_ms=40.):
    """Image transport latency requires a history, not the newest joint packet."""
    if set(histories) != {'head', 'waist', 'arm'} or any(not h for h in histories.values()):
        return None
    result = {kind:min(history, key=lambda row:abs(row['source_ns']-source_ns))
              for kind, history in histories.items()}
    if any(abs(value['source_ns']-source_ns) > max_skew_ms*1e6 or value['state'] != 0 or
           any(j['error_code'] != 0 for j in value['joints']) for value in result.values()):
        return None
    return result


@contextmanager
def open_capture(args, *, calibration_listener=None, ros_context=None):
    """Keep one read-only ROS subscriber set for sequential synchronized captures."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image
    from PIL import Image as PILImage
    if not 0 < args.max_skew_ms <= 100 or not 1 <= args.timeout_s <= 60:
        raise ValueError('Invalid synchronization tolerance or timeout')
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(args=[], context=ros_context, signal_handler_options=(
        SignalHandlerOptions.NO if ros_context is not None else None))
    node = Node('xlq_grasp_rgbd_readonly', context=ros_context, enable_rosout=False, start_parameter_services=False)
    camera_executor = SingleThreadedExecutor(context=ros_context)
    qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    frames = dict(rgb=deque(maxlen=4), depth=deque(maxlen=4))
    infos, errors, joint_histories = {}, {}, {}

    def image(message, kind):
        try:
            source = stamp(message)
            now = node.get_clock().now().nanoseconds
            if not 0 < source or not -.01 <= (now-source)*1e-9 <= .5:
                raise ValueError('Image source timestamp is stale or invalid')
            if kind == 'rgb':
                with PILImage.open(BytesIO(bytes(message.data))) as im:
                    if im.width*im.height > 16_777_216:
                        raise ValueError('RGB image too large')
                    array = np.asarray(im.convert('RGB')).copy()
            else:
                array = decode_depth(message)
            frames[kind].append((source, array, str(message.header.frame_id)))
            errors.pop(kind, None)
        except (ValueError, OSError) as error:
            errors[kind] = str(error)

    def calibration(message, kind):
        try:
            infos[kind] = camera_info(message)
            errors.pop(kind+'_info', None)
        except ValueError as error:
            errors[kind+'_info'] = str(error)

    subscriptions = [
        node.create_subscription(CompressedImage, args.rgb_topic, lambda m: image(m, 'rgb'), qos),
        node.create_subscription(Image, args.depth_topic, lambda m: image(m, 'depth'), qos)]
    info_topics = dict(rgb=args.rgb_info_topic, depth=args.depth_info_topic)
    if calibration_listener is None:
        subscriptions += [node.create_subscription(CameraInfo, topic, lambda m, k=k: calibration(m, k), qos)
                          for k, topic in info_topics.items()]
    if getattr(args, 'include_joints', False):
        from aimdk_msgs.msg import JointStateArray
        def joints(message, kind):
            value = dict(source_ns=stamp(message), state=int(message.state.value),
                joints=[dict(name=j.name, position=float(j.position), velocity=float(j.velocity),
                             effort=float(j.effort), error_code=int(j.error_code)) for j in message.joints])
            joint_histories.setdefault(kind, deque(maxlen=256)).append(value)
        for kind in ('head', 'waist', 'arm'):
            subscriptions.append(node.create_subscription(JointStateArray, '/aima/hal/joint/'+kind+'/state',
                lambda m, k=kind:joints(m, k), qos))
    opened_at = time.monotonic()
    discovery_at = opened_at

    def next_snapshot(after_ns=0, *, timeout_s=None):
        nonlocal discovery_at
        started = time.monotonic()
        timeout = args.timeout_s if timeout_s is None else min(args.timeout_s, timeout_s)
        while time.monotonic()-started < timeout:
            if calibration_listener is not None and time.monotonic() >= discovery_at:
                calibration_listener.poll(node)
                discovery_at = time.monotonic() + .25
            rclpy.spin_once(node, executor=camera_executor, timeout_sec=.05)
            pair = nearest_pair(*(tuple(f for f in frames[kind] if f[0] > after_ns)
                                  for kind in ('rgb', 'depth')), max_skew_s=args.max_skew_ms*.001)
            if pair is None:
                continue
            r, d = pair
            selected_infos = infos
            if calibration_listener is not None:
                # Warm up subscriptions for static TF and optional extrinsics,
                # and verify the requested streams on the discovered ROS graph.
                if time.monotonic()-opened_at < min(2., args.timeout_s*.5):
                    continue
                graph = calibration_listener.result['discovered_topics']
                expected = {args.rgb_topic: 'sensor_msgs/msg/CompressedImage', args.depth_topic: 'sensor_msgs/msg/Image'}
                if args.include_joints:
                    expected.update({f'/aima/hal/joint/{k}/state': 'aimdk_msgs/msg/JointStateArray'
                                     for k in ('head', 'waist', 'arm')})
                if any(kind not in graph.get(topic, ()) for topic, kind in expected.items()):
                    continue
                known = calibration_listener.result['camera_info']
                selected_infos = {}
                for kind, frame in zip(('rgb', 'depth'), pair):
                    configured = getattr(args, kind+'_info_topic')
                    candidates = [topic for topic, info in known.items() if info['frame_id'] == frame[2]
                                  and (info['height'], info['width']) == frame[1].shape[:2]]
                    if configured in candidates:
                        info_topics[kind] = configured
                    elif configured is None and len(candidates) == 1:
                        info_topics[kind] = candidates[0]
                    else:
                        errors[kind+'_info'] = dict(configured=configured, matching_topics=candidates)
                        continue
                    selected_infos[kind] = known[info_topics[kind]]
                    errors.pop(kind+'_info', None)
            if set(selected_infos) != {'rgb', 'depth'}:
                continue
            joint_states = {}
            if getattr(args, 'include_joints', False):
                joint_states = nearest_joint_snapshot(joint_histories, d[0], args.max_skew_ms)
                if joint_states is None or any(j['source_ns'] <= after_ns for j in joint_states.values()):
                    continue
            now = node.get_clock().now().nanoseconds
            if not all(-.01 <= (now-f[0])*1e-9 <= .5 for f in pair):
                continue
            validate_info(selected_infos['rgb'], r[1].shape[:2], r[2])
            validate_info(selected_infos['depth'], d[1].shape, d[2])
            metadata = dict(rgb=selected_infos['rgb'], depth=selected_infos['depth'], rgb_source_ns=r[0], depth_source_ns=d[0],
                pair_skew_ms=abs(r[0]-d[0])*1e-6, captured_at_unix_ns=time.time_ns(),
                rgb_topic=args.rgb_topic, depth_topic=args.depth_topic,
                rgb_info_topic=info_topics['rgb'], depth_info_topic=info_topics['depth'],
                depth_unit='metres; 16UC1 driver unit assumed millimetres',
                rgb_depth_alignment='unverified; needs T_rgb_depth', robot_commands_sent=0,
                joint_states=dict(joint_states))
            observed_calibration = calibration_listener.snapshot(d[0]) if calibration_listener is not None else None
            return metadata, r[1], d[1], observed_calibration
        graph = calibration_listener.result['discovered_topics'] if calibration_listener is not None else {}
        raise TimeoutError('No calibrated synchronized pair: '+json.dumps(dict(errors=errors, discovered_topics=graph)))

    try:
        yield next_snapshot
    finally:
        camera_executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=ros_context)


def capture(args, *, calibration_listener=None, persist=True):
    from PIL import Image as PILImage

    with open_capture(args, calibration_listener=calibration_listener) as next_snapshot:
        metadata, rgb, depth, calibration = next_snapshot()
    if not persist:
        return metadata, rgb, depth, calibration
    args.output.mkdir(parents=True, exist_ok=False)
    np.savez_compressed(args.output/'rgbd.npz', rgb=rgb, depth_m=depth)
    (args.output/'metadata.json').write_text(json.dumps(metadata, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')
    PILImage.fromarray(rgb).save(args.output/'rgb.png')
    if calibration is not None:
        (args.output/'calibration_probe.json').write_text(
            json.dumps(calibration, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')
    return metadata


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--rgb-topic', default='/aima/hal/sensor/rgbd_head_front/rgb_image/compressed')
    parser.add_argument('--depth-topic', default='/aima/hal/sensor/rgbd_head_front/depth_image')
    parser.add_argument('--rgb-info-topic', required=True, help='Use topic actually found by camera_calibration_probe')
    parser.add_argument('--depth-info-topic', required=True)
    parser.add_argument('--timeout-s', type=float, default=10.)
    parser.add_argument('--max-skew-ms', type=float, default=40.)
    parser.add_argument('--include-joints', action='store_true', help='Require fresh head/waist/arm snapshots within RGB-D pairing tolerance')
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError('Refusing to overwrite a capture')
    meta = capture(args)
    print(json.dumps(dict(output=str(args.output), pair_skew_ms=meta['pair_skew_ms'], robot_commands_sent=0)))


if __name__ == '__main__':
    main()
