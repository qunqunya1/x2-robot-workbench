"""Read-only head/waist/arm joint geometry snapshot with source stamps."""
import argparse
import json
from pathlib import Path
import time


def run(duration_s):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from aimdk_msgs.msg import JointStateArray
    rclpy.init()
    node = Node('xlq_grasp_geometry_readonly')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    result = dict(states={}, samples={}, robot_commands_sent=0)
    subscriptions = {}
    def callback(message, topic):
        source = int(message.header.stamp.sec)*1_000_000_000+int(message.header.stamp.nanosec)
        values = dict(source_ns=source, received_ros_ns=node.get_clock().now().nanoseconds,
            state=int(message.state.value), joints=[dict(name=j.name, position=float(j.position),
            velocity=float(j.velocity), effort=float(j.effort), error_code=int(j.error_code)) for j in message.joints])
        result['states'][topic] = values
        result['samples'].setdefault(topic, []).append(values)
    try:
        start = time.monotonic()
        while time.monotonic()-start < duration_s:
            for topic, types in node.get_topic_names_and_types():
                if topic not in subscriptions and 'aimdk_msgs/msg/JointStateArray' in types and topic in (
                    '/aima/hal/joint/head/state', '/aima/hal/joint/waist/state', '/aima/hal/joint/arm/state'):
                    subscriptions[topic] = node.create_subscription(JointStateArray, topic,
                        lambda m, t=topic:callback(m, t), qos)
            rclpy.spin_once(node, timeout_sec=.05)
    finally:
        node.destroy_node(); rclpy.shutdown()
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--duration-s', type=float, default=2.)
    a = p.parse_args()
    if a.output.exists():
        raise FileExistsError(a.output)
    if not 0 < a.duration_s <= 10:
        raise ValueError('Duration must be 0..10 seconds')
    result = run(a.duration_s)
    a.output.parent.mkdir(parents=True, exist_ok=True)
    with a.output.open('x', encoding='utf-8') as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
    print(json.dumps(dict(output=str(a.output), counts={t:len(v) for t, v in result['samples'].items()},
                          robot_commands_sent=0)))


if __name__ == '__main__':
    main()
