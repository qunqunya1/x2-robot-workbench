"""AimDK ROS2 bridge: default read-only observe; explicit gravity output mode.

No service calls, no mode changes, no MC stop/start and no hand/leg commands.
"""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import signal
import time

ROOT = Path(__file__).resolve().parents[2]


def diagnostic_json(value):
    """Keep singularity diagnostics valid JSON; nonfinite metrics become null."""
    def finite(item):
        if isinstance(item, dict):
            return {key: finite(val) for key, val in item.items()}
        if isinstance(item, (list, tuple)):
            return [finite(val) for val in item]
        return None if isinstance(item, float) and not math.isfinite(item) else item
    return json.dumps(finite(value), ensure_ascii=False, allow_nan=False)


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--mode", choices=("observe", "gravity"), default="observe")
    p.add_argument("--config", type=Path, default=ROOT/"configs/aimdk_1_1_5.json")
    p.add_argument("--check-sdk", action="store_true", help="Inspect generated SDK message types only; no ROS initialization")
    p.add_argument("--duration-s", type=float, default=0., help="0 means run until interrupted")
    p.add_argument("--log", type=Path, help="Optional JSONL diagnostics in your project/log directory")
    return p


def make_node(config, mode, log_path=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
    from aimdk_msgs.msg import JointStateArray, JointCommandArray, JointCommand
    from geometry_msgs.msg import WrenchStamped
    from std_msgs.msg import String
    from .dynamics import LiveWaistArmDynamics
    from .protocol import build_command
    from .runtime import ArmRuntime

    class Bridge(Node):
        def __init__(self):
            super().__init__("xlq_arm_gravity_wrench")
            self.config = config
            flange = json.loads((ROOT/config["flange_config"]).read_text(encoding="utf-8"))
            dynamics = LiveWaistArmDynamics(base_gravity=config["base_gravity_m_s2"])
            self.core = ArmRuntime(dynamics, config, flange, mode=mode)
            self.sequence = 0
            self.last_report = dict(state="WAITING_FOR_ARM_AND_WAIST", mode=mode,
                                    motor_command_publisher_created=mode == "gravity")
            self.last_result = None
            self.last_status_ns = self.last_log_ns = 0
            self.shutdown_deadline_ns = None
            self.terminate_requested = False
            self.created_ns = time.monotonic_ns()
            self.command_started = False
            self.arm_samples_received = 0
            self.wrench_messages_published = 0
            self.failure_counts = Counter()
            self.log_file = None
            if log_path:
                log_path.parent.mkdir(parents=True, exist_ok=True)
                self.log_file = log_path.open("x", encoding="utf-8")
            qos_state = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                   durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST)
            qos_command = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                     durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST)
            prefix = config["output_namespace"].rstrip("/")
            self.status_pub = self.create_publisher(String, prefix+"/gravity_wrench/status", 1)
            self.wrench_pub = {s: self.create_publisher(WrenchStamped, prefix+"/wrench/"+s, 1) for s in ("left", "right")}
            # In observe mode there is no publisher to ANY hardware command topic.
            self.command_pub = (self.create_publisher(JointCommandArray, config["arm_command_topic"], qos_command)
                                if mode == "gravity" else None)
            self.waist_sub = self.create_subscription(JointStateArray, config["waist_state_topic"], self.on_waist, qos_state)
            self.arm_sub = self.create_subscription(JointStateArray, config["arm_state_topic"], self.on_arm, qos_state)
            self.timer = self.create_timer(1/config["command_hz"], self.tick)
            self.get_logger().info("xlq mode="+mode+"; no robot mode-management operations are performed")

        def now_ns(self):
            return self.get_clock().now().nanoseconds

        def failed(self, reason):
            self.failure_counts[str(reason)] += 1
            self.last_result = None
            self.last_report = dict(state="INVALID_FEEDBACK", reason=str(reason), mode=mode,
                                    quality=self.core.quality(), motor_commands_started=self.command_started)
            if mode == "gravity":
                self.begin_shutdown(str(reason))

        def on_waist(self, msg):
            if self.shutdown_deadline_ns is not None:
                return
            try:
                self.core.update_waist(msg, time.monotonic_ns(), self.now_ns())
            except ValueError as error:
                self.failed(error)

        def on_arm(self, msg):
            if self.shutdown_deadline_ns is not None:
                return
            self.arm_samples_received += 1
            try:
                gravity, result = self.core.update_arm(msg, time.monotonic_ns(), self.now_ns())
                sample = self.core.latest
                quality = self.core.quality()
                self.last_report = dict(state="OBSERVING" if mode == "observe" else "GRAVITY_PREPARED",
                    mode=mode, source_ns=sample.source_ns, ordering=sample.ordering,
                    q_rad=sample.q.tolist(), dq_rad_s=sample.dq.tolist(),
                    sdk_effort_Nm=sample.torque.tolist(), gravity_Nm=gravity.tolist(),
                    waist_rad=self.core.waist[0].tolist(), quality=quality,
                    output_count=self.core.output_count, motor_commands_started=self.command_started)
                if result is not None:
                    self.last_result = result.as_dict()
                    self.last_report["wrench"] = self.last_result
                    if quality["physical_assumptions_confirmed"]:
                        for i, side in enumerate(("left", "right")):
                            if not result.valid[i]:
                                continue
                            w = WrenchStamped()
                            w.header.stamp = msg.header.stamp
                            w.header.frame_id = "xlq_"+side+"_virtual_flange_sensor"
                            force, moment = result.wrench[i, :3], result.wrench[i, 3:]
                            w.wrench.force.x, w.wrench.force.y, w.wrench.force.z = map(float, force)
                            w.wrench.torque.x, w.wrench.torque.y, w.wrench.torque.z = map(float, moment)
                            self.wrench_pub[side].publish(w)
                            self.wrench_messages_published += 1
                self.last_report["latest_wrench"] = self.last_result
                self.last_report["wrench_for_control_valid"] = (
                    bool(quality["physical_assumptions_confirmed"] and result.valid.all())
                    if result is not None else False)
            except ValueError as error:
                self.failed(error)

        def send(self, plan):
            if self.command_pub is None or plan is None:
                return
            cmd = build_command(JointCommandArray, JointCommand, q_target=plan.target,
                                kp=plan.kp, kd=plan.kd, extra=plan.extra,
                                source_ns=self.now_ns(), sequence=self.sequence)
            self.command_pub.publish(cmd)
            self.sequence += 1
            self.command_started = True

        def begin_shutdown(self, reason):
            if self.shutdown_deadline_ns is None:
                self.shutdown_deadline_ns = time.monotonic_ns()+int(config["exit_hold_duration_s"]*1e9)
                self.last_report = dict(state="EXIT_HOLD" if self.command_started else "STOPPING_WITHOUT_COMMANDS",
                                        reason=reason, motor_commands_started=self.command_started)

        def tick(self):
            now = time.monotonic_ns()
            if self.shutdown_deadline_ns is not None:
                if self.command_started:
                    self.send(self.core.exit_hold())
                if now >= self.shutdown_deadline_ns:
                    self.terminate_requested = True
            elif mode == "gravity":
                try:
                    # Wait for DDS discovery; publisher count is an additional
                    # check, not proof that native MC has released ownership.
                    if (now-self.created_ns)*1e-9 >= 2.:
                        if self.count_publishers(config["arm_command_topic"]) > 1:
                            raise ValueError("other_arm_command_publisher_detected")
                        self.send(self.core.command(now, self.now_ns()))
                except ValueError as error:
                    self.failed(error)
            elif self.core.latest is not None:
                age = (now-self.core.latest.received_ns)*1e-9
                if age > config["feedback_timeout_s"]:
                    self.last_report = dict(state="ARM_FEEDBACK_STALE", age_s=age, mode=mode)
            if now-self.last_status_ns >= 200_000_000:
                self.last_report["published_at_ros_ns"] = self.now_ns()
                msg = String()
                msg.data = diagnostic_json(self.last_report)
                self.status_pub.publish(msg)
                self.last_status_ns = now
                if self.log_file:
                    self.log_file.write(msg.data+"\n")
                    self.log_file.flush()

        def close_log(self):
            if self.log_file:
                self.log_file.close()

    return Bridge()


def main(argv=None):
    args, ros_args = parser().parse_known_args(argv)
    node = None
    try:
        from aimdk_msgs.msg import JointCommandArray, JointCommand, JointStateArray, JointState
        from .protocol import verify_sdk_types
        schema = verify_sdk_types(JointCommandArray, JointCommand, JointStateArray, JointState)
        if args.check_sdk:
            print(json.dumps(dict(actual_generated_message_types_compatible=True, schema=schema,
                                  ros_initialized=False, robot_commands_sent=False), ensure_ascii=False, indent=2))
            return 0
        config = json.loads(args.config.read_text(encoding="utf-8"))
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
        node = make_node(config, args.mode, args.log)
        interrupted = [False]
        def request_stop(signum, frame):
            interrupted[0] = True
        signal.signal(signal.SIGINT, request_stop)
        signal.signal(signal.SIGTERM, request_stop)
        start = time.monotonic()
        try:
            while rclpy.ok() and not node.terminate_requested:
                if interrupted[0] or (args.duration_s > 0 and time.monotonic()-start >= args.duration_s):
                    node.begin_shutdown("requested_exit")
                rclpy.spin_once(node, timeout_sec=.01)
        finally:
            # Keeps the ROS context alive during bounded best-effort hold on
            # exceptions, unlike shutting rclpy down before publishing.
            node.begin_shutdown("finally_exit")
            deadline = time.monotonic()+config["exit_hold_duration_s"]+.1
            while rclpy.ok() and not node.terminate_requested and time.monotonic() < deadline:
                node.tick()
                time.sleep(1/config["command_hz"])
            own_publishers = node.get_publisher_names_and_types_by_node(node.get_name(), node.get_namespace())
            hardware_publishers = [topic for topic, types in own_publishers if topic == config["arm_command_topic"]]
            node.close_log()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        final = dict(received_arm_feedback=node.core.latest is not None,
                     arm_samples_received=node.arm_samples_received,
                     wrench_estimates_computed=node.core.output_count,
                     wrench_messages_published=node.wrench_messages_published, fault=node.core.fault,
                     rejected_feedback_reasons=dict(node.failure_counts),
                     own_hardware_command_publishers=hardware_publishers,
                     motor_commands_sent=node.command_started)
        print(json.dumps(final, ensure_ascii=False))
        return 0 if final["received_arm_feedback"] and not final["fault"] else 3
    except (ImportError, ValueError, OSError) as error:
        print(json.dumps(dict(started=node is not None, error=str(error),
                              robot_commands_sent=bool(node is not None and node.command_started)), ensure_ascii=False))
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
