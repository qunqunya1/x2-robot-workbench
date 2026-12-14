"""Read-only environment and DDS discovery checks; never publishes commands."""
import ctypes
import importlib
import json
import platform
import time

result = {"architecture": platform.machine(), "python": platform.python_version()}
for name in ("rclpy", "numpy", "cv2", "ruckig", "aimdk_msgs"):
    module = importlib.import_module(name)
    result[name] = getattr(module, "__version__", "import_ok")
cuda = ctypes.CDLL("libcuda.so.1")
result["cuda_init_rc"] = cuda.cuInit(0)
count = ctypes.c_int()
result["cuda_device_count_rc"] = cuda.cuDeviceGetCount(ctypes.byref(count))
result["cuda_device_count"] = count.value
import rclpy
rclpy.init()
node = rclpy.create_node("xlq_environment_check")
deadline = time.monotonic() + 8
while time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.2)
topics = node.get_topic_names_and_types()
robot_topics = [(name, types) for name, types in topics if name.startswith("/aima/")]
result["robot_topic_count"] = len(robot_topics)
result["robot_topic_sample"] = robot_topics[:12]
node.destroy_node()
rclpy.shutdown()
print(json.dumps(result, indent=2))
assert result["cuda_init_rc"] == 0, "CUDA initialization failed"
assert result["cuda_device_count"] > 0, "No CUDA device available"
assert robot_topics, "No /aima/ robot topics discovered"
