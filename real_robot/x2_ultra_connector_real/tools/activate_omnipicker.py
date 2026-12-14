"""Select the tested local assembly for FK/IK, dynamics and simulation."""
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DIRECTORY = ROOT/"models/x2_ultra_omnipicker"
REPORT = ROOT/"reports/omnipicker_selected_v2"


def write(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")


def main():
    result = json.loads((REPORT/"summary.json").read_text(encoding="utf-8"))
    if not result["success"]:
        raise ValueError("Local assembly validation has not passed")
    hashes = json.loads((REPORT/"source_hashes.json").read_text(encoding="utf-8"))
    for path, digest in hashes.items():
        if hashlib.sha256((ROOT/path).read_bytes()).hexdigest() != digest:
            raise ValueError("Validated source/model changed: "+path)
    manifest = json.loads((DIRECTORY/"manifest.json").read_text(encoding="utf-8"))
    config = dict(name="X2 Ultra + original OmniPicker",
                  dynamics_urdf="models/x2_ultra_omnipicker/x2_ultra_omnipicker.urdf",
                  collision_urdf="models/x2_ultra_omnipicker/x2_ultra_omnipicker_simple_collision.urdf",
                  flange_sensor_config="configs/virtual_flange_sensor.json",
                  compatibility_confirmed_by_user=True, hardware_validated=False,
                  terminal_inertia_identified=False, grasp_tcp_calibrated=False,
                  finger_pose="vendor zero-angle fixed snapshot", validation_report="reports/omnipicker_selected_v2/summary.json")
    sensor_file = ROOT/"configs/virtual_flange_sensor.json"
    backup = ROOT/"configs/virtual_flange_sensor_before_omnipicker.json"
    if sensor_file.exists() and not backup.exists():
        backup.write_bytes(sensor_file.read_bytes())
    sensor = dict(calibration_confirmed=False, sensor_convention="environment_on_robot",
                  wrist_from_sensor=manifest["wrist_from_tool_mount"],
                  assembly_compatibility_confirmed_by_user=True,
                  note="Selected vendor OmniPicker mount frame. No physical sensor/TCP calibration; training sign/tare must be aligned.")
    write(sensor_file, sensor)
    write(ROOT/"configs/active_robot_model.json", config)
    manifest.update(application_model_activated=True, local_validation_passed=True,
                    hardware_validated=False, real_robot_model_ready=False)
    write(DIRECTORY/"manifest.json", manifest)
    print("ACTIVATED", config["name"], flush=True)


if __name__ == "__main__":
    main()
