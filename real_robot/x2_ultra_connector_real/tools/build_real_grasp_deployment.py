"""Build a fresh, hardware-neutral deployment archive without credentials."""
import argparse
import hashlib
import io
import json
from pathlib import Path
import tarfile

ROOT = Path(__file__).resolve().parents[1]
WORK = ROOT.parents[1]


def build(output):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    files = {}
    for name in (
        'x2_kinematics/__init__.py', 'x2_kinematics/core.py', 'x2_kinematics/model_config.py',
        'x2_kinematics/real_grasp.py', 'x2_kinematics/aimdk_bridge/__init__.py',
        'x2_kinematics/aimdk_bridge/camera_stream.py',
        'x2_kinematics/aimdk_bridge/camera_calibration_probe.py',
        'x2_kinematics/aimdk_bridge/grasp_rgbd_capture.py',
        'x2_kinematics/aimdk_bridge/grasp_state_probe.py',
        'x2_kinematics/aimdk_bridge/connector_grasp_adapter.py',
        'tools/bounded_gripper_test.py', 'tools/bounded_cartesian_test.py',
        'tools/analyze_real_grasp_frame.py',
        'tools/panda_registration_bridge.py', 'REAL_GRASP_TRANSFER.md',
        'configs/real_grasp_calibration.example.json', 'configs/active_robot_model.json',
        'configs/virtual_flange_sensor.json',
        'models/x2_ultra_omnipicker/x2_ultra_omnipicker.urdf'):
        files['programs/x2_ultra_connector_real/'+name] = ROOT/name
    source = ROOT.parent/'dual_arm_peg_in_hole/experiments/cross_embodiment_eval_20261025'
    for name in ('tabletop_registration_worker_v187.py', 'visibility_geometry_v133.py', 'splayed_grasp_select_v171.py'):
        files['programs/dual_arm_peg_in_hole/experiments/cross_embodiment_eval_20261025/'+name] = source/name
    for name in ('registration.py', 'pose_utils.py', 'config.yaml'):
        files['connector_registration/'+name] = WORK/'connector_registration'/name
    manifest = dict(files={name:dict(source=str(p), sha256=hashlib.sha256(p.read_bytes()).hexdigest())
                           for name, p in files.items()}, autonomous_grasp_executor_included=False,
                    bounded_motion_diagnostic_tools_included=True,
                    motion_diagnostics_default='dry-run; require explicit --execute',
                    inference_location='Existing PC YOLO/Open3D environments; robot captures RGB-D',
                    remote_writes='New xlq-owned project only; existing running runtime unchanged')
    (output/'manifest.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding='utf-8')
    with tarfile.open(output/'deployment.tar.gz', 'w:gz') as archive:
        for name, path in files.items():
            data = path.read_bytes()
            info = tarfile.TarInfo(name); info.size = len(data); info.mode = 0o644
            archive.addfile(info, io.BytesIO(data))
        data = json.dumps(manifest, ensure_ascii=False, indent=2).encode('utf-8')
        info = tarfile.TarInfo('manifest.json'); info.size = len(data); info.mode = 0o644
        archive.addfile(info, io.BytesIO(data))
    print(json.dumps(dict(files=len(files), archive=str(output/'deployment.tar.gz'),
                          sha256=hashlib.sha256((output/'deployment.tar.gz').read_bytes()).hexdigest())))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    build(parser.parse_args().output)
