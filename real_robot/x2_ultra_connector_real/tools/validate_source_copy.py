"""Validate the exported source on a numerical backend; never import ROS."""
import json
import argparse
import os
from pathlib import Path
import re
import socket
import subprocess
import sys
import time
import urllib.request
import uuid
import xml.etree.ElementTree as ET
import zipfile

SOURCE = Path(__file__).resolve().parents[1]
RELEASE = Path.home() / "Desktop/x2_control_source"
sys.path.insert(0, str(RELEASE))
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"


def validate_model():
    import numpy as np
    import pinocchio as pin
    from x2_kinematics.aimdk_bridge.dynamics import LiveWaistArmDynamics
    from x2_kinematics.aimdk_bridge.protocol import ARM_NAMES, WAIST_NAMES
    import x2_kinematics.aimdk_bridge.dashboard as dashboard
    assert Path(dashboard.__file__).is_relative_to(RELEASE)
    model_path = RELEASE / "models/x2_ultra_omnipicker_dynamics.urdf"
    tree = ET.fromstring(model_path.read_text(encoding="utf-8"))
    assert not tree.findall(".//mesh")
    assert not tree.findall(".//collision")
    original = pin.buildModelFromXML((SOURCE / "models/x2_ultra_omnipicker/x2_ultra_omnipicker.urdf").read_text(encoding="utf-8"))
    exported = pin.buildModelFromXML(model_path.read_text(encoding="utf-8"))
    assert list(original.names) == list(exported.names)
    assert (original.nq, original.nv, original.nframes) == (exported.nq, exported.nv, exported.nframes)
    for attr in ("lowerPositionLimit", "upperPositionLimit", "effortLimit", "velocityLimit"):
        np.testing.assert_array_equal(getattr(original, attr), getattr(exported, attr))
    a, b = original.createData(), exported.createData()
    errors = dict(gravity=0., mass=0., jacobian=0., pose=0.)
    for index in range(6):
        q = pin.neutral(original)
        for j, name in enumerate((*ARM_NAMES, *WAIST_NAMES)):
            q[original.joints[original.getJointId(name)].idx_q] = .25*np.sin(j+.4*index)
        ga = pin.computeGeneralizedGravity(original, a, q).copy()
        gb = pin.computeGeneralizedGravity(exported, b, q).copy()
        ma = pin.crba(original, a, q).copy()
        mb = pin.crba(exported, b, q).copy()
        errors['gravity'] = max(errors['gravity'], float(np.max(np.abs(ga-gb))))
        errors['mass'] = max(errors['mass'], float(np.max(np.abs(ma-mb))))
        for name in ('left_wrist_roll_link', 'right_wrist_roll_link', 'torso_link', 'imu_in_pelvis_link'):
            frame = original.getFrameId(name)
            ja = pin.computeFrameJacobian(original, a, q, frame, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED).copy()
            jb = pin.computeFrameJacobian(exported, b, q, frame, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED).copy()
            pin.framesForwardKinematics(original, a, q)
            pin.framesForwardKinematics(exported, b, q)
            errors['jacobian'] = max(errors['jacobian'], float(np.max(np.abs(ja-jb))))
            errors['pose'] = max(errors['pose'], float(np.max(np.abs(a.oMf[frame].homogeneous-b.oMf[frame].homogeneous))))
    assert max(errors.values()) < 1e-12, errors
    model = LiveWaistArmDynamics()
    assert model.urdf == model_path
    assert model.gravity(np.zeros(14)).shape == (14,)
    return errors


def validate_worker():
    import numpy as np
    from types import SimpleNamespace
    from x2_kinematics.aimdk_bridge.async_wrench import WrenchWorker
    from x2_kinematics.aimdk_bridge.dynamics import LiveWaistArmDynamics
    cfg = json.loads((RELEASE/'configs/robot.json').read_text(encoding='utf-8'))
    cfg.update(json.loads((RELEASE/'configs/joint_panel.json').read_text(encoding='utf-8')))
    flange = json.loads((RELEASE/'configs/virtual_flange_sensor.json').read_text(encoding='utf-8'))
    worker = WrenchWorker(cfg, flange)
    try:
        assert worker.ready.wait(8.), 'worker failed to initialize from standalone package'
        model = LiveWaistArmDynamics()
        q = np.array([-.4,.7,.2,-1.,.1,.1,.1,-.4,-.7,-.2,-1.,-.1,.1,-.1])
        result = None
        for i in range(25):
            sample = SimpleNamespace(source_ns=1_000_000_000+i*20_000_000,
                q=q, dq=np.zeros(14), torque=model.gravity(q))
            worker.submit(sample, np.zeros(3), np.array([0.,0.,-9.81]), 0)
            time.sleep(.012)
            latest = worker.poll(0)
            if latest is not None:
                result = latest
        assert result and result['result'] is not None and result['error'] is None, result
        return dict(initialized=True, result_fields=sorted(result['result']))
    finally:
        worker.close()


def validate_web():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    instance = 'source-copy-test-' + uuid.uuid4().hex[:10]
    url = 'http://127.0.0.1:' + str(port)
    process = subprocess.Popen([sys.executable, '-B', '-u', '-m',
        'x2_kinematics.aimdk_bridge.dashboard', '--backend', 'demo', '--mode', 'web',
        '--port', str(port), '--instance-id', instance], cwd=RELEASE,
        env=dict(os.environ), stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, encoding='utf-8')
    def get(path):
        with urllib.request.urlopen(url+path, timeout=3) as response:
            return json.loads(response.read())
    try:
        deadline = time.monotonic()+12
        while True:
            if process.poll() is not None:
                out, err = process.communicate()
                raise AssertionError('Demo exited: '+out+err)
            try:
                health = get('/api/health')
                assert health['instance_id'] == instance
                break
            except OSError:
                if time.monotonic() > deadline:
                    raise
                time.sleep(.1)
        for path in ('/', '/app.js', '/styles.css'):
            with urllib.request.urlopen(url+path, timeout=3) as response:
                assert response.status == 200 and len(response.read()) > 500
        token = get('/api/session')['token']
        def command(op, **kwargs):
            body = json.dumps(dict(op=op, client_id='source-copy-smoke', **kwargs)).encode()
            request = urllib.request.Request(url+'/api/command', data=body, method='POST',
                headers={'Origin':url, 'Content-Type':'application/json', 'X-Panel-Token':token})
            with urllib.request.urlopen(request, timeout=3) as response:
                assert response.status == 202
        def until(predicate, timeout=7):
            end = time.monotonic()+timeout
            while time.monotonic() < end:
                state = get('/api/state')
                assert state['backend'] == 'demo' and state['instance_id'] == instance
                if predicate(state):
                    return state
                time.sleep(.04)
            raise AssertionError('Demo state did not reach expected result: '+json.dumps(state, ensure_ascii=False))
        state = until(lambda s: s.get('can_arm') and s.get('wrench') is not None)
        assert len(state['q_rad']) == 14
        has_tuning='joint_gains' in state
        if has_tuning:
            kp=list(state['joint_gains']['kp_target']);kd=list(state['joint_gains']['kd_target']);kp[0]+=2
            command('joint_gains',kp=kp,kd=kd)
            state=until(lambda s:s['joint_gains']['kp_target'][0]==kp[0])
        command('gripper_target', side='left', opening=.63, effort=.35, sequence=1)
        state = until(lambda s: abs(s['grippers']['sides']['left']['position']-.63) < 1e-9)
        assert state['grippers']['sides']['right']['position'] == .5
        if has_tuning:
            assert state['gripper_drives']['left']['effort']==.35
            assert state['gripper_drives']['right']['effort']==.2
        command('gripper_target', side='right', opening=.37, sequence=2)
        state = until(lambda s: abs(s['grippers']['sides']['right']['position']-.37) < 1e-9)
        assert state['grippers']['sides']['left']['position'] == .63
        command('arm')
        state = until(lambda s: s['control_state'] == 'armed')
        target = list(state['q_rad'])
        target[0] += .01
        command('targets', q_rad=target, sequence=1)
        state = until(lambda s: s['goal_rad'] is not None and abs(s['goal_rad'][0]-target[0]) < 1e-9)
        command('hold')
        state = until(lambda s: s['control_state'] == 'holding')
        if has_tuning:
            command('control_mode',control_mode='cartesian')
            state=until(lambda s:s['selected_control_mode']=='cartesian')
            command('arm')
            state=until(lambda s:s['active_control_mode']=='cartesian' and s['control_state']=='armed')
            assert state['joint_gains']['kp_actual']==[0.]*14
            offsets=dict(left=[.004,0,0,0,0,0],right=[0,0,0,0,.02,0])
            command('cartesian_targets',offsets=offsets,sequence=2)
            state=until(lambda s:s['cartesian']['live']['offsets']==offsets)
            assert state['fault'] is None
            command('hold')
            state=until(lambda s:s['control_state']=='holding')
        assert state['motor_commands_sent'] == state['gripper_commands_sent'] == 0
        assert state['gripper_requests_generated'] == 2
        assert not state['hardware_command_publisher_created']
        assert not state['gripper_hardware_publisher_created']
        assert 'rclpy' not in sys.modules
        return dict(assets_ok=True, left_and_right_grippers_independent=True,
            joint_target_accepted=True, hold_ok=True, wrench_available=bool(state['wrench']),
            pd_tuning_and_cartesian=has_tuning,
            hardware_commands=0)
    finally:
        if process.poll() is None:
            process.terminate()
        process.communicate(timeout=8)


def finalize(report):
    private = re.compile(r"xlqyyds|192\.168\.31\.149|10\.0\.1\.41|/home/agi|/home/dev|/workspace|(?<![A-Za-z])[A-Za-z]:[\\/]|(?:password|passwd)\s*[:=]\s*['\"]", re.I)
    files = sorted(p for p in RELEASE.rglob('*') if p.is_file() and '.git' not in p.relative_to(RELEASE).parts)
    assert not list(RELEASE.rglob('__pycache__'))
    for path in files:
        assert path.suffix not in ('.pyc','.jsonl','.log','.png','.jpg','.stl'), path
        text = path.read_text(encoding='utf-8')
        assert not private.search(text), path
        if path.suffix == '.py':
            compile(text, str(path), 'exec')
    archive = RELEASE.with_suffix('.zip')
    with zipfile.ZipFile(archive, 'x', compression=zipfile.ZIP_DEFLATED, compresslevel=9) as zipped:
        for path in files:
            zipped.write(path, str(Path(RELEASE.name)/path.relative_to(RELEASE)))
    with zipfile.ZipFile(archive) as zipped:
        assert zipped.testzip() is None
        assert len(zipped.namelist()) == len(files)
    report.update(files=len(files), source_bytes=sum(p.stat().st_size for p in files),
                  zip_bytes=archive.stat().st_size, privacy_scan='passed', syntax='passed', zip_integrity='passed')
    report_dir = SOURCE/'reports/source_copy'
    report_dir.mkdir(parents=True, exist_ok=True)
    (report_dir/'validation.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    print(json.dumps(report, ensure_ascii=False))


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check-only',action='store_true')
    args=parser.parse_args()
    report = dict(model_parity=validate_model(), worker=validate_worker(), demo=validate_web())
    if args.check_only:
        report_dir=SOURCE/'reports/source_copy';report_dir.mkdir(parents=True,exist_ok=True)
        (report_dir/'local_tuning_validation.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
        print(json.dumps(report))
    else:
        finalize(report)
