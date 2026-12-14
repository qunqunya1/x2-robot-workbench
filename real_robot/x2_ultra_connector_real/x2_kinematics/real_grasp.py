"""Panda observed-reference grasp perception for native X2 RGB-D captures.

No simulator, ROS publisher or hardware SDK imports. All T_A_B map B into A;
units metres/radians, camera frames optical (+x right, +y down, +z forward).
"""
import argparse
import ast
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from .core import rigid
from .aimdk_bridge.grasp_rgbd_capture import validate_info

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT.parent/'dual_arm_peg_in_hole/experiments/cross_embodiment_eval_20261025'
ROLES = ('plug', 'socket')
SIDES = {'plug': 'left', 'socket': 'right'}


def role_sides(value=None):
    value = dict(SIDES if value is None else value)
    if set(value) != set(ROLES) or set(value.values()) != {'left','right'}:
        raise ValueError('role_to_arm must assign plug/socket to different left/right arms')
    return value


def write(path, value):
    def encode(x):
        if isinstance(x, np.ndarray):
            return x.tolist()
        if isinstance(x, np.generic):
            return x.item()
        raise TypeError(type(x).__name__)
    Path(path).write_text(json.dumps(value, default=encode, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def validate_calibration(cal, meta):
    if cal.get('coordinate_frame') != 'torso_link':
        raise ValueError('Calibration frame must be torso_link')
    for key in ('T_torso_depth_optical', 'T_rgb_optical_depth_optical'):
        rigid(cal[key])
    for kind in ('rgb', 'depth'):
        if cal[kind+'_optical_frame'] != meta[kind]['frame_id']:
            raise ValueError('Calibration optical-frame ID mismatch: '+kind)
        info = meta[kind]
        validate_info(info, (info['height'], info['width']), info['frame_id'])
        K = np.asarray(info['K'], float)
        if K.shape != (3, 3) or not np.isfinite(K).all() or K[0, 0] <= 0 or K[1, 1] <= 0 or not np.allclose(K[2], [0, 0, 1]):
            raise ValueError('Invalid camera intrinsic matrix')
        D = np.asarray(info['D'], float)
        if D.ndim != 1 or len(D) not in (0, 4, 5, 8, 12, 14) or not np.isfinite(D).all():
            raise ValueError('Invalid distortion coefficients')
        if info['distortion_model'] not in ('', 'plumb_bob', 'rational_polynomial'):
            raise ValueError('Unsupported camera distortion model')
    if not cal.get('head_configuration_verified', False):
        raise ValueError('Verify head configuration for this capture before using a static extrinsic')
    if not cal.get('rgb_depth_extrinsic_verified', False):
        raise ValueError('RGB/depth extrinsic has not been verified')
    skew = meta.get('pair_skew_ms', float('inf'))
    if not np.isfinite(skew) or not 0 <= skew <= 40:
        raise ValueError('RGB/depth synchronization exceeds 40 ms')


def selected_detection(detections, role, threshold=.5):
    matches = [d for d in detections if d.get('label') == role and d.get('confidence', 0) >= threshold]
    if len(matches) != 1:
        raise ValueError(f'Expected exactly one confident {role}, got {len(matches)}')
    return matches[0]


def object_cloud(rgb, depth, meta, cal, detection, *, max_points=4096):
    """Backproject native depth, transform/project into RGB, apply YOLO mask.

    Uses depth and RGB intrinsics separately, including lens distortion and
    factory stereo extrinsics. A bounding box alone does not isolate the table.
    """
    import cv2
    validate_calibration(cal, meta)
    if depth.shape != (meta['depth']['height'], meta['depth']['width']) or rgb.shape != (meta['rgb']['height'], meta['rgb']['width'], 3):
        raise ValueError('Native RGB-D array sizes differ from CameraInfo')
    polygon = np.asarray(detection.get('polygon_xy'), float)
    if polygon.ndim != 2 or polygon.shape[1] != 2 or len(polygon) < 3 or not np.isfinite(polygon).all():
        raise ValueError('A YOLO segmentation polygon is required for connector point clouds')
    if np.any(np.abs(polygon) > 4*max(rgb.shape[:2])):
        raise ValueError('Invalid segmentation coordinates')
    mask = np.zeros(rgb.shape[:2], np.uint8)
    cv2.fillPoly(mask, [np.rint(polygon).astype(np.int32)], 1)
    # One pixel erosion rejects mixed foreground/background depth at mask edges.
    mask = cv2.erode(mask, np.ones((3, 3), np.uint8))
    near, far = cal.get('depth_range_m', [.15, 2.])
    if not np.isfinite([near, far]).all() or not 0 < near < far:
        raise ValueError('Invalid depth range')
    v, u = np.nonzero(np.isfinite(depth) & (depth >= near) & (depth <= far))
    kd, kr = np.asarray(meta['depth']['K'], float), np.asarray(meta['rgb']['K'], float)
    dd, dr = np.asarray(meta['depth']['D'], float), np.asarray(meta['rgb']['D'], float)
    if len(u) == 0:
        raise ValueError('No valid metric depth')
    rays = cv2.undistortPoints(np.column_stack([u, v]).astype(np.float64).reshape(-1, 1, 2), kd, dd if len(dd) else None).reshape(-1, 2)
    xyz = np.column_stack([rays, np.ones(len(rays))])*depth[v, u, None]
    trd = rigid(cal['T_rgb_optical_depth_optical'])
    rgb_xyz = xyz@trd[:3, :3].T+trd[:3, 3]
    front = rgb_xyz[:, 2] > 0
    xyz, rgb_xyz = xyz[front], rgb_xyz[front]
    if not len(xyz):
        raise ValueError('No depth points in front of RGB camera')
    uv = cv2.projectPoints(rgb_xyz, np.zeros(3), np.zeros(3), kr, dr if len(dr) else None)[0].reshape(-1, 2)
    finite = np.isfinite(uv).all(1)
    uv = np.rint(np.nan_to_num(uv, nan=-1., posinf=-1., neginf=-1.)).astype(np.int64)
    inside = finite & (uv[:, 0] >= 0) & (uv[:, 0] < rgb.shape[1]) & (uv[:, 1] >= 0) & (uv[:, 1] < rgb.shape[0])
    xyz, rgb_xyz, uv = xyz[inside], rgb_xyz[inside], uv[inside]
    # RGB-view z-buffer prevents a rear depth surface projecting through an occluder.
    index = uv[:, 1]*rgb.shape[1]+uv[:, 0]
    zmin = np.full(mask.size, np.inf)
    np.minimum.at(zmin, index, rgb_xyz[:, 2])
    keep = (mask[uv[:, 1], uv[:, 0]] != 0) & (rgb_xyz[:, 2] <= zmin[index]+.002)
    xyz = xyz[keep]
    ttd = rigid(cal['T_torso_depth_optical'])
    xyz = xyz@ttd[:3, :3].T+ttd[:3, 3]
    bounds = np.asarray(cal['workspace_bounds_torso_m'], float)
    if bounds.shape != (2, 3) or not np.isfinite(bounds).all() or np.any(bounds[0] >= bounds[1]):
        raise ValueError('Invalid torso workspace bounds')
    xyz = xyz[np.all((xyz >= bounds[0]) & (xyz <= bounds[1]), axis=1)]
    if len(xyz) < 80:
        raise ValueError('Fewer than 80 segmented depth points; do not fabricate missing geometry')
    # Remove sparse flying pixels. Keep all dense surfaces, not one depth layer.
    distances, _ = cKDTree(xyz).query(xyz, k=min(8, len(xyz)))
    density = distances[:, -1]
    med = np.median(density)
    xyz = xyz[density <= max(.002, med*3)]
    raw_count = len(xyz)
    if raw_count < 80:
        raise ValueError('Too few points after depth filtering')
    if len(xyz) > max_points:
        xyz = xyz[np.random.default_rng(171).choice(len(xyz), max_points, replace=False)]
    ttr = ttd@np.linalg.inv(trd)
    return xyz, ttr, dict(raw_points=raw_count, sampled_points=len(xyz), segmentation='YOLO polygon, eroded 1 pixel',
                          source='native metric depth; no CAD sampled points')


def normals(xyz, eye):
    _, index = cKDTree(xyz).query(xyz, k=min(96, len(xyz)))
    neighbors = xyz[index]
    delta = neighbors-neighbors.mean(1, keepdims=True)
    _, axes = np.linalg.eigh(np.einsum('nki,nkj->nij', delta, delta)/index.shape[1])
    n = axes[:, :, 0]
    n *= np.where(np.einsum('ij,ij->i', n, eye-xyz) >= 0, 1., -1.)[:, None]
    return n


def detect(model_path, rgb, device='cpu'):
    # Inference runs in the existing PC YOLO environment, not the control loop.
    os.environ['YOLO_AUTOINSTALL'] = 'False'
    from ultralytics import YOLO
    model = YOLO(str(model_path))
    result = model.predict(rgb[:, :, ::-1].copy(), device=device, conf=.5, imgsz=640,
                           retina_masks=True, verbose=False, save=False)[0]
    polygons = None if result.masks is None else result.masks.xy
    rows = []
    for i, box in enumerate(result.boxes):
        cls = int(box.cls.item())
        rows.append(dict(label=result.names[cls], class_id=cls, confidence=float(box.conf.item()),
            xyxy=box.xyxy[0].cpu().tolist(), polygon_xy=None if polygons is None or i >= len(polygons) else polygons[i].tolist()))
    return rows


def prepare(capture, calibration, output, *, predictions=None, model=None, device='cpu'):
    capture, output = Path(capture), Path(output)
    meta = json.loads((capture/'metadata.json').read_text(encoding='utf-8'))
    cal = json.loads(Path(calibration).read_text(encoding='utf-8'))
    validate_calibration(cal, meta)
    with np.load(capture/'rgbd.npz', allow_pickle=False) as z:
        rgb, depth = z['rgb'].copy(), z['depth_m'].copy()
    if (predictions is None) == (model is None):
        raise ValueError('Supply exactly one of saved predictions or a YOLO model')
    if predictions is not None:
        packet = json.loads(Path(predictions).read_text(encoding='utf-8'))
        if packet.get('rgbd_sha256') != digest(capture/'rgbd.npz'):
            raise ValueError('Saved detections do not belong to this exact RGB-D capture')
        detections = packet['detections']
    else:
        detections = detect(model, rgb, device)
    output.mkdir(parents=True, exist_ok=False)
    write(output/'detections.json', dict(detections=detections, rgbd_sha256=digest(capture/'rgbd.npz'),
                                       model_sha256=None if model is None else digest(model)))
    counts = {}
    for role in ROLES:
        cloud, camera, info = object_cloud(rgb, depth, meta, cal, selected_detection(detections, role))
        np.savez_compressed(output/(role+'_observations.npz'), xyz=cloud.astype('float32'),
            normals=normals(cloud, camera[:3, 3]).astype('float32'), camera_eye=camera[None, :3, 3],
            camera_R=camera[None, :3, :3], camera_K=np.asarray(meta['rgb']['K']),
            views=np.array(1), width=np.array(meta['rgb']['width']), height=np.array(meta['rgb']['height']),
            raw_unique=np.array(info['raw_points']))
        counts[role] = info
    write(output/'provenance.json', dict(capture=str(capture.resolve()), calibration=str(Path(calibration).resolve()),
        capture_sha256=digest(capture/'rgbd.npz'), metadata_sha256=digest(capture/'metadata.json'),
        calibration_sha256=digest(calibration), counts=counts, robot_commands_sent=0,
        camera_to_robot_measured=bool(cal.get('camera_to_robot_measured', False)),
        transform_provenance=cal.get('transform_provenance', 'unspecified')))
    return counts


def make_reference(observations, fixture, output):
    """Known fixture transforms label observed surfaces; never estimates its own label."""
    config = json.loads(Path(fixture).read_text(encoding='utf-8'))
    if not config.get('fixture_pose_verified', False):
        raise ValueError('Standard fixture pose is not verified')
    output = Path(output)
    data = {}
    for role in ROLES:
        T = rigid(config['T_torso_body'][role])
        with np.load(Path(observations)/(role+'_observations.npz')) as z:
            data[role+'_xyz'] = (z['xyz']-T[:3, 3])@T[:3, :3]
            data[role+'_normals'] = z['normals']@T[:3, :3]
    output.mkdir(parents=True, exist_ok=False)
    np.savez_compressed(output/'body_frame_observed_reference.npz', **data)
    np.savez_compressed(output/'identity_reference_frame.npz',
                        **{r+'_standard_from_body': np.eye(4) for r in ROLES})
    write(output/'provenance.json', dict(source='Real depth observed in known standard fixture; no CAD point sampling',
        fixture=str(Path(fixture).resolve()), fixture_sha256=digest(fixture), observations=str(Path(observations).resolve()),
        observation_sha256={r:digest(Path(observations)/(r+'_observations.npz')) for r in ROLES}))


def register(observations, reference, priors, output, python=None, timeout_s=180):
    """Same frozen Panda v187 registration/visibility worker used by X2 v6."""
    prior_file = Path(priors).resolve()
    priors = json.loads(prior_file.read_text(encoding='utf-8'))['T_torso_body']
    reference, observations, output = Path(reference).resolve(), Path(observations).resolve(), Path(output)
    worker = ROOT/'tools/panda_registration_bridge.py'
    python = python or (str(ROOT.parents[1]/'connector_registration/.venv/Scripts/python.exe') if os.name == 'nt' else sys.executable)
    jobs = [dict(role=r, parts=['object'], network_file=str(observations/(r+'_observations.npz')),
                 initial=dict(object=np.linalg.inv(rigid(priors[r])).tolist()), seed=171+i) for i, r in enumerate(ROLES)]
    completed = subprocess.run([str(python), '-u', str(worker), str(reference/'body_frame_observed_reference.npz'),
        str(reference/'identity_reference_frame.npz')], input=''.join(json.dumps(j)+'\n' for j in jobs)+'{"quit":true}\n',
        text=True, encoding='utf-8', capture_output=True, timeout=timeout_s,
        cwd=str(ROOT.parent/'dual_arm_peg_in_hole'), creationflags=subprocess.CREATE_NO_WINDOW if os.name == 'nt' else 0)
    packets = []
    for line in completed.stdout.splitlines():
        try:
            row = json.loads(line)
        except ValueError:
            continue
        if row.get('type') == 'error':
            raise RuntimeError('Panda registration failed: '+str(row['error']))
        if row.get('type') == 'result':
            packets.append(row['result'])
    if completed.returncode or len(packets) != 2:
        raise RuntimeError('Panda worker failed: '+completed.stderr[-2000:])
    poses = {}
    for role, result in zip(ROLES, packets):
        match = result['object']
        if not np.isfinite([match['fitness'], match['rmse_mm']]).all() or match['fitness'] < .5 or match['rmse_mm'] > 1.5:
            raise ValueError('Original registration quality gate rejected '+role)
        poses[role] = np.linalg.inv(rigid(match['A']))
    output.mkdir(parents=True, exist_ok=False)
    write(output/'registration.json', dict(T_torso_body=poses, results=dict(zip(ROLES, packets)),
        observations=str(observations), robot_commands_sent=0,
        source_sha256={str(p.resolve()):digest(p) for p in (worker, SOURCE/'tabletop_registration_worker_v187.py',
            SOURCE/'visibility_geometry_v133.py', reference/'body_frame_observed_reference.npz',
            reference/'identity_reference_frame.npz', prior_file,
            observations/'plug_observations.npz', observations/'socket_observations.npz')}))
    return poses


def select_grasps(observations, poses, solve, current_q, folder, role_to_arm=None,approach_tilt_deg=0):
    """Execute original v171 selector, applying exactly the X2 v6 approach changes.

    solve(side, T_torso_grip) must solve both goal/pregrasp with real encoder seed.
    Reusing this function does not transplant the simulator-dependent v190 loop.
    """
    mapping = role_sides(role_to_arm)
    arm_side = dict(master=mapping['plug'],slave=mapping['socket'])
    file = SOURCE/'splayed_grasp_select_v171.py'
    text = file.read_text(encoding='utf-8')
    node = next(n for n in ast.parse(text).body if isinstance(n, ast.FunctionDef) and n.name == 'top_select')
    raw = ast.get_source_segment(text, node)
    if raw.count('z=(forward+down)/np.sqrt(2.)') != 1 or raw.count('for roll in (0,180):') != 1:
        raise RuntimeError('Frozen Panda grasp definition changed; review X2 adapter')
    if approach_tilt_deg not in (0,20,45):raise ValueError('Unsupported observed top-grasp tilt')
    tilt=np.deg2rad(approach_tilt_deg)
    direction=f'z={float(np.sin(tilt))!r}*forward+{float(np.cos(tilt))!r}*down'
    adapted = raw.replace('z=(forward+down)/np.sqrt(2.)', direction).replace('for roll in (0,180):', 'for roll in (0,180,30,-30,150,210):')
    for role in ROLES:
        T = rigid(poses[role])
        if np.linalg.norm(T[:2, 2]) < .1:
            raise ValueError('Grasp selector assumes insertion axis approximately horizontal')
    class Vision:
        def __init__(self):
            self.folder = observations
        def refresh(self):
            return poses
    class Sim:
        def get_joint_positions(self, arm):
            return np.asarray(current_q[arm_side[arm]])
    class Environment:
        sim = Sim()
        def solve(self, arm, goal):
            return solve(arm_side[arm], goal)
    # Original glob expects role_*_observations; our fixed names match this pattern.
    namespace = dict(np=np, Path=Path, Rotation=Rotation, write=write)
    exec(compile(adapted, str(file), 'exec'), namespace)
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=False)
    # Use tiny directory of links/copies to retain original observation naming.
    stage = folder/'observations'
    stage.mkdir()
    for role in ROLES:
        (stage/(role+'_000_observations.npz')).write_bytes((Path(observations)/(role+'_observations.npz')).read_bytes())
    vision = Vision()
    vision.folder = stage
    choices, _ = namespace['top_select'](Environment(), vision, None, None, folder, 171)
    write(folder/'method_source_receipt.json', dict(source=str(file), source_sha256=digest(file),
        definition_sha256=hashlib.sha256(raw.encode()).hexdigest(), adapted_definition=adapted,
        changes='Same X2 v6 vertical approach and six roll candidates; original observed-cloud quantile/rear-quarter grip point',
        role_to_arm=mapping,
        approach_tilt_deg=approach_tilt_deg,
        simulator_imported='mujoco' in sys.modules, robot_commands_sent=0))
    return choices


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='op', required=True)
    p = sub.add_parser('prepare')
    p.add_argument('--capture', type=Path, required=True)
    p.add_argument('--calibration', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    group = p.add_mutually_exclusive_group(required=True)
    group.add_argument('--predictions', type=Path)
    group.add_argument('--model', type=Path)
    p.add_argument('--device', default='cpu')
    p = sub.add_parser('reference')
    p.add_argument('--observations', type=Path, required=True)
    p.add_argument('--fixture', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p = sub.add_parser('register')
    p.add_argument('--observations', type=Path, required=True)
    p.add_argument('--reference', type=Path, required=True)
    p.add_argument('--priors', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--python')
    a = parser.parse_args()
    if a.op == 'prepare':
        result = prepare(a.capture, a.calibration, a.output, predictions=a.predictions, model=a.model, device=a.device)
    elif a.op == 'reference':
        result = make_reference(a.observations, a.fixture, a.output)
    else:
        result = register(a.observations, a.reference, a.priors, a.output, a.python)
    print(json.dumps(dict(output=str(a.output), result=result, robot_commands_sent=0), default=lambda x:x.tolist()))


if __name__ == '__main__':
    main()
