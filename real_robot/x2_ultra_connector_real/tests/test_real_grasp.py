import json
from pathlib import Path
import tempfile
import sys
from types import SimpleNamespace as Obj
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from x2_kinematics.aimdk_bridge.camera_calibration_probe import camera_info
from x2_kinematics.aimdk_bridge.grasp_rgbd_capture import decode_depth, nearest_pair, nearest_joint_snapshot, validate_info
from x2_kinematics.aimdk_bridge.connector_grasp_adapter import local_requests, motion_blockers, offsets_for_target, panel_anchors
from x2_kinematics.real_grasp import digest, make_reference, object_cloud, prepare, selected_detection, select_grasps, write


def scene():
    K = [[100., 0, 49.5], [0, 100., 49.5], [0, 0, 1.]]
    info = dict(K=K, D=[], width=100, height=100, distortion_model='', frame_id='optical',
                binning_x=0, binning_y=0, roi=dict(x_offset=0, y_offset=0, width=0, height=0))
    meta = dict(rgb=info.copy(), depth=info.copy(), pair_skew_ms=1.)
    cal = dict(coordinate_frame='torso_link', T_torso_depth_optical=np.eye(4).tolist(),
        T_rgb_optical_depth_optical=np.eye(4).tolist(), rgb_optical_frame='optical', depth_optical_frame='optical',
        head_configuration_verified=True, rgb_depth_extrinsic_verified=True,
        workspace_bounds_torso_m=[[-2, -2, .2], [2, 2, 1.5]], depth_range_m=[.15, 2.])
    rgb = np.zeros((100, 100, 3), np.uint8)
    depth = np.ones((100, 100), np.float32)*.5
    detection = dict(label='plug', confidence=.9, polygon_xy=[[30, 30], [70, 30], [70, 70], [30, 70]])
    return rgb, depth, meta, cal, detection


class RealGraspTests(unittest.TestCase):
    def test_camera_info_keeps_native_intrinsics_and_rejects_uncalibrated(self):
        msg = Obj(width=1920, height=1080, k=[900, 0, 960, 0, 910, 540, 0, 0, 1],
                  p=[900, 0, 960, 0, 0, 910, 540, 0, 0, 0, 1, 0], r=np.eye(3).ravel(), d=[.1, 0, 0, 0, 0],
                  distortion_model='plumb_bob', binning_x=0, binning_y=0,
                  roi=Obj(x_offset=0, y_offset=0, width=0, height=0, do_rectify=False),
                  header=Obj(frame_id='rgb_optical', stamp=Obj(sec=2, nanosec=3)))
        value = camera_info(msg)
        self.assertEqual(value['K'][1][1], 910)
        self.assertEqual(value['source_ns'], 2_000_000_003)
        msg.k = [0.]*9
        with self.assertRaises(ValueError): camera_info(msg)

    def test_big_endian_depth_and_padded_row_are_metric(self):
        image = Obj(height=2, width=2, step=6, is_bigendian=True, encoding='16UC1',
                    data=np.array([[500, 1000, 999], [0, 2000, 999]], dtype='>u2').tobytes())
        np.testing.assert_allclose(decode_depth(image), [[.5, 1.], [0., 2.]])

    def test_pairing_is_by_source_stamp_not_callback_order(self):
        r = [(1_000_000_000, 'a'), (1_100_000_000, 'b')]
        d = [(1_103_000_000, 'd')]
        self.assertEqual(nearest_pair(r, d)[0][1], 'b')
        self.assertIsNone(nearest_pair(r, [(2_000_000_000, 'd')]))

    def test_joint_pairing_uses_history_for_delayed_camera_frames(self):
        histories = {kind:[dict(source_ns=t, state=0, joints=[dict(error_code=0)])
                          for t in (1_000_000_000, 1_200_000_000)] for kind in ('head','waist','arm')}
        result = nearest_joint_snapshot(histories, 1_005_000_000)
        self.assertEqual(result['arm']['source_ns'], 1_000_000_000)
        self.assertIsNone(nearest_joint_snapshot(histories, 1_500_000_000))
        histories['head'][0]['joints'][0]['error_code'] = 1
        self.assertIsNone(nearest_joint_snapshot(histories, 1_005_000_000))

    def test_crop_and_frame_mismatch_are_not_silently_rescaled(self):
        *_, meta, cal, detection = scene()
        info = meta['rgb']
        validate_info(info, (100, 100), 'optical')
        with self.assertRaises(ValueError): validate_info(info, (50, 50), 'optical')
        with self.assertRaises(ValueError): validate_info(info, (100, 100), 'different_optical')
        info['roi']['x_offset'] = 2
        with self.assertRaises(ValueError): validate_info(info, (100, 100), 'optical')

    def test_metric_projection_and_torso_translation(self):
        rgb, depth, meta, cal, detection = scene()
        xyz, camera, _ = object_cloud(rgb, depth, meta, cal, detection)
        self.assertGreater(len(xyz), 500)
        np.testing.assert_allclose(xyz[:, 2], .5)
        cal['T_torso_depth_optical'][0][3] = .25
        shifted, camera, _ = object_cloud(rgb, depth, meta, cal, detection)
        np.testing.assert_allclose(shifted, xyz+[.25, 0, 0])
        self.assertEqual(camera[0, 3], .25)

    def test_unaligned_depth_projects_using_stereo_extrinsics(self):
        rgb, depth, meta, cal, detection = scene()
        first, _, _ = object_cloud(rgb, depth, meta, cal, detection)
        cal['T_rgb_optical_depth_optical'][0][3] = .05
        shifted, _, _ = object_cloud(rgb, depth, meta, cal, detection)
        self.assertAlmostEqual(float(shifted[:, 0].mean()-first[:, 0].mean()), -.05, places=4)

    def test_invalid_depth_and_absent_masks_do_not_make_grasp_targets(self):
        rgb, depth, meta, cal, detection = scene()
        depth[:] = np.nan
        with self.assertRaises(ValueError): object_cloud(rgb, depth, meta, cal, detection)
        depth[:] = .5
        detection['polygon_xy'] = None
        with self.assertRaises(ValueError): object_cloud(rgb, depth, meta, cal, detection)

    def test_missing_extrinsics_and_ambiguous_detection_fail(self):
        rgb, depth, meta, cal, detection = scene()
        cal['rgb_depth_extrinsic_verified'] = False
        with self.assertRaises(ValueError): object_cloud(rgb, depth, meta, cal, detection)
        with self.assertRaises(ValueError): selected_detection([detection, detection], 'plug')
        with self.assertRaises(ValueError): selected_detection([], 'socket')

    def test_saved_yolo_result_must_match_exact_capture_hash(self):
        rgb, depth, meta, cal, detection = scene()
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp); capture = root/'capture'; capture.mkdir()
            np.savez_compressed(capture/'rgbd.npz', rgb=rgb, depth_m=depth)
            write(capture/'metadata.json', meta); write(root/'cal.json', cal)
            write(root/'pred.json', dict(detections=[detection], rgbd_sha256='wrong'))
            with self.assertRaises(ValueError): prepare(capture, root/'cal.json', root/'out', predictions=root/'pred.json')
            self.assertFalse((root/'out').exists())

    def test_capture_to_observations_to_known_fixture_reference(self):
        rgb, depth, meta, cal, detection = scene()
        socket = dict(detection, label='socket', polygon_xy=[[5, 5], [25, 5], [25, 25], [5, 25]])
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp); capture = root/'capture'; capture.mkdir()
            np.savez_compressed(capture/'rgbd.npz', rgb=rgb, depth_m=depth)
            write(capture/'metadata.json', meta); write(root/'cal.json', cal)
            write(root/'pred.json', dict(detections=[detection, socket], rgbd_sha256=digest(capture/'rgbd.npz')))
            counts = prepare(capture, root/'cal.json', root/'out', predictions=root/'pred.json')
            self.assertGreater(counts['socket']['sampled_points'], 80)
            T = np.eye(4); T[2, 3] = .5
            write(root/'fixture.json', dict(fixture_pose_verified=True, T_torso_body={r:T for r in ('plug', 'socket')}))
            make_reference(root/'out', root/'fixture.json', root/'reference')
            with np.load(root/'reference/body_frame_observed_reference.npz') as z:
                np.testing.assert_allclose(z['plug_xyz'][:, 2], 0, atol=1e-8)
            provenance = json.loads((root/'out/provenance.json').read_text())
            self.assertFalse(provenance['camera_to_robot_measured'])
            self.assertEqual(provenance['robot_commands_sent'], 0)

    def test_original_pointcloud_grasp_selector_executes_without_simulator(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp); obs = root/'input'; obs.mkdir()
            rng = np.random.default_rng(171)
            poses = {}
            for i, role in enumerate(('plug', 'socket')):
                T = np.eye(4); T[:3, :3] = Rotation.from_euler('y', 90, degrees=True).as_matrix()
                T[:3, 3] = [.35, .12 if i == 0 else -.12, -.2]
                points = rng.uniform([-.01, -.015, -.02], [.01, .015, .02], (1000, 3))
                world = points@T[:3, :3].T+T[:3, 3]
                np.savez_compressed(obs/(role+'_observations.npz'), xyz=world)
                poses[role] = T
            calls = []
            def solve(side, goal):
                calls.append((side, goal.copy()))
                return np.zeros(7)
            had_simulator = 'mujoco' in sys.modules
            choices = select_grasps(obs, poses, solve, dict(left=np.zeros(7), right=np.zeros(7)), root/'selection')
            self.assertEqual(set(choices), {'plug', 'socket'})
            self.assertEqual(len(calls), 24)
            np.testing.assert_allclose(np.array(choices['plug']['T'])[:3, 2], [0, 0, -1], atol=1e-10)
            receipt = json.loads((root/'selection/method_source_receipt.json').read_text())
            self.assertEqual(receipt['simulator_imported'], had_simulator)
            self.assertEqual(receipt['robot_commands_sent'], 0)
            calls.clear()
            select_grasps(obs, poses, solve, dict(left=np.zeros(7), right=np.zeros(7)),root/'swapped_selection',
                          role_to_arm=dict(plug='right',socket='left'))
            self.assertEqual(calls[0][0],'right')
            self.assertEqual(calls[12][0],'left')


class GraspControlContractTests(unittest.TestCase):
    def setup_state(self):
        anchors = {}
        for side in ('left', 'right'):
            T = np.eye(4); T[:3, :3] = Rotation.from_euler('xyz', [12, -7, 25], degrees=True).as_matrix()
            T[:3, 3] = [.35, .12 if side == 'left' else -.12, -.2]
            anchors[side] = T
        offsets = dict(left=[.002, 0, .001, 0, .01, 0], right=[0.]*6)
        arms = {}
        for side, T in anchors.items():
            goal = T.copy(); goal[:3, 3] += T[:3, :3]@offsets[side][:3]
            goal[:3, :3] = T[:3, :3]@Rotation.from_rotvec(offsets[side][3:]).as_matrix()
            arms[side] = dict(target=dict(torso_from_flange=goal.tolist()))
        state = dict(cartesian=dict(offset_limit_m=.03, rotation_limit_rad=.2,
            live=dict(started_ns=10, reference_generation=2, offsets=offsets, drag_enabled=False)),
            cartesian_pose=dict(arms=arms, fresh=True), waist_feedback=dict(stationary=True),
            active_control_mode='cartesian', control_state='armed')
        return state, anchors

    def test_target_offsets_roundtrip_actual_controller_convention(self):
        state, anchors = self.setup_state()
        recovered = panel_anchors(state)
        for side in anchors:
            np.testing.assert_allclose(recovered[side], anchors[side], atol=1e-14)
            goal = np.array(state['cartesian_pose']['arms'][side]['target']['torso_from_flange'])
            np.testing.assert_allclose(offsets_for_target(anchors[side], goal), state['cartesian']['live']['offsets'][side], atol=1e-14)

    def test_grip_target_converts_to_control_origin_and_other_arm_stays(self):
        state, anchors = self.setup_state()
        tool = np.eye(4); tool[2, 3] = .08
        cal = dict(T_control_grip={s:tool.tolist() for s in anchors})
        choices = {r:dict(T=(anchors[s]@tool).tolist()) for r, s in (('plug', 'left'), ('socket', 'right'))}
        requests = local_requests(choices, cal, state)
        self.assertEqual(len(requests), 12)
        first = next(r for r in requests if r['op'] == 'cartesian_targets')
        self.assertEqual(first['reference'], '10:2')
        self.assertEqual(first['offsets']['right'], [0.]*6)
        descend = next(r for r in requests if r['phase'] == 'plug_descend')
        np.testing.assert_allclose(descend['torso_from_control'], anchors['left'], atol=1e-14)
        self.assertTrue(next(r for r in requests if r['phase'] == 'plug_close')['require_visual_grasp_evidence'])

    def test_large_approach_is_rejected_without_rebase_or_clipping(self):
        state, anchors = self.setup_state()
        cal = dict(T_control_grip={s:np.eye(4).tolist() for s in anchors})
        anchors['left'][0, 3] += .2
        choices = {r:dict(T=anchors[s].tolist()) for r, s in (('plug', 'left'), ('socket', 'right'))}
        with self.assertRaisesRegex(ValueError, 'local range'): local_requests(choices, cal, state)

    def test_reversed_workstation_layout_uses_configured_arm_assignment(self):
        state, anchors = self.setup_state()
        cal = dict(T_control_grip={s:np.eye(4).tolist() for s in anchors},role_to_arm=dict(plug='right',socket='left'))
        choices = {r:dict(T=anchors[s].tolist()) for r,s in cal['role_to_arm'].items()}
        requests=local_requests(choices,cal,state)
        self.assertEqual(requests[0]['side'],'right')
        self.assertEqual(next(r for r in requests if r['phase']=='socket_open')['side'],'left')

    def test_unknown_calibration_stays_a_blocker_even_if_pose_is_reachable(self):
        state, _ = self.setup_state()
        blockers = motion_blockers({}, state)
        self.assertEqual(len(blockers), 3)
        self.assertIn('camera_to_robot_measured is not verified', blockers)
        state['cartesian']['live']['drag_enabled'] = True
        self.assertEqual(len(motion_blockers({}, state)), 4)


if __name__ == '__main__':
    unittest.main()
