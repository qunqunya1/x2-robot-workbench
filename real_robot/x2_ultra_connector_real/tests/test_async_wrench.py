import json
from queue import Queue
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np

from tests.test_joint_panel import setup,NOW,SOURCE,ROOT
from tests.test_aimdk_bridge import message,Q
from x2_kinematics.aimdk_bridge.protocol import ARM_NAMES,WAIST_NAMES,ArmSample
from x2_kinematics.aimdk_bridge.async_wrench import WrenchWorker,put_latest
from x2_kinematics.flange_sensor import VirtualFlangeSensorEstimator
from x2_kinematics.dual_wrench import JointFeedback


class StubWorker:
    def __init__(self):
        self.packets=[];self.result=None
        self.process=SimpleNamespace(is_alive=lambda:True)
    def submit(self,*args):self.packets.append(args)
    def poll(self,epoch):
        result=self.result;self.result=None;return result


class AsyncWrenchTests(unittest.TestCase):
    def test_feedback_and_commands_do_not_wait_for_wrench_estimation(self):
        e,s,_=setup('web');e.wrench_worker=StubWorker()
        e.waist_feedback(message(WAIST_NAMES,np.zeros(3),ns=SOURCE),NOW,SOURCE)
        with patch.object(e.observer.estimator,'update',side_effect=AssertionError('fit on control thread')):
            e.arm_feedback(message(ARM_NAMES,Q,ns=SOURCE),NOW,SOURCE)
        self.assertEqual(len(e.wrench_worker.packets),1)
        s.submit(dict(op='arm',client_id='a'),NOW)
        plans=[];e.step(NOW,SOURCE,plans.append)
        self.assertEqual(len(plans),1);self.assertIsNone(e.control.fault)
        e.wrench_worker.result=dict(epoch=e.wrench_epoch,result=None,error='diagnostic gap')
        e.step(NOW,SOURCE,plans.append)
        self.assertEqual(len(plans),2);self.assertIsNone(e.control.fault)
        self.assertIsNone(e.wrench)

    def test_old_pose_epoch_results_cannot_reappear(self):
        worker=object.__new__(WrenchWorker);worker.outgoing=Queue()
        worker.outgoing.put(dict(epoch=1,result={'old':True}))
        self.assertIsNone(worker.poll(2))
        worker.outgoing.put(dict(epoch=2,result={'current':True}))
        self.assertTrue(worker.poll(2)['result']['current'])

    def test_full_queue_keeps_latest_without_waiting(self):
        queue=Queue(maxsize=1);queue.put('old')
        self.assertTrue(put_latest(queue,'new'));self.assertEqual(queue.get_nowait(),'new')

    def test_fifty_hz_dual_arm_tracking_keeps_motion_limits(self):
        e,s,plant=setup('web');e.cfg['command_hz']=50.
        previous_velocity=None;target=None
        for i in range(260):
            now,source=NOW+i*20_000_000,SOURCE+i*20_000_000
            plant.step(.02,now,source)
            if i==5:s.submit(dict(op='arm',client_id='a'),now)
            if i==7:
                target=plant.q.copy();target[0]+=.08;target[7]-=.06
                s.submit(dict(op='targets',client_id='a',q_rad=target.tolist(),sequence=1),now)
            if i>5:s.submit(dict(op='heartbeat',client_id='a'),now)
            e.step(now,source,lambda plan:setattr(plant,'plan',plan))
            if e.control is not None:
                self.assertIsNone(e.control.fault)
                velocity=e.control.velocity.copy()
                self.assertLessEqual(np.max(np.abs(velocity)),e.control.vmax+1e-9)
                if previous_velocity is not None:
                    self.assertLessEqual(np.max(np.abs(velocity-previous_velocity))/.02,e.control.amax+1e-8)
                previous_velocity=velocity
        np.testing.assert_allclose(plant.q[[0,7]],target[[0,7]],atol=.04)
        self.assertEqual(e.motor_commands_sent,0)

    def test_spawned_worker_matches_inline_flange_estimator(self):
        e,_,_=setup('observe');cfg=e.cfg
        flange=json.loads((ROOT/'configs/virtual_flange_sensor.json').read_text(encoding='utf-8'))
        inline=VirtualFlangeSensorEstimator(e.model,wrist_from_sensor=flange['wrist_from_sensor'],
            sensor_convention=flange['sensor_convention'],calibration_confirmed=flange['calibration_confirmed'],
            window_s=cfg['panel_wrench_window_s'],max_sample_gap_s=cfg['panel_wrench_max_gap_s'])
        tau=e.model.gravity(Q);tau[:7]-=e.model.jacobian(Q,'left').T@np.array([1.,2.,3.,.1,.2,.3])
        worker=WrenchWorker(cfg,flange)
        try:
            self.assertTrue(worker.ready.wait(8.),'worker did not initialize')
            result=expected=None
            for i in range(60):
                sample=ArmSample(SOURCE+i*4_000_000,NOW+i*4_000_000,Q.copy(),np.zeros(14),tau.copy(),'test')
                value=inline.update(JointFeedback(sample.source_ns*1e-9,sample.q,sample.dq,sample.torque))
                if value is not None:expected=value.as_dict()
                worker.submit(sample,np.zeros(3),np.array([0.,0.,-9.81]),1)
                time.sleep(.004)
                value=worker.poll(1)
                if value and value['result'] is not None:result=value['result']
            deadline=time.monotonic()+1.
            while result is None and time.monotonic()<deadline:
                time.sleep(.01);value=worker.poll(1)
                if value and value['result'] is not None:result=value['result']
            self.assertIsNotNone(result)
            np.testing.assert_array_equal(result['calibration_motion']['q_rad'], Q)
            self.assertEqual(result['calibration_motion']['dq_rad_s'], [0.] * 14)
            self.assertEqual(result['calibration_motion']['waist_q_rad'], [0.] * 3)
            for side in ('left','right'):
                np.testing.assert_allclose(result['arms'][side]['wrench'],expected['arms'][side]['wrench'],atol=1e-8)
        finally:worker.close()
        self.assertFalse(worker.process.is_alive())


if __name__=='__main__':unittest.main()
