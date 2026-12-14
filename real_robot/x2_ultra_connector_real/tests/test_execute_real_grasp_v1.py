import contextlib,copy,io,sys,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import execute_real_grasp_v1 as module


class Clock:
    def __init__(self):self.t=0.
    def now(self):self.t+=.01;return self.t
    def sleep(self,t):self.t+=t


class FakePanel:
    def __init__(self):
        self.q=[0.]*14;self.owner=None;self.mode='cartesian';self.hand=0.;self.sent=[];self.force=0.
        self.poses={s:np.eye(4) for s in ('left','right')}
        self.poses['right'][2,3]=.175
        self.anchor={s:T.copy() for s,T in self.poses.items()}
        self.references={s:T.copy() for s,T in self.poses.items()}
    def state(self):
        return dict(instance_id='fixture',control_owner=self.owner,control_state='armed' if self.owner else 'idle',fault=None,
            can_arm=True,waist_feedback=dict(stationary=True,valid=True,fresh=True),q_rad=self.q.copy(),selected_control_mode=self.mode,
            cartesian=dict(stiffness=[[1000]*3+[2]*3]*2,damping=[[20]*3+[.25]*3]*2,offset_limit_m=.03,rotation_limit_rad=.175,
                live=dict(started_ns=1,reference_generation=1,target_poses={s:T.tolist() for s,T in self.references.items()})),cartesian_pose=dict(fresh=True,
                arms={s:dict(actual=dict(torso_from_flange=T.tolist())) for s,T in self.poses.items()}),
            grippers=dict(sides={s:dict(ready=True,position=self.hand,faultcode=0) for s in self.poses}),
            wrench=dict(arms={s:dict(valid=True,wrench=[self.force,0,0,0,0,0]) for s in self.poses}))
    def send(self,m):
        self.sent.append(copy.deepcopy(m))
        if m['op']=='arm':
            self.owner=module.CLIENT;self.anchor={s:T.copy() for s,T in self.poses.items()}
            self.references={s:T.copy() for s,T in self.poses.items()}
        if m['op']=='hold':self.owner=None
        if m['op']=='control_mode':self.mode=m['control_mode']
        if m['op']=='targets':self.q=m['q_rad'].copy()
        if m['op']=='gripper_target':self.hand=1. if m['opening']==1 else .3
        if m['op']=='cartesian_targets':
            from scipy.spatial.transform import Rotation
            for s,v in m['offsets'].items():
                self.poses[s]=self.anchor[s].copy();self.poses[s][:3,3]+=self.anchor[s][:3,:3]@v[:3]
                self.poses[s][:3,:3]=self.anchor[s][:3,:3]@Rotation.from_rotvec(v[3:]).as_matrix()
                self.references[s]=self.poses[s].copy()


def plan():
    pre=np.eye(4);pre[2,3]=.32;grasp=pre.copy();grasp[2,3]-=.02
    return dict(instance_id='fixture',side='right',role='plug',initial_q14=[0.]*14,path=[[0.]*7,[.02]*7],
        T_torso_pregrasp=pre.tolist(),T_torso_grasp=grasp.tolist(),table_normal_torso=[0,0,1])


class ActualGraspProtocolTests(unittest.TestCase):
    def test_slow_geometry_and_reads_do_not_starve_approach_heartbeats(self):
        from types import SimpleNamespace
        clock=Clock()
        class SlowPanel(FakePanel):
            def __init__(self):super().__init__();self.contact=0.
            def state(self):
                clock.sleep(.18)
                if self.owner and clock.t-self.contact>.5:self.owner=None
                return dict(super().state(),joint_names=['j'+str(i) for i in range(14)])
            def send(self,message):
                if message['op'] in ('heartbeat','targets') and self.owner!=module.CLIENT:
                    raise RuntimeError('Lease expired')
                super().send(message)
                if message['op'] in ('arm','heartbeat','targets'):self.contact=clock.t
        p=SlowPanel();geometry=SimpleNamespace(measured=lambda q:None,
            swept=lambda a,b:clock.sleep(.20),queries=1)
        with tempfile.TemporaryDirectory() as tmp,patch.object(module,'Panel',return_value=p),\
             patch.dict(sys.modules,{'live_grasp_geometry':SimpleNamespace(LiveGraspGeometry=lambda *a:geometry)}),\
             patch.object(module.time,'monotonic',clock.now),patch.object(module.time,'sleep',clock.sleep),\
             contextlib.redirect_stdout(io.StringIO()):
            result=module.run(plan(),'approach',Path(tmp)/'out',True,True,'fixture_scene')
        self.assertTrue(result['execution_completed']);self.assertIsNone(p.owner)

    def test_arrival_accepts_10mm_10deg_and_rejects_larger_residuals(self):
        from scipy.spatial.transform import Rotation
        for residual_m,angle_deg,accepted in ((.010,10.,True),(.0101,0.,False),(0.,10.1,False)):
            class ResidualPanel(FakePanel):
                def send(self,message):
                    super().send(message)
                    if message['op']=='cartesian_targets':
                        self.poses['right'][0,3]+=residual_m
                        self.poses['right'][:3,:3]=Rotation.from_euler('z',angle_deg,degrees=True).as_matrix()@self.poses['right'][:3,:3]
            p=ResidualPanel();clock=Clock()
            with tempfile.TemporaryDirectory() as tmp,patch.object(module,'Panel',return_value=p),\
                 patch.object(module.time,'monotonic',clock.now),patch.object(module.time,'sleep',clock.sleep),\
                 contextlib.redirect_stdout(io.StringIO()):
                result=module.run(plan(),'grasp',Path(tmp)/'out',True,True)
            self.assertEqual(result['execution_completed'],accepted)
            if not accepted:
                self.assertIn('tracking timeout',result['error'])
                self.assertFalse(any(m['op']=='gripper_target' and m['opening']==0 for m in p.sent))

    def test_5mm_motion_is_not_complete_before_reference_reaches_target(self):
        clock=Clock()
        class SlowReferencePanel(FakePanel):
            def __init__(self):
                super().__init__();self.pending=None;self.closed_before_reference_done=False
            def state(self):
                if self.pending is not None and clock.t>=self.pending[0]:
                    self.references['right']=self.pending[1].copy();self.poses['right']=self.pending[1].copy();self.pending=None
                return super().state()
            def send(self,message):
                previous=self.references['right'].copy()
                if message['op']=='gripper_target' and message['opening']==0 and self.pending is not None:
                    self.closed_before_reference_done=True
                super().send(message)
                if message['op']=='cartesian_targets' and np.linalg.norm(self.references['right'][:3,3]-previous[:3,3])>1e-6:
                    self.pending=(clock.t+.8,self.references['right'].copy())
                    self.references['right']=previous;self.poses['right']=previous.copy()
        p=SlowReferencePanel();action=plan();action['T_torso_grasp'][2][3]=action['T_torso_pregrasp'][2][3]-.005
        with tempfile.TemporaryDirectory() as tmp,patch.object(module,'Panel',return_value=p),\
             patch.object(module.time,'monotonic',clock.now),patch.object(module.time,'sleep',clock.sleep),\
             contextlib.redirect_stdout(io.StringIO()):
            result=module.run(action,'grasp',Path(tmp)/'out',True,True)
        self.assertTrue(result['execution_completed']);self.assertFalse(p.closed_before_reference_done)
        self.assertTrue(result['arrival_criteria']['reference_must_reach_command'])

    def test_gain_change_after_planning_stops_before_takeover(self):
        for key,old in (('stiffness',[2500]*3+[2]*3),('damping',[12]*3+[.25]*3)):
            p=FakePanel();action=plan();action['expected_cartesian_'+key]=[old]*2
            with tempfile.TemporaryDirectory() as tmp,patch.object(module,'Panel',return_value=p):
                with self.assertRaisesRegex(ValueError,'changed after planning'):
                    module.run(action,'grasp',Path(tmp)/'out',execute=True)
            self.assertEqual(p.sent,[])

    def trial(self,phase,force=0,diagnostic=False):
        p=FakePanel();p.force=force;clock=Clock()
        with tempfile.TemporaryDirectory() as tmp,patch.object(module,'Panel',return_value=p),\
             patch.object(module.time,'monotonic',clock.now),patch.object(module.time,'sleep',clock.sleep),\
             contextlib.redirect_stdout(io.StringIO()):
            r=module.run(plan(),phase,Path(tmp)/'out',execute=True,estimated_force_diagnostic_only=diagnostic)
        return p,r
    def test_checked_approach_uses_joint_targets_and_releases(self):
        p,r=self.trial('approach');self.assertTrue(r['execution_completed']);self.assertTrue(r['approach_reached'])
        self.assertIsNone(p.owner);self.assertTrue(any(m['op']=='targets' for m in p.sent))
        self.assertFalse(any(m['op']=='gripper_target' for m in p.sent))
    def test_grasp_closure_does_not_claim_visual_success(self):
        p,r=self.trial('grasp');self.assertTrue(r['execution_completed']);self.assertTrue(r['lift_motion_completed'])
        self.assertIsNone(r['object_grasp_success']);self.assertEqual(r['closure_feedback']['position'],.3)
        self.assertEqual([m['opening'] for m in p.sent if m['op']=='gripper_target'],[1.,0.])
        self.assertFalse(any(m['op'] in ('cartesian_rebase','cartesian_gains','joint_gains') for m in p.sent))
    def test_moved_robot_rejects_before_takeover(self):
        p=FakePanel();p.q[0]=.1
        with tempfile.TemporaryDirectory() as tmp,patch.object(module,'Panel',return_value=p):
            with self.assertRaisesRegex(ValueError,'moved after planning'):module.run(plan(),'approach',Path(tmp)/'out',True)
        self.assertEqual(p.sent,[])
    def test_force_guard_kept_by_default(self):
        p,r=self.trial('approach',force=8)
        self.assertFalse(r['execution_completed']);self.assertIn('force above',r['error']);self.assertIsNone(p.owner)
    def test_explicit_diagnostic_mode_records_force_without_stopping(self):
        p,r=self.trial('approach',force=8,diagnostic=True)
        self.assertTrue(r['execution_completed']);self.assertEqual(r['estimated_force_mode'],'diagnostic_only_user_requested')
        self.assertEqual(r['samples'][-1]['wrench']['wrench'][0],8);self.assertIsNone(p.owner)
    def test_refine_uses_cached_pregrasp_without_gripper_or_vision(self):
        from types import SimpleNamespace
        p=FakePanel();p.poses['right'][0,3]=.008;p.joint_names=['j'+str(i) for i in range(14)]
        original=p.state
        def state():return dict(original(),joint_names=p.joint_names)
        p.state=state;clock=Clock();checked=[]
        geometry=SimpleNamespace(measured=lambda q:checked.append(q),queries=1)
        with tempfile.TemporaryDirectory() as tmp,patch.object(module,'Panel',return_value=p),\
             patch.dict(sys.modules,{'live_grasp_geometry':SimpleNamespace(LiveGraspGeometry=lambda *a:geometry)}),\
             patch.object(module.time,'monotonic',clock.now),patch.object(module.time,'sleep',clock.sleep),\
             contextlib.redirect_stdout(io.StringIO()):
            r=module.run(plan(),'refine',Path(tmp)/'out',True,True,'fixture_scene')
        self.assertTrue(r['execution_completed']);self.assertLess(r['pregrasp_position_error_mm'],1e-8)
        self.assertTrue(checked);self.assertIsNone(p.owner)
        self.assertFalse(any(m['op'] in ('gripper_target','targets') for m in p.sent))
    def test_refine_requires_geometry_before_takeover(self):
        p=FakePanel()
        with tempfile.TemporaryDirectory() as tmp,patch.object(module,'Panel',return_value=p):
            with self.assertRaisesRegex(ValueError,'requires live collision geometry'):
                module.run(plan(),'refine',Path(tmp)/'out',True)
        self.assertEqual(p.sent,[])
    def test_grasp_position_offset_over6mm_is_not_a_stop(self):
        p=FakePanel();p.poses['right'][0,3]=.008;clock=Clock()
        with tempfile.TemporaryDirectory() as tmp,patch.object(module,'Panel',return_value=p),\
             patch.object(module.time,'monotonic',clock.now),patch.object(module.time,'sleep',clock.sleep),\
             contextlib.redirect_stdout(io.StringIO()):
            r=module.run(plan(),'grasp',Path(tmp)/'out',True,True)
        self.assertTrue(r['execution_completed']);self.assertTrue(r['lift_motion_completed'])


if __name__=='__main__':unittest.main()
