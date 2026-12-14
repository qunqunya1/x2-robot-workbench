import contextlib
import io
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import run_dual_grasp_once as module


class DualGraspSequenceTests(unittest.TestCase):
    def sequence(self,fail=None):
        import check_real_grasp_collision_v1 as geometry
        import plan_real_coarse_approach_v1 as planner
        import execute_real_grasp_v1 as executor
        pose=[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]
        cached=dict(T_torso_table=pose,choices_torso={r:dict(T=pose) for r in ('socket','plug')})
        state=dict(control_owner=None,fault=None,can_arm=True,instance_id='fixture',
            cartesian=dict(stiffness=[[1000]*3+[2]*3]*2,damping=[[20]*3+[.25]*3]*2))
        collision=dict(roles={r:dict(stages={s:dict(clear=True,target_torso=pose)
            for s in ('pregrasp','grasp')}) for r in ('socket','plug')})
        calls=[]
        def coarse(capture,scene,role,*a):
            return dict(success=True,role=role,side='right' if role=='socket' else 'left',
                initial_q14=[0]*14,path=[[0]*7,[.01]*7])
        def execute(action,phase,*a,**kw):
            self.assertEqual(action['expected_cartesian_stiffness'],state['cartesian']['stiffness'])
            self.assertEqual(action['expected_cartesian_damping'],state['cartesian']['damping'])
            calls.append((action['role'],phase))
            return dict(execution_completed=(action['role'],phase)!=fail,error='fixture stop' if (action['role'],phase)==fail else None)
        with tempfile.TemporaryDirectory() as temp,\
             patch.object(module,'robot_planning_state',return_value=cached),\
             patch.object(geometry,'build',return_value=collision),patch.object(planner,'plan',side_effect=coarse),\
             patch.object(executor,'Panel',return_value=SimpleNamespace(state=lambda:state)),\
             patch.object(executor,'run',side_effect=execute):
            output=Path(temp)
            if fail:
                with self.assertRaisesRegex(ValueError,'fixture stop'):
                    module.execute_roles(output,output,output,SimpleNamespace(estimated_force_diagnostic_only=True),lambda *a,**k:None)
            else:module.execute_roles(output,output,output,SimpleNamespace(estimated_force_diagnostic_only=True),lambda *a,**k:None)
        return calls

    def test_both_arms_advance_without_manual_stage_commands(self):
        self.assertEqual(self.sequence(),[(r,s) for r in ('socket','plug') for s in ('approach','refine','grasp')])

    def test_failed_refinement_prevents_closure_and_second_arm(self):
        self.assertEqual(self.sequence(('socket','refine')),[('socket','approach'),('socket','refine')])

    def test_existing_fault_stops_before_capture_or_motion(self):
        import execute_real_grasp_v1 as executor
        with tempfile.TemporaryDirectory() as temp,\
             patch.object(executor,'Panel',return_value=SimpleNamespace(state=lambda:dict(fault='waist_fault',control_owner=None,can_arm=True))),\
             patch.object(module,'capture_once') as capture,contextlib.redirect_stdout(io.StringIO()):
            result=module.run(SimpleNamespace(output=Path(temp)/'run',execute=True))
        capture.assert_not_called();self.assertFalse(result['execution_completed'])
        self.assertIn('no automatic fault reset',result['error'])


if __name__=='__main__':unittest.main()
