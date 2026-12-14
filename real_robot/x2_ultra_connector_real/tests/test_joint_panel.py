import copy
import http.client
import json
from pathlib import Path
import threading
import unittest
import numpy as np

from x2_kinematics.aimdk_bridge.dashboard import PanelEngine, PanelStore, DemoPlant, make_server
from x2_kinematics.aimdk_bridge.joint_panel_control import JointPanelControl
from x2_kinematics.aimdk_bridge.protocol import build_command
from tests.test_aimdk_bridge import Array, Joint, Q

ROOT = Path(__file__).resolve().parents[1]
NOW, SOURCE = 10_000_000_000, 1_800_000_000_000_000_000


def setup(mode="control"):
    cfg=json.loads((ROOT/"configs/aimdk_1_1_5.json").read_text(encoding="utf-8"))
    cfg.update(json.loads((ROOT/"configs/joint_panel.json").read_text(encoding="utf-8")))
    cfg["panel_waist_stable_duration_s"]=0.  # Other tests isolate their own state-machine conditions.
    cfg.update({key:True for key in ("actual_onboard_sdk_verified", "base_assumption_confirmed", "effort_feedback_semantics_confirmed", "control_ownership_confirmed")})
    flange=json.loads((ROOT/"configs/virtual_flange_sensor.json").read_text(encoding="utf-8"))
    flange["calibration_confirmed"]=True
    store=PanelStore("test",mode!="observe")
    engine=PanelEngine(cfg,flange,store,backend="demo",mode=mode)
    return engine,store,DemoPlant(engine)


class JointPanelTests(unittest.TestCase):
    def test_static_configuration_is_read_once_while_feedback_is_rechecked(self):
        e,_,p=setup('web');p.step(.004,NOW,SOURCE)
        class CountingConfig(dict):
            def get(self,key,default=None):
                if key=='actual_onboard_sdk_verified':self.reads+=1
                return super().get(key,default)
        e.cfg=CountingConfig(e.cfg);e.cfg.reads=0
        first={c['key']:c['ok'] for c in e.startup_checks(NOW,SOURCE)}
        later={c['key']:c['ok'] for c in e.startup_checks(NOW+200_000_000,SOURCE+200_000_000)}
        self.assertEqual(e.cfg.reads,1)
        self.assertTrue(first['actual_onboard_sdk_verified']);self.assertTrue(later['actual_onboard_sdk_verified'])
        self.assertTrue(first['feedback']);self.assertFalse(later['feedback'])
    def test_cached_imu_and_startup_checks_expire_without_mutating_snapshot(self):
        import time
        store=PanelStore("imu-frozen",True)
        store.write(dict(connection="live",feedback_age_ms=1.,can_arm=True,
            base_imu=dict(age_ms=1.,ready=True),
            startup_checks=[dict(key="feedback",ok=True),dict(key="base_imu",ok=True)],
            quality=dict(physical_assumptions_confirmed=True,reasons=[])))
        store.updated_ns=time.monotonic_ns()-200_000_000
        state=store.read()
        self.assertFalse(state['base_imu']['ready'])
        self.assertFalse(any(c['ok'] for c in state['startup_checks']))
        self.assertFalse(state['quality']['physical_assumptions_confirmed'])
        self.assertTrue(store.snapshot['base_imu']['ready'])
        self.assertTrue(all(c['ok'] for c in store.snapshot['startup_checks']))

    def test_web_mode_starts_without_controller_or_any_commands(self):
        engine,store,plant=setup("web")
        engine.backend="robot"
        created=[]
        engine.activate_transport=lambda:created.append("publisher")
        sent=[]
        for i in range(20):
            now,source=NOW+i*4_000_000,SOURCE+i*4_000_000
            plant.step(.004,now,source)
            engine.step(now,source,sent.append)
        self.assertIsNone(engine.control)
        self.assertEqual(created,[])
        self.assertEqual(sent,[])
        self.assertFalse(engine.snapshot(now,source)["hardware_command_publisher_created"])
        store.submit(dict(op="start_control",client_id="a"),now)
        engine.step(now,source,sent.append)
        self.assertEqual(created,["publisher"])
        self.assertEqual(len(sent),1)
        np.testing.assert_allclose(sent[0].target,plant.q)
        first=sent[0]
        actual_tau=first.kp*(first.target-plant.q)+first.kd*(first.velocity-plant.dq)+first.extra
        np.testing.assert_allclose(actual_tau,plant.tau,atol=1e-10)

    def test_web_failed_configuration_stays_observing_without_transport(self):
        engine,store,plant=setup("web")
        engine.cfg["effort_feedback_semantics_confirmed"]=False
        created=[]
        engine.activate_transport=lambda:created.append(1)
        plant.step(.004,NOW,SOURCE)
        store.submit(dict(op="start_control",client_id="a"),NOW)
        sent=[];engine.step(NOW,SOURCE,sent.append)
        self.assertIsNone(engine.control)
        self.assertEqual(created,[]);self.assertEqual(sent,[])
        self.assertIn("关节力矩反馈含义已确认",engine.action_error)
        # The next telemetry update cannot erase the action failure message.
        plant.step(.004,NOW+4_000_000,SOURCE+4_000_000)
        self.assertIn("关节力矩反馈含义已确认",engine.snapshot(NOW+4_000_000,SOURCE+4_000_000)["error"])

    def test_web_stale_start_is_rejected_before_transport_creation(self):
        engine,store,plant=setup("web")
        plant.step(.004,NOW,SOURCE)
        created=[];engine.activate_transport=lambda:created.append(1)
        delay=round((engine.cfg['feedback_timeout_s']+.01)*1e9)
        store.submit(dict(op="start_control",client_id="a"),NOW+delay)
        sent=[];engine.step(NOW+delay,SOURCE+delay,sent.append)
        self.assertEqual(created,[]);self.assertEqual(sent,[])
        self.assertIsNone(engine.control)

    def test_web_transport_failure_does_not_commit_control_or_owner(self):
        engine,store,plant=setup("web")
        plant.step(.004,NOW,SOURCE)
        def failed_transport():raise RuntimeError("transport failed")
        engine.activate_transport=failed_transport
        store.submit(dict(op="start_control",client_id="a"),NOW)
        sent=[];engine.step(NOW,SOURCE,sent.append)
        self.assertIsNone(engine.control);self.assertIsNone(store.lease()[0])
        self.assertEqual(sent,[])
        self.assertIn("transport failed",engine.action_error)

    def test_delay_during_activation_stays_observing_and_requires_fresh_retry(self):
        engine,store,plant=setup("web")
        plant.step(.004,NOW,SOURCE)
        delay=round((engine.cfg['feedback_timeout_s']+.01)*1e9)
        engine.refresh_clocks=lambda:(NOW+delay,SOURCE+delay)
        store.submit(dict(op="start_control",client_id="a"),NOW)
        sent=[];engine.step(NOW,SOURCE,sent.append)
        self.assertIsNone(engine.control)
        self.assertEqual(sent,[])
        self.assertIsNone(store.lease()[0])
        self.assertIn("再次点击启动",engine.action_error)
        # The operator retries after new feedback; preparation did not
        # automatically arm or create a motion/fault command.
        engine.refresh_clocks=None
        plant.step(.004,NOW+delay+4_000_000,SOURCE+delay+4_000_000)
        store.submit(dict(op="start_control",client_id="a"),NOW+delay+4_000_000)
        engine.step(NOW+delay+4_000_000,SOURCE+delay+4_000_000,sent.append)
        self.assertEqual(engine.control.state,"armed")
        self.assertEqual(len(sent),1)
        np.testing.assert_allclose(sent[0].target,plant.q)

    def test_frozen_backend_snapshot_becomes_stale(self):
        import time
        store=PanelStore("frozen",False)
        store.write(dict(connection="live",feedback_age_ms=1.,wrench_age_ms=2.,can_arm=True))
        store.updated_ns=time.monotonic_ns()-200_000_000
        state=store.read()
        self.assertEqual(state["connection"],"stale")
        self.assertFalse(state["can_arm"])
        self.assertGreaterEqual(state["wrench_age_ms"],200)

    def test_two_queued_arm_requests_cannot_steal_control(self):
        engine,store,plant=setup()
        plant.step(.004,NOW,SOURCE)
        store.submit(dict(op="arm",client_id="a"),NOW)
        store.submit(dict(op="arm",client_id="b"),NOW)
        engine.step(NOW,SOURCE,lambda p:None)
        self.assertEqual(store.lease()[0],"a")

    def test_control_requires_verified_physical_configuration(self):
        engine,_,_=setup()
        cfg=dict(engine.cfg,effort_feedback_semantics_confirmed=False)
        with self.assertRaisesRegex(ValueError,"effort_feedback"):
            JointPanelControl(engine.model,cfg)

    def test_web_authority_is_default_without_legacy_confirmation_or_boot_token(self):
        engine,store,plant=setup('web')
        engine.cfg['control_ownership_confirmed']=False
        engine.cfg['control_ownership_boot_id']='obsolete'
        engine.backend='robot'
        created=[];engine.activate_transport=lambda:created.append(1)
        plant.step(.004,NOW,SOURCE)
        checks={c['key'] for c in engine.startup_checks(NOW,SOURCE)}
        self.assertNotIn('control_ownership_confirmed',checks)
        self.assertNotIn('ownership_session',checks)
        store.submit(dict(op='arm',client_id='a'),NOW)
        sent=[];engine.step(NOW,SOURCE,sent.append)
        self.assertEqual(created,[1]);self.assertEqual(len(sent),1)
        np.testing.assert_allclose(sent[0].target,plant.q)

    def test_other_command_publisher_still_blocks_default_web_authority(self):
        engine,store,plant=setup('web');engine.backend='robot'
        engine.arm_blocked='检测到其他手臂指令发布器'
        created=[];engine.activate_transport=lambda:created.append(1)
        plant.step(.004,NOW,SOURCE)
        store.submit(dict(op='arm',client_id='a'),NOW)
        sent=[];engine.step(NOW,SOURCE,sent.append)
        self.assertEqual(created,[]);self.assertEqual(sent,[])
        self.assertIsNone(engine.control)

    def test_observe_cannot_accept_arm_or_emit_commands(self):
        engine,store,plant=setup("observe")
        with self.assertRaises(ValueError):store.submit(dict(op="arm",client_id="a"),NOW)
        sent=[]
        for i in range(20):
            plant.step(.004,NOW+i*4_000_000,SOURCE+i*4_000_000)
            engine.step(NOW+i*4_000_000,SOURCE+i*4_000_000,sent.append)
        self.assertEqual(sent,[])
        self.assertFalse(engine.snapshot(NOW+76_000_000,SOURCE+76_000_000)["hardware_command_publisher_created"])

    def test_demo_tracks_both_arms_with_bounded_trajectory_and_finite_wrench(self):
        engine,store,plant=setup()
        previous_position=previous_velocity=None
        max_velocity=max_acceleration=0.
        target=None
        for i in range(1100):
            now,source=NOW+i*4_000_000,SOURCE+i*4_000_000
            plant.step(.004,now,source)
            if i==10:store.submit(dict(op="arm",client_id="a"),now)
            if i==12:
                target=plant.q.copy();target[0]+=.08;target[7]-=.06
                store.submit(dict(op="targets",client_id="a",q_rad=target.tolist(),sequence=1),now)
            if i>10:store.submit(dict(op="heartbeat",client_id="a"),now)
            engine.step(now,source,lambda p:setattr(plant,"plan",p))
            if engine.control is not None and engine.control.state=="armed":
                p,v=engine.control.position.copy(),engine.control.velocity.copy()
                max_velocity=max(max_velocity,float(np.max(np.abs(v))))
                if previous_velocity is not None:
                    max_acceleration=max(max_acceleration,float(np.max(np.abs(v-previous_velocity))/.004))
                previous_position,previous_velocity=p,v
        self.assertIsNone(engine.control.fault)
        self.assertLessEqual(max_velocity,engine.control.vmax+1e-9)
        self.assertLessEqual(max_acceleration,engine.control.amax+1e-8)
        np.testing.assert_allclose(plant.q[[0,7]],target[[0,7]],atol=.04)
        self.assertIsNotNone(engine.wrench)
        for arm in engine.wrench["arms"].values():
            self.assertTrue(np.isfinite(arm["wrench"]).all())
        self.assertEqual(engine.motor_commands_sent,0)

    def test_lease_loss_holds_measured_pose_and_releases_browser(self):
        engine,store,plant=setup()
        plant.step(.004,NOW,SOURCE)
        store.submit(dict(op="arm",client_id="a"),NOW)
        engine.step(NOW,SOURCE,lambda p:None)
        for i in range(1,140):
            now,source=NOW+i*4_000_000,SOURCE+i*4_000_000
            plant.step(.004,now,source)
            engine.step(now,source,lambda p:setattr(plant,"plan",p))
        self.assertEqual(engine.control.state,"holding")
        self.assertIsNone(store.lease()[0])

    def test_invalid_targets_stale_sequence_and_second_browser_rejected(self):
        engine,store,plant=setup()
        plant.step(.004,NOW,SOURCE)
        store.submit(dict(op="arm",client_id="a"),NOW)
        engine.step(NOW,SOURCE,lambda p:None)
        with self.assertRaises(ValueError):store.submit(dict(op="hold",client_id="b"),NOW)
        for value in ([0]*13,[float("nan")]*14,[True]*14):
            with self.assertRaises(ValueError):store.submit(dict(op="targets",client_id="a",q_rad=value,sequence=1),NOW)
        store.submit(dict(op="targets",client_id="a",q_rad=Q.tolist(),sequence=2),NOW)
        with self.assertRaises(ValueError):store.submit(dict(op="targets",client_id="a",q_rad=Q.tolist(),sequence=1),NOW)
        q=Q.copy();q[0]=engine.model.upper[0]+1
        with self.assertRaises(ValueError):engine.control.target(q)

    def test_stale_feedback_latches_fault_and_hold_keeps_measured_pose(self):
        engine,store,plant=setup()
        plant.step(.004,NOW,SOURCE)
        store.submit(dict(op="arm",client_id="a"),NOW)
        engine.step(NOW,SOURCE,lambda p:None)
        q=plant.q.copy()
        delay=round((engine.cfg['feedback_timeout_s']+.01)*1e9)
        plan=engine.control.step(NOW+delay,SOURCE+delay)
        self.assertEqual(engine.control.state,"fault")
        np.testing.assert_allclose(plan.target,q)
        with self.assertRaises(ValueError):engine.control.arm(NOW,SOURCE)

    def test_command_serializes_trajectory_velocity(self):
        v=np.linspace(-.1,.1,14)
        m=build_command(Array,Joint,q_target=Q,kp=np.ones(14),kd=np.ones(14),extra=np.zeros(14),velocity_target=v,source_ns=SOURCE)
        np.testing.assert_allclose([j.velocity for j in m.joints],v)


class HttpTests(unittest.TestCase):
    def setUp(self):
        self.store=PanelStore("http-test",True)
        self.server=make_server(self.store,0)
        self.thread=threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start()
        self.port=self.server.server_port

    def tearDown(self):
        self.server.shutdown();self.server.server_close();self.thread.join()

    def request(self,method,path,body=None,headers=None):
        c=http.client.HTTPConnection("127.0.0.1",self.port,timeout=3)
        c.request(method,path,body=body,headers=headers or {})
        r=c.getresponse();result=(r.status,r.read(),dict(r.getheaders()));c.close();return result

    def test_assets_and_no_path_traversal(self):
        for path in ("/","/app.js","/styles.css","/api/state","/api/health"):
            self.assertEqual(self.request("GET",path)[0],200)
        self.assertEqual(self.request("GET","/../configs/aimdk_1_1_5.json")[0],404)
        self.assertEqual(self.request("GET","/",headers={"Host":"untrusted.example"})[0],403)

    def test_control_requires_same_origin_and_session_token(self):
        body=json.dumps(dict(op="arm",client_id="a"))
        headers={"Content-Type":"application/json","Origin":f"http://127.0.0.1:{self.port}"}
        self.assertEqual(self.request("POST","/api/command",body,headers)[0],403)
        headers["X-Panel-Token"]=self.store.token
        self.assertEqual(self.request("POST","/api/command",body,headers)[0],202)
        headers["Origin"]="https://untrusted.example"
        self.assertEqual(self.request("POST","/api/command",body,headers)[0],403)


if __name__=="__main__":unittest.main()
