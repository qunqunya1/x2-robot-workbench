import unittest

from tests.test_joint_panel import NOW, SOURCE, setup


class PublisherControlTests(unittest.TestCase):
    def test_release_discards_queued_targets_and_does_not_restore_control(self):
        engine, store, plant = setup('web')
        plant.step(.004, NOW, SOURCE)
        sent = []
        store.submit(dict(op='arm', client_id='owner'), NOW)
        engine.step(NOW, SOURCE, sent.append)
        self.assertTrue(sent)
        self.assertEqual(store.owner, 'owner')

        store.submit(dict(op='targets', q_rad=[0.] * 14, sequence=1, client_id='owner'), NOW)
        store.submit(dict(op='publisher_control', enabled=False, confirmed=True, client_id='owner'), NOW)
        with self.assertRaises(ValueError):
            store.submit(dict(op='hold', client_id='owner'), NOW)
        registered = ['arm', 'waist', 'leg', 'hand', 'head']
        engine.registered_publishers = lambda: registered.copy()
        engine.release_transport = registered.clear
        engine.body.active = True
        engine.damping_groups.add('head')
        sent.clear()
        engine.step(NOW, SOURCE, sent.append)

        result = engine.snapshot(NOW, SOURCE)
        self.assertEqual(result['control_state'], 'released')
        self.assertEqual(result['publisher_control']['groups'], [])
        self.assertFalse(result['can_arm'])
        self.assertFalse(engine.body.active)
        self.assertFalse(engine.damping_groups)
        self.assertIsNone(store.owner)
        self.assertIsNone(engine.control)
        self.assertEqual(sent, [])
        for op in ('arm', 'body_zero', 'gripper_target', 'emergency_stop'):
            with self.subTest(op=op), self.assertRaises(ValueError):
                store.submit(dict(op=op, client_id='owner'), NOW)

        store.submit(dict(op='publisher_control', enabled=True, client_id='other'), NOW)
        engine.step(NOW, SOURCE, sent.append)
        self.assertEqual(engine.snapshot(NOW, SOURCE)['control_state'], 'idle')
        self.assertIsNone(store.owner)
        self.assertEqual(sent, [])

    def test_release_requires_confirmation_and_emergency_has_precedence(self):
        engine, store, _ = setup('web')
        request = dict(op='publisher_control', enabled=False, client_id='owner')
        with self.assertRaises(ValueError):
            store.submit(request, NOW)
        request['confirmed'] = True
        store.submit(request, NOW)
        queued, = store.drain()
        store.submit(dict(op='emergency_stop', client_id='other'), NOW)
        with self.assertRaises(ValueError):
            engine.set_publisher_control(queued['enabled'])
        self.assertTrue(store.publishers_enabled)
        self.assertTrue(store.emergency.is_set())
        with self.assertRaises(ValueError):
            store.submit(request, NOW)

    def test_teleop_lock_blocks_enable_submission_execution_and_restart(self):
        from x2_kinematics.aimdk_bridge.dashboard import PanelStore

        engine, store, _ = setup('web')
        reserved = False
        store.publisher_guard = lambda: reserved
        engine.set_publisher_control(False)
        request = dict(op='publisher_control', enabled=True, client_id='another-window')
        store.submit(request, NOW)
        pending, = store.drain()
        reserved = True
        with self.assertRaisesRegex(ValueError, '遥操'):
            engine.set_publisher_control(pending['enabled'])
        with self.assertRaisesRegex(ValueError, '遥操'):
            store.submit(request, NOW)
        self.assertFalse(store.publishers_enabled)
        self.assertTrue(engine.snapshot(NOW, SOURCE)['publisher_control']['teleop_interlock'])
        restarted = PanelStore('restarted', True, store.publisher_guard)
        self.assertFalse(restarted.publishers_enabled)
        reserved = False
        engine.set_publisher_control(True)
        self.assertTrue(store.publishers_enabled)

    def test_teleop_panel_client_http_handoff_against_simulated_dashboard(self):
        import importlib.util
        from pathlib import Path
        import sys
        import threading
        from unittest.mock import patch
        from x2_kinematics.aimdk_bridge.dashboard import make_server

        path = Path(__file__).resolve().parents[2] / "desktop_app" / "teleop_runtime.py"
        spec = importlib.util.spec_from_file_location("workbench_teleop_test", path)
        teleop = importlib.util.module_from_spec(spec)
        with patch.object(sys, "path", [str(path.parent), *sys.path]):
            spec.loader.exec_module(teleop)
        engine, store, plant = setup('web')
        plant.step(.004, NOW, SOURCE)
        reserved = True
        store.publisher_guard = lambda: reserved
        def snapshot():
            store.write(dict(engine.snapshot(NOW, SOURCE), backend="robot"))

        snapshot()
        server = make_server(store, 0)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            with patch.object(teleop, "PANEL_URL", f"http://127.0.0.1:{server.server_port}"):
                client = teleop.Panel(store.instance_id)
                self.assertFalse(teleop.released(client.state()))
                client.change(False)
                sent = []
                engine.step(NOW, SOURCE, sent.append)
                snapshot()
                self.assertTrue(teleop.released(client.state()))
                with self.assertRaisesRegex(RuntimeError, "遥操"):
                    client.change(True)
                reserved = False
                client.change(True)
                engine.step(NOW, SOURCE, sent.append)
                snapshot()
                self.assertTrue(client.state()["publisher_control"]["enabled"])
                self.assertEqual(sent, [])
                with self.assertRaisesRegex(RuntimeError, "更换"):
                    teleop.Panel("another-instance").state()
        finally:
            server.shutdown()
            server.server_close()
            thread.join()

    def test_failed_removal_stays_disabled_and_requires_retry(self):
        engine, store, _ = setup('web')
        registered = ['waist']
        engine.registered_publishers = lambda: registered.copy()

        def fail_once():
            raise RuntimeError('waist publisher was not removed')

        engine.release_transport = fail_once
        with self.assertRaises(RuntimeError):
            engine.set_publisher_control(False)
        publishing = engine.snapshot(NOW, SOURCE)['publisher_control']
        self.assertFalse(publishing['enabled'])
        self.assertEqual(publishing['groups'], ['waist'])
        self.assertTrue(publishing['release_error'])
        with self.assertRaises(ValueError):
            engine.set_publisher_control(True)
        engine.release_transport = registered.clear
        engine.set_publisher_control(False)
        engine.set_publisher_control(True)
        self.assertTrue(store.publishers_enabled)


if __name__ == '__main__':
    unittest.main()
