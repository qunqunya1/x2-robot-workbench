import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import tempfile
import unittest


MAIN_ID, OWN_ID, OTHER_ID, UNLABELLED_ID = (letter * 64 for letter in "abcd")
BASH = shutil.which("bash")
SERVICE = Path(__file__).with_name("robot_service.sh")

PODMAN = """#!/bin/bash
set -eu
case "$1" in
ps)
    [[ "$*" == "ps --filter status=running --no-trunc --format {{.ID}}" ]]
    if [[ "$CASE" != empty ]]; then printf '%s\\n' "$MAIN_ID" "$OWN_ID" "$OTHER_ID"; fi
    ;;
inspect)
    if [[ "$2" != --format ]]; then
        [[ "$*" == "inspect $MAIN_ID $OWN_ID $OTHER_ID" ]]
        cat "$TEST_INSPECT"
        exit
    fi
    key=$3
    id=$4
    if [[ "$CASE" == no_main && ( "$id" == x2-xlq-dev || "$id" == "$MAIN_ID" ) ]]; then exit 93; fi
    case "$key" in
        *.Id*) echo "$MAIN_ID";;
        *Mounts*) echo "$TEST_ROOT";;
        *dev.owner*)
            case "$id" in
                "$OTHER_ID") echo cqx;;
                "$UNLABELLED_ID") echo '';;
                *) if [[ "$CASE" == wrong_panel_owner ]]; then echo cqx; else echo xlq; fi;;
            esac
            ;;
        *.Name*)
            if [[ "$CASE" == missing_container ]]; then exit 1; fi
            case "$id" in
                "$MAIN_ID") echo /x2-xlq-dev;;
                "$OWN_ID") echo /xlq-compute;;
                "$OTHER_ID") echo /cqx-dev;;
                "$UNLABELLED_ID") echo /unlabelled;;
                *) exit 1;;
            esac
            ;;
        *State.Running*)
            if [[ "$CASE" == state_error ]]; then exit 1; fi
            if [[ -f "$TEST_STOPPED" || "$CASE" == stopped ]]; then echo false; else echo true; fi
            ;;
        *) exit 91;;
    esac
    ;;
stop)
    [[ "$*" == "stop --time 10 $EXPECTED_STOP" ]]
    printf '%s\\n' "$4" > "$TEST_STOPPED"
    ;;
*) exit 92;;
esac
"""

MOCKS = {
    "podman": PODMAN,
    "flock": """#!/bin/bash
[[ "$CASE" != no_main && ( "$CASE" != busy || "$2" != 9 ) ]]
""",
    "ss": """#!/bin/bash
if [[ "$CASE" != no_panel && "$CASE" != no_main ]]; then
    echo 'LISTEN 0 5 127.0.0.1:8765 *:* users:(("python",pid=1234,fd=9))'
fi
""",
    "grep": """#!/bin/bash
[[ "$CASE" != foreign_listener && "$*" == "-Fq libpod-$MAIN_ID.scope/ /proc/1234/cgroup" ]]
""",
    "cat": """#!/bin/bash
if [[ "$CASE" == foreign_listener && "$*" == /proc/1234/cgroup ]]; then
    printf '0::/user.slice/libpod-%s.scope/container\n' "$OTHER_ID"
else
    exec /bin/cat "$@"
fi
""",
    "curl": """#!/bin/bash
[[ "$CASE" != no_main ]] || exit 94
cat "$TEST_STATE"
""",
    "python3": """#!/bin/bash
exec "$TEST_PYTHON" "$@"
""",
}


@unittest.skipUnless(BASH, "bash is required")
class RobotContainerServiceTests(unittest.TestCase):
    def bash_path(self, path):
        if os.name != "nt":
            return str(path)
        return subprocess.check_output(
            [BASH, "-c", 'cygpath -u "$1"', "test", str(path)], text=True
        ).strip()

    def setUp(self):
        area = tempfile.TemporaryDirectory()
        self.addCleanup(area.cleanup)
        root = Path(area.name)
        (root / "logs").mkdir()
        (root / "container").mkdir()
        (root / "container" / "run.sh").write_text(
            'printf started > "$TEST_STARTED"\n', encoding="utf-8", newline="\n")
        mock_bin = root / "bin"
        mock_bin.mkdir()
        for name, script in MOCKS.items():
            path = mock_bin / name
            path.write_text(script, encoding="utf-8", newline="\n")
            path.chmod(0o755)

        self.inspect = root / "inspect.json"
        self.state = root / "state.json"
        self.stopped = root / "stopped"
        self.started = root / "started"
        root_path = self.bash_path(root)
        self.env = dict(
            os.environ,
            TEST_ROOT=root_path,
            TEST_BIN=root_path + "/bin",
            TEST_INSPECT=root_path + "/inspect.json",
            TEST_STATE=root_path + "/state.json",
            TEST_STOPPED=root_path + "/stopped",
            TEST_STARTED=root_path + "/started",
            TEST_PYTHON=self.bash_path(Path(sys.executable)),
            MAIN_ID=MAIN_ID,
            OWN_ID=OWN_ID,
            OTHER_ID=OTHER_ID,
            UNLABELLED_ID=UNLABELLED_ID,
            PYTHONIOENCODING="utf-8",
        )
        script = root / "service.sh"
        source = SERVICE.read_text(encoding="utf-8")
        script.write_text(
            source.replace("root=/home/agi/xlq-dev", "root=" + shlex.quote(root_path)),
            encoding="utf-8", newline="\n",
        )
        self.script = root_path + "/service.sh"
        self.write_state()

    def write_state(self, enabled=False):
        self.state.write_text(json.dumps({
            "instance_id": "workbench-panel",
            "backend": "robot",
            "control_owner": None,
            "body_zero": {"active": False},
            "publisher_control": {"teleop_interlock": True, "enabled": enabled, "groups": []},
        }), encoding="utf-8")

    def run_service(self, action, *args, scenario="", expected_stop=OWN_ID):
        instance = "desktop-" + "1" * 32 if action == "panel" else "workbench-panel"
        return subprocess.run(
            [BASH, "-c", 'export PATH="$TEST_BIN:$PATH"; exec bash "$@"', "test",
             self.script, action, "8765", instance, *args],
            env=dict(self.env, CASE=scenario, EXPECTED_STOP=expected_stop),
            input="", capture_output=True, encoding="utf-8", timeout=20,
        )

    def test_panel_reports_healthy_foreign_listener_before_starting_main(self):
        result = self.run_service("panel", scenario="foreign_listener")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("X2_PANEL_CONNECT_BLOCKED 机载 8765 被 cqx-dev 占用", result.stderr)
        self.assertNotIn("X2_DESKTOP_PANEL_READY", result.stdout)
        self.assertFalse(self.started.exists())

    def test_panel_reuses_only_its_healthy_listener(self):
        result = self.run_service("panel")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("X2_DESKTOP_PANEL_READY", result.stdout)
        self.assertFalse(self.started.exists())

    def test_list_returns_visible_running_containers_with_ownership(self):
        self.inspect.write_text(json.dumps([
            {"Id": MAIN_ID, "Name": "/x2-xlq-dev", "State": {"Running": True},
             "Config": {"Labels": {"dev.owner": "xlq"}}, "ImageName": "localhost/x2-xlq-dev:current"},
            {"Id": OWN_ID, "Name": "/xlq-compute", "State": {"Running": True},
             "Config": {"Labels": None, "Image": "localhost/xlq-compute"}},
            {"Id": OTHER_ID, "Name": "/cqx-dev", "State": {"Running": True},
             "Config": {"Labels": {"dev.owner": "cqx"}}},
            {"Id": "e" * 64, "Name": "/stopped-during-inspect", "State": {"Running": False}},
        ]), encoding="utf-8")
        result = self.run_service("list-containers")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue(result.stdout.startswith("X2_CONTAINERS "))
        self.assertEqual(json.loads(result.stdout.removeprefix("X2_CONTAINERS ")), [
            {"id": OTHER_ID, "name": "cqx-dev", "image": "", "owner": "cqx"},
            {"id": MAIN_ID, "name": "x2-xlq-dev", "image": "localhost/x2-xlq-dev:current", "owner": "xlq"},
            {"id": OWN_ID, "name": "xlq-compute", "image": "localhost/xlq-compute", "owner": ""},
        ])
        self.assertFalse(self.stopped.exists())
        empty = self.run_service("list-containers", scenario="empty")
        self.assertEqual(empty.returncode, 0, empty.stderr)
        self.assertEqual(empty.stdout.strip(), "X2_CONTAINERS []")

    def test_stops_secondary_when_publishing_or_main_is_unavailable(self):
        self.write_state(enabled=True)
        for scenario in ("", "no_main"):
            with self.subTest(scenario=scenario):
                self.stopped.unlink(missing_ok=True)
                result = self.run_service("stop-container", OTHER_ID, "cqx-dev", scenario=scenario,
                                          expected_stop=OTHER_ID)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertEqual(self.stopped.read_text(encoding="utf-8").strip(), OTHER_ID)

    def test_stops_primary_by_exact_selection(self):
        result = self.run_service("stop-container", MAIN_ID, "x2-xlq-dev", expected_stop=MAIN_ID)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.stopped.read_text(encoding="utf-8").strip(), MAIN_ID)

    def test_selected_target_can_have_any_label(self):
        for identifier, name in ((OTHER_ID, "cqx-dev"), (UNLABELLED_ID, "unlabelled")):
            with self.subTest(name=name):
                self.stopped.unlink(missing_ok=True)
                result = self.run_service("stop-container", identifier, name, expected_stop=identifier)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertEqual(self.stopped.read_text(encoding="utf-8").strip(), identifier)

    def test_rejects_stale_selection(self):
        for identifier, name, scenario in (
            (OWN_ID, "x2-xlq-dev", ""),
            (OWN_ID, "xlq-compute", "missing_container"),
            (OWN_ID, "xlq-compute", "state_error"),
        ):
            with self.subTest(name=name, scenario=scenario):
                result = self.run_service("stop-container", identifier, name, scenario=scenario)
                self.assertNotEqual(result.returncode, 0, result.stderr)
                self.assertFalse(self.stopped.exists())

    def test_keeps_existing_listener_publish_and_lock_checks(self):
        for scenario in ("wrong_panel_owner", "foreign_listener", "no_panel", "busy"):
            with self.subTest(scenario=scenario):
                result = self.run_service("stop-container", MAIN_ID, "x2-xlq-dev", scenario=scenario,
                                          expected_stop=MAIN_ID)
                self.assertNotEqual(result.returncode, 0, result.stderr)
                self.assertFalse(self.stopped.exists())
        self.write_state(enabled=True)
        for target in ((), (MAIN_ID, "x2-xlq-dev")):
            with self.subTest(target=target):
                result = self.run_service("stop-container", *target, expected_stop=MAIN_ID)
                self.assertNotEqual(result.returncode, 0, result.stderr)
                self.assertFalse(self.stopped.exists())


if __name__ == "__main__":
    unittest.main()

