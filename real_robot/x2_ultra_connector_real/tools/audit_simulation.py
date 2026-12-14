"""Check saved trajectories independently; correct legacy render time headers.

No physics rerun. The .npz data and per-case metrics are never modified.
"""
import argparse
import json
from pathlib import Path
import sys

import cv2
import numpy as np
from PIL import Image, ImageSequence
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from x2_kinematics import ArmKinematics


def audit(folder):
    summary = json.loads((folder/"summary.json").read_text(encoding="utf-8"))
    checks = []
    for result in summary["cases"]:
        with np.load(folder/(result["case"]+".npz")) as data:
            for key in data.files:
                if not np.isfinite(data[key]).all():
                    raise AssertionError("Nonfinite saved data: "+key)
            np.testing.assert_allclose(np.diff(data["time"]), .001, atol=1e-12, rtol=0)
            pos = np.linalg.norm(data["target"][:, :, :3, 3]-data["actual"][:, :, :3, 3], axis=2)
            angles = []
            max_fk_error = 0.
            for i, side in enumerate(("left", "right")):
                relative = data["target"][:, i, :3, :3] @ data["actual"][:, i, :3, :3].transpose(0, 2, 1)
                angles.append(np.linalg.norm(Rotation.from_matrix(relative).as_rotvec(), axis=1))
                arm = ArmKinematics(ROOT/"models/x2_ultra.urdf", side)
                for k in np.linspace(0, len(pos)-1, 25, dtype=int):
                    fk = arm.fk(data["q"][k, i*7:(i+1)*7])
                    max_fk_error = max(max_fk_error, np.max(np.abs(fk-data["actual"][k, i])))
            angles = np.array(angles).T
            np.testing.assert_allclose(pos, data["position_error"], atol=1e-12, rtol=0)
            np.testing.assert_allclose(angles, data["angle_error"], atol=1e-12, rtol=0)
            np.testing.assert_allclose(pos.max(axis=0)*1000, result["maximum_position_error_mm"], atol=1e-10, rtol=0)
            np.testing.assert_allclose(np.degrees(angles.max(axis=0)), result["maximum_orientation_error_deg"], atol=1e-10, rtol=0)
            if max_fk_error > 1e-10 or np.any(data["contact_count"]):
                raise AssertionError("Saved pose or collision audit failed")
            checks.append(dict(case=result["case"], samples=len(pos), simulation_duration_s=float(data["time"][-1]),
                               sampled_fk_matrix_max_error=float(max_fk_error),
                               max_servo_joint_tracking_difference_rad=float(np.max(np.abs(data["q"]-data["qref"]))),
                               passed=True))
    media = {}
    video = folder/"cartesian_tracking.mp4"
    if video.exists():
        cap = cv2.VideoCapture(str(video))
        if not cap.isOpened():
            raise RuntimeError("Unable to decode simulation video")
        fps = cap.get(cv2.CAP_PROP_FPS)
        count = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        if fps == 20.:
            # Original recording sampled at 10 Hz; repair playback rate only.
            size = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
            corrected = folder/"cartesian_tracking_corrected.mp4"
            writer = cv2.VideoWriter(str(corrected), cv2.VideoWriter_fourcc(*"mp4v"), 10., size)
            if not writer.isOpened():
                raise RuntimeError("Unable to create corrected video")
            decoded = 0
            while True:
                ok, frame = cap.read()
                if not ok:
                    break
                writer.write(frame)
                decoded += 1
            writer.release()
            cap.release()
            if decoded != count:
                raise AssertionError("Video decode frame count mismatch")
            video.rename(folder/"cartesian_tracking_initial_20fps.mp4")
            corrected.rename(video)
        else:
            cap.release()
        cap = cv2.VideoCapture(str(video))
        output_fps = cap.get(cv2.CAP_PROP_FPS)
        output_count = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        cap.release()
        expected = sum(row["simulation_duration_s"] for row in checks)
        if output_fps != 10. or output_count != count or abs(output_count/output_fps-expected) > .11:
            raise AssertionError("Playback timeline does not match simulation")
        media["video"] = dict(fps=output_fps, frames=output_count, duration_s=output_count/output_fps,
                              original_fps=fps, playback="real time", path=str(video))
    gif = folder/"simulation_preview.gif"
    if gif.exists():
        with Image.open(gif) as image:
            old_duration = image.info.get("duration")
            frames = [frame.convert("RGB") for frame in ImageSequence.Iterator(image)]
        if old_duration == 200:
            gif.rename(folder/"simulation_preview_initial_200ms.gif")
            frames[0].save(gif, save_all=True, append_images=frames[1:], duration=400, loop=0, optimize=False)
        with Image.open(gif) as image:
            media["gif"] = dict(frames=image.n_frames, duration_per_frame_ms=image.info.get("duration"))
    report = dict(success=True, checked_cases=checks, media=media, raw_physics_logs_modified=False,
                  robot_commands_sent=False, note="Original render rate mismatch, if present, is repaired without rerunning physics")
    (folder/"artifact_audit.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--folder", type=Path, default=ROOT/"reports/cartesian_simulation")
    args = parser.parse_args()
    print(json.dumps(audit(args.folder.resolve()), ensure_ascii=False, indent=2))
