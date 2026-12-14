"""Read a local LeRobot v3 episode and prepare a WebView-only X2 replay."""
import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import re
import string
import subprocess
import sys
import xml.etree.ElementTree as ET

import imageio_ffmpeg
import mujoco
import numpy as np
import pyarrow.dataset as arrow
import pyarrow.parquet as parquet

DESKTOP = Path(__file__).resolve().parent
MODEL = DESKTOP.parent / "x2_ultra_connector_real/models/x2_ultra_simple_collision.urdf"
ARM_JOINTS = [
    f"{side}_{joint}_joint"
    for side in ("left", "right")
    for joint in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_yaw", "wrist_pitch", "wrist_roll")
]
DATA_TEMPLATE = "data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet"
VIDEO_TEMPLATE = "videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mp4"


def scoped(root, relative):
    path = (root / relative).resolve()
    if not path.is_relative_to(root):
        raise ValueError("数据集索引引用了目录之外的文件。")
    return path


def shard_path(root, template, values):
    # LeRobot uses plain placeholders with integer padding. Do not evaluate
    # attribute lookups or other formatting operations from a dataset file.
    formatter = string.Formatter()
    for _, key, spec, conversion in formatter.parse(template):
        if key is not None and (key not in values or conversion or spec not in ("", "03d", "04d", "05d", "06d")):
            raise ValueError("不支持的数据集文件路径格式。")
    return scoped(root, template.format(**values))


def load_dataset(folder):
    root = folder.resolve()
    if not scoped(root, "meta/info.json").is_file():
        children = [path for path in root.iterdir() if path.is_dir() and path.resolve().is_relative_to(root)
                    and scoped(path.resolve(), "meta/info.json").is_file()]
        if len(children) == 1:
            root = children[0].resolve()
    info = json.loads(scoped(root, "meta/info.json").read_text(encoding="utf-8"))
    if not str(info.get("codebase_version", "")).lstrip("v").startswith("3."):
        raise ValueError("请选择 LeRobot v3 数据集目录。")
    shards = sorted(scoped(root, "meta/episodes").glob("chunk-*/file-*.parquet"))
    rows = [row for path in shards for row in parquet.read_table(scoped(root, path)).to_pylist()]
    episodes = {row["episode_index"]: row for row in rows}
    if not episodes or len(rows) != len(episodes):
        raise ValueError("数据集没有可用的分段索引，或索引重复。")
    return root, info, episodes


@dataclass(frozen=True)
class Camera:
    name: str
    source: Path
    start: float
    duration: float
    by_index: bool
    exact_count: bool


def cameras_for(root, info, row, fps, frame_count, first_timestamp, timeline_duration):
    for key, feature in info.get("features", {}).items():
        if feature.get("dtype") != "video":
            continue
        label = key.removeprefix("observation.images.").removeprefix("observation.image.")
        # Workbench fallback exports use video_<label>_* and official v3
        # uses videos/<feature key>/* offsets into shared shards.
        official = f"videos/{key}/"
        local = f"video_{label}_"
        official_index = row.get(official + "chunk_index")
        local_index = row.get(local + "chunk_index")
        if official_index is not None and official_index >= 0:
            prefix, video_key, by_index = official, key, False
        elif local_index is not None and local_index >= 0:
            prefix, video_key, by_index = local, label, True
        else:
            continue
        raw_fps = feature.get("info", {}).get("video.fps", fps)
        video_fps = float(raw_fps or fps)
        if not math.isfinite(video_fps) or video_fps <= 0:
            raise ValueError("相机帧率无效。")
        source = shard_path(root, info.get("video_path") or VIDEO_TEMPLATE, dict(
            video_key=video_key, chunk_index=row[prefix + "chunk_index"], file_index=row[prefix + "file_index"]))
        if by_index:
            begin = row[prefix + "from_index"]
            end = row[prefix + "to_index"]
            start = begin / video_fps
            duration = (end - begin) / video_fps
            exact_count = (end - begin) == frame_count
        else:
            start = float(row[prefix + "from_timestamp"]) + first_timestamp
            duration = float(row.get(prefix + "to_timestamp", start + timeline_duration)) - start
            exact_count = True
        if math.isfinite(start) and math.isfinite(duration) and start >= 0 and duration > 0:
            yield Camera(label, source, start, duration, by_index, exact_count)


AUX_SIGNAL = re.compile(r"(?:^|[._/])(?:efforts?|torques?|forces?|wrenches|wrench|ft|fext)(?:$|[._/])")
CAMERA_ORDER = {"head_front": 0, "left_wrist": 1, "right_wrist": 2}


def is_aux_signal(name):
    return bool(AUX_SIGNAL.search(name.lower()))


def position_name(name):
    return name.removesuffix(".pos").removesuffix(".position")


def series(rows, feature, info):
    arrays = [row[feature] for row in rows]
    values = np.asarray(arrays, dtype=np.float64)
    if values.ndim != 2 or not np.isfinite(values).all():
        raise ValueError("关节数据维度不一致或包含无效数值。")
    names = info.get("features", {}).get(feature, {}).get("names")
    if not isinstance(names, list) or len(names) != values.shape[1] or not all(isinstance(n, str) for n in names):
        names = [f"分量 {i + 1}" for i in range(values.shape[1])]
    return names, values


def auxiliary_track(rows, feature, info):
    samples = [row[feature] for row in rows]
    first = next((sample for sample in samples if sample is not None), None)
    if first is None:
        return None
    if isinstance(first, dict):
        names = list(first)
        samples = [[sample.get(name) for name in names] if sample is not None else [None] * len(names)
                   for sample in samples]
    else:
        dim = len(first) if isinstance(first, (list, tuple)) else 1
        samples = [([None] * dim if sample is None else sample if isinstance(sample, (list, tuple)) else [sample])
                   for sample in samples]
        names = info.get("features", {}).get(feature, {}).get("names")
        if not isinstance(names, list) or len(names) != dim or not all(isinstance(n, str) for n in names):
            names = [f"分量 {i + 1}" for i in range(dim)] if dim > 1 else [feature.split(".")[-1]]
    try:
        values = np.asarray(samples, dtype=np.float64)
    except (ValueError, TypeError):
        return None
    if values.ndim != 2 or not np.isfinite(values).any():
        return None
    # Preserve unavailable samples as gaps rather than manufacturing zero values.
    values = [[round(float(v), 6) if math.isfinite(v) else None for v in row] for row in values]
    return dict(label=feature, names=names, values=values)


def x2_model():
    robot = ET.parse(MODEL).getroot()
    for link in robot.findall("link"):
        for item in list(link):
            if item.tag in ("visual", "collision"):
                link.remove(item)
    return mujoco.MjModel.from_xml_string(ET.tostring(robot, encoding="unicode"))


def arm_points(model, names, values):
    cleaned = [position_name(name) for name in names]
    if any(cleaned.count(name) != 1 for name in ARM_JOINTS):
        return None
    columns = [cleaned.index(name) for name in ARM_JOINTS]
    ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name) for name in ARM_JOINTS]
    if min(ids) < 0:
        raise ValueError("本机 X2 模型缺少双臂关节。")
    addresses = model.jnt_qposadr[ids]
    tips = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, side + "_wrist_roll_link") for side in ("left", "right")]
    if min(tips) < 0:
        raise ValueError("本机 X2 模型缺少腕部连杆。")
    data = mujoco.MjData(model)
    points = []
    for row in values[:, columns]:
        data.qpos[addresses] = row
        mujoco.mj_kinematics(model, data)
        # Include the wrist frame direction so wrist roll changes the drawing.
        tool = data.xpos[tips] + data.xmat[tips].reshape(2, 3, 3)[:, :, 0] * .09
        roll = tool + data.xmat[tips].reshape(2, 3, 3)[:, :, 1] * .045
        points.append(np.round(np.vstack((data.xanchor[ids], tool, roll)), 4).tolist())
    return points


def transcode(camera, path, timeline_duration):
    duration = min(timeline_duration, camera.duration)
    completed = subprocess.run([
        imageio_ffmpeg.get_ffmpeg_exe(), "-hide_banner", "-loglevel", "error", "-nostdin", "-y",
        "-protocol_whitelist", "file", "-ss", f"{camera.start:.9f}", "-i", str(camera.source),
        "-t", f"{duration:.9f}", "-map", "0:v:0", "-an", "-sn", "-dn", "-map_metadata", "-1",
        "-vf", "scale=w='min(960,iw)':h=-2", "-c:v", "libx264", "-preset", "veryfast", "-crf", "22",
        "-pix_fmt", "yuv420p", "-movflags", "+faststart", "-threads", "2", str(path),
    ], capture_output=True, text=True, encoding="utf-8", errors="replace")
    if completed.returncode or not path.is_file() or path.stat().st_size == 0:
        raise ValueError(completed.stderr.strip()[-300:] or "相机片段生成失败。")
    return duration


def prepare_episode(root, info, row, output):
    fps = float(info["fps"])
    if not math.isfinite(fps) or fps <= 0:
        raise ValueError("数据集帧率无效。")
    path = shard_path(root, info.get("data_path") or DATA_TEMPLATE, dict(
        chunk_index=row.get("data/chunk_index", row.get("data_chunk_index")),
        file_index=row.get("data/file_index", row.get("data_file_index")),
    ))
    dataset = arrow.dataset(path, format="parquet")
    base_columns = {"timestamp", "episode_index", "frame_index", "action", "observation.state"}
    columns = [name for name in dataset.schema.names if name in base_columns or is_aux_signal(name)]
    if not {"timestamp", "episode_index"}.issubset(columns):
        raise ValueError("数据分片缺少时间戳或分段索引。")
    table = dataset.to_table(columns=columns, filter=arrow.field("episode_index") == row["episode_index"])
    if not table.num_rows or table.num_rows != int(row["length"]):
        raise ValueError("分段索引和数据帧数不一致。")
    if "frame_index" in columns:
        table = table.sort_by("frame_index")
    rows = table.to_pylist()
    stamps = np.asarray([item["timestamp"] for item in rows], dtype=np.float64).reshape(len(rows), -1)
    if stamps.shape[1] != 1 or not np.isfinite(stamps).all() or np.any(np.diff(stamps[:, 0]) < 0):
        raise ValueError("采集时间戳无效或逆序。")
    raw = stamps[:, 0]
    times = raw - raw[0]
    warnings = []
    if np.any(np.diff(times) == 0):
        warnings.append("部分时间戳重复，动作时间轴采用数据集帧率。")
        times = np.arange(len(rows)) / fps
    timing = sorted(cameras_for(root, info, row, fps, len(rows), raw[0], times[-1] + 1 / fps),
                    key=lambda camera: (CAMERA_ORDER.get(camera.name, 3), camera.name))
    if timing and all(camera.by_index for camera in timing):
        times = np.arange(len(rows)) / fps
    duration = float(times[-1] + 1 / fps)
    model = None
    tracks = {}
    for feature, label in (("action", "指令"), ("observation.state", "实测")):
        if feature not in columns:
            continue
        names, values = series(rows, feature, info)
        if model is None and set(ARM_JOINTS).issubset(map(position_name, names)):
            model = x2_model()
        points = arm_points(model, names, values) if model is not None else None
        tracks[feature] = dict(label=label, names=names, values=np.round(values, 6).tolist(), points=points)
    for feature in columns:
        if feature in base_columns:
            continue
        track = auxiliary_track(rows, feature, info)
        if track is not None:
            tracks[feature] = track
    if not tracks and not timing:
        raise ValueError("这段没有可回放的动作或视频。")
    video = []
    for index, camera in enumerate(timing):
        if not camera.source.is_file():
            warnings.append(camera.name + " 的本地视频文件缺失。")
            continue
        if not camera.exact_count:
            warnings.append(camera.name + " 的视频帧数与动作帧数不同，只能按时间对照。")
        print(f"正在准备视频 {camera.name}…", flush=True)
        file = f"camera-{index}.mp4"
        try:
            stop = transcode(camera, output / file, duration)
        except ValueError as error:
            warnings.append(camera.name + " 无法读取：" + str(error))
            continue
        video.append(dict(name=camera.name, file=file, duration=stop))
    if not tracks and not video:
        raise ValueError("没有成功加载任何可回放的动作或视频。")
    return dict(episode=row["episode_index"], fps=fps, duration=duration, times=times.tolist(),
                recorded_times=raw.tolist(), tracks=tracks, cameras=video, warnings=warnings)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=("catalog", "episode"))
    parser.add_argument("dataset", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("episode", type=int, nargs="?")
    args = parser.parse_args()
    root, info, episodes = load_dataset(args.dataset)
    if args.mode == "catalog":
        result = dict(name=root.name, root=str(root), episodes=[dict(index=i, frames=episodes[i]["length"]) for i in sorted(episodes)])
        file = args.output / "catalog.json"
    else:
        print("正在读取动作和实测关节数据…", flush=True)
        result = prepare_episode(root, info, episodes[args.episode], args.output)
        file = args.output / "episode.json"
    file.write_text(json.dumps(result, ensure_ascii=False, allow_nan=False, separators=(",", ":")), encoding="utf-8")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, TypeError) as error:
        sys.exit("回放准备失败：" + str(error))
