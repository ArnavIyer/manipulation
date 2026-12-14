#!/usr/bin/env python3
"""Convert episodic Piper + GELLO + dual Orbbec recordings to LeRobotDataset v3."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
from pathlib import Path
import shutil
from typing import Any

import cv2
from lerobot.datasets.lerobot_dataset import LeRobotDataset
import numpy as np

DEFAULT_REPO_ID = "local/piper_tabletop"
DEFAULT_FPS = 15
DEFAULT_WIDTH = 320
DEFAULT_HEIGHT = 200
DEFAULT_CONTEXT_SERIAL = "CV2L7610012F"
DEFAULT_WRIST_SERIAL = "CV2L7610005W"
DEFAULT_TASK = "Place the sockball into the bowl"
DEFAULT_UNITS = "rad_m"
DEFAULT_VCODEC = "libx264"
DEFAULT_MAX_SYNC_GAP_MS = 150.0

VCODEC_ALIASES = {
    "libx264": "h264",
}

JOINT_AND_GRIPPER_NAMES = ["j1", "j2", "j3", "j4", "j5", "j6", "gripper"]


@dataclass(frozen=True)
class EpisodePlan:
    """Validated alignment plan and metadata for a single episode."""

    episode_dir: Path
    episode_name: str
    task: str
    context_serial: str
    wrist_serial: str
    context_video_path: Path
    wrist_video_path: Path
    grid_ts_ns: np.ndarray
    context_video_frames: np.ndarray
    wrist_video_frames: np.ndarray
    states: np.ndarray
    actions: np.ndarray
    max_ctx_sync_ms: float
    max_wrist_sync_ms: float
    max_teleop_sync_ms: float
    mean_ctx_sync_ms: float
    mean_wrist_sync_ms: float
    mean_teleop_sync_ms: float
    total_teleop_rows: int
    kept_teleop_rows: int


def _episode_sort_key(path: Path) -> tuple[int, str]:
    suffix = path.name.removeprefix("episode_")
    return (int(suffix), path.name) if suffix.isdigit() else (2**31 - 1, path.name)


def discover_episodes(input_dir: Path) -> list[Path]:
    """Return sorted `episode_*` directories under `input_dir`."""
    if not input_dir.is_dir():
        raise FileNotFoundError(f"Input directory does not exist: {input_dir}")
    episodes = sorted(
        (p for p in input_dir.iterdir() if p.is_dir() and p.name.startswith("episode_")),
        key=_episode_sort_key,
    )
    if not episodes:
        raise FileNotFoundError(f"No episode_* directories found in: {input_dir}")
    return episodes


def load_json_optional(path: Path) -> dict[str, Any]:
    """Load a JSON object if `path` exists, otherwise return an empty dict."""
    if not path.is_file():
        return {}
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"Expected JSON object in {path}, got {type(data).__name__}")
    return data


def _extract_serial_from_entry(entry: Any) -> str | None:
    if isinstance(entry, str) and entry:
        return entry
    if isinstance(entry, dict):
        for key in ("serial", "serial_number", "id"):
            val = entry.get(key)
            if isinstance(val, str) and val:
                return val
    return None


def _serials_from_cameras_field(cameras: Any) -> tuple[str | None, str | None]:
    ctx_serial: str | None = None
    wrist_serial: str | None = None
    if isinstance(cameras, dict):
        ctx_serial = _extract_serial_from_entry(cameras.get("context"))
        wrist_serial = _extract_serial_from_entry(cameras.get("wrist"))
        return ctx_serial, wrist_serial
    if isinstance(cameras, list):
        for item in cameras:
            if not isinstance(item, dict):
                continue
            role = str(item.get("role") or item.get("name") or item.get("camera") or "").lower()
            serial = _extract_serial_from_entry(item)
            if role == "context" and serial:
                ctx_serial = serial
            elif role == "wrist" and serial:
                wrist_serial = serial
        if ctx_serial is None and wrist_serial is None and len(cameras) == 2:
            if all(isinstance(x, str) and x for x in cameras):
                return cameras[0], cameras[1]
    return ctx_serial, wrist_serial


def resolve_camera_serials(
    episode_meta: dict[str, Any],
    session_meta: dict[str, Any],
    cli_context_serial: str | None,
    cli_wrist_serial: str | None,
) -> tuple[str, str]:
    """Resolve context and wrist camera serials with CLI override over metadata."""
    ep_ctx, ep_wrist = _serials_from_cameras_field(episode_meta.get("cameras"))
    sess_ctx, sess_wrist = _serials_from_cameras_field(session_meta.get("cameras"))
    context_serial = cli_context_serial or ep_ctx or sess_ctx or DEFAULT_CONTEXT_SERIAL
    wrist_serial = cli_wrist_serial or ep_wrist or sess_wrist or DEFAULT_WRIST_SERIAL
    return context_serial, wrist_serial


def resolve_task(episode_meta: dict[str, Any], fallback_task: str) -> str:
    """Return task description from `episode_meta['task']` if present, else fallback."""
    task = episode_meta.get("task")
    if isinstance(task, str) and task.strip():
        return task.strip()
    return fallback_task


def load_camera_frames(frames_path: Path) -> tuple[np.ndarray, np.ndarray]:
    """Parse `{serial}_frames.jsonl` into sorted `(host_mono_ns, video_frame)` arrays."""
    if not frames_path.is_file():
        raise FileNotFoundError(f"Camera frames file not found: {frames_path}")
    timestamps: list[int] = []
    video_frames: list[int] = []
    with frames_path.open("r", encoding="utf-8") as handle:
        for line_num, raw in enumerate(handle, start=1):
            line = raw.strip()
            if not line:
                continue
            row = json.loads(line)
            if "host_mono_ns" not in row or "video_frame" not in row:
                raise ValueError(f"Missing required camera fields in {frames_path}:{line_num}")
            timestamps.append(int(row["host_mono_ns"]))
            video_frames.append(int(row["video_frame"]))
    if not timestamps:
        raise ValueError(f"No camera frame records found in {frames_path}")
    ts_arr = np.asarray(timestamps, dtype=np.int64)
    vf_arr = np.asarray(video_frames, dtype=np.int64)
    if np.any(np.diff(ts_arr) < 0):
        order = np.argsort(ts_arr, kind="mergesort")
        ts_arr = ts_arr[order]
        vf_arr = vf_arr[order]
    return ts_arr, vf_arr


def _pack_vector(joints: list[float], gripper: float, units: str) -> np.ndarray:
    if len(joints) != 6:
        raise ValueError(f"Expected 6 joint values, got {len(joints)}")
    joint_arr = np.asarray(joints, dtype=np.float64)
    gripper_val = float(gripper)
    if units == "rad_m":
        joint_arr = np.deg2rad(joint_arr)
        gripper_val /= 1000.0
    elif units != "deg_mm":
        raise ValueError(f"Unsupported units '{units}'; expected 'rad_m' or 'deg_mm'")
    vec = np.empty(7, dtype=np.float32)
    vec[:6] = joint_arr.astype(np.float32)
    vec[6] = np.float32(gripper_val)
    return vec


def load_teleop_samples(
    teleop_path: Path,
    units: str,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, int]:
    """Parse `teleoperation.jsonl`, filter rejoin/null rows, and convert units."""
    if not teleop_path.is_file():
        raise FileNotFoundError(f"Teleoperation log not found: {teleop_path}")
    timestamps: list[int] = []
    states: list[np.ndarray] = []
    actions: list[np.ndarray] = []
    total_rows = 0
    with teleop_path.open("r", encoding="utf-8") as handle:
        for line_num, raw in enumerate(handle, start=1):
            line = raw.strip()
            if not line:
                continue
            total_rows += 1
            row = json.loads(line)
            if row.get("phase") == "reference_rejoin":
                continue
            gripper_meas = row.get("gripper_measured_mm")
            gripper_tgt = row.get("gripper_target_mm")
            if gripper_meas is None or gripper_tgt is None:
                continue
            if "host_mono_ns" not in row or "q_deg" not in row or "command_deg" not in row:
                raise ValueError(f"Missing required teleop fields in {teleop_path}:{line_num}")
            timestamps.append(int(row["host_mono_ns"]))
            states.append(_pack_vector(row["q_deg"], gripper_meas, units))
            actions.append(_pack_vector(row["command_deg"], gripper_tgt, units))
    if not timestamps:
        raise ValueError(f"No valid teleoperation records left after filtering in {teleop_path}")
    ts_arr = np.asarray(timestamps, dtype=np.int64)
    state_arr = np.stack(states, axis=0)
    action_arr = np.stack(actions, axis=0)
    if np.any(np.diff(ts_arr) < 0):
        order = np.argsort(ts_arr, kind="mergesort")
        ts_arr = ts_arr[order]
        state_arr = state_arr[order]
        action_arr = action_arr[order]
    return ts_arr, state_arr, action_arr, total_rows


def find_nearest_indices(
    source_ts: np.ndarray,
    query_ts: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """Find nearest-neighbor indices and absolute nanosecond deltas via `np.searchsorted`."""
    idx_right = np.clip(np.searchsorted(source_ts, query_ts, side="left"), 0, len(source_ts) - 1)
    idx_left = np.clip(idx_right - 1, 0, len(source_ts) - 1)
    dist_right = np.abs(source_ts[idx_right] - query_ts)
    dist_left = np.abs(source_ts[idx_left] - query_ts)
    use_left = dist_left <= dist_right
    nearest_idx = np.where(use_left, idx_left, idx_right)
    deltas_ns = np.minimum(dist_left, dist_right)
    return nearest_idx, deltas_ns


def _validate_sync_deltas(
    episode_name: str,
    stream_name: str,
    deltas_ns: np.ndarray,
    max_sync_gap_ms: float,
) -> tuple[float, float]:
    deltas_ms = deltas_ns.astype(np.float64) / 1_000_000.0
    max_ms = float(np.max(deltas_ms))
    mean_ms = float(np.mean(deltas_ms))
    if max_ms > max_sync_gap_ms:
        raise ValueError(
            f"{episode_name} ({stream_name}) max sync gap {max_ms:.2f} ms "
            f"exceeds --max-sync-gap-ms={max_sync_gap_ms:.2f} ms"
        )
    return max_ms, mean_ms


def plan_episode(
    episode_dir: Path,
    session_meta: dict[str, Any],
    fps: int,
    units: str,
    max_sync_gap_ms: float,
    cli_context_serial: str | None,
    cli_wrist_serial: str | None,
    fallback_task: str,
) -> EpisodePlan:
    """Load metadata and streams for one episode and compute validated timestamp alignment."""
    episode_meta = load_json_optional(episode_dir / "episode_meta.json")
    ctx_serial, wrist_serial = resolve_camera_serials(
        episode_meta, session_meta, cli_context_serial, cli_wrist_serial
    )
    task = resolve_task(episode_meta, fallback_task)

    ctx_video_path = episode_dir / f"{ctx_serial}_rgb.avi"
    wrist_video_path = episode_dir / f"{wrist_serial}_rgb.avi"
    for video_path in (ctx_video_path, wrist_video_path):
        if not video_path.is_file():
            raise FileNotFoundError(f"Video file not found: {video_path}")

    ctx_ts, ctx_vf = load_camera_frames(episode_dir / f"{ctx_serial}_frames.jsonl")
    wrist_ts, wrist_vf = load_camera_frames(episode_dir / f"{wrist_serial}_frames.jsonl")
    teleop_ts, teleop_states, teleop_actions, total_teleop_rows = load_teleop_samples(
        episode_dir / "teleoperation.jsonl", units
    )

    t_start = int(max(ctx_ts[0], wrist_ts[0], teleop_ts[0]))
    t_end = int(min(ctx_ts[-1], wrist_ts[-1], teleop_ts[-1]))
    if t_end < t_start:
        raise ValueError(
            f"{episode_dir.name}: streams do not overlap in time "
            f"(start={t_start}, end={t_end})"
        )

    step_ns = round(1_000_000_000 / fps)
    num_steps = int((t_end - t_start) // step_ns) + 1
    grid_ts = t_start + np.arange(num_steps, dtype=np.int64) * step_ns

    ctx_idx, ctx_deltas = find_nearest_indices(ctx_ts, grid_ts)
    wrist_idx, wrist_deltas = find_nearest_indices(wrist_ts, grid_ts)
    teleop_idx, teleop_deltas = find_nearest_indices(teleop_ts, grid_ts)

    max_ctx_ms, mean_ctx_ms = _validate_sync_deltas(
        episode_dir.name, "context", ctx_deltas, max_sync_gap_ms
    )
    max_wrist_ms, mean_wrist_ms = _validate_sync_deltas(
        episode_dir.name, "wrist", wrist_deltas, max_sync_gap_ms
    )
    max_teleop_ms, mean_teleop_ms = _validate_sync_deltas(
        episode_dir.name, "teleop", teleop_deltas, max_sync_gap_ms
    )

    return EpisodePlan(
        episode_dir=episode_dir,
        episode_name=episode_dir.name,
        task=task,
        context_serial=ctx_serial,
        wrist_serial=wrist_serial,
        context_video_path=ctx_video_path,
        wrist_video_path=wrist_video_path,
        grid_ts_ns=grid_ts,
        context_video_frames=ctx_vf[ctx_idx],
        wrist_video_frames=wrist_vf[wrist_idx],
        states=teleop_states[teleop_idx],
        actions=teleop_actions[teleop_idx],
        max_ctx_sync_ms=max_ctx_ms,
        max_wrist_sync_ms=max_wrist_ms,
        max_teleop_sync_ms=max_teleop_ms,
        mean_ctx_sync_ms=mean_ctx_ms,
        mean_wrist_sync_ms=mean_wrist_ms,
        mean_teleop_sync_ms=mean_teleop_ms,
        total_teleop_rows=total_teleop_rows,
        kept_teleop_rows=len(teleop_ts),
    )


def decode_needed_frames(
    video_path: Path,
    frame_indices: np.ndarray,
    width: int,
    height: int,
) -> dict[int, np.ndarray]:
    """Sequentially decode only the unique `frame_indices` from an AVI into RGB `(H, W, 3)`."""
    needed = sorted({int(i) for i in frame_indices})
    if not needed:
        return {}
    if needed[0] < 0:
        raise ValueError(f"Negative video frame index {needed[0]} in {video_path}")

    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
        raise RuntimeError(f"Failed to open video file: {video_path}")

    needed_set = set(needed)
    max_needed = needed[-1]
    decoded: dict[int, np.ndarray] = {}
    frame_idx = 0
    try:
        while frame_idx <= max_needed:
            ok, bgr = cap.read()
            if not ok:
                break
            if frame_idx in needed_set:
                rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                if rgb.shape[1] != width or rgb.shape[0] != height:
                    rgb = cv2.resize(rgb, (width, height), interpolation=cv2.INTER_AREA)
                decoded[frame_idx] = np.ascontiguousarray(rgb, dtype=np.uint8)
            frame_idx += 1
    finally:
        cap.release()

    missing = [idx for idx in needed if idx not in decoded]
    if missing:
        raise RuntimeError(
            f"Video {video_path} ended at frame {frame_idx}; missing frame indices: {missing[:5]}"
        )
    return decoded


def build_features(height: int, width: int) -> dict[str, dict[str, Any]]:
    """Build the LeRobotDataset feature schema for Piper + dual Orbbec setup."""
    return {
        "observation.images.context": {
            "dtype": "video",
            "shape": (height, width, 3),
            "names": ["height", "width", "channels"],
        },
        "observation.images.wrist": {
            "dtype": "video",
            "shape": (height, width, 3),
            "names": ["height", "width", "channels"],
        },
        "observation.state": {
            "dtype": "float32",
            "shape": (7,),
            "names": JOINT_AND_GRIPPER_NAMES,
        },
        "action": {
            "dtype": "float32",
            "shape": (7,),
            "names": JOINT_AND_GRIPPER_NAMES,
        },
    }


def resolve_vcodec_name(vcodec: str) -> str:
    """Normalize codec aliases (e.g. `libx264` -> `h264`) for lerobot==0.4.4."""
    return VCODEC_ALIASES.get(vcodec, vcodec)


def _write_episode(
    dataset: LeRobotDataset,
    plan: EpisodePlan,
    width: int,
    height: int,
) -> None:
    ctx_images = decode_needed_frames(plan.context_video_path, plan.context_video_frames, width, height)
    wrist_images = decode_needed_frames(plan.wrist_video_path, plan.wrist_video_frames, width, height)

    for step in range(len(plan.grid_ts_ns)):
        dataset.add_frame(
            {
                "task": plan.task,
                "observation.images.context": ctx_images[int(plan.context_video_frames[step])],
                "observation.images.wrist": wrist_images[int(plan.wrist_video_frames[step])],
                "observation.state": plan.states[step],
                "action": plan.actions[step],
            }
        )
    dataset.save_episode()


def _verify_dataset(
    repo_id: str,
    output_dir: Path,
    expected_episodes: int,
    expected_frames: int,
) -> None:
    reloaded = LeRobotDataset(repo_id=repo_id, root=output_dir)
    if reloaded.num_episodes != expected_episodes:
        raise RuntimeError(
            f"Verification failed: expected {expected_episodes} episodes, found {reloaded.num_episodes}"
        )
    if len(reloaded) != expected_frames:
        raise RuntimeError(
            f"Verification failed: expected {expected_frames} frames, found {len(reloaded)}"
        )


def _episode_summary(plan: EpisodePlan, fps: int) -> dict[str, Any]:
    return {
        "episode_name": plan.episode_name,
        "task": plan.task,
        "context_serial": plan.context_serial,
        "wrist_serial": plan.wrist_serial,
        "num_frames": int(len(plan.grid_ts_ns)),
        "duration_s": float(len(plan.grid_ts_ns) / fps),
        "overlap_start_ns": int(plan.grid_ts_ns[0]),
        "overlap_end_ns": int(plan.grid_ts_ns[-1]),
        "max_ctx_sync_ms": plan.max_ctx_sync_ms,
        "max_wrist_sync_ms": plan.max_wrist_sync_ms,
        "max_teleop_sync_ms": plan.max_teleop_sync_ms,
        "mean_ctx_sync_ms": plan.mean_ctx_sync_ms,
        "mean_wrist_sync_ms": plan.mean_wrist_sync_ms,
        "mean_teleop_sync_ms": plan.mean_teleop_sync_ms,
        "total_teleop_rows": plan.total_teleop_rows,
        "kept_teleop_rows": plan.kept_teleop_rows,
    }


def convert_dataset(
    input_dir: Path,
    output_dir: Path,
    *,
    repo_id: str = DEFAULT_REPO_ID,
    fps: int = DEFAULT_FPS,
    width: int = DEFAULT_WIDTH,
    height: int = DEFAULT_HEIGHT,
    context_serial: str | None = None,
    wrist_serial: str | None = None,
    task: str = DEFAULT_TASK,
    units: str = DEFAULT_UNITS,
    vcodec: str = DEFAULT_VCODEC,
    max_sync_gap_ms: float = DEFAULT_MAX_SYNC_GAP_MS,
    overwrite: bool = False,
    push_to_hub: bool = False,
    verify: bool = True,
    report_path: Path | None = None,
) -> dict[str, Any]:
    """Convert all episodes in `input_dir` into a `LeRobotDataset` at `output_dir`."""
    if fps <= 0:
        raise ValueError(f"--fps must be positive, got {fps}")
    if width <= 0 or height <= 0:
        raise ValueError(f"--width and --height must be positive, got {width}x{height}")
    if max_sync_gap_ms < 0:
        raise ValueError(f"--max-sync-gap-ms must be non-negative, got {max_sync_gap_ms}")

    if output_dir.exists() and not overwrite:
        raise FileExistsError(
            f"Output directory already exists: {output_dir} (pass --overwrite to replace)"
        )

    episode_dirs = discover_episodes(input_dir)
    session_meta = load_json_optional(input_dir / "session_meta.json")
    plans = [
        plan_episode(
            ep_dir,
            session_meta=session_meta,
            fps=fps,
            units=units,
            max_sync_gap_ms=max_sync_gap_ms,
            cli_context_serial=context_serial,
            cli_wrist_serial=wrist_serial,
            fallback_task=task,
        )
        for ep_dir in episode_dirs
    ]

    if output_dir.exists() and overwrite:
        shutil.rmtree(output_dir)

    resolved_vcodec = resolve_vcodec_name(vcodec)
    dataset = LeRobotDataset.create(
        repo_id=repo_id,
        fps=fps,
        features=build_features(height=height, width=width),
        root=output_dir,
        robot_type="piper",
        use_videos=True,
        vcodec=resolved_vcodec,
    )
    for plan in plans:
        _write_episode(dataset, plan, width=width, height=height)
    dataset.finalize()

    total_frames = sum(len(p.grid_ts_ns) for p in plans)
    if verify:
        _verify_dataset(
            repo_id=repo_id,
            output_dir=output_dir,
            expected_episodes=len(plans),
            expected_frames=total_frames,
        )
    if push_to_hub:
        dataset.push_to_hub()

    resolved_report_path = report_path or Path(f"{output_dir}.report.json")
    resolved_report_path.parent.mkdir(parents=True, exist_ok=True)
    report = {
        "repo_id": repo_id,
        "input_dir": str(input_dir),
        "output_dir": str(output_dir),
        "fps": fps,
        "width": width,
        "height": height,
        "units": units,
        "vcodec": resolved_vcodec,
        "max_sync_gap_ms": max_sync_gap_ms,
        "num_episodes": len(plans),
        "total_frames": total_frames,
        "verified": verify,
        "episodes": [_episode_summary(p, fps) for p in plans],
    }
    resolved_report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Parse command-line arguments."""
    parser = argparse.ArgumentParser(
        description="Convert Piper + GELLO + dual Orbbec episodic recordings to LeRobotDataset."
    )
    parser.add_argument("--input", required=True, type=Path, help="Episodic recording root directory")
    parser.add_argument("--output-dir", required=True, type=Path, help="Target LeRobotDataset root")
    parser.add_argument("--overwrite", action="store_true", help="Replace --output-dir if it exists")
    parser.add_argument("--repo-id", default=DEFAULT_REPO_ID, help="Hugging Face / local dataset ID")
    parser.add_argument("--fps", type=int, default=DEFAULT_FPS, help="Target dataset FPS")
    parser.add_argument("--width", type=int, default=DEFAULT_WIDTH, help="Target image width")
    parser.add_argument("--height", type=int, default=DEFAULT_HEIGHT, help="Target image height")
    parser.add_argument(
        "--context-serial",
        default=None,
        help=f"Override context camera serial (default from episode_meta.json or {DEFAULT_CONTEXT_SERIAL})",
    )
    parser.add_argument(
        "--wrist-serial",
        default=None,
        help=f"Override wrist camera serial (default from episode_meta.json or {DEFAULT_WRIST_SERIAL})",
    )
    parser.add_argument(
        "--task",
        default=DEFAULT_TASK,
        help="Fallback task description when episode_meta.json lacks 'task'",
    )
    parser.add_argument(
        "--units",
        choices=("rad_m", "deg_mm"),
        default=DEFAULT_UNITS,
        help="State/action units: rad_m (radians, metres) or deg_mm (degrees, mm)",
    )
    parser.add_argument("--vcodec", default=DEFAULT_VCODEC, help="Video codec (e.g. libx264, h264)")
    parser.add_argument(
        "--max-sync-gap-ms",
        type=float,
        default=DEFAULT_MAX_SYNC_GAP_MS,
        help="Maximum allowed nearest-neighbor timestamp delta in milliseconds",
    )
    parser.add_argument("--push-to-hub", action="store_true", help="Push converted dataset to HF Hub")
    parser.add_argument(
        "--verify",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Reload saved dataset after finalize() to verify episode/frame counts",
    )
    parser.add_argument(
        "--report",
        type=Path,
        default=None,
        help="Optional conversion report JSON path (defaults to <output-dir>.report.json)",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    """CLI entry point."""
    args = parse_args(argv)
    report = convert_dataset(
        input_dir=args.input,
        output_dir=args.output_dir,
        repo_id=args.repo_id,
        fps=args.fps,
        width=args.width,
        height=args.height,
        context_serial=args.context_serial,
        wrist_serial=args.wrist_serial,
        task=args.task,
        units=args.units,
        vcodec=args.vcodec,
        max_sync_gap_ms=args.max_sync_gap_ms,
        overwrite=args.overwrite,
        push_to_hub=args.push_to_hub,
        verify=args.verify,
        report_path=args.report,
    )
    print(
        f"Converted {report['num_episodes']} episodes ({report['total_frames']} frames) "
        f"to {report['output_dir']} (verified={report['verified']})."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
