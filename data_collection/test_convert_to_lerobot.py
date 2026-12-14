"""Unit tests for convert_to_lerobot.py."""

from __future__ import annotations

import json
from pathlib import Path
import sys

import cv2
from lerobot.datasets.lerobot_dataset import LeRobotDataset
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

import convert_to_lerobot as ctl  # noqa: E402

CTX_SERIAL = "CV2L7610012F"
WRIST_SERIAL = "CV2L7610005W"


def _write_synthetic_camera_stream(
    episode_dir: Path,
    serial: str,
    timestamps_ns: list[int],
    colors_rgb: list[tuple[int, int, int]],
    width: int = 128,
    height: int = 80,
) -> None:
    video_path = episode_dir / f"{serial}_rgb.avi"
    writer = cv2.VideoWriter(
        str(video_path),
        cv2.VideoWriter_fourcc(*"MJPG"),
        30.0,
        (width, height),
    )
    assert writer.isOpened(), f"Could not open VideoWriter for {video_path}"
    try:
        with (episode_dir / f"{serial}_frames.jsonl").open("w", encoding="utf-8") as f:
            for idx, (ts_ns, (r, g, b)) in enumerate(zip(timestamps_ns, colors_rgb, strict=True)):
                frame_bgr = np.empty((height, width, 3), dtype=np.uint8)
                frame_bgr[:, :, 0] = b
                frame_bgr[:, :, 1] = g
                frame_bgr[:, :, 2] = r
                # Paint a subtle center marker to exercise resize & spatial encoding.
                frame_bgr[height // 4 : (3 * height) // 4, width // 4 : (3 * width) // 4] = (
                    b,
                    g,
                    r,
                )
                writer.write(frame_bgr)
                f.write(json.dumps({"video_frame": idx, "host_mono_ns": ts_ns}) + "\n")
    finally:
        writer.release()


def _teleop_values_at_time(t_s: float, ep_idx: int) -> tuple[list[float], list[float], float, float]:
    base_q = np.array([10.0, -20.0, 30.0, -40.0, 50.0, -60.0], dtype=np.float64) + ep_idx * 5.0
    slope = np.array([15.0, 10.0, -12.0, 8.0, -6.0, 20.0], dtype=np.float64)
    q_deg = (base_q + slope * t_s).tolist()
    cmd_deg = (base_q + slope * t_s + 1.5).tolist()
    grip_meas = 12.0 + ep_idx * 4.0 + 30.0 * t_s
    grip_tgt = grip_meas + 2.5
    return q_deg, cmd_deg, grip_meas, grip_tgt


def _write_synthetic_episode(
    root: Path,
    ep_idx: int,
    *,
    duration_s: float = 1.0,
    start_ns: int = 1_000_000_000_000,
    task: str = "Place the sockball into the bowl",
    ctx_serial: str = CTX_SERIAL,
    wrist_serial: str = WRIST_SERIAL,
    inject_camera_gap_ns: int | None = None,
) -> dict[str, object]:
    ep_dir = root / f"episode_{ep_idx:03d}"
    ep_dir.mkdir(parents=True, exist_ok=True)

    num_cam_frames = int(round(duration_s * 30)) + 1
    cam_step_ns = round(1_000_000_000 / 30)
    cam_ts = [start_ns + i * cam_step_ns for i in range(num_cam_frames)]
    if inject_camera_gap_ns is not None:
        # Remove middle frames so there is a large gap around the midpoint.
        mid = len(cam_ts) // 2
        kept_indices = [i for i in range(len(cam_ts)) if abs(cam_ts[i] - cam_ts[mid]) >= inject_camera_gap_ns]
        cam_ts = [cam_ts[i] for i in kept_indices]

    # Distinct asymmetric RGB ramps so BGR<->RGB swaps or frame mismatches fail loudly.
    ctx_colors = [
        (min(255, 20 + i * 7), 40, max(0, 230 - i * 6)) for i in range(len(cam_ts))
    ]
    wrist_colors = [
        (30, min(255, 25 + i * 7), min(255, 50 + ep_idx * 60)) for i in range(len(cam_ts))
    ]

    _write_synthetic_camera_stream(ep_dir, ctx_serial, cam_ts, ctx_colors)
    _write_synthetic_camera_stream(ep_dir, wrist_serial, cam_ts, wrist_colors)

    # 50 Hz teleoperation stream spanning slightly beyond cameras, plus filtered rows.
    teleop_step_ns = round(1_000_000_000 / 50)
    num_teleop = int(round(duration_s * 50)) + 1
    valid_teleop_ts: list[int] = []
    valid_states_rad_m: list[np.ndarray] = []
    valid_actions_rad_m: list[np.ndarray] = []

    with (ep_dir / "teleoperation.jsonl").open("w", encoding="utf-8") as f:
        # Filtered pre-roll row: reference_rejoin
        f.write(
            json.dumps(
                {
                    "host_mono_ns": start_ns - teleop_step_ns,
                    "phase": "reference_rejoin",
                    "q_deg": [0.0] * 6,
                    "command_deg": [0.0] * 6,
                    "gripper_measured_mm": 0.0,
                    "gripper_target_mm": 0.0,
                }
            )
            + "\n"
        )
        # Filtered row with None gripper values
        f.write(
            json.dumps(
                {
                    "host_mono_ns": start_ns - teleop_step_ns // 2,
                    "q_deg": [0.0] * 6,
                    "command_deg": [0.0] * 6,
                    "gripper_measured_mm": None,
                    "gripper_target_mm": None,
                }
            )
            + "\n"
        )
        for j in range(num_teleop):
            ts_ns = start_ns + j * teleop_step_ns
            t_s = (ts_ns - start_ns) / 1e9
            q_deg, cmd_deg, grip_meas, grip_tgt = _teleop_values_at_time(t_s, ep_idx)
            f.write(
                json.dumps(
                    {
                        "host_mono_ns": ts_ns,
                        "phase": "teleop",
                        "q_deg": q_deg,
                        "command_deg": cmd_deg,
                        "gripper_measured_mm": grip_meas,
                        "gripper_target_mm": grip_tgt,
                    }
                )
                + "\n"
            )
            valid_teleop_ts.append(ts_ns)
            valid_states_rad_m.append(
                np.asarray([*np.deg2rad(q_deg), grip_meas / 1000.0], dtype=np.float32)
            )
            valid_actions_rad_m.append(
                np.asarray([*np.deg2rad(cmd_deg), grip_tgt / 1000.0], dtype=np.float32)
            )

    (ep_dir / "episode_meta.json").write_text(
        json.dumps(
            {
                "episode_index": ep_idx,
                "task": task,
                "cameras": [
                    {"role": "context", "serial": ctx_serial},
                    {"role": "wrist", "serial": wrist_serial},
                ],
            },
            indent=2,
        ),
        encoding="utf-8",
    )

    return {
        "cam_ts": np.asarray(cam_ts, dtype=np.int64),
        "ctx_colors": ctx_colors,
        "wrist_colors": wrist_colors,
        "teleop_ts": np.asarray(valid_teleop_ts, dtype=np.int64),
        "states": np.stack(valid_states_rad_m, axis=0),
        "actions": np.stack(valid_actions_rad_m, axis=0),
        "task": task,
    }


def test_end_to_end_conversion_two_episodes(tmp_path: Path) -> None:
    input_dir = tmp_path / "recordings"
    output_dir = tmp_path / "lerobot_ds"

    ep0 = _write_synthetic_episode(
        input_dir, 0, duration_s=1.0, start_ns=1_000_000_000_000, task="Task zero"
    )
    ep1 = _write_synthetic_episode(
        input_dir, 1, duration_s=0.8, start_ns=2_000_000_000_000, task="Task one"
    )

    target_fps = 15
    width, height = 96, 64
    repo_id = "local/test_piper"

    report = ctl.convert_dataset(
        input_dir=input_dir,
        output_dir=output_dir,
        repo_id=repo_id,
        fps=target_fps,
        width=width,
        height=height,
        units="rad_m",
        vcodec="libx264",
        max_sync_gap_ms=150.0,
        verify=True,
    )

    assert Path(f"{output_dir}.report.json").is_file()
    assert report["num_episodes"] == 2
    assert report["verified"] is True

    ds = LeRobotDataset(repo_id=repo_id, root=output_dir)
    assert ds.num_episodes == 2

    # 1.0s at 15 fps -> 16 frames (t=0..15/15); 0.8s at 15 fps -> 13 frames (0..12/15 = 0.800s).
    step_ns = round(1_000_000_000 / target_fps)
    expected_ep0_len = int((ep0["cam_ts"][-1] - ep0["cam_ts"][0]) // step_ns) + 1
    expected_ep1_len = int((ep1["cam_ts"][-1] - ep1["cam_ts"][0]) // step_ns) + 1
    assert len(ds) == expected_ep0_len + expected_ep1_len

    for ep_idx, (ep_meta, offset, ep_len) in enumerate(
        [(ep0, 0, expected_ep0_len), (ep1, expected_ep0_len, expected_ep1_len)]
    ):
        grid_ts = ep_meta["cam_ts"][0] + np.arange(ep_len, dtype=np.int64) * step_ns
        nearest_teleop, _ = ctl.find_nearest_indices(ep_meta["teleop_ts"], grid_ts)
        nearest_cam, _ = ctl.find_nearest_indices(ep_meta["cam_ts"], grid_ts)

        prev_ctx_red = -1.0
        prev_ctx_blue = 2.0
        for local_i in range(ep_len):
            sample = ds[offset + local_i]
            assert sample["task"] == ep_meta["task"]
            assert sample["episode_index"].item() == ep_idx

            ctx_img = sample["observation.images.context"]
            wrist_img = sample["observation.images.wrist"]
            assert tuple(ctx_img.shape) == (3, height, width)
            assert tuple(wrist_img.shape) == (3, height, width)

            # Check RGB mean values against nearest source camera frame (tolerant to H264/MJPG).
            cam_i = int(nearest_cam[local_i])
            expected_ctx_rgb = np.array(ep_meta["ctx_colors"][cam_i], dtype=np.float32) / 255.0
            expected_wrist_rgb = np.array(ep_meta["wrist_colors"][cam_i], dtype=np.float32) / 255.0
            actual_ctx_rgb = ctx_img.mean(dim=(1, 2)).numpy()
            actual_wrist_rgb = wrist_img.mean(dim=(1, 2)).numpy()
            assert np.allclose(actual_ctx_rgb, expected_ctx_rgb, atol=0.05)
            assert np.allclose(actual_wrist_rgb, expected_wrist_rgb, atol=0.05)

            # Verify monotonic color progression across frames in the episode.
            assert actual_ctx_rgb[0] >= prev_ctx_red - 0.02
            assert actual_ctx_rgb[2] <= prev_ctx_blue + 0.02
            prev_ctx_red = float(actual_ctx_rgb[0])
            prev_ctx_blue = float(actual_ctx_rgb[2])

            state = sample["observation.state"]
            action = sample["action"]
            assert tuple(state.shape) == (7,)
            assert tuple(action.shape) == (7,)
            assert state.dtype.is_floating_point
            assert action.dtype.is_floating_point

            t_idx = int(nearest_teleop[local_i])
            assert np.allclose(state.numpy(), ep_meta["states"][t_idx], atol=1e-5)
            assert np.allclose(action.numpy(), ep_meta["actions"][t_idx], atol=1e-5)


def test_sync_gap_rejection_and_atomic_output(tmp_path: Path) -> None:
    input_dir = tmp_path / "recordings"
    output_dir = tmp_path / "lerobot_ds"

    _write_synthetic_episode(input_dir, 0, duration_s=0.6, start_ns=1_000_000_000_000)
    # Inject a 300 ms half-window (~600 ms total gap) into episode_001.
    _write_synthetic_episode(
        input_dir,
        1,
        duration_s=1.0,
        start_ns=2_000_000_000_000,
        inject_camera_gap_ns=300_000_000,
    )

    with pytest.raises(ValueError, match="max sync gap"):
        ctl.convert_dataset(
            input_dir=input_dir,
            output_dir=output_dir,
            fps=15,
            width=96,
            height=64,
            max_sync_gap_ms=100.0,
        )

    assert not output_dir.exists()


def test_overwrite_guard_and_cli_serial_override(tmp_path: Path) -> None:
    input_dir = tmp_path / "recordings"
    output_dir = tmp_path / "lerobot_ds"
    custom_ctx = "CUSTOM_CTX_01"
    custom_wrist = "CUSTOM_WRIST_02"

    _write_synthetic_episode(
        input_dir,
        0,
        duration_s=0.4,
        ctx_serial=custom_ctx,
        wrist_serial=custom_wrist,
    )
    # Remove cameras list from episode_meta.json to test CLI override fallback.
    meta_path = input_dir / "episode_000" / "episode_meta.json"
    meta_path.write_text(json.dumps({"episode_index": 0}), encoding="utf-8")

    # Fails without CLI serials since defaults CV2L... do not exist in episode_000.
    with pytest.raises(FileNotFoundError):
        ctl.convert_dataset(input_dir=input_dir, output_dir=output_dir, fps=15, width=96, height=64)

    exit_code = ctl.main(
        [
            "--input",
            str(input_dir),
            "--output-dir",
            str(output_dir),
            "--fps",
            "15",
            "--width",
            "96",
            "--height",
            "64",
            "--context-serial",
            custom_ctx,
            "--wrist-serial",
            custom_wrist,
            "--units",
            "deg_mm",
            "--task",
            "Fallback CLI task",
        ]
    )
    assert exit_code == 0

    ds = LeRobotDataset(repo_id=ctl.DEFAULT_REPO_ID, root=output_dir)
    assert ds[0]["task"] == "Fallback CLI task"
    # Verify deg_mm units were preserved (q_deg[0] starts at 10.0 deg, gripper at 12.0 mm).
    assert np.isclose(ds[0]["observation.state"][0].item(), 10.0, atol=1e-4)
    assert np.isclose(ds[0]["observation.state"][6].item(), 12.0, atol=1e-4)

    # Re-running without --overwrite must fail.
    with pytest.raises(FileExistsError):
        ctl.convert_dataset(
            input_dir=input_dir,
            output_dir=output_dir,
            fps=15,
            width=96,
            height=64,
            context_serial=custom_ctx,
            wrist_serial=custom_wrist,
        )

    # Re-running with --overwrite succeeds.
    report = ctl.convert_dataset(
        input_dir=input_dir,
        output_dir=output_dir,
        fps=15,
        width=96,
        height=64,
        context_serial=custom_ctx,
        wrist_serial=custom_wrist,
        overwrite=True,
    )
    assert report["num_episodes"] == 1
