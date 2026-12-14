"""Unit tests for data_collection.record_episodes without live hardware."""
import json
import os
from pathlib import Path
import tempfile
import unittest

import cv2
import numpy as np

from data_collection.record_episodes import (
    DEFAULT_CONTEXT_SERIAL,
    DEFAULT_TASK,
    DEFAULT_WRIST_SERIAL,
    EpisodeManager,
    OrbbecStream,
    StdinLineReader,
    TeleopTailer,
    build_frame_row,
    copy_reference_files,
    parse_terminal_command,
    poll_trigger_files,
    run_event_loop,
    validate_source_session,
)


class FakeClock:
    """Deterministic nanosecond clock for testing episode and teleop windows."""

    def __init__(self, initial_ns: int = 1_000_000_000):
        self.now_ns = initial_ns

    def __call__(self) -> int:
        return self.now_ns

    def advance(self, delta_ns: int) -> int:
        self.now_ns += delta_ns
        return self.now_ns


class FakeStream:
    """Lightweight in-memory camera stream double matching OrbbecStream interface."""

    def __init__(self, serial: str, role: str, width: int = 64, height: int = 48, fps: int = 30):
        self.serial = serial
        self.role = role
        self.meta = {
            "serial": serial,
            "role": role,
            "width": width,
            "height": height,
            "fps": fps,
            "intrinsic": {"fx": 600.0, "fy": 600.0, "cx": 32.0, "cy": 24.0, "width": width, "height": height},
            "distortion": {"k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0, "k3": 0.0, "k4": 0.0, "k5": 0.0, "k6": 0.0},
            "distortion_model": "TEST_MODEL",
        }
        self._active_dir: Path | None = None
        self.frames_per_attach = 3

    def attach_sink(self, episode_dir: Path, start_ns: int) -> None:
        self._active_dir = episode_dir
        (episode_dir / f"{self.serial}_rgb.avi").write_bytes(b"FAKEAVI")
        rows = [
            build_frame_row(
                video_frame=i,
                frame_index=100 + i,
                host_mono_ns=start_ns + (i + 1) * 1_000_000,
                device_timestamp_us=1000 + i * 33333,
                system_timestamp_us=2000 + i * 33333,
                global_timestamp_us=3000 + i * 33333,
            )
            for i in range(self.frames_per_attach)
        ]
        (episode_dir / f"{self.serial}_frames.jsonl").write_text(
            "".join(json.dumps(r) + "\n" for r in rows),
            encoding="utf-8",
        )

    def detach_sink(self) -> int:
        if self._active_dir is None:
            return 0
        self._active_dir = None
        return self.frames_per_attach


def make_source_session(root: Path, active: bool = True) -> Path:
    source = root / "source_session"
    source.mkdir(parents=True, exist_ok=True)
    if active:
        (source / "ACTIVE").write_text("12345\n", encoding="utf-8")
    (source / "reference.json").write_text(
        json.dumps({"follower_reference_deg": [0, 0, 0, 0, 0, 0]}),
        encoding="utf-8",
    )
    (source / "health.json").write_text(
        json.dumps({"host_mono_ns": 1000, "status": "active", "workspace_blocked": False}),
        encoding="utf-8",
    )
    (source / "motion.jsonl").write_text("", encoding="utf-8")
    return source


def append_motion(motion_path: Path, rows: list[dict]) -> None:
    with motion_path.open("a", encoding="utf-8") as f:
        for row in rows:
            f.write(json.dumps(row) + "\n")


class TeleopTailerTests(unittest.TestCase):
    def test_incremental_tailing_partial_lines_and_episode_windows(self):
        with tempfile.TemporaryDirectory() as tmp:
            motion_path = Path(tmp) / "motion.jsonl"
            motion_path.write_text(
                json.dumps({"host_mono_ns": 50, "q_deg": [0]}) + "\n",
                encoding="utf-8",
            )
            # seek_end=True skips pre-existing rows before session startup.
            tailer = TeleopTailer(motion_path, seek_end=True)
            self.assertEqual(tailer.take_window(0, 1000), [])

            # Write a complete row and a partial line (no trailing newline yet).
            with motion_path.open("a", encoding="utf-8") as f:
                f.write(json.dumps({"host_mono_ns": 100, "q_deg": [1]}) + "\n")
                f.write('{"host_mono_ns": 200, ')
            self.assertEqual(tailer.poll(), 1)

            # Finish the partial line and append more rows across two episode windows.
            with motion_path.open("a", encoding="utf-8") as f:
                f.write('"phase": "reference_rejoin", "workspace_blocked": false}\n')
                f.write(json.dumps({"host_mono_ns": 300, "workspace_blocked": True}) + "\n")
                f.write(json.dumps({"host_mono_ns": 350, "workspace_blocked": False}) + "\n")
                f.write(json.dumps({"host_mono_ns": 450, "workspace_blocked": False}) + "\n")
                f.write(json.dumps({"host_mono_ns": 500, "workspace_blocked": False}) + "\n")

            ep0 = tailer.take_window(150, 350)
            self.assertEqual([r["host_mono_ns"] for _, r in ep0], [200, 300])
            self.assertEqual(ep0[0][1]["phase"], "reference_rejoin")

            # Boundary row at 350 was preserved for the next episode window [350, 500).
            ep1 = tailer.take_window(350, 500)
            self.assertEqual([r["host_mono_ns"] for _, r in ep1], [350, 450])

            # Row at 500 remains buffered for [500, 600).
            ep2 = tailer.take_window(500, 600)
            self.assertEqual([r["host_mono_ns"] for _, r in ep2], [500])
            tailer.close()


class EpisodeManagerTests(unittest.TestCase):
    def test_state_transitions_contiguous_numbering_and_metadata(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = make_source_session(root)
            out_dir = root / "out"
            out_dir.mkdir()
            copy_reference_files(source, out_dir)
            self.assertTrue((out_dir / "reference.json").exists())

            clock = FakeClock(1_000_000_000)
            streams = [
                FakeStream(DEFAULT_CONTEXT_SERIAL, "context"),
                FakeStream(DEFAULT_WRIST_SERIAL, "wrist"),
            ]
            tailer = TeleopTailer(source / "motion.jsonl", seek_end=True)
            manager = EpisodeManager(
                out_dir=out_dir,
                source_dir=source,
                streams=streams,
                tailer=tailer,
                task=DEFAULT_TASK,
                lock_auto=True,
                clock_ns=clock,
            )

            # Idle row should be dropped before episode_000 starts.
            append_motion(source / "motion.jsonl", [{"host_mono_ns": 999_000_000, "q_deg": [0]}])
            manager.step_idle()

            # 1) Start -> Stop (episode_000 accepted)
            self.assertTrue(manager.handle_command("start"))
            self.assertTrue(manager.is_recording)
            clock.advance(500_000_000)
            append_motion(
                source / "motion.jsonl",
                [
                    {"host_mono_ns": 1_100_000_000, "workspace_blocked": False},
                    {"host_mono_ns": 1_400_000_000, "workspace_blocked": True},
                ],
            )
            manager.step_recording()
            clock.advance(500_000_000)
            append_motion(
                source / "motion.jsonl",
                [{"host_mono_ns": 1_800_000_000, "workspace_blocked": True}],
            )
            self.assertTrue(manager.handle_command("stop"))
            self.assertFalse(manager.is_recording)
            self.assertEqual([e["dir"] for e in manager.accepted_episodes], ["episode_000"])

            # 2) Start -> Discard active (episode_001 moved to _discarded)
            clock.advance(100_000_000)
            self.assertTrue(manager.handle_command("start"))
            clock.advance(200_000_000)
            self.assertTrue(manager.handle_command("discard"))
            self.assertFalse(manager.is_recording)
            self.assertEqual([e["dir"] for e in manager.accepted_episodes], ["episode_000"])
            self.assertFalse((out_dir / "episode_001").exists())
            self.assertTrue((out_dir / "_discarded" / "episode_001").is_dir())

            # 3) Start -> Stop (reuses contiguous episode_001)
            clock.advance(100_000_000)
            self.assertTrue(manager.handle_command("start"))
            clock.advance(400_000_000)
            append_motion(
                source / "motion.jsonl",
                [{"host_mono_ns": 2_500_000_000, "workspace_blocked": False}],
            )
            self.assertTrue(manager.handle_command("stop"))
            self.assertEqual([e["dir"] for e in manager.accepted_episodes], ["episode_000", "episode_001"])

            # 4) Discard last while idle (moves episode_001 to _discarded with collision-safe name)
            self.assertTrue(manager.handle_command("discard"))
            self.assertEqual([e["dir"] for e in manager.accepted_episodes], ["episode_000"])
            self.assertFalse((out_dir / "episode_001").exists())
            self.assertEqual(len(manager.discarded_episodes), 2)
            self.assertTrue((out_dir / manager.discarded_episodes[1]["discarded_dir"]).is_dir())

            # 5) Start -> Stop -> Quit (reuses episode_001 again, keeping 000 and 001 contiguous)
            clock.advance(100_000_000)
            self.assertTrue(manager.handle_command("start"))
            clock.advance(300_000_000)
            append_motion(
                source / "motion.jsonl",
                [{"host_mono_ns": 3_100_000_000, "workspace_blocked": False}],
            )
            self.assertFalse(manager.handle_command("quit"))
            self.assertFalse(manager.is_recording)

            session_meta_path = manager.finalize_session()
            tailer.close()

            # Verify accepted dirs are strictly contiguous: episode_000, episode_001.
            self.assertEqual([e["dir"] for e in manager.accepted_episodes], ["episode_000", "episode_001"])
            self.assertTrue((out_dir / "episode_000").is_dir())
            self.assertTrue((out_dir / "episode_001").is_dir())

            ep0_meta = json.loads((out_dir / "episode_000" / "episode_meta.json").read_text(encoding="utf-8"))
            self.assertEqual(ep0_meta["episode_index"], 0)
            self.assertEqual(ep0_meta["task"], DEFAULT_TASK)
            self.assertAlmostEqual(ep0_meta["duration_s"], 1.0)
            self.assertEqual(ep0_meta["control_samples"], 3)
            self.assertEqual(ep0_meta["workspace_blocked_samples"], 2)
            self.assertEqual(len(ep0_meta["cameras"]), 2)
            self.assertEqual(ep0_meta["cameras"][0]["role"], "context")
            self.assertEqual(ep0_meta["cameras"][1]["role"], "wrist")
            self.assertEqual(ep0_meta["cameras"][0]["frames_recorded"], 3)

            ep0_teleop_lines = (out_dir / "episode_000" / "teleoperation.jsonl").read_text(encoding="utf-8").splitlines()
            self.assertEqual(len(ep0_teleop_lines), 3)

            session_meta = json.loads(session_meta_path.read_text(encoding="utf-8"))
            self.assertEqual([e["dir"] for e in session_meta["accepted_episodes"]], ["episode_000", "episode_001"])
            self.assertEqual(len(session_meta["discarded_episodes"]), 2)
            self.assertEqual(session_meta["discarded_episodes"][0]["reason"], "discarded_active")
            self.assertEqual(session_meta["discarded_episodes"][1]["reason"], "discarded_last")
            self.assertTrue(session_meta["lock_auto"])
            self.assertEqual(len(session_meta["cameras"]), 2)


class CommandAndTriggerTests(unittest.TestCase):
    def test_terminal_command_mapping_and_stdin_pipe(self):
        self.assertEqual(parse_terminal_command("", is_recording=False), "start")
        self.assertEqual(parse_terminal_command("s\n", is_recording=False), "start")
        self.assertEqual(parse_terminal_command("", is_recording=True), "stop")
        self.assertEqual(parse_terminal_command("S", is_recording=True), "stop")
        self.assertEqual(parse_terminal_command("d", is_recording=True), "discard")
        self.assertEqual(parse_terminal_command("q", is_recording=False), "quit")
        self.assertEqual(parse_terminal_command("?", is_recording=False), "help")

        r_fd, w_fd = os.pipe()
        try:
            reader = StdinLineReader(r_fd)
            self.assertEqual(reader.poll_lines(), [])
            os.write(w_fd, b"\ns\nd\nq\n")
            self.assertEqual(reader.poll_lines(), ["", "s", "d", "q"])
            os.close(w_fd)
            w_fd = -1
            self.assertEqual(reader.poll_lines(), [])
            self.assertTrue(reader.eof)
        finally:
            os.close(r_fd)
            if w_fd >= 0:
                os.close(w_fd)

    def test_trigger_files_consumed_and_unlinked(self):
        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp)
            for name in ("START_EPISODE", "STOP_EPISODE", "DISCARD_EPISODE", "QUIT"):
                (out_dir / name).write_text("", encoding="utf-8")

            cmds = poll_trigger_files(out_dir)
            self.assertEqual(cmds, ["start", "stop", "discard", "quit"])
            for name in ("START_EPISODE", "STOP_EPISODE", "DISCARD_EPISODE", "QUIT"):
                self.assertFalse((out_dir / name).exists())

    def test_event_loop_file_triggers_and_active_loss_mid_episode(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = make_source_session(root, active=True)
            out_dir = root / "out"
            out_dir.mkdir()
            streams = [FakeStream(DEFAULT_CONTEXT_SERIAL, "context"), FakeStream(DEFAULT_WRIST_SERIAL, "wrist")]
            tailer = TeleopTailer(source / "motion.jsonl", seek_end=True)
            manager = EpisodeManager(out_dir=out_dir, source_dir=source, streams=streams, tailer=tailer)

            # Trigger start + stop + quit via files.
            (out_dir / "START_EPISODE").write_text("", encoding="utf-8")
            (out_dir / "STOP_EPISODE").write_text("", encoding="utf-8")
            (out_dir / "QUIT").write_text("", encoding="utf-8")
            errors = run_event_loop(
                manager=manager,
                source_dir=source,
                out_dir=out_dir,
                camera_errors=[],
                active_check_interval_s=0.01,
                poll_sleep_s=0.005,
            )
            self.assertEqual(errors, [])
            self.assertEqual(len(manager.accepted_episodes), 1)

            # Now test ACTIVE disappearing mid-episode.
            (out_dir / "START_EPISODE").write_text("", encoding="utf-8")
            manager.handle_command("start")
            (source / "ACTIVE").unlink()
            errors = run_event_loop(
                manager=manager,
                source_dir=source,
                out_dir=out_dir,
                camera_errors=[],
                active_check_interval_s=0.0,
                poll_sleep_s=0.005,
            )
            self.assertEqual(len(errors), 1)
            self.assertIn("ACTIVE", errors[0]["error"])
            self.assertTrue(errors[0]["was_recording"])
            meta_path = manager.finalize_session(errors=errors)
            session_meta = json.loads(meta_path.read_text(encoding="utf-8"))
            self.assertEqual(len(session_meta["accepted_episodes"]), 2)
            self.assertEqual(len(session_meta["accepted_episodes"][1]["errors"]), 1)
            self.assertEqual(len(session_meta["errors"]), 1)
            tailer.close()


class CameraStreamAndValidationTests(unittest.TestCase):
    def test_orbbec_stream_writes_mjpeg_avi_and_frames_jsonl(self):
        with tempfile.TemporaryDirectory() as tmp:
            ep_dir = Path(tmp) / "episode_000"
            ep_dir.mkdir()
            stream = OrbbecStream(
                serial=DEFAULT_CONTEXT_SERIAL,
                role="context",
                pipeline=None,
                device=None,
                meta={"serial": DEFAULT_CONTEXT_SERIAL, "role": "context", "width": 64, "height": 48, "fps": 30},
            )
            img = np.zeros((48, 64, 3), dtype=np.uint8)
            # Frame before sink attachment updates preview only.
            stream.handle_frame(img, host_ns=50, frame_index=1, device_timestamp_us=10, system_timestamp_us=20, global_timestamp_us=None)
            self.assertIsNotNone(stream.latest)

            stream.attach_sink(ep_dir, start_ns=100)
            # Frame prior to start_ns is excluded.
            stream.handle_frame(img, host_ns=99, frame_index=2, device_timestamp_us=11, system_timestamp_us=21, global_timestamp_us=None)
            # Frames >= start_ns are recorded.
            stream.handle_frame(img, host_ns=100, frame_index=3, device_timestamp_us=12, system_timestamp_us=22, global_timestamp_us=32)
            stream.handle_frame(img, host_ns=200, frame_index=4, device_timestamp_us=13, system_timestamp_us=23, global_timestamp_us=33)
            count = stream.detach_sink()

            self.assertEqual(count, 2)
            self.assertTrue((ep_dir / f"{DEFAULT_CONTEXT_SERIAL}_rgb.avi").exists())
            cap = cv2.VideoCapture(str(ep_dir / f"{DEFAULT_CONTEXT_SERIAL}_rgb.avi"))
            self.assertTrue(cap.isOpened())
            self.assertEqual(int(cap.get(cv2.CAP_PROP_FRAME_COUNT)), 2)
            cap.release()

            rows = [
                json.loads(line)
                for line in (ep_dir / f"{DEFAULT_CONTEXT_SERIAL}_frames.jsonl").read_text(encoding="utf-8").splitlines()
            ]
            self.assertEqual([r["video_frame"] for r in rows], [0, 1])
            self.assertEqual([r["host_mono_ns"] for r in rows], [100, 200])
            self.assertEqual(rows[0]["global_timestamp_us"], 32)

    def test_validate_source_session_checks_active_and_required_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            inactive = make_source_session(root / "inactive", active=False)
            with self.assertRaisesRegex(RuntimeError, "not active"):
                validate_source_session(inactive)

            active = make_source_session(root / "active", active=True)
            validate_source_session(active)


if __name__ == "__main__":
    unittest.main()
