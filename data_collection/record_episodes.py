"""Record multi-attempt episodes of synchronized dual Orbbec RGB and GELLO teleop.

Read-only with respect to Piper/GELLO: tails an active gello_relative.py session
without opening CAN or Dynamixel ports. Keeps both Gemini 305 RGB cameras
streaming continuously across episodes and supports interactive + file triggers.
Run with /home/arnav/orbbec_env/bin/python.
"""
import argparse
from collections import deque
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import select
import shutil
import signal
import sys
import threading
import time

import cv2
import numpy as np


DEFAULT_CONTEXT_SERIAL = "CV2L7610012F"
DEFAULT_WRIST_SERIAL = "CV2L7610005W"
DEFAULT_TASK = "Place the sockball into the bowl"

TRIGGER_COMMANDS = (
    ("START_EPISODE", "start"),
    ("STOP_EPISODE", "stop"),
    ("DISCARD_EPISODE", "discard"),
    ("QUIT", "quit"),
)

AUTO_BOOL_PROPS = (
    "COLOR_AUTO_EXPOSURE_BOOL",
    "COLOR_AUTO_WHITE_BALANCE_BOOL",
)
AUTO_INT_PROPS = (
    "COLOR_EXPOSURE_INT",
    "COLOR_GAIN_INT",
    "COLOR_WHITE_BALANCE_INT",
)


def utc_now_iso() -> str:
    """Return current UTC timestamp in ISO-8601 format."""
    return datetime.now(timezone.utc).isoformat()


def build_frame_row(
    video_frame: int,
    frame_index: int,
    host_mono_ns: int,
    device_timestamp_us: int,
    system_timestamp_us: int,
    global_timestamp_us: int | None = None,
) -> dict:
    """Construct a frame timestamp log dictionary matching repo conventions."""
    return {
        "video_frame": video_frame,
        "frame_index": frame_index,
        "host_mono_ns": host_mono_ns,
        "device_timestamp_us": device_timestamp_us,
        "system_timestamp_us": system_timestamp_us,
        "global_timestamp_us": global_timestamp_us,
    }


def parse_terminal_command(line: str, is_recording: bool) -> str:
    """Map an interactive terminal input line to a recorder command."""
    token = line.strip().lower()
    if token in ("", "s"):
        return "stop" if is_recording else "start"
    if token == "d":
        return "discard"
    if token == "q":
        return "quit"
    return "help"


def poll_trigger_files(out_dir: Path) -> list[str]:
    """Check and consume trigger files inside out_dir in deterministic order."""
    commands = []
    for filename, command in TRIGGER_COMMANDS:
        path = out_dir / filename
        if path.exists():
            try:
                path.unlink()
            except FileNotFoundError:
                continue
            commands.append(command)
    return commands


class StdinLineReader:
    """Non-blocking line reader over a file descriptor using select + os.read."""

    def __init__(self, fd: int):
        self._fd = fd
        self._buf = bytearray()
        self.eof = False

    def poll_lines(self) -> list[str]:
        """Return any complete lines currently available without blocking."""
        if self.eof:
            return []
        try:
            readable, _, _ = select.select([self._fd], [], [], 0.0)
        except (OSError, ValueError):
            self.eof = True
            return []
        if not readable:
            return []
        chunk = os.read(self._fd, 4096)
        if not chunk:
            self.eof = True
            if self._buf:
                line = self._buf.decode("utf-8", errors="replace")
                self._buf.clear()
                return [line]
            return []
        self._buf.extend(chunk)
        lines = []
        while True:
            idx = self._buf.find(b"\n")
            if idx < 0:
                break
            raw_line = bytes(self._buf[:idx])
            del self._buf[: idx + 1]
            lines.append(raw_line.decode("utf-8", errors="replace").rstrip("\r"))
        return lines


class TeleopTailer:
    """Incrementally tail source/motion.jsonl and filter rows by [start_ns, end_ns)."""

    def __init__(self, motion_path: Path, seek_end: bool = True):
        self.motion_path = Path(motion_path)
        self._file = self.motion_path.open("r", encoding="utf-8")
        if seek_end:
            self._file.seek(0, os.SEEK_END)
        self._pending = ""
        self._rows: deque[tuple[str, dict]] = deque()

    def poll(self) -> int:
        """Read newly appended complete JSONL rows into the internal buffer."""
        chunk = self._file.read()
        if not chunk:
            return 0
        self._pending += chunk
        lines = self._pending.split("\n")
        self._pending = lines.pop()
        added = 0
        for line in lines:
            stripped = line.strip()
            if not stripped:
                continue
            row = json.loads(stripped)
            self._rows.append((stripped, row))
            added += 1
        return added

    def discard_before(self, cutoff_ns: int) -> int:
        """Poll and drop buffered rows with host_mono_ns < cutoff_ns."""
        self.poll()
        dropped = 0
        while self._rows and self._rows[0][1]["host_mono_ns"] < cutoff_ns:
            self._rows.popleft()
            dropped += 1
        return dropped

    def take_window(self, start_ns: int, end_ns: int | None = None) -> list[tuple[str, dict]]:
        """Return buffered rows in [start_ns, end_ns), retaining rows >= end_ns."""
        self.discard_before(start_ns)
        matched = []
        while self._rows:
            ts = self._rows[0][1]["host_mono_ns"]
            if end_ns is not None and ts >= end_ns:
                break
            matched.append(self._rows.popleft())
        return matched

    def close(self) -> None:
        """Close the underlying motion log file handle."""
        if not self._file.closed:
            self._file.close()


class CameraFrameSink:
    """Per-episode MJPEG AVI writer and frame timestamp JSONL logger."""

    def __init__(self, episode_dir: Path, serial: str, width: int, height: int, fps: int, start_ns: int):
        self.start_ns = start_ns
        self.count = 0
        video_path = episode_dir / f"{serial}_rgb.avi"
        frames_path = episode_dir / f"{serial}_frames.jsonl"
        self._writer = cv2.VideoWriter(
            str(video_path), cv2.VideoWriter_fourcc(*"MJPG"), fps, (width, height)
        )
        if not self._writer.isOpened():
            raise RuntimeError(f"MJPEG video writer unavailable for {video_path}")
        self._frames_file = frames_path.open("x", encoding="utf-8", buffering=1)

    def write(self, image: np.ndarray, row: dict) -> None:
        """Write one BGR frame and its timestamp row."""
        self._writer.write(image)
        self._frames_file.write(json.dumps(row) + "\n")
        self.count += 1

    def close(self) -> int:
        """Release video writer and close timestamp file, returning frame count."""
        try:
            self._writer.release()
        finally:
            if not self._frames_file.closed:
                self._frames_file.close()
        return self.count


class OrbbecStream:
    """Thread-safe holder for a single continuously streaming Orbbec RGB camera."""

    def __init__(self, serial: str, role: str, pipeline, device, meta: dict):
        self.serial = serial
        self.role = role
        self.pipeline = pipeline
        self.device = device
        self.meta = meta
        self.lock = threading.Lock()
        self.latest: tuple[np.ndarray, int] | None = None
        self.sink: CameraFrameSink | None = None
        self.thread: threading.Thread | None = None

    def attach_sink(self, episode_dir: Path, start_ns: int) -> None:
        """Open and attach a per-episode sink under lock."""
        sink = CameraFrameSink(
            episode_dir,
            self.serial,
            self.meta["width"],
            self.meta["height"],
            self.meta["fps"],
            start_ns,
        )
        with self.lock:
            if self.sink is not None:
                sink.close()
                raise RuntimeError(f"Stream {self.serial} already has an active sink")
            self.sink = sink

    def detach_sink(self) -> int:
        """Detach active sink under lock and close its writers, returning frames written."""
        with self.lock:
            sink = self.sink
            self.sink = None
        if sink is None:
            return 0
        return sink.close()

    def handle_frame(
        self,
        image: np.ndarray,
        host_ns: int,
        frame_index: int,
        device_timestamp_us: int,
        system_timestamp_us: int,
        global_timestamp_us: int | None,
    ) -> None:
        """Update latest preview frame and write to active episode sink if within window."""
        with self.lock:
            self.latest = (image, host_ns)
            if self.sink is None or host_ns < self.sink.start_ns:
                return
            row = build_frame_row(
                video_frame=self.sink.count,
                frame_index=frame_index,
                host_mono_ns=host_ns,
                device_timestamp_us=device_timestamp_us,
                system_timestamp_us=system_timestamp_us,
                global_timestamp_us=global_timestamp_us,
            )
            self.sink.write(image, row)


def read_device_properties(device, ob) -> dict:
    """Read supported color exposure and white-balance properties from an Orbbec device."""
    out = {}
    for name in (*AUTO_BOOL_PROPS, *AUTO_INT_PROPS):
        prop = getattr(ob.OBPropertyID, "OB_PROP_" + name)
        try:
            if device.is_property_supported(prop, ob.OBPermissionType.PERMISSION_READ):
                getter = device.get_bool_property if name.endswith("BOOL") else device.get_int_property
                out[name] = getter(prop)
        except Exception as exc:
            out[name] = {"error": str(exc)}
    return out


def lock_device_auto_controls(device, ob) -> tuple[dict, dict, int]:
    """Freeze auto-exposure and auto-white-balance, returning (before, locked, lock_ns)."""
    before = read_device_properties(device, ob)
    for name in AUTO_BOOL_PROPS:
        if not isinstance(before.get(name), bool):
            raise RuntimeError(f"{name} cannot be read; cannot lock controls")
        device.set_bool_property(getattr(ob.OBPropertyID, "OB_PROP_" + name), False)
    for name in AUTO_INT_PROPS:
        if isinstance(before.get(name), int):
            device.set_int_property(getattr(ob.OBPropertyID, "OB_PROP_" + name), before[name])
    locked = read_device_properties(device, ob)
    return before, locked, time.monotonic_ns()


def restore_device_auto_controls(device, ob, original: dict) -> dict:
    """Restore auto-exposure and white-balance properties saved before locking."""
    for name in AUTO_INT_PROPS:
        if isinstance(original.get(name), int):
            device.set_int_property(getattr(ob.OBPropertyID, "OB_PROP_" + name), original[name])
    for name in AUTO_BOOL_PROPS:
        if isinstance(original.get(name), bool):
            device.set_bool_property(getattr(ob.OBPropertyID, "OB_PROP_" + name), original[name])
    return read_device_properties(device, ob)


class OrbbecCameraSession:
    """Manages continuous dual Gemini 305 RGB streaming across multiple episodes."""

    def __init__(
        self,
        context_serial: str,
        wrist_serial: str,
        width: int,
        height: int,
        fps: int,
        lock_auto: bool = False,
        warmup_seconds: float = 3.0,
    ):
        if context_serial == wrist_serial:
            raise ValueError("context_serial and wrist_serial must be distinct")
        self.role_by_serial = {
            context_serial: "context",
            wrist_serial: "wrist",
        }
        self.width = width
        self.height = height
        self.fps = fps
        self.lock_auto = lock_auto
        self.warmup_seconds = warmup_seconds
        self._ob = None
        self.stop_event = threading.Event()
        self.streams: list[OrbbecStream] = []
        self.errors: list[dict] = []

    def _reader_loop(self, stream: OrbbecStream) -> None:
        ob = self._ob
        try:
            while not self.stop_event.is_set():
                frames = stream.pipeline.wait_for_frames(100)
                host_ns = time.monotonic_ns()
                frame = frames.get_color_frame() if frames is not None else None
                if frame is None:
                    continue
                if frame.get_format() != ob.OBFormat.YUYV:
                    raise RuntimeError("Unexpected frame format; requested YUYV")
                h, w = frame.get_height(), frame.get_width()
                raw = np.frombuffer(frame.get_data(), dtype=np.uint8).reshape(h, w, 2)
                image = cv2.cvtColor(raw, cv2.COLOR_YUV2BGR_YUYV)
                try:
                    global_ts = frame.get_global_timestamp_us()
                except Exception:
                    global_ts = None
                stream.handle_frame(
                    image=image,
                    host_ns=host_ns,
                    frame_index=frame.get_index(),
                    device_timestamp_us=frame.get_timestamp_us(),
                    system_timestamp_us=frame.get_system_timestamp_us(),
                    global_timestamp_us=global_ts,
                )
        except BaseException as exc:
            self.errors.append({"serial": stream.serial, "role": stream.role, "error": repr(exc)})
            self.stop_event.set()

    def open(self) -> None:
        """Discover both expected cameras, start streaming, and optionally lock auto controls."""
        import pyorbbecsdk as ob

        self._ob = ob
        ob.Context.set_logger_to_console(ob.OBLogLevel.ERROR)
        ctx = ob.Context()
        devices = ctx.query_devices()
        matched_devices = {}
        found_serials = []
        for idx in range(devices.get_count()):
            device = devices[idx]
            serial = device.get_device_info().get_serial_number()
            found_serials.append(serial)
            if serial in self.role_by_serial:
                matched_devices[serial] = device

        missing = [s for s in self.role_by_serial if s not in matched_devices]
        if missing:
            raise RuntimeError(
                f"Expected cameras {list(self.role_by_serial)} not all present; "
                f"missing={missing}, found={found_serials}"
            )

        for serial, role in self.role_by_serial.items():
            device = matched_devices[serial]
            info = device.get_device_info()
            pipe = ob.Pipeline(device)
            profile = pipe.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR).get_video_stream_profile(
                self.width, self.height, ob.OBFormat.YUYV, self.fps
            )
            intrinsic, distortion = profile.get_intrinsic(), profile.get_distortion()
            meta = {
                "serial": serial,
                "role": role,
                "model": info.get_name(),
                "firmware": info.get_firmware_version(),
                "connection": info.get_connection_type(),
                "width": self.width,
                "height": self.height,
                "fps": self.fps,
                "format": "YUYV -> MJPEG AVI",
                "intrinsic": {k: getattr(intrinsic, k) for k in ("fx", "fy", "cx", "cy", "width", "height")},
                "distortion": {
                    k: getattr(distortion, k) for k in ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")
                },
                "distortion_model": str(distortion.model),
                "properties_before": read_device_properties(device, ob),
            }
            meta["global_timestamp_supported"] = device.is_global_timestamp_supported()
            if meta["global_timestamp_supported"]:
                device.enable_global_timestamp(True)
            config = ob.Config()
            config.enable_stream(profile)
            pipe.start(config)
            stream = OrbbecStream(serial=serial, role=role, pipeline=pipe, device=device, meta=meta)
            self.streams.append(stream)
            stream.thread = threading.Thread(target=self._reader_loop, args=(stream,), daemon=True)
            stream.thread.start()

        deadline = time.monotonic() + 15.0
        while any(s.latest is None for s in self.streams):
            if self.errors or time.monotonic() > deadline:
                raise RuntimeError(f"Both camera streams did not become ready: {self.errors}")
            time.sleep(0.05)

        if self.lock_auto:
            warmup_end = time.monotonic() + max(0.0, self.warmup_seconds)
            while time.monotonic() < warmup_end:
                if self.errors:
                    raise RuntimeError(f"Camera error during auto-exposure warmup: {self.errors}")
                time.sleep(0.05)
            for stream in self.streams:
                before, locked, lock_ns = lock_device_auto_controls(stream.device, ob)
                stream.meta["properties_before_lock"] = before
                stream.meta["properties_locked"] = locked
                stream.meta["lock_host_mono_ns"] = lock_ns

    def save_previews(self, out_dir: Path) -> None:
        """Save an initial <serial>_preview.jpg for each camera stream."""
        for stream in self.streams:
            with stream.lock:
                latest = stream.latest
            if latest is None:
                continue
            preview_path = out_dir / f"{stream.serial}_preview.jpg"
            if not cv2.imwrite(str(preview_path), latest[0]):
                raise OSError(f"Failed to write preview image {preview_path}")

    def close(self, errors_out: list[dict] | None = None) -> None:
        """Stop reader threads, restore auto controls if locked, and stop pipelines."""
        self.stop_event.set()
        for stream in self.streams:
            try:
                stream.detach_sink()
            except Exception as exc:
                err = {"serial": stream.serial, "detach_error": repr(exc)}
                self.errors.append(err)
                if errors_out is not None:
                    errors_out.append(err)
            if stream.thread is not None:
                stream.thread.join(2.0)

        for stream in self.streams:
            try:
                if self._ob is not None:
                    stream.meta["properties_after"] = read_device_properties(stream.device, self._ob)
                    if self.lock_auto and "properties_before_lock" in stream.meta:
                        stream.meta["properties_restored"] = restore_device_auto_controls(
                            stream.device, self._ob, stream.meta["properties_before_lock"]
                        )
            except Exception as exc:
                err = {"serial": stream.serial, "cleanup_error": repr(exc)}
                self.errors.append(err)
                if errors_out is not None:
                    errors_out.append(err)
            finally:
                try:
                    stream.pipeline.stop()
                except Exception as exc:
                    err = {"serial": stream.serial, "stop_error": repr(exc)}
                    self.errors.append(err)
                    if errors_out is not None:
                        errors_out.append(err)


class EpisodeManager:
    """Coordinates multi-attempt episode recording, discarding, and metadata output."""

    def __init__(
        self,
        out_dir: Path,
        source_dir: Path,
        streams: list,
        tailer: TeleopTailer,
        task: str = DEFAULT_TASK,
        lock_auto: bool = False,
        clock_ns=time.monotonic_ns,
    ):
        self.out_dir = Path(out_dir)
        self.source_dir = Path(source_dir)
        self.streams = list(streams)
        self.tailer = tailer
        self.task = task
        self.lock_auto = lock_auto
        self._clock_ns = clock_ns
        self.started_utc = utc_now_iso()
        self.accepted_episodes: list[dict] = []
        self.discarded_episodes: list[dict] = []
        self.session_errors: list[dict] = []
        self._discard_seq = 0
        self._active: dict | None = None

    @property
    def is_recording(self) -> bool:
        """Return True while an episode is actively recording."""
        return self._active is not None

    @property
    def next_episode_index(self) -> int:
        """Next contiguous accepted episode index."""
        return len(self.accepted_episodes)

    def _next_discard_dest(self, episode_name: str) -> Path:
        discard_root = self.out_dir / "_discarded"
        discard_root.mkdir(parents=True, exist_ok=True)
        dest = discard_root / episode_name
        if dest.exists():
            dest = discard_root / f"{episode_name}_discard_{self._discard_seq:03d}"
        self._discard_seq += 1
        return dest

    def _write_teleop_rows(self, rows: list[tuple[str, dict]]) -> None:
        if self._active is None:
            return
        teleop_file = self._active["teleop_file"]
        for raw_line, row in rows:
            teleop_file.write(raw_line + "\n")
            self._active["control_samples"] += 1
            if row.get("workspace_blocked"):
                self._active["workspace_blocked_samples"] += 1

    def start_episode(self) -> Path:
        """Start recording the next contiguous episode."""
        if self._active is not None:
            raise RuntimeError("Cannot start episode while another episode is active")
        ep_index = self.next_episode_index
        ep_name = f"episode_{ep_index:03d}"
        ep_dir = self.out_dir / ep_name
        ep_dir.mkdir(parents=False, exist_ok=False)

        start_ns = self._clock_ns()
        self.tailer.discard_before(start_ns)
        teleop_file = (ep_dir / "teleoperation.jsonl").open("x", encoding="utf-8", buffering=1)
        attached = []
        try:
            for stream in self.streams:
                stream.attach_sink(ep_dir, start_ns)
                attached.append(stream)
        except Exception:
            for stream in attached:
                stream.detach_sink()
            teleop_file.close()
            raise

        self._active = {
            "episode_index": ep_index,
            "name": ep_name,
            "dir": ep_dir,
            "start_ns": start_ns,
            "start_utc": utc_now_iso(),
            "teleop_file": teleop_file,
            "control_samples": 0,
            "workspace_blocked_samples": 0,
        }
        print(f"RECORDING STARTED: {ep_name}", flush=True)
        return ep_dir

    def step_idle(self) -> None:
        """Discard stale idle teleoperation rows to keep buffer bounded."""
        self.tailer.discard_before(self._clock_ns())

    def step_recording(self) -> None:
        """Flush teleoperation rows up to current monotonic timestamp into active episode."""
        if self._active is None:
            return
        now_ns = self._clock_ns()
        rows = self.tailer.take_window(self._active["start_ns"], end_ns=now_ns)
        self._write_teleop_rows(rows)

    def stop_episode(self, errors: list | None = None) -> dict:
        """Stop active episode, finalize logs and episode_meta.json, and accept it."""
        if self._active is None:
            raise RuntimeError("No active episode to stop")
        active = self._active
        self._active = None

        frame_counts = {}
        for stream in self.streams:
            frame_counts[stream.serial] = stream.detach_sink()

        end_ns = self._clock_ns()
        end_utc = utc_now_iso()
        remaining = self.tailer.take_window(active["start_ns"], end_ns=end_ns)
        for raw_line, row in remaining:
            active["teleop_file"].write(raw_line + "\n")
            active["control_samples"] += 1
            if row.get("workspace_blocked"):
                active["workspace_blocked_samples"] += 1
        active["teleop_file"].close()

        ep_errors = list(errors) if errors else []
        if active["control_samples"] == 0:
            print(
                f"WARNING: {active['name']} recorded 0 teleoperation samples",
                flush=True,
            )

        camera_entries = []
        for stream in self.streams:
            meta = stream.meta
            camera_entries.append(
                {
                    "serial": stream.serial,
                    "role": stream.role,
                    "width": meta["width"],
                    "height": meta["height"],
                    "fps": meta["fps"],
                    "intrinsic": meta["intrinsic"],
                    "distortion": meta["distortion"],
                    "distortion_model": meta.get("distortion_model"),
                    "frames_recorded": frame_counts[stream.serial],
                }
            )

        episode_meta = {
            "episode_index": active["episode_index"],
            "task": self.task,
            "start_host_mono_ns": active["start_ns"],
            "end_host_mono_ns": end_ns,
            "duration_s": (end_ns - active["start_ns"]) / 1e9,
            "start_utc": active["start_utc"],
            "end_utc": end_utc,
            "control_samples": active["control_samples"],
            "workspace_blocked_samples": active["workspace_blocked_samples"],
            "cameras": camera_entries,
            "errors": ep_errors,
        }
        (active["dir"] / "episode_meta.json").write_text(
            json.dumps(episode_meta, indent=2) + "\n", encoding="utf-8"
        )

        summary = {
            "episode_index": active["episode_index"],
            "dir": active["name"],
            "duration_s": episode_meta["duration_s"],
            "control_samples": episode_meta["control_samples"],
            "workspace_blocked_samples": episode_meta["workspace_blocked_samples"],
            "frames_recorded": frame_counts,
            "errors": ep_errors,
        }
        self.accepted_episodes.append(summary)
        print(
            f"RECORDING STOPPED & SAVED: {active['name']} "
            f"(duration={episode_meta['duration_s']:.2f}s, "
            f"teleop={episode_meta['control_samples']}, frames={frame_counts})",
            flush=True,
        )
        return episode_meta

    def discard_episode(self) -> dict | None:
        """Discard the active episode, or the most recent accepted episode if idle."""
        if self._active is not None:
            active = self._active
            self._active = None
            for stream in self.streams:
                stream.detach_sink()
            active["teleop_file"].close()
            dest = self._next_discard_dest(active["name"])
            shutil.move(str(active["dir"]), str(dest))
            record = {
                "episode_index": active["episode_index"],
                "original_dir": active["name"],
                "discarded_dir": str(dest.relative_to(self.out_dir)),
                "reason": "discarded_active",
                "was_active": True,
            }
            self.discarded_episodes.append(record)
            print(f"DISCARDED ACTIVE EPISODE: {active['name']} -> {dest}", flush=True)
            return record

        if not self.accepted_episodes:
            print("Nothing to discard (idle with no accepted episodes).", flush=True)
            return None

        last = self.accepted_episodes.pop()
        src_dir = self.out_dir / last["dir"]
        dest = self._next_discard_dest(last["dir"])
        shutil.move(str(src_dir), str(dest))
        record = {
            "episode_index": last["episode_index"],
            "original_dir": last["dir"],
            "discarded_dir": str(dest.relative_to(self.out_dir)),
            "reason": "discarded_last",
            "was_active": False,
        }
        self.discarded_episodes.append(record)
        print(f"DISCARDED LAST EPISODE: {last['dir']} -> {dest}", flush=True)
        return record

    def handle_command(self, cmd: str) -> bool:
        """Execute one parsed command. Returns False when quitting, True otherwise."""
        if cmd == "start":
            if self.is_recording:
                print("Already recording; ignoring start.", flush=True)
            else:
                self.start_episode()
            return True
        if cmd == "stop":
            if not self.is_recording:
                print("Currently idle; ignoring stop.", flush=True)
            else:
                self.stop_episode()
            return True
        if cmd == "discard":
            self.discard_episode()
            return True
        if cmd == "quit":
            if self.is_recording:
                self.stop_episode()
            return False
        print(
            "Commands: [Enter or s] start/stop episode, [d] discard active/last, [q] quit",
            flush=True,
        )
        return True

    def finalize_session(self, errors: list | None = None) -> Path:
        """Stop any active episode with errors if needed and write session_meta.json."""
        all_errors = list(self.session_errors)
        if errors:
            all_errors.extend(errors)
        if self.is_recording:
            self.stop_episode(errors=errors if errors else None)

        session_meta = {
            "task": self.task,
            "source_session": str(self.source_dir),
            "started_utc": self.started_utc,
            "ended_utc": utc_now_iso(),
            "camera_time_note": (
                "host_mono_ns is userspace frame retrieval, not exposure time; no latency correction applied"
            ),
            "control_time_note": (
                "source control timestamp follows observation and command processing; raw timestamps retained"
            ),
            "units": {"joints": "degrees", "gripper": "mm", "time": "monotonic ns"},
            "lock_auto": self.lock_auto,
            "accepted_episodes": self.accepted_episodes,
            "discarded_episodes": self.discarded_episodes,
            "cameras": [dict(s.meta) for s in self.streams],
            "errors": all_errors,
        }
        meta_path = self.out_dir / "session_meta.json"
        meta_path.write_text(json.dumps(session_meta, indent=2) + "\n", encoding="utf-8")
        return meta_path


def validate_source_session(source_dir: Path) -> None:
    """Verify required files from an active gello_relative.py session are present."""
    if not (source_dir / "ACTIVE").exists():
        raise RuntimeError(f"Teleoperation is not active (missing {source_dir / 'ACTIVE'})")
    if not (source_dir / "reference.json").exists():
        raise RuntimeError(f"Missing reference.json in {source_dir}")
    if not (source_dir / "motion.jsonl").exists():
        raise RuntimeError(f"Missing motion.jsonl in {source_dir}")
    health_path = source_dir / "health.json"
    if health_path.exists():
        try:
            health = json.loads(health_path.read_text(encoding="utf-8"))
        except Exception as exc:
            raise RuntimeError(f"Unreadable health.json in {source_dir}: {exc}") from exc
        status = health.get("status")
        if status is not None and status != "active":
            raise RuntimeError(f"Teleoperation health status is {status!r}, expected 'active'")


def copy_reference_files(
    source_dir: Path,
    out_dir: Path,
    gello_reference_path: Path | None = None,
) -> None:
    """Copy source/reference.json and gello_reference.json into out_dir."""
    shutil.copyfile(source_dir / "reference.json", out_dir / "reference.json")
    candidates = []
    if gello_reference_path is not None:
        candidates.append(gello_reference_path)
    candidates.append(Path(__file__).resolve().parent.parent / "calibration" / "gello_reference.json")
    candidates.append(source_dir / "gello_reference.json")
    for candidate in candidates:
        if candidate.exists():
            shutil.copyfile(candidate, out_dir / "gello_reference.json")
            return


def run_event_loop(
    manager: EpisodeManager,
    source_dir: Path,
    out_dir: Path,
    camera_errors: list[dict],
    stdin_reader: StdinLineReader | None = None,
    active_check_interval_s: float = 0.5,
    poll_sleep_s: float = 0.02,
) -> list[dict]:
    """Run interactive/trigger episode control loop until quit, fault, or signal."""
    runtime_errors: list[dict] = []
    last_active_check = time.monotonic()
    running = True

    while running:
        if camera_errors:
            runtime_errors.extend(camera_errors)
            print(f"ERROR: Camera stream fault detected: {camera_errors}", flush=True)
            break

        now = time.monotonic()
        if now - last_active_check >= active_check_interval_s:
            last_active_check = now
            if not (source_dir / "ACTIVE").exists():
                msg = "Teleoperation ACTIVE flag disappeared"
                runtime_errors.append({"error": msg, "was_recording": manager.is_recording})
                print(f"ERROR: {msg}; stopping safely.", flush=True)
                break

        if stdin_reader is not None:
            for line in stdin_reader.poll_lines():
                cmd = parse_terminal_command(line, manager.is_recording)
                if not manager.handle_command(cmd):
                    running = False
                    break
        if not running:
            break

        for cmd in poll_trigger_files(out_dir):
            if not manager.handle_command(cmd):
                running = False
                break
        if not running:
            break

        if manager.is_recording:
            manager.step_recording()
        else:
            manager.step_idle()

        time.sleep(poll_sleep_s)

    return runtime_errors


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Parse CLI arguments for episodic teleop+RGB recording."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="Output session directory (must not exist)")
    parser.add_argument("--source", type=Path, required=True, help="Active gello_relative.py session directory")
    parser.add_argument("--task", type=str, default=DEFAULT_TASK, help="Task description stored in episode_meta.json")
    parser.add_argument("--context-serial", type=str, default=DEFAULT_CONTEXT_SERIAL)
    parser.add_argument("--wrist-serial", type=str, default=DEFAULT_WRIST_SERIAL)
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=800)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument(
        "--lock-auto",
        action="store_true",
        help="Freeze auto-exposure and auto white balance after warmup, restoring on exit",
    )
    parser.add_argument("--warmup-seconds", type=float, default=3.0)
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> None:
    """Entrypoint for continuous dual-camera episodic data collection."""
    def interrupted(signum, _frame):
        raise KeyboardInterrupt(f"Signal {signum}")

    signal.signal(signal.SIGTERM, interrupted)
    args = parse_args(argv)
    if args.width <= 0 or args.height <= 0 or args.fps <= 0:
        raise ValueError("width, height, and fps must be positive")

    source_dir = args.source.resolve()
    validate_source_session(source_dir)
    args.out.mkdir(parents=True, exist_ok=False)
    copy_reference_files(source_dir, args.out)

    cv2.setNumThreads(1)
    cameras = OrbbecCameraSession(
        context_serial=args.context_serial,
        wrist_serial=args.wrist_serial,
        width=args.width,
        height=args.height,
        fps=args.fps,
        lock_auto=args.lock_auto,
        warmup_seconds=args.warmup_seconds,
    )
    tailer = TeleopTailer(source_dir / "motion.jsonl", seek_end=True)
    manager: EpisodeManager | None = None
    session_errors: list[dict] = []

    try:
        cameras.open()
        cameras.save_previews(args.out)
        manager = EpisodeManager(
            out_dir=args.out,
            source_dir=source_dir,
            streams=cameras.streams,
            tailer=tailer,
            task=args.task,
            lock_auto=args.lock_auto,
        )
        print(
            "READY: cameras streaming continuously. "
            "Commands: [Enter/s] start/stop episode, [d] discard active/last, [q] quit "
            "(or touch START_EPISODE / STOP_EPISODE / DISCARD_EPISODE / QUIT in --out).",
            flush=True,
        )
        stdin_reader = None
        try:
            stdin_reader = StdinLineReader(sys.stdin.fileno())
        except (OSError, ValueError, AttributeError):
            stdin_reader = None
        runtime_errors = run_event_loop(
            manager=manager,
            source_dir=source_dir,
            out_dir=args.out,
            camera_errors=cameras.errors,
            stdin_reader=stdin_reader,
        )
        session_errors.extend(runtime_errors)
    except KeyboardInterrupt as exc:
        session_errors.append({"interrupted": str(exc)})
        print(f"Interrupted ({exc}); finalizing session cleanly...", flush=True)
    except BaseException as exc:
        session_errors.append({"fatal_error": repr(exc)})
        raise
    finally:
        # Stop active episode before closing camera pipelines so writers flush cleanly,
        # unless a camera thread already errored, then close pipelines and write session_meta.json.
        if manager is not None and manager.is_recording:
            try:
                manager.stop_episode(errors=session_errors or None)
            except Exception as exc:
                session_errors.append({"episode_finalize_error": repr(exc)})
        cameras.close(errors_out=session_errors)
        tailer.close()
        if manager is not None:
            meta_path = manager.finalize_session(errors=session_errors or None)
            print(f"SESSION SAVED: {meta_path}", flush=True)


if __name__ == "__main__":
    main()
