# GELLO on this Jetson

## Hardware detection, 2026-11-13

Read from live host sysfs in this session:

- FTDI USB serial adapter **0403:6014**, serial **FTAKRMGP**, USB path **1-2.4**.
- Kernel driver **ftdi_sio**; kernel serial device **ttyUSB0**, major/minor **188:0**.
- Serial exactly matches the U2D2 path in `~/gello_software/configs/piper.yaml` and `piper_no_gripper.yaml`:
  `/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTAKRMGP-if00-port0`.
- Piper USB-CAN adapter is currently **can0**, driver **gs_usb**, USB **1-2.1:1.0**; **can1** is built-in **mttcan**. Re-identify each session.
- Both Gemini 305 cameras enumerate: wrist **CV2L7610005W**, context **CV2L7610012F**.

**Full-access follow-up: all seven servos confirmed by real Protocol 2.0 replies at 57600 baud.** IDs 1–6 report model 1200 (XL330-M288); ID 7 reports model 1190 (XL330-M077). All seven torque-enable registers read zero, as appropriate for passive hand operation. The earlier managed execution sandbox hid the serial devices; full access resolved that execution restriction. Live Piper feedback was healthy with all six drivers enabled and no faults.

Dynamixels sit behind the U2D2 and do not each enumerate as USB devices. They need separate appropriate servo power: [ROBOTIS U2D2 documentation](https://emanual.robotis.com/docs/en/parts/interface/u2d2/). USB attachment alone does not prove the servo chain has power.

## Confirm the servo chain

From a Jetson host terminal with serial-device access, while no other GELLO process owns the port:

```bash
timeout 15 ~/gello_software/.venv/bin/python \
  /home/arnav/diffpol/calibration/probe_gello.py
```

The probe uses Protocol 2.0 at **57600 baud**, as the local GELLO code does, and pings IDs **1–7**. It prints actual model numbers and fails if any requested ID does not reply cleanly. It does not write servo registers, enable/disable torque, kill other processes, change permissions, or simulate a connection. Changing the host baud rate does not reconfigure servo baud rates. A timeout or missing reply leaves connectivity unconfirmed; check servo power, cabling, ownership/permissions, configured baud rate and IDs. Stop the relative controller before running the probe: only one process should own the serial port.

## Current controller

**Power-off handoff:** the user requested everything off. All six Piper arm drivers and the gripper were explicitly disabled, and all seven GELLO torque-enable registers were verified zero. Robot/camera/recording processes were already stopped; all connections opened for the final check were closed. Evidence: `calibration/results/poweroff_ready_20261113.json`. Hardware is ready for the user's physical power-off. Do not infer power remains on in a later session; start from fresh hardware detection.

**Session ended at the user's request. Teleoperation and recorders are stopped.** After the user confirmed physically supporting Piper, exactly one `MotionCtrl_1(2,0,0)` reset was sent. Independent feedback for two seconds afterward showed normal standby, error zero, **all six drivers disabled and no motor fault flags**. No re-enable, gripper command, or restart followed. Final joints were approximately `[-30.087,152.878,-126.307,62.090,47.514,-9.540]` degrees. The saved GELLO mapping is preserved. Evidence: `calibration/results/piper_session_end_reset_20261113/report.json`. **Do not restart following or the two-minute recording.** That recording never started; only the earlier continuous diagnostic motion logs exist. Earlier active-session notes below are historical.

**Correction for future startup:** the earlier 17.19 degree/second interpretation came from outdated SDK unit comments. [AgileX's current release notes](https://github.com/agilexrobotics/piper_sdk/releases) specify maximum-speed raw units of **0.01 rad/s for firmware V1.5-8 onward**, versus 0.001 rad/s on older firmware. The previously read controller version was S-V1.7-3; raw 300 therefore corresponds to **3 rad/s (about 172 degrees/second)** under the corrected protocol description. No motor speed setting was changed in this session. The current controller's `live_speeds` metadata conversion still needs a firmware-aware correction before future use; do not trust its old 17 degree/second label as a hardware cap. The [official Piper manual](https://cdn.shopify.com/s/files/1/0551/0630/6141/files/PIPER_Product_User_Manual_EN_1.pdf), section 2.4.2, explicitly specifies the J6 limit bolt and flange limit slots. Do not remove that bolt as a shortcut around a stall fault.

**Latest session: `calibration/results/gello_isolated_live_20261113`.** Direct arm following and gripper following are enabled, without the added slew ramp, ±10 degree trial window, or session timeout. Check its `ACTIVE`, **`health.json` heartbeat**, motion log and console for current status. Stop it with `touch ~/diffpol/calibration/results/gello_isolated_live_20261113/STOP`. Do not launch another arm controller or serial-port probe while it is running. Earlier failure/recovery evidence is in [the incident report](calibration/results/gello_drop_20261113_report.md).

The user selected relative control. `calibration/gello_relative.py` reads the real servos directly and requires Piper already enabled with fresh healthy CAN MOVE-J feedback. The mapping is `q_reference + signs * (leader - leader_reference)` in degrees, with encoder revolution alignment. Signs are `[1,1,1,1,-1,1]`. **The reference is persisted in `calibration/gello_reference.json` and reused across restarts. Never silently recapture it from current poses.** It was restored from `gello_relative_gripper_live_20261113`, the session the user confirmed was working. An incorrect recapture during a prior restart created an approximately 87 degree J2 mismatch; `--rejoin` now performs a checked, coordinated return at up to 5 degrees/second before direct following. Encoder-zero calibration is not changed.

- Current flags are `--direct --full-range --gripper --seconds 0`. The arm uses direct targets at a requested 50 Hz and 100% controller speed, matching the old integration's settings. The queried motor speed limits are 0.3 rad/s (about 17.19 degrees/second); they were not changed. Joint bounds remain, including conservative J6 ±120 degrees. The 1 degree/second and ±10 degree defaults apply only when launching without the current flags.
- Gripper uses servo 7's saved **110 degree open / 57 degree closed** endpoints and the live queried **100 mm stroke**. Aperture is sent in SDK **0.001 mm units**, with 0.5 N·m effort and zero-calibration flag 0. The user confirmed correct opening/closing. Gripper motion is absolute even though the arm uses a relative mapping.
- Software faults latch the latest verified measured arm/gripper positions and prevent further following; they do not send quick-stop, reset, disable, or mode recovery. This requests holding but cannot guarantee support if the hardware/controller has failed. Normal STOP/SIGINT/SIGTERM also requests the measured positions. SIGKILL/power loss are not normal stopping mechanisms.
- Startup now requires actual CAN MOVE-J feedback with teaching off, in addition to enabled driver flags. Standby after quick-stop is rejected; this script never clears a latched stop automatically.
- Passive CAN feedback now runs in a **separate process** (`process_feedback.py`) so serial/SDK Python work cannot starve its receive thread. Only the latest state crosses shared memory; there is no accumulating IPC queue. The SDK receiver subscribes only to status and limit replies. Per-stream ages/gaps, queue drops, receiver-process health, and shared-state age are published in `health.json` every second. The joint/status/gripper 150 ms and motor-status 250 ms thresholds remain unchanged. A prior same-process session accumulated 3,455 receive-queue drops and stopped after a 250.8 ms motor-status gap despite healthy hardware.
- The 140 mm flange-height guard is a local check, not complete collision detection. A low requested pose now holds the last allowed arm target and records `workspace_blocked=true`, while gripper/teleoperation stay active. Moving GELLO back into the allowed region resumes following. A measured arm pose below the guard still triggers a fault. The previous implementation exited on a rejected target; this caused a later loss of following without a motor fault.
- Preview omits motion commands; execution explicitly requires `--execute`. Twenty-six offline tests pass, including persistent-reference restart behavior, shared-state decoding/receiver-failure checks, stop handling, workspace rejection/resumption and gripper units. A read-only CPU-contention check received 200 status frames during one second of parent CPU work with zero receiver drops. The user confirmed direct following and gripper behavior. The isolated receiver's longer live health evidence is recorded with the latest session.
- The isolated session subsequently passed **five minutes continuously active with zero receiver drops**, normal CAN MOVE-J/status/error, and maximum motor interarrival gap below 28 ms. Evidence: `gello_isolated_live_20261113/receiver_validation.json` and its sampled JSONL. Main control used about one CPU core while the independent receiver used about 8% of a core. This verifies the observed run; continue checking current `ACTIVE` and health timestamps before interaction.
- `--seconds 0` runs until STOP, a signal, or a fault. This is not yet a camera-integrated training recorder; motion logs are diagnostic.

Example launch (choose a new output directory each time):

```bash
~/gello_software/.venv/bin/python -u \
  ~/diffpol/calibration/gello_relative.py --execute --direct --full-range \
  --gripper --seconds 0 --rejoin \
  --out ~/diffpol/calibration/results/gello_session_NEW
```

Stop the currently documented session while requesting holding:

```bash
touch ~/diffpol/calibration/results/gello_isolated_live_20261113/STOP
```

The saved reference defines the mapping independently of process startup. For example, a +5 degree leader change asks for a +5 degree follower change (J5 sign reversed). A restart preserves that mapping and requires controlled rejoining if measured poses differ substantially. Piper's all-zero target is a physical pose, distinct from recalibrating encoder zeros. The earlier request to put J1–J5 at zero while retaining J6 was completed before teleoperation; it is not an instruction to re-zero on each restart.

That zero-pose move completed in six bounded segments at 0.5 degree/second. Independent passive verification measured **`[0, 0, 0, 0, 0, 71.998]` degrees**, all six motors enabled, arm status/error zero. J6's target was fixed at 71.997 degrees throughout. No gripper or zero-calibration commands were used. Evidence: `calibration/results/gello_zero_except_j6_20261113/`. A ten-minute relative session was subsequently launched into `gello_relative_live_20261113` but exited on the watchdog fault described above. At the zero reference J2 could move positive and J3 negative within conservative joint limits; outward requests were clamped.

The existing GELLO virtual environment has `dynamixel_sdk`, `numpy`, `tyro`, `omegaconf`, and `piper_sdk`; it currently lacks `pygame`, which the stock recording UI requires.

## Prior work and startup behavior

The existing integration is in **`/home/arnav/gello_software`**:

- `PIPER_INTEGRATION_GUIDE.md`: prior setup guide; use implementation and latest project notes when they differ.
- `configs/piper.yaml`: six arm servos, gripper servo 7, 50 Hz, port above. Stored offsets `[0, 3.142, 0, 3.142, 4.712, 1.571]`, signs `[1, 1, 1, 1, -1, 1]`, gripper endpoints `[7, 110, 57]` degrees. These are prior calibration values, not freshly validated.
- `configs/piper_no_gripper.yaml`: different J1 offset (`6.283`) and `can1`; do not interchange configs without checking alignment.
- `scripts/gello_get_offset.py`: finds offsets for a manually established matching reference pose; it is not automatic physical homing. The driver it instantiates has side effects and a fake fallback.
- `gello/robots/dynamixel.py`: computes leader joint targets as `(encoder_angle - offset) * sign`; leader torque is disabled for passive hand movement. Gripper output is **0=open, 1=closed**.
- `gello/robots/piper.py`: follower implementation. Its constructor enables motors and closes the gripper. Every joint command selects MOVE-J with a **100% speed setting**. It lacks the current calibration helper's freshness, tracking, and workspace guards.
- `gello/dynamixel/driver.py`: defaults `use_fake_fallback=True`; failed initialization can produce simulated readings. It also attempts process killing/permission repair. Hardware collection must fail closed and avoid those recovery side effects.

Read [camera_calibration.md](camera_calibration.md) before any arm interaction. Its latest handoff supersedes older `piper_info.md` CAN naming and preserves the arm's enabled holding state. Historical state is not a fresh telemetry check.

Before supervised teleoperation:

1. Confirm real replies from all expected leader IDs. Read changing encoder positions while moving the leader alone; keep Piper disconnected from the command loop.
2. Verify offsets, signs, wrap handling, and gripper endpoints against actual follower feedback. Establish a matching start pose and reject large initial differences before handing over control.
3. The old `gello_software` Piper class still misinterprets normalized gripper closure as metres and uses an outdated 80 mm feedback normalization. The new controller fixes the mapping using queried stroke and physical aperture; do not switch back to the old class unchanged.
4. Use fresh passive Piper feedback, valid holding targets, conservative joint/workspace limits, speed and acceleration limits, and stale-feedback/fault/tracking watchdogs. Preserve holding when recording stops. Enable only if needed after checking state; do not reset, home, or close the gripper as connection initialization.
5. Add both Orbbec camera streams and synchronized logging before collecting training demonstrations. Verify fingertip visibility; the last calibration notes say fingertips were not clearly visible in the wrist view.

## Existing recorder

The stock invocation, **after correcting and validating the integration above**, is:

```bash
cd ~/gello_software
source .venv/bin/activate
python experiments/launch_yaml.py \
  --left-config-path configs/piper.yaml --use-save-interface
```

This is a motion-producing launch command, not a connectivity check. Do not run it unchanged on this setup.

- `S` starts a new episode; `Q` stops recording while teleoperation continues. The pygame window must receive keyboard focus. Recording stop is not an emergency stop.
- Frames are timestamp-named pickles under `~/gello_software/data/GelloAgent/<MMDD_HHMMSS>/` for the command above.
- Saved keys include follower `joint_positions`, `joint_velocities`, `ee_pos_quat`, `gripper_position`, and `control` (the leader action, saved before executing that timestep's action).
- **`launch_yaml.py` constructs `RobotEnv` without cameras**, so this currently saves no images. `run_env.py` also has its camera clients commented out. Existing RealSense camera helpers do not integrate the Orbbecs automatically.
- Filename wall-clock timestamps are not sufficient to establish camera/state/action alignment. The current pickle write is synchronous and would need reevaluation under image logging load.

## Diffusion policy data path

For this setup, a straightforward initial action representation is six absolute joint targets in radians plus gripper aperture in metres. Save both raw leader commands and the final targets actually sent after all mapping/limits, plus measured follower state. Train against the final command targets; preserve measured state as observation.

At each observation timestep record both RGB views, measured six joint angles and gripper aperture, and the corresponding action. Also retain camera frame indices/device timestamps/host monotonic receipt times, robot feedback times, action send times, faults, and episode boundaries/success labels. Keep reset movements outside demonstrations. Use a fixed documented observation/action rate; for example, evaluate a 20–30 Hz image policy while the arm command loop runs at 50 Hz. Check actual throughput and latency before choosing the final rate.

The visual policy learns `recent RGB + measured state -> future action sequence`. At execution, apply a short prefix of that sequence, observe again, and replan. Use the same preprocessing, units, action conventions and bounded controller at training and deployment. GELLO supplies demonstrations and is not required for autonomous inference.

The [reference Diffusion Policy implementation](https://github.com/real-stanford/diffusion_policy) uses task-specific dataset adapters and Zarr replay buffers with episode boundaries in `meta/episode_ends`. This repo currently has camera/arm calibration utilities, not a configured training pipeline. Required remaining implementation is the guarded GELLO-to-Piper controller, Orbbec recorder integration, dataset conversion/adapter, task configuration and policy runner. The existing `demo_to_gdict.py` conversion is for another behavior-cloning stack, not a ready-made Diffusion Policy adapter.

Collect a small set of successful pilot demonstrations first, inspect alignment and playback, then expand across relevant object placements and task variation. Split validation by complete episodes. RGB policies can use images directly without explicit camera extrinsics, but timing still needs validation; the completed hand-eye calibration does not settle observation/action latency. Train on a suitable GPU machine and benchmark policy inference on this Jetson before selecting a deployment rate.
