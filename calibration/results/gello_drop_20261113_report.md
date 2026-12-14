# GELLO relative trial: drop and loss of following

## Established sequence

1. All seven leader servos replied at 57600 baud; torque registers were zero. Piper had fresh normal CAN MOVE-J feedback with all drivers enabled.
2. The user requested J1–J5 at zero while preserving J6. Six bounded 0.5 degree/second moves completed. Independent passive verification measured `[0,0,0,0,0,71.998]` degrees with status/error zero and all drivers enabled. Gripper and encoder calibration were not commanded.
3. The relative session started at 21:43 UTC and logged 487 control iterations over 25.335 seconds. The leader barely changed during this interval; the follower stayed at zero except for about 0.06 degree J1 encoder variation. There is no recorded large movement target before the failure. Logs: `gello_relative_live_20261113/reference.json`, `motion.jsonl`, `session.json`, and sibling console log.
4. The independent watchdog raised `Stale motor-status feedback`. The first implementation called `MotionCtrl_1(1,0,0)` in the watchdog, and again in its outer exception handler, then exited. No raw CAN capture was running at that exact instant, so transmission is established by the code path and SDK call, not an independent frame trace.
5. The user reported that the arm dropped and moving GELLO no longer moved Piper. [AgileX explains](https://github.com/agilexrobotics/piper_sdk/issues/20) that this quick-stop command causes damped descent and prevents subsequent motion commands until a reset. This directly matches both symptoms. The controller should not have used it for a software telemetry timeout.
6. Passive capture at 21:44:57 UTC showed `ctrl_mode=0` (standby), normal status/error zero, all enabled flags still set, 23 V supplies, and no driver faults. Joints were approximately `[0.451,-2.864,1.835,0,21.961,72.123]` degrees. All required streams were present. Driver enabled flags alone did not mean the arm was holding. Kernel CAN bus/error/drop counters were zero. Capture: `gello_drop_20261113_arm/`; fresh camera views: `gello_drop_20261113_rgb/`.

## Feedback timing investigation

No movement, enable/disable, gripper, quick-stop, or reset commands were transmitted during these diagnostic captures. SDK connections used `piper_init=False`.

- An initial read-only control-load reproduction was terminated with status 143 after about 27 s. Its retained samples showed motor ages as high as 214 ms while joint feedback remained fresh. It did not produce a final report; the reason for process termination is not established.
- A separate 55 s reproduction using the original receiver, with leader polling and the SDK receive threads active, saw motor sample ages up to **181 ms**. No threshold violation occurred in that particular run.
- A simultaneous independent raw-CAN capture for 60 s saw motor interarrival gaps no greater than **31 ms**, with no missing required streams. This supports local receive/processing delays rather than persistent loss of motor traffic on the bus. The exact transient that crossed 250 ms in the original live trial was not recorded with per-stream diagnostics, so its underlying cause cannot be proven retrospectively.
- The original raw receiver accepted the entire bus (roughly 3,000 frames/s), although it needed only ten IDs. It had the default receive buffer and no queue-overflow instrumentation. The corrected receiver filters required IDs in the kernel, requests a larger receive buffer, and records per-stream ages/gaps, receive-queue drops, and reader errors. It keeps the existing freshness thresholds.
- Comparison artifacts: `gello_drop_passive_baseline_20261113/`, `gello_drop_independent_bus_20261113/`, and `gello_drop_passive_filtered_20261113/`.
- The completed **55 s filtered run** had **zero freshness errors** and maximum motor sample age **47 ms**, compared with 181 ms in the original-receiver run. These are passive trials, not proof of fault-free live teleoperation.

## Corrections and verification

- Relative-controller software faults now latch the most recent bounded position target without sending quick-stop/reset/disable or selecting a recovery mode. Subsequent follow commands are refused after latching. This requests holding; it cannot guarantee support if hardware or controller state prevents torque.
- Normal stop requests the fresh measured position. Command writes and stop latching are serialized to prevent a late follow command from overriding a stop.
- Startup and continuous checks now require actual CAN MOVE-J feedback with teaching off, rather than trusting enabled flags alone. The current standby state must not be automatically resumed.
- Fourteen offline tests passed, including regressions that forbid quick-stop/reset on telemetry timeout, verify that following cannot resume after a latched stop, and reject standby even with enabled flags. The longer filtered passive comparison is recorded separately. The corrected controller has not yet undergone another live following trial.
- A live **preview-only** check of the corrected startup refused the current standby mode before any movement commands. Its diagnostics recorded mode `[0,1,0]` and zero receive-queue drops; no motion log was created. Evidence: `gello_drop_standby_refusal_20261113/`.

## Recovery status

No reset, re-enable, homing, zero-calibration or gripper command was sent during the initial diagnosis. After the user confirmed that the arm was securely resting, a single supervised recovery was attempted with `recover_piper_hold.py`. It sent one reset, staged the current valid holding target (recovering at most 2.864 degrees on J2 and 1.835 degrees on J3), enabled if needed, and selected CAN MOVE-J at 10%. Before meaningful movement, the controller reported arm status 5 and error 63 (`0x003f`, all six internal motor communication flags). Receiver telemetry remained fresh, zero receive-queue drops were recorded, and host CAN error counters stayed zero. The failure handler sent only the bounded holding target; no second reset or quick-stop was sent. Evidence: `gello_recovery_execute_20261113/report.json` and motion log.

The independent post-fault check found normal standby, all drivers disabled, and joints `[1.197,-2.870,1.309,-0.633,21.363,71.855]` degrees. This matches the earlier pre-power-cycle behavior documented in `control_mode_diagnosis.json`; a physical power cycle previously cleared it, though the underlying firmware/controller cause is not proven. The user has been asked to power-cycle only the supported Piper arm. Recovery and GELLO following remain pending that physical action. After confirmed power cycling, use the recovery helper's `--after-power-cycle` option to omit another reset. Re-read state and limits before continuing.

The prior calibration `arm_step.py` also uses quick-stop on execution faults; that fault response needs deliberate review before relying on it for recovery.

## Confirmed physical power cycle and recovery

The user confirmed a physical Piper power cycle. Fresh passive feedback showed normal standby, teaching off, and all six drivers disabled. All seven GELLO servos still replied. The recovery helper was first previewed, then executed with `--after-power-cycle --supported`: **zero software resets**, measured holding targets staged before activation, and conservative recovery of initial J2/J3 limit excess (2.509 and 0.951 degrees). J1–J5 then ramped to zero at no more than 0.5 degree/second. J6 retained its fresh post-cycle angle.

Recovery completed at **`[0,0,0,0,0,71.847]` degrees** with active CAN MOVE-J feedback and all drivers enabled. No controller fault or receive-queue drop occurred; maximum observed required feedback gap was below 74 ms. Evidence: `gello_postcycle_recovery_execute_20261113/report.json` and `motion.jsonl`; fresh preflight capture is in `gello_postcycle_20261113_arm/` and camera views in `gello_postcycle_20261113_rgb/`.

The corrected relative controller was then launched for up to 30 minutes into `gello_relative_live_fixed_20261113`, with a simultaneous independent 60-second raw CAN capture in `gello_fixed_live_bus_20261113`. Its reference is the recovered zero pose, with 1 degree/second speed and ±10 degree excursions subject to limits. Gripper control remains excluded. Check its `ACTIVE`, motion log, and eventual session report for live status. The original failed session is retained separately; its STOP file does not control this new session. Stop the current session by creating `gello_relative_live_fixed_20261113/STOP`.

## Subsequent user tuning and final reference repair

The user confirmed following, requested removal of the added speed ramp and trial window, then requested gripper following. Direct targets now use requested 50 Hz / 100% controller speed with unchanged queried motor limits; joint bounds and clearance checks remain. Gripper maps leader 110/57 degrees to queried 100 mm aperture using 0.001 mm SDK units and 0.5 N·m effort. The user confirmed correct opening/closing.

A later low requested pose triggered the old 140 mm clearance guard and exited the gripper session. No quick-stop/reset was sent: independent feedback showed normal active CAN MOVE-J, all drivers enabled, and measured flange height approximately 143 mm. The guard was changed to reject low requested targets while keeping following and gripper polling alive; returning GELLO to allowed space resumes motion. The session timeout was removed (`--seconds 0`).

Restarting after that guard exit incorrectly recaptured current positions, causing an approximately 87 degree J2 mapping shift. The user identified this. Following was paused normally. The last user-confirmed working mapping from `gello_relative_gripper_live_20261113/reference.json` was restored into **`calibration/gello_reference.json`**. Restarts now reuse that file; a large mismatch requires explicit `--rejoin` rather than silently redefining the mapping. A checked, coordinated 5 degree/second return completed successfully before resuming direct control. Twenty-three offline tests pass, including saved-reference restart behavior, workspace rejection/resumption, gripper units and safe stop latching.

**Current session: `gello_persistent_live_20261113`, PID recorded in its `ACTIVE` file.** Direct arm and gripper following remain enabled with no trial window or session timeout. Rejoin and post-rejoin tracking evidence is in `gello_persistent_reference_validation_20261113.json`. Current operating notes are in `../../gello_info.md`. Stop by creating this session's `STOP` file. Earlier session paths and blocked states in this report are historical.

## Confirmed receive-queue overflow and process isolation

The persistent-reference session subsequently exited on a 250.8 ms `0x264` motor-status age. Its final diagnostics established **3,455 kernel socket receive-queue drops** and a 260.4 ms maximum `0x264` arrival gap. Joint/status/gripper streams were still fresh, all motor flags were `0x40`, and mode remained CAN MOVE-J with status/error zero. The corrected fault handler requested the latest verified measured pose, without quick-stop/reset or reference changes. An independent passive check again found healthy active holding. This establishes local queue overflow as the proximate receive problem; it is not evidence of a new robot communication fault.

`process_feedback.py` now runs passive reception in a separate process, isolated from the SDK/serial interpreter's Python thread contention. Only latest values, arrival times and counters cross a fixed shared-memory array; there is no accumulating inter-process message queue. Worker exit, stale shared-state heartbeat, missing streams, motor/gripper faults and the original per-stream freshness thresholds still fail closed. The SDK process subscribes only to status and limit/configuration replies, avoiding duplicate high-rate motor parsing.

Twenty-six offline checks passed, including shared numeric flag decoding, worker-exit detection and preservation of the original motor freshness threshold. A read-only live stress check kept the parent CPU busy for one second; the receiver still collected 200 status frames, with zero drops and motor arrival gaps below 26 ms. Evidence: `gello_process_receiver_stress_20261113.json`.

**Latest session: `gello_isolated_live_20261113`.** It preserves `calibration/gello_reference.json`, uses direct/full-range arm and calibrated gripper following, has no session timeout, and completed the small controlled rejoin. `health.json` is atomically refreshed once per second with receiver PID/aliveness, shared-state age, per-stream ages/gaps/counts and queue drops. Live validation samples and the final validation summary are in that session directory. Use its STOP file to end following; the previous persistent-reference session is historical.

The isolated live session passed **five minutes continuously active with zero receive-queue drops** and maximum motor arrival gaps below 28 ms. All sampled modes were CAN MOVE-J with normal status/error and enabled driver flags. The saved mapping remained unchanged. The controller was left running with arm/gripper following enabled and no session timeout. Validation is in `gello_isolated_live_20261113/receiver_validation.json` and `receiver_validation.jsonl`; this is evidence for that run rather than a guarantee against later hardware or communication faults.

## Final J6 fault and user-requested session end

During later user motion the isolated controller received real J6 flags `0xb4`: driver overcurrent, collision, driver error and stall, with J6 disabled. Other motors remained enabled and CAN receive drops stayed zero. J6 feedback was near -44.9 degrees, within the software ±120 degree bound; the fault's mechanical cause is not proven. The user reported installing the large Piper's J6 limit bolt. The official user manual section 2.4.2 specifies this bolt; it should not be removed to bypass a stall.

The planned two-minute recording did not begin. The user asked to reset the arm and end the session, then confirmed physical support. Exactly one reset was issued, with no automatic re-enable or gripper commands. Subsequent passive checks showed normal standby, error zero, all six driver flags zero and no motor fault flags. All teleoperation/recording processes are off. Evidence: `piper_session_end_reset_20261113/report.json`; final joints `[-30.087,152.878,-126.307,62.090,47.514,-9.540]` degrees. The saved mapping remains in `calibration/gello_reference.json`.
