# Gemini 305 RGB calibration and timing

Session: 2026-11-13, Jetson, Piper arm. RGB training only. Targets: **AprilTag 36h11, IDs 0, 43, 432; measured outer black-square side length 80 mm (0.08 m), excluding the white margin.** The user corrected the earlier 100 mm assumption. All current geometry below uses 80 mm.

## Read this first: handoff for the next session

- **Final physical power-off preparation:** at the user's explicit request, all Piper arm drivers and gripper were disabled and all seven GELLO torque-enable registers verified zero. No robot/camera/recording process remains; SDK/serial connections closed. See `calibration/results/poweroff_ready_20261113.json`. The user is switching the hardware off. Any later session must re-detect power/USB/CAN and start from disabled state; earlier holding/live notes are historical.
- **Final session state, user-requested reset/end:** after the user confirmed physically supporting Piper, exactly one `MotionCtrl_1(2,0,0)` reset was sent. Two seconds of subsequent passive checks showed normal standby, error zero, **all six drivers disabled, no motor fault flags**. Final joints were approximately `[-30.087,152.878,-126.307,62.090,47.514,-9.540]°`. No enable, gripper command, or restart followed; no controller or recording process remains. Evidence: `calibration/results/piper_session_end_reset_20261113/report.json`. **Do not automatically restart control or recording.** The requested two-minute recording never started. Preserve `calibration/gello_reference.json`; earlier live/holding notes below are historical.
- **Firmware speed-unit correction discovered during J6 research:** current official SDK release notes state raw maximum speed uses 0.01 rad/s from firmware V1.5-8 onward. On the previously read S-V1.7-3 controller, raw 300 therefore means 3 rad/s, not the 0.3 rad/s inferred from outdated installed SDK comments. Earlier 17 degree/second statements below are superseded. No configured motor speed was changed. Fix the new controller's metadata/headroom conversion before another live session; see `gello_info.md` and the official release notes.
- **Latest receiver repair/session:** `gello_persistent_live_20261113` later stopped on a **250.8 ms motor-status gap** with **3,455 kernel receive-queue drops**, despite healthy active CAN MOVE-J and enabled motors. Relative calibration was preserved and no quick-stop/reset occurred. CAN reception is now isolated in a dedicated process with shared latest-state memory; SDK reception is restricted to status/limit replies. **Current session: `calibration/results/gello_isolated_live_20261113`**, continuous direct arm + gripper following using the same persistent reference. Inspect `ACTIVE`, `health.json` (updated once/second), and console before other arm access. Twenty-six offline tests and a read-only parent CPU-contention check passed. Freshness limits were not relaxed. Earlier session paths below are historical.
- **Latest GELLO configuration:** current session `calibration/results/gello_persistent_live_20261113` uses direct relative arm targets, full queried/conservative joint range, gripper following, and no session timeout. Check `ACTIVE` and logs before touching hardware. **Relative mapping is now persisted in `calibration/gello_reference.json` and must survive restarts.** It was restored from the last user-confirmed working gripper session; `--rejoin` performs a checked, coordinated return if needed. A prior restart incorrectly recaptured current poses, creating an ~87 degree J2 mismatch. The 140 mm target-height guard now rejects low targets without exiting; measured-height violations and hardware/feedback faults still stop following while requesting holding. The gripper maps leader 110/57 degrees to queried 100 mm opening, 0.5 N·m effort, zero-setting flag 0. The user confirmed correct arm and gripper behavior. See [current GELLO notes](gello_info.md). Earlier session paths/blocked states below are historical.
- **Superseding successful recovery:** the user confirmed a physical Piper power cycle. Fresh checks were healthy; `recover_piper_hold.py --after-power-cycle --execute --supported` completed with **zero software resets**, restoring **`[0,0,0,0,0,71.847]°`**, active CAN MOVE-J and all drivers enabled. No faults or receive-queue drops; required feedback gaps stayed below 74 ms. Evidence: `calibration/results/gello_postcycle_recovery_execute_20261113/`. The corrected relative GELLO session is in **`gello_relative_live_fixed_20261113`**, launched for up to 30 minutes; check its `ACTIVE` and logs before any other arm controller. Its STOP file ends following while requesting holding. A simultaneous independent bus capture is in `gello_fixed_live_bus_20261113`. Gripper and encoder-zero calibration remain unchanged. Earlier blocked recovery notes below are historical.
- **Latest recovery attempt after user confirmed secure resting:** one software reset, valid holding target, enable-if-needed and MOVE-J selection reproduced controller status 5 / error `0x003f` before meaningful movement. The corrected receiver stayed fresh, with zero queue drops and host CAN errors. No reset/quick-stop retry was sent. Independent passive feedback then showed normal standby with all six drivers disabled. **Physical Piper power cycle requested; recovery and GELLO following remain pending.** Evidence: `calibration/results/gello_recovery_execute_20261113/report.json`, `gello_recovery_fault_20261113_arm/`. A confirmed post-power-cycle recovery should omit another reset (`recover_piper_hold.py --after-power-cycle`) and re-read current state/limits first. Gripper and joint-zero calibration remain unchanged.
- **Superseding arm status, GELLO trial at 21:43 UTC:** after the user-requested J1–J5 zero move (J6 retained near 72°), the first relative controller exited after about 25 s on stale motor-status feedback and sent quick-stop. The user reported a drop. AgileX documents that quick-stop permits damped descent and blocks commands until reset. The 21:44:57 UTC passive check showed standby (`ctrl_mode=0`), status/error zero, enabled driver flags, and joints approximately `[0.451,-2.864,1.835,0,21.961,72.123]°`. **Enabled flags do not establish holding. No reset/re-enable/recovery has been sent during this investigation.** The controller's fault handler and receive filtering have been corrected and tested offline/passively; live following remains unvalidated. See [incident report](calibration/results/gello_drop_20261113_report.md). Obtain a fresh state and arrange physical support before any reset, which can remove support. Earlier successful holding handoffs below are historical.
- **Hand–eye collection and held-out evaluation complete, 2026-11-13:** **27 poses (22 fit / 5 held out)**. Held-out image RMS **3.51 px**, branch-conditioned tag consistency **4.36 mm / 0.91° RMS**. Results remain provisional for precision work. [Results and limitations](#hand-eye-results-2026-11-13), [transform JSON](calibration/results/handeye_20261113/result.json). Arm left enabled holding; camera-to-robot timing remains pending.
- **Historical permission blocker, 18:17 UTC — resolved:** USB/raw-CAN access was restored before collection. The failed passive attempt below is retained as an execution-permission diagnostic, not an arm fault.
- **Persistent user instruction:** leave the arm powered, engaged, and holding its current pose. Collection preserved the existing enabled state. Do not reset, disengage or command the gripper as cleanup or connection initialization.
- **Successful arm test after user power cycle, 2026-11-13 18:05 UTC:** J1 moved **+9.988°**, from **−0.748° to +9.240°**, against a +10° target. Maximum commanded ramp was 0.5°/s; holding/recovery plus trajectory took 25.7 s. Initial J2/J3 offsets were recovered to 0° (+2.505° / −2.137°); J4–J6 held near their measured positions. Final maximum six-joint target error was 0.036°. [Verification](calibration/results/powercycle_j1_move/verification.json), [motion log](calibration/results/powercycle_j1_move/motion.jsonl), [raw CAN capture](calibration/results/powercycle_j1_capture/frames.jsonl).
- **Fault diagnosis:** all-six communication fault `0x003f` was reproducible approximately 0.508 s after entering CAN MOVE-J before the physical power cycle, even though standby activation succeeded. Driver voltage samples stayed at least 23.0 V and host CAN bus-error counters stayed zero. After the user power-cycled arm power, the same guarded MOVE-J sequence succeeded; the 50 s capture had status/error zero throughout and every driver remained enabled after activation. This is consistent with a stale controller/driver mode state; **the exact internal cause is not proven and a persistent hardware defect has not been established**. The installed SDK says reset is required when leaving teaching/MIT mode for position-speed control. Ending teaching alone did not clear this session's fault. Do not repeatedly reset/re-enable if it recurs. [Pre-cycle diagnosis](calibration/results/control_mode_diagnosis.json), [standby activation](calibration/results/enable_standby/report.json), [failed mode-transition attempt](calibration/results/j1_plus5_move/error.txt), [successful capture report](calibration/results/powercycle_j1_capture/report.json). Earlier restricted-session access failures were execution permissions, not arm faults.
- Project directory: `/home/arnav/diffpol`. Python interpreter: `/home/arnav/orbbec_env/bin/python`. This directory is not currently a Git repository. The user authorized camera/arm access and slow calibration movements; the requested +10° J1 diagnostic is now completed.
- **Latest arm hardware check: 2026-11-13 18:42:56–18:43:01 UTC**, [passive report](calibration/results/handeye_20261113_final_arm/report.json). Normal CAN MOVE-J, error zero, teaching off, all six motors enabled holding, driver flags `0x40`, reported supply 23.0 V. Latest driver temperatures 36–46°C and motor temperatures 27–38°C; no temperature faults. Verified `can0` is `gs_usb` at USB path `1-2.1:1.0`, 1 Mbit/s, host bus errors zero. No recording/control process remains. Re-read live state before later motion.
- Latest measured joint angles, degrees: **`[9.237, 11.964, -13.963, 8.003, 36.987, 72.022]`**. All joints are within queried/conservative limits. Do not reuse the old static wrist-to-context transform; compute it from current flange feedback and the calibrated fixed transforms.
- Both cameras' auto exposure and auto white balance read back as **enabled**. No recording or robot-control process is left running at session end. Firmware: cameras **1.0.70**; arm controller **S-V1.7-3**. Full Access enabled USB and CAN access in this session; if devices disappear next session, check the execution permissions before diagnosing missing hardware.
- Completed: RGB inspection/role identification, factory-intrinsic export, tag detection, corrected static geometry, shared-light timing, bounded local motion, **hand–eye/base-tag fitting and held-out evaluation, plus a provisional context-to-base pose**. **Not completed: independent absolute-accuracy validation, camera-to-robot timing, deployment-ready latency correction, gripper-tip/TCP calibration, or full-workspace validation.**
- The earlier motion-control blocker cleared after the user power cycle. This session added 26 successful local slow moves without motor faults; one read-only limit query was refused before motion and recovered after investigation. This does not establish full-workspace reliability.
- The **80 mm black-square measurement is now confirmed by the user**. The geometry tool's default is 0.08 m. [static_geometry.json](calibration/results/static_geometry.json) and [static_geometry_80mm.json](calibration/results/static_geometry_80mm.json) are the corrected results. [static_geometry_100mm_SUPERSEDED.json](calibration/results/static_geometry_100mm_SUPERSEDED.json) is retained only as an obsolete archive: its metric translations are 25% too large. Pixel coordinates, reprojection errors, viewing angles, and timing are unaffected by the size correction. Physical pose accuracy is still unvalidated.
- Ten offline checks pass, including synthetic hand–eye recovery on unseen poses, SDK FK agreement, 80 mm geometry, feedback guards and passive decoder agreement. No firmware, joint-zero calibration, configured limits, gripper state or controller gains were changed.
- Latest final images: [context](calibration/results/handeye_20261113/pose_026/CV2L7610012F_00_tags.png), [wrist](calibration/results/handeye_20261113/pose_026/CV2L7610005W_00_tags.png). Both use 1280×800 RGB. Context decodes 0/43; wrist reliably decodes 0. Fingertips are still not clearly visible in the wrist view; final-task viewpoint suitability remains separate from geometric calibration.

Environment versions: Python **3.10.12**, `pyorbbecsdk2` **2.1.3** (import `pyorbbecsdk`), `piper_sdk` **0.6.1**, OpenCV **4.5.4** with ArUco support, NumPy **1.21.5**, SciPy **1.8.0**. SDK source references: `/home/arnav/pyorbbecsdk` and `/home/arnav/piper_sdk`; the actual imported Piper package is `/home/arnav/.local/lib/python3.10/site-packages/piper_sdk`, so inspect the imported implementation when debugging rather than assuming every repository checkout matches it.

### Next session's starting sequence

1. Read this document and the [latest passive handoff JSON](calibration/results/handeye_20261113_final_arm/report.json). Re-identify the `gs_usb` adapter by driver and USB path; names switched since the original `piper_info.md`. Confirm fresh joint/status/motor feedback and motor-enable state without commanding motion. **The arm was deliberately left enabled in CAN MOVE-J; preserve that state instead of resetting/re-enabling as initialization.** Avoid constructing `gello.robots.piper.PiperRobot`, which enables motors and commands the gripper in its constructor. SDK passive connection is `ConnectPort(piper_init=False)`.
2. Verify normal status, fresh joint and driver feedback, and the present enable state before selecting a motion mode. Standby enable alone did not prove healthy motion in this session; the successful +10° J1 test followed a physical power cycle. Keep bounded tracking/fault watchdogs active. Controller reset/disable can remove support and cause sag; do not run them as routine initialization.
3. Capture new images before choosing any movement, because the joint pose changed after the original geometric capture. Confirm clearance, cable slack, fingertip visibility, and that the fixed tags have not moved. The last wrist view could already detect tag 0, so visibility does not require a blind search.
4. Review the completed [hand–eye results](#hand-eye-results-2026-11-13) and residual limits before using the transforms. Further geometric work should investigate systematic errors or independently validate physical placement. Repeat collection if the mount changes; keep fixed targets unchanged during any new dataset. Preserve enabled holding between supervised movements and at session end.
5. Run the camera-to-robot timing experiment and repeat camera timing under the final data-collection workload. Preserve raw timestamps; do not install a precise constant offset based on the first light test. Use the confirmed **0.08 m** black-square size for every metric tag pose.

## Hand-eye results (2026-11-13)

**Collection, fitting, and held-out evaluation are complete.** Recorded **27 settled poses: 22 training poses (`pose_000`–`pose_021`) and five new held-out poses (`pose_022`–`pose_026`)**. The resulting geometry is **provisional for precision manipulation** because measured residuals exceed image-corner noise and no independent physical metrology was performed. Final transforms are in [result.json](calibration/results/handeye_20261113/result.json); plots and execution evidence are in [session_report.json](calibration/results/handeye_20261113/session_report.json).

| Measurement | Training, 22 poses | Held out, 5 poses |
|---|---:|---:|
| Tag-corner reprojection RMS, pooled over poses | 4.13 px | **3.51 px** |
| Worst pose's corner RMS | 8.85 px | 4.79 px |
| Tag-in-base translation consistency RMS | 6.19 mm | **4.36 mm** |
| Tag-in-base rotation consistency RMS | 0.81° | **0.91°** |

**Interpretation of validation:** held-out pixel predictions are the primary independent image check. The millimetre/degree values compare the inferred fixed tag pose across stops, using a planar-PnP branch selected for consistency with the fitted geometry; they are **branch-conditioned internal consistency, not measured absolute robot positioning accuracy**. No held-out pixels were used in fitting the hand–eye/base-tag transforms or selecting the context-camera branch. Re-running the solve with all five holdouts excluded reproduced the pre-validation frozen transforms within `1e-10`. [Validation protocol](calibration/results/handeye_20261113/validation_protocol.json), [frozen training-only fit](calibration/results/handeye_20261113/frozen_training22.json).

### Estimated transforms and mounting angle

`T_A_B` maps coordinates in B into A. **JSON translations are metres; the summary table below uses millimetres.** Euler values are SciPy extrinsic `xyz` angles in degrees, with `R = Rz(yaw) @ Ry(pitch) @ Rx(roll)`; use the full matrices in the JSON for computation. Flange means the installed SDK's modified-DH link 6 with `dh_is_offset=1`, not an assumed gripper-tip frame. Camera optical axes are x right, y down, z forward.

| Transform | Translation [x, y, z], mm | Euler [roll, pitch, yaw], degrees |
|---|---|---|
| `T_flange_wrist_camera` — Wrist optical frame in flange | [-6.90, 59.40, 85.85] | [-12.95, -0.08, -163.62] |
| `T_base_tag0` — Tag 0 in robot base | [483.26, -1.56, 12.76] | [-0.64, -0.05, 88.57] |
| `T_base_context_camera` — Context optical frame in robot base | [584.38, 534.83, 802.55] | [-140.92, 10.14, 143.13] |

The wrist camera's optical axis is approximately **12.95° from flange +Z**, estimated from the data. This is not its angle below the table, which changes with arm pose. At robot pose `G`, the wrist camera's base pose is `G @ T_flange_wrist_camera`; its relative pose in the fixed context camera is `inverse(T_base_context_camera) @ G @ T_flange_wrist_camera`.

Whole-pose bootstrap, **40/40 successful resamples**, gives wrist-mount translation standard deviations **[3.50, 4.28, 3.15] mm** along flange x/y/z and a **1.43°** 95th-percentile angular deviation from the full-data fit. This measures sensitivity to this dataset; it excludes systematic tag-size, tag-flatness, camera-intrinsic and robot-kinematic errors. Training rotation changes span **42.76°** between poses; relative-rotation singular values are **[4.69, 2.87, 2.69]**, demonstrating excitation about more than one axis. The fit Jacobian condition number is **198.2** for radians/metres and depends on parameter scaling.

### Context camera and second-tag check

The context pose is derived against the same fixed tag 0. Both positive-depth planar candidates remain in `result.json`. Candidate **0** is preferred: a separate tag-43 base pose fitted from **two stable, uncorrected training wrist views** predicts context tag-43 corners at **9.34 px RMS**, versus **48.63 px** for the alternative candidate. With the wrist transform fixed, two square views suffice to constrain this tag pose, but provide limited redundancy. Other wrist tag-43 detections required bit recovery or did not pass the quality gates and were excluded; tag 432 was not used in the solve.

The **9.34 px second-tag discrepancy is material**, so the context-to-base result should also remain provisional for precision work. No held-out wrist views of tag 43 passed the uncorrected-detection gates; this is a two-view cross-camera consistency check, not independent absolute calibration. Held-out context tag-0 reprojection is **0.76 px RMS**, which measures camera/tag stability only: the hand–eye/base transforms cancel algebraically in that check. Neither that small value nor an individual tag's low four-corner PnP fit establishes metric accuracy.

### Acquisition, motion evidence, and final state

- Both cameras: **1280×800 RGB YUYV, nominal 30 FPS**, factory intrinsics and full eight-coefficient Brown–Conrady rational distortion retained. Tag family 36h11; user-confirmed **80 mm outer black square**. Tag 0 was decoded without correction at every stop. Each pose contains **six raw images per camera**, contemporaneous measured joint feedback, full pose candidates and timestamps: **162 images per camera**. No primary calibration poses were rejected; maximum within-stop coordinate standard deviation was **0.223 px**.
- Continuous metadata logs contain **31,960 wrist frames / 31,985 context frames**, approximately **30.022 FPS** on each device clock and **zero frame-index gaps or nonincreasing indices within recording segments**. Acquisition has an explicit restart pause; this was not continuous gap-free wall-clock recording. Segment 0 and segment 2 carry RGB frames; segment 1's attempted startup produced none. Automatic exposure and white balance remained enabled and were read back enabled at the end. Save raw timestamps: this experiment does not estimate camera/robot latency.
- **26 successful local moves**, commanded at no more than **0.5°/s**, with at most **0.01°** between logged command increments. Maximum logged joint tracking error was **0.320°** and maximum final target error across successful moves **0.048°**. All recorded arm-status frames reported zero error and every observed driver stayed enabled without fault flags. Driver voltage remained **23.0 V**. These movements validate this local region only; flange-height and image checks are not complete collision checking.
- One extra attempt, `move_021`, was refused **before motion** because a read-only motor-limit reply was missing. No plan/motion log or controller stop was generated. Fresh passive telemetry confirmed the unchanged enabled hold. Read-only limit queries now retry missing replies at most three times; motion still requires all live limits and fresh healthy feedback. [Refusal](calibration/results/handeye_20261113/move_021/error.txt), [passive recheck](calibration/results/handeye_20261113_validation_stop_check/report.json), [successful dry-run recheck](calibration/results/handeye_validation_retry_plan/plan.json).
- The initial recorder exited with status **143** without its final metadata report. Raw logs and all completed poses were retained. A restart's fixed three-second camera startup returned no images, while a subsequent eight-second read-only inspection succeeded; startup now waits up to twelve seconds for fresh frames. The resumed recorder verified the same camera serials/profiles/intrinsics and the existing enabled pose. Final acquisition exited cleanly. [Camera recheck](calibration/results/handeye_validation_camera_recheck/report.json), [final recorder report](calibration/results/handeye_20261113/session_final.json). No conclusion about the cause of the initial process exit is established.
- Raw CAN contains **no `0x150` stop/reset/teaching commands, no `0x471` enable/disable, no `0x475` joint configuration, and no `0x159` gripper commands** during collection. No firmware, zero positions, configured limits, or controller gains were changed.
- **Final independent passive check: 18:42:56–18:43:01 UTC**, normal CAN MOVE-J, error zero, teaching off, all six motors enabled holding. Latest joints: **`[9.237, 11.964, -13.963, 8.003, 36.987, 72.022]` degrees**. Latest driver temperatures **36–46°C**, motor temperatures **27–38°C**, all driver flags `0x40`, reported supply **23.0 V**. Host CAN bus-error and packet-error counters stayed zero. No recording or robot-control process was left running. [Final passive report](calibration/results/handeye_20261113_final_arm/report.json).

The initial lift increased flange height by approximately 29 mm. Across the dataset, flange height ranged **183.8–277.8 mm** in the nominal kinematic model, with approximately **28.7 / 36.6 / 94.1 mm** translation spans along base x/y/z. This remains a local folded-arm calibration, not a validation throughout the workspace.

### Residual diagnosis and remaining work

The image corners were substantially steadier than the multi-pose residuals, and one training pose still has **8.85 px** corner RMS. An offline check using the first sixteen poses compared the current link-6 model (**3.48 px RMS**) with a camera rigidly attached upstream of J6 (**18.62 px**), strongly disfavoring the latter. Switching the SDK's DH offset convention did not resolve the error (**3.57 px RMS**). Controller end-pose feedback agreed with the installed link-6 FK within approximately **0.004 mm / 0.003°** at two checked poses; this verifies controller/software consistency, not physical kinematic accuracy. The worst inspected pose had fresh frames, stationary feedback and low single-image PnP error. [Diagnostic evidence](calibration/results/handeye_20261113/frame_model_diagnostic.json).

Physical robot kinematics, mounting compliance, factory intrinsics and target geometry remain possible sources of systematic error; their individual contributions were not identified. **Use these transforms for diagnostics and coarse geometric work; independently validate/refine before relying on precision contact or absolute placement.** Camera-to-robot timing, deployment latency correction and the gripper-tip/TCP transform remain unmeasured. Recalibrate if a camera mount changes; the tag-to-base result also becomes stale if the reference tag moves.

[Validation plot](calibration/results/handeye_20261113/calibration_validation.png), [wrist-view contact sheet](calibration/results/handeye_20261113/calibration_contact_sheet.png), [last wrist view](calibration/results/handeye_20261113/pose_026/CV2L7610005W_00_tags.png), [last context view](calibration/results/handeye_20261113/pose_026/CV2L7610012F_00_tags.png).

Offline checks: **10 tests pass**, covering existing tag/timing/feedback decoding guards, SDK FK matrix agreement, and noisy synthetic hand–eye recovery with unseen poses. Scripts: [recorder](calibration/collect_handeye.py), [bounded motion](calibration/arm_step.py), [solver](calibration/solve_handeye.py), [offline report](calibration/report_handeye_session.py). To reproduce the final numerical solve without hardware:

```bash
/home/arnav/orbbec_env/bin/python calibration/solve_handeye.py \
  calibration/results/handeye_20261113 \
  --holdout pose_022 pose_023 pose_024 pose_025 pose_026 --bootstrap 40 \
  --out /tmp/handeye_recomputed.json
```

## Audible holding beat: passive check at 2026-11-13 18:19 UTC

The user reported a regular beat around 2–3 Hz while the arm held position, and clarified that it was audible without visible rocking. A **15-second passive raw-CAN capture**, with no application frames transmitted by the diagnostic tool, observed:

- Normal CAN MOVE-J status throughout; arm error zero; all six driver flags `0x40` (enabled, no fault bits). Reported supply voltage stayed at **23.0 V**, driver temperatures were **34–41°C**, and motor temperatures **26–35°C**. Host CAN error counters were zero.
- Reported joint angles J1–J5 were constant in this capture. J6 ranged **69.931–69.982°**, a **0.051°** span. Filtering, encoder quantization, and compliance mean that constant feedback does not exclude small physical vibration.
- Signed high-speed motor-current feedback for **J4 and J5 has a spectral peak at 2.867 Hz**, close to the reported audible beat. About 25% of each current signal's analyzed 0.5–10 Hz spectral power lies in the 2–3.5 Hz band. These are electrical observations, not synchronized acoustic measurements or proof of the sound's cause.
- No motion-control process was found in the process inspection, and the passive capture contains feedback IDs only, with no external control-command frames. This does not exclude internal controller behavior.
- Two stationary RGB snapshots showed tag-0 corner ranges of approximately **0.22 px wrist / 0.27 px context** across the snapshots. These do not establish a continuous vibration amplitude or frequency. Both cameras acquired at approximately 30 FPS with zero frame-index gaps.

**Interpretation:** motors actively vary torque to hold against gravity and disturbances. The data are consistent with small changes in holding effort while reported position remains steady; they do not establish why the current is modulated or certify the sound as normal. Servo corrections, friction/backlash interaction, and acoustic resonance remain hypotheses. [AgileX's discussion of position-hold vibration and planetary-gear backlash](https://github.com/agilexrobotics/piper_sdk/issues/131) concerns an externally moving robot platform; [the MIT-mode twitch discussion](https://github.com/agilexrobotics/piper_sdk/issues/67) concerns a different control mode. Neither proves the cause here. No firmware, gains, motor zeros, or modes were changed to diagnose the sound. Slow calibration collection proceeded with fault/tracking checks and settled-image checks after the user confirmed no visible rocking.

Evidence: [passive report](calibration/results/handeye_pulsing_20261113_arm/report.json), [raw CAN](calibration/results/handeye_pulsing_20261113_arm/frames.jsonl), [current-spectrum analysis](calibration/results/handeye_pulsing_20261113_arm/pulsing_analysis.json), [diagnostic plot](calibration/results/handeye_pulsing_20261113_arm/holding_diagnostic.png), [RGB report](calibration/results/handeye_pulsing_20261113_rgb/report.json). The exploratory `holding_statistics.json` records arbitrary spectral-bin maxima for flat signals; those flat-signal peaks have no physical meaning and are not used for this interpretation.

## Handeye collection attempt: 2026-11-13 18:17 UTC (historical, resolved)

The user authorized completing spatial hand–eye calibration and recording the results here. Collection could not begin because both required live preflight checks failed in the current restricted execution environment:

| Check | Result | Evidence |
|---|---|---|
| Passive arm feedback, `diagnose_arm.py --seconds 3` | Raw CAN socket creation denied: `PermissionError(1, 'Operation not permitted')`. Zero received frames; no live joint, fault, or motor-enable measurements. | [Passive preflight report](calibration/results/handeye_20261113_preflight_arm/report.json) |
| Both RGB cameras, `inspect_rgb.py --width 1280 --height 800 --seconds 5` | `/dev/bus/usb` absent; `RuntimeError('USB devices are hidden from this execution environment.')` before camera enumeration. No images captured. | [Camera failure report](calibration/results/handeye_20261113_preflight_rgb/access_failure.json) |
| Adapter identity through sysfs | `can0` still resolves to USB path `1-2.1:1.0`, driver `gs_usb`; this identifies the adapter but does not verify bus health or robot state. | `/sys/class/net/can0/device/driver` |

**Result:** zero new settled poses, no hand–eye solution, and no held-out validation. No motion, reset, enable, disable, homing, teaching, or gripper commands were sent. The user's reported enabled hold was preserved by sending no commands, but cannot be independently confirmed from this attempt. Existing static geometry remains provisional; the earlier successful arm-state measurements are historical.

The blocker is execution access to USB devices and raw CAN sockets, not evidence of missing cameras or an arm fault. At that time hardware collection remained pending. Access was subsequently restored and the collection documented above was completed.

## Initial measured state (historical; latest state above)

Live USB and SocketCAN access was restored after the user enabled Full Access. Earlier sandbox failures were execution restrictions, not missing cameras. No firmware or joint-zero calibration was changed.

| Role | Serial | Firmware | Connection |
|---|---|---|---|
| Context camera | CV2L7610012F | 1.0.70 | USB3.2 |
| Wrist camera | CV2L7610005W | 1.0.70 | USB3.2 |

The roles were identified from fresh images. Both streams were opened concurrently, RGB YUYV, 848×530 at 30 FPS. Initial capture: [report](calibration/results/initial/report.json), [context image](calibration/results/initial/CV2L7610012F_color_tags.png), [wrist image](calibration/results/initial/CV2L7610005W_color_tags.png).

- Context: 355 frames, 30.022 FPS on the device clock, zero frame-index gaps. IDs 0 and 43 detected in the final raw frame. Mean grayscale intensity 106.8/255; 4.21% below 20; 2.12% above 250, including the bright window. The third tabletop tag is visible but was not decoded in this capture.
- Wrist: 346 frames, 30.022 FPS on the device clock, zero frame-index gaps. ID 0 detected in the final raw frame. Mean grayscale 108.1/255; 0.52% below 20; 0.023% above 250. Another tag is clipped at the lower-left edge. The current view is shallow and contains substantial wall; it is usable for detection but could be improved for tabletop manipulation.
- Both cameras expose factory intrinsics and an eight-coefficient Brown–Conrady rational distortion model (`BROWN_CONRADY_K6`), saved in the report. OpenCV coefficient order is `[k1,k2,p1,p2,k3,k4,k5,k6]`; do not silently truncate or reorder them.
- Both cameras report support for SDK global timestamps. This does **not** mean the two cameras have synchronized exposures or that timestamp mappings have been validated.
- Auto exposure and auto white balance were enabled. No exposure or gain changes were made for the initial inspection.

The verified USB-CAN adapter is **can0**, driver `gs_usb`, bus `1-2.1:1.0`, bitrate 1,000,000. The built-in `mttcan` adapter is can1 and was left untouched. Names changed since the earlier setup notes; identify the adapter each session.

Initial read-only feedback: [raw report](calibration/results/initial_arm.json), [SDK state and forward kinematics](calibration/results/arm_sdk_initial.json). Joint feedback arrives at approximately 200 Hz; motor status at 40 Hz. Initially all six motors were disabled, arm status was normal, and error code was zero. Initial joints, degrees: `[4.107, -2.355, 2.163, 8.076, 19.084, 63.338]`. J2 and J3 were slightly outside the queried command limits; this must be handled before a motion trajectory. The SDK forward-kinematics model with `dh_is_offset=1` agrees with the controller end pose at this sample to approximately 0.01 mm and 0.01 degrees; this is an internal consistency check, not an external accuracy measurement.

Queried command limits in degrees: J1 `[-150,150]`, J2 `[0,180]`, J3 `[-170,0]`, J4 `[-100,100]`, J5 `[-70,70]`, J6 `[-180,180]`. The motion helper conservatively uses J6 `[-120,120]` because older SDK/URDF limits differ. Queried maximum joint speed was **0.3 rad/s** for each joint. A controller speed percentage is not a measured angular speed. Re-query limits in a new session.

### Subsequent findings and completion status

The supported **1280×800 at 30 FPS** profile improves tag sampling: [capture report](calibration/results/highres/report.json). The initially undecoded tag is consistent with ID **432**. OpenCV 4.5.4 sets the AprilTag dictionary's `maxCorrectionBits` to zero by default. An explicit pass allowing at most three corrected bits decodes 432, while IDs 0 and 43 decode without correction. The inspection tool records the pass and correction allowance for every detection. See [corrected context overlay](calibration/results/corrected_tag_inspection/CV2L7610012F_color_tags.png). Three-bit recovery is a decoder setting, not proof that exactly three bits were corrected. Do not confuse a false detection from a different marker dictionary with evidence of a different printed tag family.

[Provisional static geometry](calibration/results/static_geometry.json) retains both positive-depth planar PnP candidates rather than discarding ambiguity silently. Best candidate reprojection RMS at 1280×800: context IDs 43 / 0 / 432 = **0.114 / 0.256 / 0.540 px**; wrist ID 0 = **0.173 px**. These are four-corner fit residuals, not independently measured metric accuracy. With the confirmed **80 mm** black square, wrist-to-tag-0 range in that capture is about **0.395 m**, and its optical axis points approximately **27.6° below the table plane**. Context-to-tag-0 range is approximately **0.962 m** and viewing angle approximately **49.7°**. These describe the original capture pose, not the unknown camera mounting angle relative to the robot wrist or the latest arm pose. All tag-pose and relative-camera translations were recomputed and checked against the expected 0.8 scale change; rotations were unchanged within numerical tolerance.

The current wrist view is usable for tag detection, but contains substantial wall, clips a nearby tag, and does not clearly show the fingertips. Improve the robot viewpoint first; only change the physical mount if the task interaction area remains poorly visible across useful working poses. The current context view covers the tabletop and arm, but distant tag 432 benefits from higher resolution.

**Historical status before the successful post-power-cycle J1 test and later hand–eye collection. The failed-lift history below is retained for fault diagnosis. Camera-to-robot timing remains incomplete; current spatial results are above.** The small lift plan was checked in kinematics but did not execute successfully. The initial holding attempt timed out without joint tracking. Later enable attempts reported arm status **5** (joint communication abnormal) with error code **63** (all six motor communication flags), and the watchdog sent stop commands. Follow-up telemetry returned to normal standby with all motors disabled. Host USB-CAN counters showed zero bus errors, so this is not evidence that the USB adapter itself lost traffic. Controller firmware reads **S-V1.7-3**. The cause of the enable fault has not been established. Do not infer successful lifting or validated motion control from the existence of plan files.

Motion evidence: [first attempt](calibration/results/lift_move/), [retry fault](calibration/results/lift_retry/error.txt), [post-stop state](calibration/results/after_retry_fault.json), [10% sequence attempt](calibration/results/lift_verified_sequence/error.txt). Tiny position changes after reset/disable are not the planned lift. `MotionCtrl_1(2,0,0)` is a controller recovery/reset command and may remove support; it is not a routine passive connection operation.

Earlier post-stop read-only state at **2026-11-13 17:43:18 UTC**: [telemetry](calibration/results/final_arm_state.json). At that time, arm status was normal, error code zero, all six motors disabled, CAN0 up, and joints in degrees `[4.055, -2.743, 2.420, 7.946, 19.834, 63.394]`. This is superseded by the latest handoff state at the top of this document. This was the historical stopping point before the later successful post-power-cycle J1 test; see the latest handoff above. The corrected black-square measurement is **80 mm**; metric geometry has been recomputed, although external geometric accuracy remains unvalidated.

## Reproduce camera inspection

From `/home/arnav/diffpol`:

```bash
/home/arnav/orbbec_env/bin/python calibration/inspect_rgb.py \
  --out calibration/results/new_inspection --seconds 12
```

The output directory must not already exist. The script opens RGB only, runs one acquisition thread per camera, retains a few raw snapshots, and writes grayscale brightness, frame index, device timestamp, SDK system/global timestamps, host monotonic retrieval time, and available exposure/gain/automatic-control metadata for every acquired frame. Tag detection runs after acquisition, on raw grayscale, optionally CLAHE, and a labelled three-bit recovery pass, with the successful detection input explicitly recorded. Original color images remain unmodified. This is a diagnostic recorder, not the final training recorder.

Use `--width 1280 --height 800` for the supported higher-resolution 30 FPS profile. Calibration intrinsics must match the exact capture profile. Sampling frames from separate streams does not make those snapshots simultaneous; use their timestamps and stationary scenes for geometric calibration.

Supporting tools:

- `calibration/inspect_rgb.py`: live RGB/metadata acquisition or `--images` offline inspection; `--lock-auto` freezes controls after warmup and restores them on exit.
- `calibration/analyze_timing.py`: signed cross-correlation and independently matched brightness events; writes a JSON report and a static plot. It rejects flat/nonmonotonic input and flags event spread approaching a frame period.
- `calibration/estimate_geometry.py`: factory-intrinsic PnP with explicit rational distortion ordering and retained planar candidates. Defaults to the project's 80 mm black square; `--tag-size-confirmed` records the user's measurement provenance. Produces only provisional static geometry, not robot-base extrinsics.
- `calibration/arm_step.py`: supervised one-step controller, default dry run. It queries live limits, checks all three joint-feedback pairs and six motor-status streams for freshness, and separates activation from selecting motion mode. The post-cycle +10° J1 test succeeded using `--j1-delta 10 --recover-near-limit --execute`; relative targets are computed from fresh feedback. Arbitrary six-joint targets remain limited to 8° per step; relative J1 tests allow at most 10°. `--recover-near-limit` permits only initial J2/J3 excess up to 3° and does not change zeros or limits. Recovery to the nearest valid holding target can involve up to 3° before the 0.5°/s command ramp begins. The 140 mm flange-height check is not full-arm collision checking.
- `calibration/diagnose_arm.py`: passive raw CAN capture with per-stream gaps, driver voltage/temperature/current/enable/faults, and status transitions. Transmits no application frames. Use a new output directory per run.
- `calibration/test_calibration.py`: eight offline checks covering timing, tags, metric pose, feedback guards, and passive protocol decoding. These do not replace physical-motion verification.

Examples, run from the project root:

```bash
/home/arnav/orbbec_env/bin/python calibration/inspect_rgb.py \
  --out calibration/results/new_light_test --seconds 120 --lock-auto

/home/arnav/orbbec_env/bin/python calibration/analyze_timing.py \
  calibration/results/light_timing/CV2L7610012F_frames.jsonl \
  calibration/results/light_timing/CV2L7610005W_frames.jsonl \
  --time-key global_timestamp_us --out calibration/results/new_timing_analysis

/home/arnav/orbbec_env/bin/python calibration/estimate_geometry.py \
  calibration/results/highres/report.json --tag-size-m 0.08 --tag-size-confirmed \
  --out calibration/results/new_static_geometry.json

/home/arnav/orbbec_env/bin/python -m unittest discover -s calibration -p 'test_*.py' -v
```

## Spatial calibration procedure

1. Keep all tabletop tags fixed, flat, and unobstructed. A planar target is sufficient for this procedure; a single fixed view is insufficient to independently recalibrate all camera intrinsics. Start with factory intrinsics and validate them.
2. Read live faults, motor enables, joint feedback freshness, and queried limits. Verify cable slack and clearance from both images and kinematics. Establish a holding target before enabling. Use bounded slow motion and stop on stale feedback, faults, or unexpected tracking error. Do not run the SDK's go-zero or joint-zero examples.
3. Collect approximately 15–25 settled wrist poses with translations and rotations about at least two nonparallel axes. Record the same tag's camera pose and the robot flange pose at each sample. Keep the target away from the image boundary and reject blurred, clipped, tiny, or ambiguous planar pose solutions. Separate static extrinsic collection from dynamic latency estimation.
4. Solve `T_base_flange(i) @ T_flange_wrist_camera @ T_wrist_camera_tag(i) = T_base_tag`. Recover the fixed wrist-camera mounting transform and the fixed tag-to-base relationship. The mounting angle is estimated, rather than assumed to be 10° or 15°.
5. Obtain the context camera's pose against the same tag: `T_base_context_camera = T_base_tag @ inverse(T_context_camera_tag)`. Independently validate against held-out wrist poses and other tags. A fixed table homography alone does not determine the table's pose relative to the robot base.
6. Save units, frame definitions, camera serials, image profile, intrinsics, distortion model, transform directions, sample timestamps, rejected samples, reprojection errors, and held-out translation/rotation residuals. Report uncertainty and conditioning before calling the calibration validated.

Here `T_A_B` maps points in frame B into frame A. Translations in final calibration files should use metres; rotations should use matrices or explicitly ordered quaternions. Camera optical axes are x right, y down, z forward. Use a defined flange frame rather than an undocumented gripper-tip offset. The camera-to-camera transform changes with robot pose:

`T_context_wrist(i) = inverse(T_base_context) @ T_base_flange(i) @ T_flange_wrist`.

Reference: [OpenCV hand–eye calibration](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html). At least two motions about nonparallel rotation axes are required; substantially more than three poses should be used in practice.

## Experiment 1: relative camera timing from shared light changes

### Performed light test

The user switched the room lights while both cameras recorded with the robot stationary. [Raw capture and settings](calibration/results/light_timing/report.json), [brightness/correlation plot](calibration/results/light_analysis/global/timing.png), [analysis using SDK global timestamps](calibration/results/light_analysis/global/timing.json), [analysis using host monotonic retrieval times](calibration/results/light_analysis/host/timing.json).

- Context: **3599** frames; wrist: **3588** frames; zero frame-index gaps in either stream. Different totals reflect sequential stream startup, not measured dropped frames.
- After warmup, both streams' per-frame metadata remained exposure **156**, gain **16**, auto exposure **0**, and auto white balance **0**, in SDK-reported units. Automatic exposure and white balance were restored and read back as enabled after recording. Register units have not been converted to a physical exposure duration.
- Full-image mean brightness gave clear shared changes: context approximately **50–107/255**, wrist **76–109/255**. This first experiment uses the whole image; a fixed tabletop ROI is preferable for repetition under varying background activity.
- The transition detector found **23** events in each stream and matched **19** by polarity and timing. Most matching events occurred within approximately 26 seconds; this does not validate long-session drift.
- Normalized brightness correlation **0.985**. Interpolated best lag **−3 ms**, defined as wrist minus context. This suggests similar relative timing at this operating profile, rather than a large extra queue in one camera.
- Individual matched-event lags on global timestamps cluster near **−10.4 ms** and **+22.8 ms**, separated by one **33.3 ms** frame period. Event 5th–95th percentile span is approximately **−10.62 to +22.88 ms**. Host-retrieval timestamps give the same one-frame pattern.
- **No precise fixed offset is selected for the data collector.** The analysis flags the broad event-lag span. Interpolation does not prove −3 ms physical sensor latency; exposure phase, timestamp semantics, lamp response, and frame sampling affect the result. A small within-cluster MAD would hide this bimodality and must not be used as the overall uncertainty.

[Timestamp diagnostics](calibration/results/light_timing/timestamp_diagnostics.json) also record SDK system-minus-global timestamp differences of approximately 26 ms for both streams. This is a clock-mapping diagnostic, not an independently verified absolute optical delay.

The following protocol describes how to repeat or improve the test.

Keep the arm stationary. Warm up both streams, then freeze exposure, gain, and white balance for the measurement; record settings and restore them afterward. Use ordinary room lighting switches, observed by both cameras, with at least 10 irregular changes at intervals of roughly 1–3 seconds. Leave lights on afterward. The human's switch time need not be known for relative timing, since both cameras observe the same optical event.

Measure a stable tabletop region in each image, avoiding the window, moving people, shadows, and saturated regions. Save continuous per-frame intensity and all timestamps. Fit the relative delay by normalized signal alignment and match individual transition times as an independent check. Report the lag sign explicitly, per-event variability, median, percentile spread, frame gaps, and any drift between early and late windows. Reject flat signals, insufficient events, or multiple plausible correlation peaks. Repeat under the actual collection workload.

At approximately 30 FPS, frames are 33.3 ms apart. Exposure duration, lamp response/flicker, unsynchronized exposure phase, and sampling limit precision. Subframe fitting is an estimate, not proof of submillisecond synchronization. Auto exposure would confound global brightness signals, which is why it must be frozen for this test.

Device timestamps use separate device clocks. SDK system timestamps describe host arrival; global timestamps map device capture times into a host clock domain when supported. Record and verify clock types and exposure timestamp conventions. Do not subtract unrelated clocks. User-space retrieval timestamps include queueing and scheduling; distinguish them from actual capture timestamps. Relative alignment cannot reveal latency shared by both cameras. Absolute optical latency requires an independently timestamped optical reference.

Reference: [Orbbec timestamp guide](https://orbbec.github.io/OrbbecSDK_v2/docs/tutorial/timestamp.html). The installed SDK API must be checked before adopting newer documentation examples. Plain USB cables provide data transport; they do not establish a shared hardware exposure trigger. Gemini 305 hardware sync requires suitable wiring, described in [Orbbec's Gemini 301-series guide](https://github.com/orbbec/Multi-Device-Synchronization-Example/blob/v2-main/docs/Gemini301Series.md).

## Experiment 2: camera-to-robot timing

With lights steady and spatial geometry sufficiently validated, run a small trajectory with irregular starts, stops, and direction changes in an already checked clear region. Record camera frames, timestamped joint feedback, and commanded targets separately.

Track stationary table tags in the moving wrist camera. Track the tool in the context camera using reliable features or an additional rigidly attached marker if necessary. Compare the image observations to projections predicted from timestamped robot kinematics, fitting a time offset per camera. Raw pixel velocities in the two images are not directly comparable. The gripper may barely move in the wrist image because the camera and gripper move together. A binary motion signal is a coarse cross-check, not the sole estimator.

Separate command-to-motion response from camera-to-feedback alignment. CAN reception times are not guaranteed to be motor encoder sampling times, so camera-versus-feedback fitting cannot by itself establish absolute camera latency. Repeated sinusoidal motion produces ambiguous phase shifts; use irregular excitation and report fit residuals and uncertainty.

## Implications for training

For RGB-only diffusion policy or VLA fine-tuning, explicit camera extrinsics are generally optional when the model consumes images directly. Consistent viewpoints, image preprocessing, action conventions, and observation/action timing are the immediate priorities. Save calibration anyway for diagnostics, geometric operations, later point-cloud use, and camera reinstallation checks.

Record commanded actions and measured robot states separately, with units, frame conventions, gripper meaning, and timestamps. Align by validated capture times rather than arrival order; preserve raw streams so alignment can be revised. Offline processing must avoid giving training examples future observations that deployment cannot access. Measure inference and action execution delays separately when deploying the policy.

No spatial transform or latency value should be treated as measured until the corresponding experiments and held-out validation have completed.
