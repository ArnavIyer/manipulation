# Piper arm setup and gotchas

Verified on this Jetson on 2026-11-12. Re-read live state before moving the arm.

## Code and instructions

- `~/piper_sdk/`: API in `piper_sdk/interface/piper_interface_v2.py` (`C_PiperInterface_V2`); examples in `piper_sdk/demo/V2/` (`piper_ctrl_enable.py`, `piper_ctrl_joint.py`, `piper_ctrl_gripper.py`, `piper_ctrl_go_zero.py`). Inspect before running: examples can move continuously or close the gripper.
- `~/gello_software/`: `PIPER_INTEGRATION_GUIDE.md`, `gello/robots/piper.py`, `configs/piper.yaml`. Constructing `PiperRobot` enables motors and commands the gripper.
- `~/yantr/README.md`: ROS instructions; publisher in `src/piper_state_publisher/piper_state_publisher/piper_state_publisher.py`.
- `~/piper_ros/src/piper_description/urdf/`: models. `~/jetson-gs_usb-kernel-builder/README.md`: USB-CAN driver setup (already working).

## Connect without moving

1. Identify the USB-CAN interface each session:

   ```bash
   lsusb
   ip -details link show type can
   ```

   Our adapter (`1d50:606f`, **`gs_usb`**, USB `1-2.1:1.0`) was **`can1`**; `can0` was built-in **`mttcan`**. Names can switch after boot/reconnection. Identify by driver/bus; `ethtool -i can1` also helps.

2. Configure only the identified adapter (do not bring down an interface already used by another controller):

   ```bash
   export PIPER_CAN=can1  # replace after checking above
   sudo ip link set "$PIPER_CAN" down
   sudo ip link set "$PIPER_CAN" type can bitrate 1000000 listen-only off
   sudo ip link set "$PIPER_CAN" up
   timeout 3 candump "$PIPER_CAN"
   ```

   Normal reception sends acknowledgements but no application commands. Hardware `listen-only on` gave us repeated `0x2A1` status only; normal reception yielded full joint feedback. Status alone does not verify joint telemetry.

3. Open the SDK without its automatic initialization queries:

   ```python
   import os, time
   from piper_sdk import C_PiperInterface_V2

   piper = C_PiperInterface_V2(can_name=os.environ["PIPER_CAN"])
   piper.ConnectPort(piper_init=False)
   time.sleep(0.5)
   print(piper.GetArmStatus())
   print(piper.GetArmJointMsgs())
   # Check fresh, updating feedback before trusting these values.
   # No EnableArm, JointCtrl, or GripperCtrl calls are needed to read state.
   ```

## Initialize for motion

- Connecting, enabling motors, moving to zero, and recalibrating zeros are separate operations; enabling does not require homing.
- Read fresh positions/faults and query limits with `SearchMotorMaxAngleSpdAccLimit(j, 0x01)`. Establish valid holding targets before enabling to avoid old/default targets causing motion.
- Enable with `EnableArm(7)` / `EnablePiper()`; verify all six enable flags with a bounded timeout, e.g. 5 seconds. Initially J2 = −2.543° and J3 = +2.171° were slightly outside limits; we approved and slowly corrected these.
- `MotionCtrl_2(1, 1, 10, 0)` selects joint control at 10%; `JointCtrl(j1, ..., j6)` uses **0.001°**. Ramp targets at **0.5–1°/s** and stop on faults, stale feedback, or unexpected deviation. Percentage alone is not degrees/second.
- Emergency stop: `MotionCtrl_1(1, 0, 0)`. Investigate before resetting. Disabling may remove support. We left motors enabled holding position, with CAN up.

## Observed limits and other gotchas

- Live degree limits: J1 **[−150,150]**, J2 **[0,180]**, J3 **[−170,0]**, J4 **[−100,100]**, J5 **[−70,70]**, J6 **[−180,180]**. Older SDK/URDF says J6 **±120°**: use the narrower range until resolved. Reported max speeds: **0.3 rad/s**.
- Gripper: `ArmParamEnquiryAndConfig(param_enquiry=4)` → `GetGripperTeachingPendantParamFeedback()` reported **100 mm** travel (other models: 70 mm). `GripperCtrl(position, effort, 1, 0)` uses **0.001 mm**, **0.001 N·m**; observed open ≈99.2 mm, closed ≈0.5 mm. Keep the calibration flag 0.
- Default `ConnectPort()` sends limit/firmware queries. The “read-only” ROS publisher uses that default; use `piper_init=False` for no application transmissions and override its `can_port=can0` default.
- Feedback: `0x2A5/6/7` carry J1–6, paired signed big-endian int32s in 0.001°; `0x2A8` is gripper, `0x2A1` status.
- SDK “go zero” means all joints 0° plus closed gripper. Simulation `third_party/mujoco_menagerie/agilex_piper/piper.xml` defines home ≈**[0,90,−77.3,0,0,0]°**. All-zero tool pitch is **85°**, so the gripper need not look horizontal.
- `piper_set_joint_zero.py` changes calibration; it is not homing. `gello_software/scripts/reset_all_can.sh` resets every CAN interface. `/tmp/piper_*` scripts/logs are temporary session artifacts, not reusable startup scripts.
