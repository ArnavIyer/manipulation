"""Relative GELLO control. Preview only unless --execute is supplied.

Optional direct targets, full joint range, and calibrated gripper following.
Normal stop holds measured position. Software faults latch the last verified
position without changing arm mode or support. No automatic emergency stop/reset.
This is a supervised local trial, not a collision planner or training recorder.
"""

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import signal
import threading
import time

import numpy as np

from process_feedback import ProcessFeedback as Feedback
from probe_gello import DEFAULT_PORT


SIGNS = np.array([1, 1, 1, 1, -1, 1])


def gripper_aperture_mm(angle, maximum, open_degrees=110., closed_degrees=57.):
    """Absolute leader endpoints -> physical aperture; never interpret closure as metres."""
    return float(np.clip((angle-closed_degrees)/(open_degrees-closed_degrees), 0, 1)*maximum)


def workspace_target(command, candidate, height, minimum=140):
    """Reject a low requested pose without disconnecting teleoperation."""
    z = height(candidate)
    if not np.isfinite(z):
        raise RuntimeError('Invalid target flange height')
    return (command.copy(), True) if z < minimum else (candidate.copy(), False)


def read_reference(path, current_q, current_g):
    """Keep mapping calibration separate from each process's engagement pose."""
    if path.exists():
        data = json.loads(path.read_text())
    else:
        data = dict(follower_reference_deg=current_q.tolist(), leader_reference_deg=current_g.tolist())
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(data, indent=2)+'\n')
    q = np.array(data['follower_reference_deg'], dtype=float)
    g = np.array(data['leader_reference_deg'], dtype=float)[:6]
    if q.shape != (6,) or g.shape != (6,) or not np.isfinite(q).all() or not np.isfinite(g).all():
        raise RuntimeError('Invalid persistent GELLO reference')
    return q, g


def advance(command, target, speed, dt):
    return command + np.clip(target-command, -speed*min(dt, .05), speed*min(dt, .05))


def advance_ramped(command, velocity, target, speed, acceleration, dt):
    """Bound setpoint speed/acceleration; scheduling stalls never enlarge a step."""
    dt = min(max(dt, 1e-6), .05)
    delta = target-command
    braking_speed = np.sqrt((acceleration*dt)**2+2*acceleration*np.abs(delta))-acceleration*dt
    desired = np.sign(delta)*np.minimum(speed, braking_speed)
    velocity = velocity+np.clip(desired-velocity, -acceleration*dt, acceleration*dt)
    step = velocity*dt
    overshoot = (step*delta >= 0) & (np.abs(step) > np.abs(delta))
    step = np.where(overshoot, delta, step)
    return command+step, step/dt


class CommandLatch:
    """Serialize sends with fault handling; no commands can follow a latched stop.

    Piper quick-stop deliberately permits damped descent. It must never be used
    as an automatic response to a telemetry timeout. Holding requests cannot
    guarantee torque when the controller or hardware has itself failed.
    """
    def __init__(self, piper, command, speed_percent=10, gripper_mm=None, gripper_effort=500):
        self.piper = piper
        self.speed_percent = speed_percent
        self.command = np.array(command, dtype=float)
        self.lock = threading.Lock()
        self.latched = False
        self.reason = None
        self.gripper_mm = gripper_mm
        self.gripper_effort = gripper_effort

    def send(self, command, gripper_mm=None):
        with self.lock:
            if self.latched:
                return False
            self.command = np.array(command, dtype=float)
            self.piper.MotionCtrl_2(1, 1, self.speed_percent, 0)
            self.piper.JointCtrl(*np.rint(self.command*1000).astype(int).tolist())
            if gripper_mm is not None:
                self.gripper_mm = gripper_mm
                self.piper.GripperCtrl(int(round(gripper_mm*1000)), self.gripper_effort, 1, 0)
            return True

    def freeze(self, reason, measured=None, gripper_measured=None):
        with self.lock:
            if self.latched:
                return
            self.latched = True
            self.reason = reason
            if measured is not None:
                self.command = np.array(measured, dtype=float)
            # A position target alone neither resets nor re-enables the arm.
            self.piper.JointCtrl(*np.rint(self.command*1000).astype(int).tolist())
            if self.gripper_mm is not None:
                if gripper_measured is not None:
                    self.gripper_mm = gripper_measured
                self.piper.GripperCtrl(int(round(self.gripper_mm*1000)), self.gripper_effort, 1, 0)


class StallGuard:
    """Direct targets can lead measured position; detect lack of progress instead."""
    def __init__(self):
        self.since = np.full(6, np.nan)
        self.origin = np.zeros(6)
        self.direction = np.zeros(6)

    def check(self, measured, target, now):
        error = target-measured
        direction = np.sign(error)
        reset = (np.abs(error) <= 5) | (direction != self.direction) | np.isnan(self.since)
        self.since[reset] = now
        self.origin[reset] = measured[reset]
        self.direction = direction
        elapsed = now-self.since >= 1.5
        stalled = elapsed & (np.abs(error) > 5) & (direction*(measured-self.origin) < .2)
        if stalled.any():
            raise RuntimeError(f'No tracking progress on joints {(np.where(stalled)[0]+1).tolist()}')
        self.since[elapsed] = now
        self.origin[elapsed] = measured[elapsed]


class Leader:
    max_consecutive_failures = 5

    def __init__(self, port_name):
        from dynamixel_sdk import COMM_SUCCESS, GroupSyncRead, PacketHandler, PortHandler
        self.success = COMM_SUCCESS
        self.port = PortHandler(port_name)
        self.packet = PacketHandler(2.0)
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.error = None
        self.latest = None
        if not self.port.openPort() or not self.port.setBaudRate(57600):
            self.port.closePort()
            raise RuntimeError('Cannot open GELLO serial port at 57600 baud')
        try:
            for i in range(1, 8):
                model, result, error = self.packet.ping(self.port, i)
                expected = 1200 if i <= 6 else 1190
                if result != self.success or error or model != expected:
                    raise RuntimeError(f'Unexpected/missing leader servo {i}: {model, result, error}')
                torque, result, error = self.packet.read1ByteTxRx(self.port, i, 64)
                if result != self.success or error or torque:
                    raise RuntimeError(f'Leader servo {i} must already have torque off')
            self.reader = GroupSyncRead(self.port, self.packet, 132, 4)
            for i in range(1, 8):
                if not self.reader.addParam(i):
                    raise RuntimeError('Cannot configure group read')
            self.thread = threading.Thread(target=self.read, daemon=True)
            self.thread.start()
        except BaseException:
            self.port.closePort()
            raise

    def read(self):
        previous = None
        unwrapped = None
        consecutive_failures = 0
        try:
            while not self.stop.is_set():
                failure_msg = None
                values = []
                if self.reader.txRxPacket() != self.success:
                    failure_msg = 'Leader group read failed'
                else:
                    for i in range(1, 8):
                        if not self.reader.isAvailable(i, 132, 4):
                            failure_msg = f'Missing leader position {i}'
                            break
                        value = self.reader.getData(i, 132, 4)
                        values.append(value if value < 2**31 else value-2**32)
                if failure_msg is not None:
                    consecutive_failures += 1
                    if consecutive_failures >= self.max_consecutive_failures:
                        raise RuntimeError(failure_msg)
                    print(
                        f'Warning: transient GELLO read error ({failure_msg}) '
                        f'[{consecutive_failures}/{self.max_consecutive_failures}]',
                        flush=True,
                    )
                    self.stop.wait(.005)
                    continue
                consecutive_failures = 0
                raw = np.array(values, dtype=float)*360/4096
                if previous is None:
                    unwrapped = raw.copy()
                else:
                    delta = (raw-previous+180) % 360-180
                    if np.max(np.abs(delta[:6])) > 15:
                        raise RuntimeError('Leader discontinuity or movement too fast (>15 degrees/sample)')
                    unwrapped += delta
                previous = raw
                with self.lock:
                    self.latest = (time.monotonic(), unwrapped.copy())
                self.stop.wait(.005)
        except BaseException as exc:
            with self.lock:
                self.error = repr(exc)

    def snapshot(self):
        with self.lock:
            if self.error:
                raise RuntimeError(self.error)
            if self.latest is None or time.monotonic()-self.latest[0] > .15:
                raise RuntimeError('Leader feedback missing/stale')
            return self.latest[1].copy()

    def close(self):
        self.stop.set()
        self.thread.join(.3)
        self.port.closePort()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--can', default='can0')
    parser.add_argument('--port', default=DEFAULT_PORT)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--seconds', type=float, default=600,
                        help='Session duration; 0 runs until STOP, signal, or fault')
    parser.add_argument('--speed', type=float, default=1,
                        help='Setpoint speed in degrees/second, at most 10')
    parser.add_argument('--acceleration', type=float, default=20,
                        help='Setpoint acceleration in degrees/second squared, at most 40')
    parser.add_argument('--direct', action='store_true',
                        help='Send relative targets directly, using Piper speed limits without an extra slew ramp')
    parser.add_argument('--full-range', action='store_true',
                        help='Use queried joint limits instead of the +/-10 degree trial window')
    parser.add_argument('--gripper', action='store_true',
                        help='Map leader servo 7 endpoints 110/57 degrees to queried Piper aperture')
    parser.add_argument('--reference-file', type=Path,
                        default=Path(__file__).resolve().parent/'gello_reference.json',
                        help='Persistent relative mapping, reused across restarts')
    parser.add_argument('--rejoin', action='store_true',
                        help='Slowly realign to the saved mapping before direct following')
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    if not 0 <= args.seconds <= 1800:
        parser.error('--seconds must be in [0, 1800]; 0 has no session timeout')
    if not 0 < args.speed <= 10 or not 0 < args.acceleration <= 40:
        parser.error('--speed must be in (0,10] and --acceleration in (0,40]')
    speed_percent = 100 if args.direct or args.speed > 1 else 10
    period = .02 if args.direct else .05
    args.out.mkdir(parents=True, exist_ok=False)
    stop_file = args.out/'STOP'
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    from piper_sdk import C_PiperInterface_V2
    from piper_sdk.kinematics.piper_fk import C_PiperForwardKinematics
    leader = feedback = piper = None
    watchdog_stop = threading.Event()
    watchdog = None
    started_motion = False
    commands = None
    last_measured = [None]
    last_gripper = [None]
    maximum_gripper_mm = None
    heartbeat = [time.monotonic()]
    faults = []
    report = dict(utc=datetime.now(timezone.utc).isoformat(), executed=args.execute,
                  speed_deg_s=None if args.direct else args.speed,
                  acceleration_deg_s2=None if args.direct else args.acceleration,
                  direct_targets=args.direct, target_rate_hz=1/period,
                  controller_speed_percent=speed_percent,
                  excursion_deg=None if args.full_range else 10, gripper_control=args.gripper,
                  session_timeout_s=args.seconds,
                  stop_file=str(stop_file.resolve()))
    try:
        leader = Leader(args.port)
        feedback = Feedback(args.can)
        piper = C_PiperInterface_V2(can_name=args.can)
        piper.ConnectPort(piper_init=False)
        # The SDK needs limits/status here, not the entire 3,000-frame/s bus.
        # Avoid losing rare limit replies in its separate Python receive queue.
        sdk_ids = [0x473, 0x47e, 0x2a1]
        piper.GetCanBus().bus.set_filters([
            dict(can_id=i, can_mask=0x7ff, extended=False) for i in sdk_ids])
        time.sleep(.5)
        q0, _ = feedback.snapshot(True, require_can=True)
        last_measured[0] = q0.copy()
        g0 = leader.snapshot()
        missing = list(range(1, 7))
        for _ in range(3):
            for i in missing:
                piper.SearchMotorMaxAngleSpdAccLimit(i, 1)
                time.sleep(.05)
            time.sleep(.3)
            feedback.snapshot(True, require_can=True)
            limits = piper.GetAllMotorAngleLimitMaxSpd().all_motor_angle_limit_max_spd.motor
            missing = [i for i in range(1, 7) if limits[i].motor_num != i]
            if not missing:
                break
        if missing:
            raise RuntimeError(f'Missing motor limits: {missing}')
        lower = np.array([limits[i].min_angle_limit/10 for i in range(1, 7)])
        upper = np.array([limits[i].max_angle_limit/10 for i in range(1, 7)])
        lower[5], upper[5] = max(lower[5], -120), min(upper[5], 120)
        live_speeds = np.degrees([limits[i].max_joint_spd*.001 for i in range(1, 7)])
        if not np.isfinite(live_speeds).all() or np.min(live_speeds) <= 0:
            raise RuntimeError('Invalid live motor speed limits')
        if not args.direct and args.speed > .75*float(np.min(live_speeds)):
            raise RuntimeError('Requested setpoint speed lacks headroom within live motor speed limits')
        report['live_motor_speed_limits_deg_s'] = live_speeds.tolist()
        if args.gripper:
            for _ in range(3):
                piper.ArmParamEnquiryAndConfig(param_enquiry=4)
                time.sleep(.15)
                maximum_gripper_mm = piper.GetGripperTeachingPendantParamFeedback().arm_gripper_teaching_param_feedback.max_range_config
                if maximum_gripper_mm in (70, 100):
                    break
            else:
                raise RuntimeError('Missing/unsupported live gripper stroke')
            grip = feedback.gripper_snapshot(require_enabled=True)
            last_gripper[0] = grip['aperture_mm']
            report.update(gripper_maximum_mm=maximum_gripper_mm, gripper_open_degrees=110,
                          gripper_closed_degrees=57, gripper_effort_nm=.5,
                          gripper_start_mm=last_gripper[0])
        if np.any(q0 < lower) or np.any(q0 > upper):
            raise RuntimeError('Initial follower position outside limits')
        if not args.full_range:
            lower, upper = np.maximum(lower, q0-10), np.minimum(upper, q0+10)
        fk = C_PiperForwardKinematics(1)
        def flange_height(q):
            return fk.CalFK(np.radians(q).tolist())[-1][2]
        def check_height(q):
            if flange_height(q) < 140:
                raise RuntimeError('Flange height below local 140 mm guard')
        check_height(q0)
        reference_q, reference_g = read_reference(args.reference_file, q0, g0)
        # Resolve encoder revolutions using the currently measured follower pose.
        expected_g = reference_g+SIGNS*(q0-reference_q)
        encoder_shift = 360*np.round((expected_g-g0[:6])/360)
        def mapped_target(g):
            return np.clip(reference_q+SIGNS*(g[:6]+encoder_shift-reference_g), lower, upper)
        rejoin_goal = mapped_target(g0)
        rejoin_distance = float(np.max(abs(rejoin_goal-q0)))
        if rejoin_distance > 2 and not args.rejoin:
            raise RuntimeError(f'Saved mapping differs by {rejoin_distance:.2f} degrees; --rejoin required')
        if args.rejoin:
            for pose in np.linspace(q0, rejoin_goal, 101):
                check_height(pose)
        report.update(follower_reference_deg=reference_q.tolist(), leader_reference_deg=reference_g.tolist(),
                      reference_file=str(args.reference_file.resolve()), engagement_deg=q0.tolist(),
                      encoder_shift_deg=encoder_shift.tolist(), rejoin_goal_deg=rejoin_goal.tolist(),
                      rejoin_distance_deg=rejoin_distance,
                      signs=SIGNS.tolist(), lower_deg=lower.tolist(), upper_deg=upper.tolist())
        (args.out/'reference.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2), flush=True)
        if not args.execute:
            print('PREVIEW ONLY: no movement commands sent', flush=True)
            return
        # Sample both references immediately before engagement, after limit queries.
        q0, _ = feedback.snapshot(True, require_can=True)
        g0 = leader.snapshot()
        if args.gripper:
            last_gripper[0] = feedback.gripper_snapshot(True)['aperture_mm']
        if not args.full_range:
            lower, upper = np.maximum(lower, q0-10), np.minimum(upper, q0+10)
        check_height(q0)
        rejoin_goal = mapped_target(g0)
        rejoin_distance = float(np.max(abs(rejoin_goal-q0)))
        if rejoin_distance > 2 and not args.rejoin:
            raise RuntimeError('Arm/leader moved before engagement; controlled rejoin required')
        if args.rejoin:
            for pose in np.linspace(q0, rejoin_goal, 101):
                check_height(pose)
        report.update(engagement_deg=q0.tolist(), rejoin_goal_deg=rejoin_goal.tolist(),
                      rejoin_distance_deg=rejoin_distance,
                      lower_deg=lower.tolist(), upper_deg=upper.tolist())
        (args.out/'reference.json').write_text(json.dumps(report, indent=2)+'\n')
        def monitor():
            while not watchdog_stop.wait(.025):
                try:
                    feedback.snapshot(True, require_can=True)
                    leader.snapshot()
                    if args.gripper:
                        feedback.gripper_snapshot(True)
                    if time.monotonic()-heartbeat[0] > .3:
                        raise RuntimeError('Controller heartbeat timed out')
                except BaseException as exc:
                    faults.append(repr(exc))
                    stop.set()
                    commands.freeze(repr(exc), measured=last_measured[0], gripper_measured=last_gripper[0])
                    return
        command = q0.copy()
        last_measured[0] = q0.copy()
        velocity = np.zeros(6)
        stall = StallGuard()
        heartbeat[0] = time.monotonic()
        # The arm is already enabled: install a measured holding target first.
        piper.JointCtrl(*np.rint(command*1000).astype(int).tolist())
        started_motion = True
        piper.MotionCtrl_2(1, 1, speed_percent, 0)
        commands = CommandLatch(piper, command, speed_percent, gripper_mm=last_gripper[0])
        watchdog = threading.Thread(target=monitor, daemon=True)
        watchdog.start()
        began = previous = time.monotonic()
        last_health = began-1
        (args.out/'ACTIVE').write_text(str(__import__('os').getpid())+'\n')
        print(f'ACTIVE: relative following; direct={args.direct}, full_range={args.full_range}. Touch STOP to hold and exit.', flush=True)
        with (args.out/'motion.jsonl').open('x', buffering=1) as log:
            if args.rejoin and rejoin_distance > .1:
                print('Realigning to saved mapping at up to 5 deg/s; keep GELLO still.', flush=True)
                progress = np.zeros(1)
                progress_velocity = np.zeros(1)
                deadline = time.monotonic()+rejoin_distance/5+20
                settled = None
                while not stop.is_set() and not stop_file.exists():
                    now = time.monotonic()
                    q, _ = feedback.snapshot(True, require_can=True)
                    last_measured[0] = q.copy()
                    g = leader.snapshot()
                    if args.gripper:
                        last_gripper[0] = feedback.gripper_snapshot(True)['aperture_mm']
                    if np.max(abs(q-command)) > 3:
                        raise RuntimeError('Tracking error during reference realignment')
                    progress, progress_velocity = advance_ramped(progress, progress_velocity,
                        np.array([rejoin_distance]), 5, 20, now-previous)
                    command = q0+(rejoin_goal-q0)*float(progress[0]/rejoin_distance)
                    check_height(q)
                    check_height(command)
                    if not commands.send(command, last_gripper[0]):
                        break
                    heartbeat[0] = time.monotonic()
                    previous = now
                    log.write(json.dumps(dict(host_mono_ns=time.monotonic_ns(), phase='reference_rejoin',
                        q_deg=q.tolist(), leader_deg=g.tolist(), target_deg=rejoin_goal.tolist(),
                        command_deg=command.tolist(), workspace_blocked=False,
                        gripper_measured_mm=last_gripper[0], gripper_target_mm=last_gripper[0]))+'\n')
                    if progress[0] >= rejoin_distance-1e-6 and np.max(abs(q-rejoin_goal)) < .3:
                        settled = settled or now
                        if now-settled > .5:
                            break
                    else:
                        settled = None
                    if now > deadline:
                        raise RuntimeError('Reference realignment timed out')
                    stop.wait(max(0, .02-(time.monotonic()-now)))
                print('Saved-reference realignment complete.', flush=True)
                previous = time.monotonic()
            while not stop.is_set() and not stop_file.exists() and (args.seconds == 0 or time.monotonic()-began < args.seconds):
                now = time.monotonic()
                q, _ = feedback.snapshot(True, require_can=True)
                last_measured[0] = q.copy()
                g = leader.snapshot()
                gripper_target = None
                if args.gripper:
                    last_gripper[0] = feedback.gripper_snapshot(True)['aperture_mm']
                    gripper_target = gripper_aperture_mm(g[6], maximum_gripper_mm)
                if not args.direct and np.max(np.abs(q-command)) > 2:
                    raise RuntimeError('Follower tracking error above 2 degrees')
                target = mapped_target(g)
                if args.direct:
                    next_command = target.copy()
                else:
                    next_command, velocity = advance_ramped(command, velocity, target,
                        args.speed, args.acceleration, now-previous)
                clipped = np.clip(next_command, lower, upper)
                velocity = np.where(clipped != next_command, 0, velocity)
                next_command = clipped
                check_height(q)
                next_command, workspace_blocked = workspace_target(command, next_command, flange_height)
                if workspace_blocked:
                    velocity[:] = 0
                if args.direct:
                    stall.check(q, next_command, now)
                command = next_command
                if not commands.send(command, gripper_target):
                    break
                heartbeat[0] = time.monotonic()
                previous = now
                log.write(json.dumps(dict(host_mono_ns=time.monotonic_ns(), q_deg=q.tolist(),
                    leader_deg=g.tolist(), target_deg=target.tolist(), command_deg=command.tolist(),
                    workspace_blocked=workspace_blocked,
                    gripper_measured_mm=last_gripper[0], gripper_target_mm=gripper_target))+'\n')
                if now-last_health >= 1:
                    health = dict(host_mono_ns=time.monotonic_ns(), status='active',
                                  workspace_blocked=workspace_blocked, feedback=feedback.diagnostics())
                    (args.out/'health.tmp').write_text(json.dumps(health)+'\n')
                    (args.out/'health.tmp').replace(args.out/'health.json')
                    last_health = now
                stop.wait(max(0, period-(time.monotonic()-now)))
        if faults:
            raise RuntimeError(f'Watchdog fault: {faults}')
        # Cancel any remaining small target error while keeping motor support.
        q, _ = feedback.snapshot(True, require_can=True)
        if args.gripper:
            last_gripper[0] = feedback.gripper_snapshot(True)['aperture_mm']
        commands.freeze('normal stop', measured=q, gripper_measured=last_gripper[0])
        report.update(result='stopped_holding', final_q_deg=q.tolist())
        print('Following stopped; motors remain enabled holding', q.tolist(), flush=True)
    except BaseException as exc:
        report.update(result='error', error=repr(exc))
        if started_motion and commands is not None:
            commands.freeze(repr(exc), measured=last_measured[0], gripper_measured=last_gripper[0])
            report['fault_action'] = 'latched_last_verified_measured_position_without_mode_change'
        print('STOPPED:', repr(exc), flush=True)
        raise
    finally:
        watchdog_stop.set()
        if watchdog:
            watchdog.join(.5)
        if feedback:
            report['feedback_diagnostics'] = feedback.diagnostics()
        if (args.out/'ACTIVE').exists():
            (args.out/'ACTIVE').unlink()
        (args.out/'session.json').write_text(json.dumps(report, indent=2)+'\n')
        if leader:
            leader.close()
        if feedback:
            feedback.close()
        if piper:
            piper.DisconnectPort()


if __name__ == '__main__':
    main()
