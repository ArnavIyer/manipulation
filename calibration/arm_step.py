"""One bounded Piper joint move after live inspection; dry run unless --execute.

Never homes, changes zeros, automatically resets faults, or commands the gripper. Successful
moves leave motors enabled holding position. Faults send the controller stop.
This is a supervised calibration tool, not a general collision planner.
"""
import argparse
import json
import math
from pathlib import Path
import socket
import struct
import threading
import time

import numpy as np


class Feedback:
    def __init__(self, interface):
        self.socket = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        # Filter in the kernel: the bus carries thousands of unrelated frames/s.
        ids = [0x2a1, 0x2a5, 0x2a6, 0x2a7, 0x2a8, *range(0x261, 0x267)]
        mask = socket.CAN_SFF_MASK | socket.CAN_EFF_FLAG | socket.CAN_RTR_FLAG
        self.socket.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                               b''.join(struct.pack('=II', i, mask) for i in ids))
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024*1024)
        self.socket.setsockopt(socket.SOL_SOCKET, getattr(socket, 'SO_RXQ_OVFL', 40), 1)
        self.socket.bind((interface,))
        self.socket.settimeout(.1)
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.joints = {}
        self.motors = {}
        self.status = None
        self.mode = None
        self.gripper = None
        self.read_error = None
        self.rx_drops = 0
        self.counts = {}
        self.max_gaps = {}
        self.seen = {}
        self.thread = threading.Thread(target=self.read, daemon=True)
        self.thread.start()

    def read(self):
        while not self.stop.is_set():
            try:
                packet, ancillary, _, _ = self.socket.recvmsg(16, socket.CMSG_SPACE(4))
            except socket.timeout:
                continue
            except OSError as exc:
                if not self.stop.is_set():
                    with self.lock:
                        self.read_error = repr(exc)
                return
            can_id, length, data = struct.unpack('=IB3x8s', packet)
            if length != 8 or can_id & (socket.CAN_EFF_FLAG | socket.CAN_RTR_FLAG | socket.CAN_ERR_FLAG):
                continue
            now = time.monotonic()
            with self.lock:
                for level, kind, value in ancillary:
                    if level == socket.SOL_SOCKET and kind == getattr(socket, 'SO_RXQ_OVFL', 40):
                        self.rx_drops = struct.unpack('=I', value[:4])[0]
                if can_id in self.seen:
                    self.max_gaps[can_id] = max(self.max_gaps.get(can_id, 0), now-self.seen[can_id])
                self.seen[can_id] = now
                self.counts[can_id] = self.counts.get(can_id, 0)+1
                if 0x2a5 <= can_id <= 0x2a7:
                    self.joints[can_id] = (now, np.array(struct.unpack('>ii', data)) / 1000.)
                elif can_id == 0x2a1:
                    self.status = (now, data[1], int.from_bytes(data[6:8], 'big'))
                    self.mode = (data[0], data[2], data[3])
                elif can_id == 0x2a8:
                    aperture, effort, flags, _ = struct.unpack('>ihBB', data)
                    self.gripper = (now, aperture/1000., flags, effort/1000.)
                elif 0x261 <= can_id <= 0x266:
                    self.motors[can_id] = (now, data[5])

    def snapshot(self, require_enabled=False, require_can=False):
        with self.lock:
            now = time.monotonic()
            if getattr(self, 'read_error', None):
                raise RuntimeError(f'Feedback reader failed: {self.read_error}')
            if len(self.joints) != 3 or len(self.motors) != 6 or self.status is None:
                raise RuntimeError('Incomplete arm feedback')
            if any(now-v[0] > .15 for v in self.joints.values()) or now-self.status[0] > .15:
                raise RuntimeError('Stale joint or arm-status feedback')
            if any(now-v[0] > .25 for v in self.motors.values()):
                stale = {hex(i): round(now-v[0], 4) for i, v in self.motors.items() if now-v[0] > .25}
                raise RuntimeError(f'Stale motor-status feedback: ages_s={stale}')
            if self.status[1:] != (0, 0):
                raise RuntimeError(f'Arm fault: {self.status}')
            if any(v[1] & 0xbf for v in self.motors.values()):
                raise RuntimeError('Motor fault')
            enabled = all(v[1] & 0x40 for v in self.motors.values())
            if require_enabled and not enabled:
                raise RuntimeError('A motor became disabled')
            if require_can and self.mode != (1, 1, 0):
                raise RuntimeError(f'Active CAN MOVE-J with teaching off required; mode={self.mode}')
            return np.concatenate([self.joints[i][1] for i in [0x2a5, 0x2a6, 0x2a7]]), enabled

    def gripper_snapshot(self, require_enabled=False):
        with self.lock:
            if self.gripper is None or time.monotonic()-self.gripper[0] > .15:
                raise RuntimeError('Gripper feedback missing/stale')
            _, aperture, flags, effort = self.gripper
            if flags & 0x3f:
                raise RuntimeError(f'Gripper fault flags: {hex(flags)}')
            if require_enabled and not flags & 0x40:
                raise RuntimeError('Gripper became disabled')
            return dict(aperture_mm=aperture, effort_nm=effort, flags=flags)

    def diagnostics(self):
        with self.lock:
            now = time.monotonic()
            return dict(ages_s={hex(i): now-t for i, t in self.seen.items()},
                        max_gaps_s={hex(i): gap for i, gap in self.max_gaps.items()},
                        counts={hex(i): n for i, n in self.counts.items()},
                        rx_drops=self.rx_drops, read_error=self.read_error,
                        mode=self.mode, status=self.status,
                        motor_flags={hex(i): value[1] for i, value in self.motors.items()})

    def close(self):
        self.stop.set()
        self.thread.join(.3)
        self.socket.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--can', default='can0')
    goal = parser.add_mutually_exclusive_group(required=True)
    goal.add_argument('--target', type=float, nargs=6, metavar='DEG')
    goal.add_argument('--j1-delta', type=float, help='Relative J1 test, at most 10 degrees; hold other joints within limits')
    parser.add_argument('--speed', type=float, default=.5, help='maximum commanded degrees per second')
    parser.add_argument('--recover-near-limit', action='store_true', help='Permit up to 3 degrees initial J2/J3 limit excess, recovering toward valid limits')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--require-enabled', action='store_true', help='Refuse activation; require the existing enabled holding state')
    parser.add_argument('--resume-after-stop', action='store_true', help='Explicit recovery after an investigated prior stop; can remove motor support briefly')
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    if not 0 < args.speed <= 1:
        parser.error('Speed must be in (0, 1] degrees/second')
    args.out.mkdir(parents=True, exist_ok=False)
    from piper_sdk import C_PiperInterface_V2
    from piper_sdk.kinematics.piper_fk import C_PiperForwardKinematics
    feedback = Feedback(args.can)
    piper = None
    motion_started = False
    try:
        piper = C_PiperInterface_V2(can_name=args.can)
        piper.ConnectPort(piper_init=False)
        time.sleep(.5)
        start_q, enabled = feedback.snapshot()
        if args.require_enabled and not enabled:
            raise RuntimeError('Existing enabled hold required; no activation allowed')
        missing = list(range(1, 7))
        for attempt in range(3):
            for i in missing:
                piper.SearchMotorMaxAngleSpdAccLimit(i, 1)
                time.sleep(.05)
            time.sleep(.3)
            feedback.snapshot(require_enabled=args.require_enabled)
            values = piper.GetAllMotorAngleLimitMaxSpd().all_motor_angle_limit_max_spd.motor
            missing = [i for i in range(1, 7) if values[i].motor_num != i]
            if not missing:
                break
        if missing:
            raise RuntimeError('Missing live motor limits')
        lower = np.array([values[i].min_angle_limit/10 for i in range(1, 7)])
        upper = np.array([values[i].max_angle_limit/10 for i in range(1, 7)])
        lower[5], upper[5] = max(lower[5], -120), min(upper[5], 120)
        target = np.array(args.target) if args.target is not None else np.clip(start_q, lower, upper)
        if args.j1_delta is not None:
            if not math.isfinite(args.j1_delta) or not 0 < abs(args.j1_delta) <= 10:
                raise RuntimeError('Relative J1 test must be nonzero and at most 10 degrees')
            target[0] = start_q[0] + args.j1_delta
        if not np.isfinite(target).all() or (target < lower).any() or (target > upper).any():
            raise RuntimeError('Target outside live/conservative limits')
        if args.j1_delta is None and np.max(np.abs(target-start_q)) > 8:
            raise RuntimeError('One step is limited to 8 degrees per joint')
        holding = np.clip(start_q, lower, upper)
        excess = np.abs(holding-start_q)
        if excess.any() and (not args.recover_near_limit or excess.max() > 3 or excess[[0, 3, 4, 5]].any()):
            raise RuntimeError('Starting joints outside limits; near-limit recovery not allowed')
        fk = C_PiperForwardKinematics(1)
        path = np.linspace(start_q, target, 51)
        tool_path = [fk.CalFK(np.radians(q).tolist())[-1] for q in path]
        if min(p[2] for p in tool_path) < 140:
            raise RuntimeError('Predicted flange is below 140 mm; inspect clearance before a different plan')
        plan = dict(start_deg=start_q.tolist(), holding_deg=holding.tolist(), target_deg=target.tolist(),
                    lower_deg=lower.tolist(), upper_deg=upper.tolist(), initially_enabled=enabled,
                    tool_path_mm_deg=tool_path, executed=args.execute, speed_deg_s=args.speed)
        (args.out/'plan.json').write_text(json.dumps(plan, indent=2))
        print(json.dumps({k:v for k,v in plan.items() if k != 'tool_path_mm_deg'}, indent=2), flush=True)
        if not args.execute:
            return
        current, _ = feedback.snapshot()
        if np.max(np.abs(current-start_q)) > .2:
            raise RuntimeError('Arm moved while planning')
        if args.require_enabled:
            feedback.snapshot(True)
        if args.resume_after_stop:
            piper.MotionCtrl_1(2, 0, 0)
            time.sleep(.2)
            feedback.snapshot()
        # Holding targets precede motor enable; clamping recovers only small J2/J3 excess.
        motion_started = True
        piper.JointCtrl(*np.rint(holding*1000).astype(int).tolist())
        deadline = time.monotonic()+5
        # Keep activation separate from selecting motion mode for diagnosis.
        # Standby activation succeeds, but does not itself prove motion works.
        current, enabled = feedback.snapshot()
        while not enabled:
            if args.require_enabled:
                raise RuntimeError('Motor became disabled; activation refused')
            piper.EnableArm(7)
            time.sleep(.02)
            current, enabled = feedback.snapshot()
            if np.max(np.abs(current-start_q)) > 3:
                raise RuntimeError('Unexpected movement during enable')
            if time.monotonic() > deadline:
                raise RuntimeError('Motor enable timeout')
        piper.MotionCtrl_2(1, 1, 10, 0)
        piper.JointCtrl(*np.rint(holding*1000).astype(int).tolist())
        with (args.out/'motion.jsonl').open('w', buffering=1) as log:
            # Use the 10% MOVE-J mode verified on this controller in the prior session.
            # The only unslewed recovery is at most 3 degrees on initial J2/J3.
            deadline = time.monotonic()+30
            while True:
                current, _ = feedback.snapshot(True)
                err = float(np.max(np.abs(current-holding)))
                log.write(json.dumps(dict(host_mono_ns=time.monotonic_ns(), phase='holding', q_deg=current.tolist(), command_deg=holding.tolist()))+'\n')
                if err < .4:
                    break
                if err > 3 or time.monotonic() > deadline:
                    raise RuntimeError('Holding target did not settle')
                piper.MotionCtrl_2(1, 1, 10, 0)
                piper.JointCtrl(*np.rint(holding*1000).astype(int).tolist())
                time.sleep(.02)
            # Wall-clock stalls do not advance the command by more than one 20 ms increment.
            command = holding.copy()
            deadline = time.monotonic()+np.max(np.abs(target-holding))/args.speed+25
            settled_at = None
            while True:
                current, _ = feedback.snapshot(True)
                if np.max(np.abs(current-command)) > 2:
                    raise RuntimeError('Joint tracking error >2 degrees')
                command += np.clip(target-command, -args.speed*.02, args.speed*.02)
                piper.MotionCtrl_2(1, 1, 10, 0)
                piper.JointCtrl(*np.rint(command*1000).astype(int).tolist())
                log.write(json.dumps(dict(host_mono_ns=time.monotonic_ns(), phase='trajectory', q_deg=current.tolist(), command_deg=command.tolist()))+'\n')
                if np.max(np.abs(current-target)) < .4 and np.max(np.abs(command-target)) < .001:
                    settled_at = settled_at or time.monotonic()
                    if time.monotonic()-settled_at > 1:
                        break
                else:
                    settled_at = None
                if time.monotonic() > deadline:
                    raise RuntimeError('Trajectory timeout')
                time.sleep(.02)
        final_q, _ = feedback.snapshot(True)
        (args.out/'final.json').write_text(json.dumps(dict(q_deg=final_q.tolist(), motors_left_enabled=True), indent=2))
        print('Move complete; motors holding:', final_q.tolist(), flush=True)
    except BaseException as exc:
        if motion_started and piper is not None:
            piper.MotionCtrl_1(1, 0, 0)
        (args.out/'error.txt').write_text(repr(exc))
        raise
    finally:
        feedback.close()
        if piper is not None:
            piper.DisconnectPort()


if __name__ == '__main__':
    main()
