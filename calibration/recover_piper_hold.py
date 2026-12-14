"""One supervised quick-stop recovery after physical support is confirmed.

Preview unless --execute --supported. One reset only; preserve gripper and J6.
Use --after-power-cycle to omit the reset after a confirmed physical power cycle.
On failure latch the last bounded target, never issue another stop/reset.
"""
import argparse
import json
from pathlib import Path
import time

import numpy as np

from arm_step import Feedback


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--supported', action='store_true')
    parser.add_argument('--after-power-cycle', action='store_true',
                        help='Physical power cycle confirmed: do not send another reset')
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    if args.execute and not args.supported:
        parser.error('Physical support must be confirmed with --supported')
    args.out.mkdir(parents=True, exist_ok=False)
    from piper_sdk import C_PiperInterface_V2
    from piper_sdk.kinematics.piper_fk import C_PiperForwardKinematics
    fb = Feedback('can0')
    piper = C_PiperInterface_V2('can0')
    piper.ConnectPort(piper_init=False)
    report = dict(executed=args.execute, physical_support_confirmed=args.supported,
                  after_power_cycle=args.after_power_cycle, commands=[], reset_count=0)
    command = None
    try:
        time.sleep(.5)
        start, _ = fb.snapshot()
        mode = fb.diagnostics()['mode']
        if mode is None or mode[0] != 0 or mode[2] != 0:
            raise RuntimeError('Expected stopped standby with teaching off')
        for attempt in range(3):
            for i in range(1, 7):
                piper.SearchMotorMaxAngleSpdAccLimit(i, 1)
                time.sleep(.05)
            time.sleep(.25)
            limits = piper.GetAllMotorAngleLimitMaxSpd().all_motor_angle_limit_max_spd.motor
            if all(limits[i].motor_num == i for i in range(1, 7)):
                break
        else:
            raise RuntimeError('Missing live limits')
        lower = np.array([limits[i].min_angle_limit/10 for i in range(1, 7)])
        upper = np.array([limits[i].max_angle_limit/10 for i in range(1, 7)])
        lower[5], upper[5] = max(lower[5], -120), min(upper[5], 120)
        holding = np.clip(start, lower, upper)
        excess = np.abs(start-holding)
        if excess.max() > 3 or excess[[0, 3, 4, 5]].any():
            raise RuntimeError('Only initial J2/J3 limit excess up to 3 degrees is allowed')
        goal = holding.copy()
        goal[:5] = 0
        fk = C_PiperForwardKinematics(1)
        path = np.vstack([np.linspace(start, holding, 51), np.linspace(holding, goal, 101)])
        minimum_z = min(fk.CalFK(np.radians(q).tolist())[-1][2] for q in path)
        if minimum_z < 140:
            raise RuntimeError('Local flange-height guard failed')
        report.update(start_deg=start.tolist(), holding_deg=holding.tolist(), goal_deg=goal.tolist(),
                      min_flange_z_mm=minimum_z)
        (args.out/'plan.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2), flush=True)
        if not args.execute:
            return
        current, _ = fb.snapshot()
        if np.max(np.abs(current-start)) > .2:
            raise RuntimeError('Arm moved while planning')
        # Never reset again after a physical power cycle or retry a failed reset.
        if not args.after_power_cycle:
            report['reset_count'] = 1
            report['commands'].append('MotionCtrl_1(2,0,0): one supported recovery reset')
            piper.MotionCtrl_1(2, 0, 0)
            time.sleep(.3)
        current, _ = fb.snapshot()
        if np.max(np.abs(current-start)) > .5:
            raise RuntimeError('Pose changed during initialization; inspect support before continuing')
        command = holding.copy()
        piper.JointCtrl(*np.rint(command*1000).astype(int).tolist())
        deadline = time.monotonic()+5
        current, enabled = fb.snapshot()
        while not enabled:
            piper.EnableArm(7)
            time.sleep(.05)
            current, enabled = fb.snapshot()
            if time.monotonic() > deadline or np.max(np.abs(current-start)) > 3:
                raise RuntimeError('Enable timeout/unexpected movement')
        report['commands'].append('JointCtrl(valid holding pose), enable if needed, MOVE-J 10%')
        piper.MotionCtrl_2(1, 1, 10, 0)
        piper.JointCtrl(*np.rint(command*1000).astype(int).tolist())
        with (args.out/'motion.jsonl').open('x', buffering=1) as log:
            for phase, target, tolerance, max_error, duration in [
                    ('holding', holding, .25, 3.5, 20),
                    ('zero_j1_j5', goal, .1, 2, np.max(abs(goal-holding))/.5+20)]:
                print('Recovery phase:', phase, flush=True)
                deadline = time.monotonic()+duration
                settled = None
                while True:
                    current, _ = fb.snapshot(True)
                    if np.max(abs(current-command)) > max_error:
                        raise RuntimeError('Unexpected tracking error')
                    if phase != 'holding':
                        command += np.clip(target-command, -.5*.02, .5*.02)
                    if fk.CalFK(np.radians(current).tolist())[-1][2] < 140:
                        raise RuntimeError('Flange height guard failed')
                    piper.MotionCtrl_2(1, 1, 10, 0)
                    piper.JointCtrl(*np.rint(command*1000).astype(int).tolist())
                    log.write(json.dumps(dict(host_mono_ns=time.monotonic_ns(),phase=phase,
                        q_deg=current.tolist(),command_deg=command.tolist()))+'\n')
                    if np.max(abs(current-target)) < tolerance and np.max(abs(command-target)) < .001:
                        settled = settled or time.monotonic()
                        if time.monotonic()-settled > 1:
                            break
                    else:
                        settled = None
                    if time.monotonic() > deadline:
                        raise RuntimeError('Recovery phase timed out')
                    time.sleep(.02)
                fb.snapshot(True, require_can=True)
        report.update(result='recovered_holding', final_deg=current.tolist())
        print('RECOVERED HOLDING:', current.tolist(), flush=True)
    except BaseException as exc:
        report.update(result='error', error=repr(exc))
        if command is not None:
            piper.JointCtrl(*np.rint(command*1000).astype(int).tolist())
            report['fault_action'] = 'last_bounded_target_only; no further reset or quick-stop'
        raise
    finally:
        report['feedback_diagnostics'] = fb.diagnostics()
        (args.out/'report.json').write_text(json.dumps(report, indent=2)+'\n')
        fb.close()
        piper.DisconnectPort()


if __name__ == '__main__':
    main()
