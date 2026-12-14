"""One supervised enable attempt in standby; no motion mode, reset, or gripper commands."""
import json
from pathlib import Path
import time

import numpy as np
from piper_sdk import C_PiperInterface_V2

from arm_step import Feedback


def main():
    out = Path('calibration/results/enable_standby')
    out.mkdir(exist_ok=False)
    feedback = Feedback('can0')
    piper = None
    attempted = False
    report = dict(commands=[], successful=False)
    try:
        piper = C_PiperInterface_V2('can0')
        piper.ConnectPort(piper_init=False)
        time.sleep(.5)
        start, enabled = feedback.snapshot()
        status = piper.GetArmStatus().arm_status
        if int(status.ctrl_mode) != 0 or enabled:
            raise RuntimeError('Expected disabled standby before diagnostic')
        report['initial_status'] = str(status)
        report['start_deg'] = start.tolist()
        # End teaching record only. This is not emergency recovery/reset.
        if int(status.teach_status) == 1:
            report['commands'].append('MotionCtrl_1(0,0,2): end teaching')
            piper.MotionCtrl_1(0, 0, 2)
            time.sleep(.3)
            current, _ = feedback.snapshot()
            if np.max(np.abs(current-start)) > .2:
                raise RuntimeError('Pose changed ending teaching')
        # Stage the measured pose before enabling. No motion-control-mode command.
        report['commands'].append('JointCtrl(measured pose): stage hold in standby')
        piper.JointCtrl(*np.rint(start*1000).astype(int).tolist())
        attempted = True
        report['commands'].append('EnableArm(7): one request, remain in standby')
        piper.EnableArm(7)
        deadline = time.monotonic()+5
        with (out/'states.jsonl').open('x', buffering=1) as log:
            while time.monotonic() < deadline:
                current, enabled = feedback.snapshot()
                state = dict(host_mono_ns=time.monotonic_ns(), q_deg=current.tolist(),
                             enabled=enabled, sdk_status=str(piper.GetArmStatus()),
                             sdk_motors=str(piper.GetArmLowSpdInfoMsgs()))
                log.write(json.dumps(state)+'\n')
                if np.max(np.abs(current-start)) > .5:
                    raise RuntimeError('Unexpected movement during standby enable')
                if enabled:
                    # Check a further full second rather than trusting a transient.
                    if not report.get('all_enabled_at'):
                        report['all_enabled_at'] = time.monotonic()
                    if time.monotonic()-report['all_enabled_at'] > 1:
                        report['successful'] = True
                        break
                else:
                    report.pop('all_enabled_at', None)
                time.sleep(.01)
        if not report['successful']:
            raise RuntimeError('Standby enable did not succeed within 5 seconds')
        report['final_deg'] = current.tolist()
        report['motors_left_enabled'] = True
    except BaseException as exc:
        report['error'] = repr(exc)
        if attempted and piper is not None:
            piper.MotionCtrl_1(1, 0, 0)
            report['commands'].append('MotionCtrl_1(1,0,0): fault stop')
        raise
    finally:
        (out/'report.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2), flush=True)
        feedback.close()
        if piper is not None:
            piper.DisconnectPort()


if __name__ == '__main__':
    main()
