"""Copy a fixed-duration window from active GELLO/Piper control logs, without commands."""
import argparse
import csv
from datetime import datetime, timezone
import json
from pathlib import Path
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=120)
    args = parser.parse_args()
    if not 0 < args.seconds <= 3600:
        parser.error('--seconds must be in (0,3600]')
    if not (args.source/'ACTIVE').exists():
        raise RuntimeError('Teleoperation is not active')
    args.out.mkdir(parents=True, exist_ok=False)
    (args.out/'controller_reference.json').write_text((args.source/'reference.json').read_text())
    (args.out/'gello_reference.json').write_text(Path(__file__).with_name('gello_reference.json').read_text())
    report = dict(requested_seconds=args.seconds, source_session=str(args.source.resolve()),
        angle_units='degrees', gripper_units='mm', application_commands_transmitted=0,
        timing_note='host_mono_ns is the existing control-loop log timestamp, not simultaneous hardware sampling',
        geometry_note='Joint angles cannot determine physical link lengths or a uniform geometric scale',
        samples=0, errors=[])
    with (args.source/'motion.jsonl').open() as source, (args.out/'teleoperation.jsonl').open('x',buffering=1) as raw, \
            (args.out/'joint_angles.csv').open('x',newline='',buffering=1) as table, \
            (args.out/'health.jsonl').open('x',buffering=1) as health:
        source.seek(0,2)
        begin = time.monotonic_ns()
        end = begin+int(args.seconds*1e9)
        report.update(start_host_mono_ns=begin,end_host_mono_ns=end,start_utc=datetime.now(timezone.utc).isoformat())
        csv_out = csv.writer(table)
        csv_out.writerow(['host_mono_ns','elapsed_s']+[f'gello_j{i}_deg' for i in range(1,7)]+
            ['gello_gripper_encoder_deg']+[f'piper_j{i}_deg' for i in range(1,7)]+
            ['piper_gripper_mm']+[f'command_j{i}_deg' for i in range(1,7)]+['command_gripper_mm','workspace_blocked'])
        (args.out/'RECORDING.json').write_text(json.dumps(report,indent=2)+'\n')
        print('RECORDING STARTED',flush=True)
        pending = ''
        next_health = 0
        while time.monotonic_ns() < end+100_000_000:
            pending += source.read()
            lines = pending.split('\n');pending = lines.pop()
            for line in lines:
                row = json.loads(line)
                if not begin <= row['host_mono_ns'] < end:
                    continue
                raw.write(line+'\n')
                csv_out.writerow([row['host_mono_ns'],(row['host_mono_ns']-begin)/1e9]+
                    row['leader_deg']+row['q_deg']+[row.get('gripper_measured_mm')]+
                    row['command_deg']+[row.get('gripper_target_mm'),row.get('workspace_blocked',False)])
                report['samples'] += 1
            now = time.monotonic()
            if now >= next_health:
                elapsed = (time.monotonic_ns()-begin)/1e9
                if not (args.source/'ACTIVE').exists():
                    report['errors'].append('Teleoperation stopped during recording')
                    break
                health.write((args.source/'health.json').read_text().strip()+'\n')
                (args.out/'progress.json').write_text(json.dumps(dict(elapsed_s=elapsed,samples=report['samples']))+'\n')
                next_health=now+1
            time.sleep(.01)
    report.update(recording_elapsed_s=(time.monotonic_ns()-begin)/1e9,end_utc=datetime.now(timezone.utc).isoformat())
    (args.out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    print('RECORDING COMPLETE',json.dumps(report),flush=True)


if __name__=='__main__':main()
