"""Report saved calibration artifacts offline; never opens hardware interfaces."""
import argparse
from collections import Counter
import json
from pathlib import Path
import struct

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

WRIST = 'CV2L7610005W'
COMMANDS = {0x150: 'motion/stop/resume/trajectory', 0x151: 'motion mode',
            0x152: 'Cartesian target XY', 0x153: 'Cartesian target Z/RX',
            0x154: 'Cartesian target RY/RZ', 0x155: 'joint targets 1/2',
            0x156: 'joint targets 3/4', 0x157: 'joint targets 5/6',
            0x159: 'gripper command', 0x471: 'motor enable/disable',
            0x475: 'joint configuration/zero/error clear'}


def read(path):
    with path.open() as f:
        return json.load(f)


def lines(path):
    if path.exists():
        with path.open() as f:
            for number, line in enumerate(f, 1):
                if line.strip():
                    try:
                        yield json.loads(line)
                    except json.JSONDecodeError as exc:
                        raise ValueError(f'{path}:{number}: {exc}') from exc


def can_summary(path):
    counts, states, commands = Counter(), Counter(), {}
    drivers, times = {}, [None, None]
    for row in lines(path):
        ident = row['can_id']
        ident = int(ident, 0) if isinstance(ident, str) else int(ident)
        counts[hex(ident)] += 1
        t = row.get('host_mono_ns')
        if t is not None:
            times[0] = t if times[0] is None else min(times[0], t)
            times[1] = t if times[1] is None else max(times[1], t)
        data = bytes.fromhex(row['data'])
        if ident in COMMANDS:
            commands.setdefault(hex(ident), Counter())[data.hex()] += 1
        if len(data) != 8:
            continue
        if ident == 0x2a1:
            states[(data[0], data[1], data[2], data[3], data[4], int.from_bytes(data[6:8], 'big'))] += 1
        if 0x261 <= ident <= 0x266:
            voltage, driver, motor, flags, _ = struct.unpack('>HhbBH', data)
            d = drivers.setdefault(str(ident - 0x260), dict(count=0, ranges={}, flags=Counter()))
            d['count'] += 1
            d['flags'][flags] += 1
            for key, value in [('voltage_v', voltage / 10), ('driver_temp_c', driver), ('motor_temp_c', motor)]:
                bounds = d['ranges'].setdefault(key, [value, value])
                bounds[0], bounds[1] = min(bounds[0], value), max(bounds[1], value)
    for d in drivers.values():
        d['flag_states'] = [dict(flags=k, enabled=bool(k & 0x40), fault_bits=k & 0xbf, count=v) for k, v in sorted(d.pop('flags').items())]
    state_rows = [dict(zip(['ctrl_mode', 'arm_status', 'mode_feed', 'teach_status', 'motion_status', 'error_code'], k), count=v) for k, v in states.items()]
    return dict(present=path.exists(), start_mono_ns=times[0], end_mono_ns=times[1],
                duration_s=(times[1]-times[0])/1e9 if times[0] is not None else None,
                id_counts=dict(sorted(counts.items())), status_states=state_rows,
                error_states=[s for s in state_rows if s['error_code'] or s['arm_status']],
                drivers=drivers, command_ids={hex(k): dict(name=v, appeared=hex(k) in commands, payload_counts=dict(commands.get(hex(k), {}))) for k, v in COMMANDS.items()},
                interpretation='Observed frames do not establish sender or execution. 0x150 byte0: 1 emergency stop, 2 resume, 0 inactive; remaining bytes have trajectory/teaching functions. Presence alone is not a reset. 0x471 byte1: 1 disable, 2 enable; 0x475 is joint configuration. SDK motor-index descriptions vary; raw payloads are preserved.')


def max_vector(rows):
    return np.max(rows, axis=0).tolist() if rows else None


def motion_summary(directory):
    results = []
    for move in sorted(directory.glob('move_*')):
        if not move.is_dir():
            continue
        plan = read(move/'plan.json') if (move/'plan.json').exists() else {}
        final = read(move/'final.json') if (move/'final.json').exists() else {}
        errors, increments, previous, failures, n = [], [], None, [], 0
        for row in lines(move/'motion.jsonl'):
            n += 1
            if 'error' in row or row.get('success') is False:
                failures.append(row)
            if 'command_deg' in row:
                command = np.asarray(row['command_deg'], dtype=float)
                if previous is not None:
                    increments.append(np.abs(command-previous))
                previous = command
                if 'q_deg' in row:
                    errors.append(np.abs(command-np.asarray(row['q_deg'])))
        if 'error' in final or final.get('success') is False:
            failures.append(final)
        if not final:
            failures.append({'reason': 'missing final.json; completion not established'})
        error_text=(move/'error.txt').read_text() if (move/'error.txt').exists() else None
        preflight_refusal=not (move/'motion.jsonl').exists() and error_text is not None and not plan
        final_error = (np.abs(np.asarray(final['q_deg'])-np.asarray(plan['target_deg'])).tolist()
                       if 'q_deg' in final and 'target_deg' in plan else None)
        results.append(dict(move=move.name, executed=plan.get('executed'), samples=n,
                            preflight_refusal=preflight_refusal,error_text=error_text,
                            max_tracking_error_deg=max_vector(errors),
                            max_command_increment_deg=max_vector(increments),
                            final_target_abs_error_deg=final_error, failures=failures))
    aggregate = {key: max_vector([r[key] for r in results if r[key] is not None]) for key in ['max_tracking_error_deg', 'max_command_increment_deg', 'final_target_abs_error_deg']}
    return dict(moves=results, aggregate_per_joint=aggregate, note='Tracking errors compare asynchronously sampled feedback with the logged command; increments are between logged commands, not necessarily every transmitted CAN target.')


def camera_frame_summary(directory):
    cameras={}
    for path in directory.glob('*_frames.jsonl'):
        if path.name=='can_frames.jsonl':continue
        segments={}
        for row in lines(path):
            key=str(row.get('segment',0))
            s=segments.setdefault(key,dict(count=0,gaps=0,nonincreasing=0,first=None,last=None))
            if s['last'] is not None:
                delta=row['frame_index']-s['last']['frame_index']
                s['gaps']+=max(0,delta-1)
                s['nonincreasing']+=int(delta<=0)
            s['first']=s['first'] or row
            s['last']=row
            s['count']+=1
        for s in segments.values():
            dt=s['last']['device_timestamp_us']-s['first']['device_timestamp_us']
            s['fps_device_clock']=(s['count']-1)*1e6/dt if dt>0 else None
        cameras[path.stem.replace('_frames','')]=dict(segments=segments,
            total_frames=sum(s['count'] for s in segments.values()),total_frame_index_gaps=sum(s['gaps'] for s in segments.values()),
            note='Gaps counted within recording segments. Recorder restart pauses are separate and not classified as dropped frames.')
    return cameras


def pose_summary(samples):
    def span(key, transform=False):
        a = np.asarray([np.asarray(s[key])[:3, 3] if transform else s[key] for _, s in samples if key in s])
        return dict(min=a.min(axis=0).tolist(), max=a.max(axis=0).tolist(), peak_to_peak=np.ptp(a, axis=0).tolist()) if a.size else None
    return dict(count=len(samples), joint_deg=span('q_deg'), flange_xyz_m=span('T_base_flange', True),
                camera_observation_counts=dict(Counter(c['serial'] for _, s in samples for c in s.get('cameras', []) for _ in c.get('observations', []))))


def figures(directory, geometry, samples):
    fig = plt.figure(figsize=(13, 9), layout='constrained')
    keys = [('pixel_rms', 'Corner RMS (px)'), ('tag_base_translation_error_mm', 'Tag translation error (mm; branch-conditioned)'), ('tag_base_rotation_error_deg', 'Tag rotation error (deg; branch-conditioned)')]
    for index, (key, label) in enumerate(keys, 1):
        ax = fig.add_subplot(2, 2, index)
        for split, marker in [('training', 'o'), ('heldout', 's')]:
            rows = geometry.get(split, {}).get('poses', [])
            if rows:
                ax.plot([r['pose'] for r in rows], [r[key] for r in rows], marker, label=split)
        ax.set_ylabel(label); ax.tick_params(axis='x', rotation=75, labelsize=7); ax.grid(alpha=.25)
        if ax.lines: ax.legend()
    ax = fig.add_subplot(2, 2, 4, projection='3d')
    X = np.asarray(geometry['T_flange_wrist_camera'])
    positions = np.asarray([(np.asarray(s['T_base_flange']) @ X)[:3, 3] for _, s in samples if 'T_base_flange' in s])
    if positions.size:
        ax.scatter(*positions.T)
    ax.set(xlabel='Base X (m)', ylabel='Base Y (m)', zlabel='Base Z (m)', title='Wrist camera positions: G @ X')
    fig.suptitle('Calibration internal consistency — heldout poses exclude fitting\nBranch-conditioned pose errors; shared intrinsics, tag size and robot kinematics limit absolute accuracy', fontsize=11)
    fig.savefig(directory/'calibration_validation.png', dpi=160); plt.close(fig)
    fig, axes = plt.subplots(2, 4, figsize=(14, 7), layout='constrained')
    lookup = dict(samples)
    for ax, index in zip(axes.flat, [0, 3, 6, 9, 12, 15, 19, 24]):
        name = f'pose_{index:03d}'
        ax.set_title(name); ax.axis('off')
        sample = lookup.get(name, {})
        cameras = [c for c in sample.get('cameras', []) if c['serial'] == WRIST]
        observations = cameras[0].get('observations', []) if cameras else []
        if observations and observations[0].get('image'):
            source = Path(observations[0]['image'])
            candidates = [source, directory/name/source.name]
            image = next((p for p in candidates if p.exists()), None)
            if image: ax.imshow(plt.imread(image))
            else: ax.text(.5, .5, 'Image unavailable', ha='center')
        else: ax.text(.5, .5, 'Pose unavailable', ha='center')
    fig.suptitle('First saved raw wrist images — visual coverage, not an accuracy test')
    fig.savefig(directory/'calibration_contact_sheet.png', dpi=130); plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--geometry', type=Path, required=True)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    geometry = read(args.geometry)
    samples = [(p.parent.name, read(p)) for p in sorted(args.directory.glob('pose_*/sample.json'))]
    report = dict(directory=str(args.directory), geometry=str(args.geometry),
                  can=can_summary(args.directory/'can_frames.jsonl'), motion=motion_summary(args.directory),
                  poses=pose_summary(samples), validation={k: geometry.get(k) for k in ['status', 'validation_passed', 'validation_note', 'training', 'heldout', 'conditioning']},
                  camera_frames=camera_frame_summary(args.directory),
                  limitations='Offline internal consistency only; no independent metrology or automatic acceptance. Missing artifacts are not evidence of successful completion.')
    figures(args.directory, geometry, samples)
    output = args.out or args.directory/'session_report.json'
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2)+'\n')
    print(output)


if __name__ == '__main__':
    main()
