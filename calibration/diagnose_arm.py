"""Capture passive Piper telemetry. Never transmits application CAN frames."""
import argparse
from collections import Counter
from datetime import datetime, timezone
import json
from pathlib import Path
import socket
import struct
import time


def decode(can_id, data):
    if len(data) != 8:
        return None
    if can_id == 0x2a1:
        return dict(ctrl_mode=data[0], arm_status=data[1], mode_feed=data[2],
                    teach_status=data[3], motion_status=data[4],
                    error_code=int.from_bytes(data[6:8], 'big'),
                    communication_fault_joints=[j+1 for j in range(6) if data[7] & (1 << j)],
                    angle_limit_fault_joints=[j+1 for j in range(6) if data[6] & (1 << j)])
    if 0x2a5 <= can_id <= 0x2a7:
        return dict(joints_deg=[v / 1000 for v in struct.unpack('>ii', data)])
    if 0x261 <= can_id <= 0x266:
        voltage, driver_temp, motor_temp, flags, current = struct.unpack('>HhbBH', data)
        return dict(joint=can_id-0x260, voltage_v=voltage/10,
                    driver_temp_c=driver_temp, motor_temp_c=motor_temp,
                    enabled=bool(flags & 0x40), fault_bits=flags & 0xbf,
                    flags=flags, bus_current_a=current/1000)
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--can', default='can0')
    parser.add_argument('--seconds', type=float, default=5)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    if not 0 < args.seconds <= 60:
        parser.error('--seconds must be in (0, 60]')
    args.out.mkdir(parents=True, exist_ok=False)
    report = dict(utc=datetime.now(timezone.utc).isoformat(), interface=args.can,
                  application_frames_transmitted=0)
    counts, latest, seen, min_voltage, max_gap = Counter(), {}, {}, {}, {}
    status_states = Counter()
    sock = None
    started = time.monotonic()
    try:
        sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        sock.bind((args.can,))
        sock.settimeout(.1)
        with (args.out/'frames.jsonl').open('x', buffering=1) as log:
            while time.monotonic()-started < args.seconds:
                try:
                    packet = sock.recv(16)
                except socket.timeout:
                    continue
                can_id, length, payload = struct.unpack('=IB3x8s', packet)
                data = payload[:length]
                now = time.monotonic()
                counts[can_id] += 1
                log.write(json.dumps(dict(host_mono_ns=time.monotonic_ns(),
                                          can_id=hex(can_id), data=data.hex()))+'\n')
                decoded = decode(can_id, data)
                if decoded is None:
                    continue
                if can_id in seen:
                    max_gap[can_id] = max(max_gap.get(can_id, 0), now-seen[can_id])
                seen[can_id] = now
                latest[can_id] = decoded
                if can_id == 0x2a1:
                    status_states[(data[0], data[1], decoded['error_code'])] += 1
                if 'voltage_v' in decoded:
                    min_voltage[can_id] = min(min_voltage.get(can_id, float('inf')), decoded['voltage_v'])
    except OSError as exc:
        report['access_error'] = repr(exc)
    finally:
        if sock is not None:
            sock.close()
    ended = time.monotonic()
    required = [0x2a1, 0x2a5, 0x2a6, 0x2a7, *range(0x261, 0x267)]
    report.update(duration_s=ended-started,
                  missing_required_ids=[hex(i) for i in required if i not in seen],
                  counts={hex(k): v for k, v in counts.items()},
                  latest={hex(k): dict(**v, age_s=ended-seen[k],
                                      max_gap_s=max_gap.get(k)) for k, v in latest.items()},
                  minimum_driver_voltage_v={hex(k): v for k, v in min_voltage.items()},
                  status_states=[dict(ctrl_mode=k[0], arm_status=k[1], error_code=k[2], count=v)
                                 for k, v in status_states.items()])
    (args.out/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
    return 2 if 'access_error' in report or report['missing_required_ids'] else 0


if __name__ == '__main__':
    raise SystemExit(main())
