"""Record synchronized-by-host-time RGB and existing teleoperation logs.

Read-only with respect to robot control. Wait for both cameras, then START file.
Camera clocks, host retrieval times and control-log times are retained separately.
"""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import threading
import time

import cv2
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=120)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    import pyorbbecsdk as ob
    cv2.setNumThreads(1)
    ob.Context.set_logger_to_console(ob.OBLogLevel.ERROR)
    ctx = ob.Context()
    devices = ctx.query_devices()
    if devices.get_count() != 2:
        raise RuntimeError('Expected both Gemini cameras')
    source = args.source.resolve()
    if not (source/'ACTIVE').exists():
        raise RuntimeError('Teleoperation is not active')
    stop = threading.Event()
    start_ns = [None]
    end_ns = [None]
    errors = []
    streams = []
    report = dict(requested_seconds=args.seconds, source_session=str(source),
        camera_time_note='host_mono_ns is userspace frame retrieval, not exposure time; no latency correction applied',
        control_time_note='source control timestamp follows observation and command processing; raw timestamps retained',
        units=dict(joints='degrees', gripper='mm', time='monotonic ns'), errors=errors)

    def reader(stream):
        try:
            while not stop.is_set():
                frames = stream['pipeline'].wait_for_frames(100)
                host_ns = time.monotonic_ns()
                frame = frames.get_color_frame() if frames is not None else None
                if frame is None:
                    continue
                raw = np.frombuffer(frame.get_data(), dtype=np.uint8).reshape(800, 1280, 2)
                image = cv2.cvtColor(raw, cv2.COLOR_YUV2BGR_YUYV)
                stream['latest'] = (image, host_ns)
                if start_ns[0] is None or host_ns < start_ns[0] or host_ns >= end_ns[0]:
                    continue
                row = dict(video_frame=stream['count'], frame_index=frame.get_index(),
                    host_mono_ns=host_ns, device_timestamp_us=frame.get_timestamp_us(),
                    system_timestamp_us=frame.get_system_timestamp_us())
                try:
                    row['global_timestamp_us'] = frame.get_global_timestamp_us()
                except Exception:
                    row['global_timestamp_us'] = None
                stream['writer'].write(image)
                stream['timestamps'].write(json.dumps(row)+'\n')
                stream['count'] += 1
        except BaseException as exc:
            errors.append(dict(serial=stream['serial'], error=repr(exc)))
            stop.set()

    try:
        for i in range(devices.get_count()):
            device = devices[i]
            info = device.get_device_info()
            serial = info.get_serial_number()
            pipe = ob.Pipeline(device)
            profile = pipe.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR).get_video_stream_profile(
                1280, 800, ob.OBFormat.YUYV, 30)
            intrinsic, distortion = profile.get_intrinsic(), profile.get_distortion()
            config = ob.Config()
            config.enable_stream(profile)
            writer = cv2.VideoWriter(str(args.out/f'{serial}_rgb.avi'), cv2.VideoWriter_fourcc(*'MJPG'), 30, (1280, 800))
            if not writer.isOpened():
                raise RuntimeError('MJPEG video writer unavailable')
            timestamps = (args.out/f'{serial}_frames.jsonl').open('x', buffering=1)
            stream = dict(serial=serial, pipeline=pipe, writer=writer, timestamps=timestamps,
                          count=0, latest=None, meta=dict(serial=serial, width=1280, height=800,
                fps=30, format='YUYV -> MJPEG AVI', firmware=info.get_firmware_version(),
                intrinsic={k:getattr(intrinsic,k) for k in ['fx','fy','cx','cy','width','height']},
                distortion={k:getattr(distortion,k) for k in ['k1','k2','p1','p2','k3','k4','k5','k6']},
                distortion_model=str(distortion.model)))
            streams.append(stream)
            pipe.start(config)
            stream['thread'] = threading.Thread(target=reader,args=(stream,),daemon=True)
            stream['thread'].start()
        deadline = time.monotonic()+15
        while any(s['latest'] is None for s in streams):
            if errors or time.monotonic() > deadline:
                raise RuntimeError('Both camera streams did not become ready')
            time.sleep(.05)
        for s in streams:
            cv2.imwrite(str(args.out/f"{s['serial']}_preview.jpg"),s['latest'][0])
        (args.out/'READY.json').write_text(json.dumps(dict(cameras=[s['serial'] for s in streams]))+'\n')
        print('READY: both camera streams live; waiting for START file',flush=True)
        deadline = time.monotonic()+300
        while not (args.out/'START').exists():
            if errors or time.monotonic()>deadline:
                raise RuntimeError('Recording start timed out')
            time.sleep(.05)
        if not (source/'ACTIVE').exists():
            raise RuntimeError('Teleoperation stopped before recording')
        (args.out/'gello_reference.json').write_text(Path(__file__).with_name('gello_reference.json').read_text())
        (args.out/'controller_reference.json').write_text((source/'reference.json').read_text())
        with (source/'motion.jsonl').open() as incoming, (args.out/'teleoperation.jsonl').open('x',buffering=1) as output:
            incoming.seek(0,2)
            # Publish end first, then start, so camera threads see a complete window.
            begin = time.monotonic_ns()
            end_ns[0] = begin+int(args.seconds*1e9)
            start_ns[0] = begin
            report.update(start_host_mono_ns=begin,end_host_mono_ns=end_ns[0],
                          start_utc=datetime.now(timezone.utc).isoformat(),control_samples=0)
            (args.out/'RECORDING.json').write_text(json.dumps(report)+'\n')
            print('RECORDING STARTED',flush=True)
            pending = ''
            last_health = 0
            with (args.out/'controller_health.jsonl').open('x',buffering=1) as health:
                while time.monotonic_ns()<end_ns[0] and not stop.is_set():
                    pending += incoming.read()
                    lines = pending.split('\n')
                    pending = lines.pop()
                    for line in lines:
                        row=json.loads(line)
                        if begin <= row['host_mono_ns'] < end_ns[0]:
                            output.write(line+'\n')
                            report['control_samples']+=1
                    now=time.monotonic()
                    if now-last_health>=1:
                        if not (source/'ACTIVE').exists():
                            errors.append(dict(error='Teleoperation stopped during recording'))
                            break
                        health.write((source/'health.json').read_text().strip()+'\n')
                        (args.out/'progress.json').write_text(json.dumps(dict(elapsed_s=(time.monotonic_ns()-begin)/1e9,
                            control_samples=report['control_samples'],camera_frames={s['serial']:s['count'] for s in streams}))+'\n')
                        last_health=now
                    time.sleep(.01)
                pending += incoming.read()
                for line in pending.splitlines():
                    row=json.loads(line)
                    if begin <= row['host_mono_ns'] < end_ns[0]:
                        output.write(line+'\n');report['control_samples']+=1
        report['capture_elapsed_s']=(time.monotonic_ns()-start_ns[0])/1e9
    finally:
        stop.set()
        for s in streams:
            if 'thread' in s:s['thread'].join(2)
            try:s['pipeline'].stop()
            except Exception as exc:errors.append(dict(serial=s['serial'],stop_error=repr(exc)))
            s['writer'].release();s['timestamps'].close()
            if s['latest'] is not None:cv2.imwrite(str(args.out/f"{s['serial']}_last.jpg"),s['latest'][0])
        report['cameras']=[dict(**s['meta'],frames_recorded=s['count']) for s in streams]
        report['end_utc']=datetime.now(timezone.utc).isoformat()
        (args.out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
        print('RECORDING FINISHED',json.dumps(report),flush=True)


if __name__=='__main__':main()
