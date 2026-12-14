"""Capture both Gemini RGB streams, timestamps, brightness, and AprilTag overlays.

No robot commands. Run with /home/arnav/orbbec_env/bin/python.
"""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import signal
import threading
import time

import cv2
import numpy as np


TAG_IDS = {0, 43, 432}


def brightness(bgr):
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    return dict(mean=float(gray.mean()), p05=float(np.percentile(gray, 5)),
                p50=float(np.median(gray)), p95=float(np.percentile(gray, 95)),
                dark_fraction=float((gray < 20).mean()),
                saturated_fraction=float((gray > 250).mean()))


def detect_tags(bgr):
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    dictionary = cv2.aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11)
    # OpenCV 4.5.4's AprilTag dictionary defaults to zero error correction.
    # Try exact decoding first, then explicitly label a <=3-bit recovery pass.
    params = cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    params.adaptiveThreshWinSizeMax = 53
    found = {}
    for label, image, correction in [('raw', gray, 0), ('clahe', cv2.createCLAHE(2.0, (8, 8)).apply(gray), 0), ('raw_corrected', gray, 3)]:
        dictionary.maxCorrectionBits = correction
        params.errorCorrectionRate = 1.0
        corners, ids, _ = cv2.aruco.detectMarkers(image, dictionary, parameters=params)
        if ids is None:
            continue
        for tag_id, points in zip(ids.ravel(), corners):
            tag_id = int(tag_id)
            if tag_id in found:
                continue
            p = points.reshape(4, 2)
            found[tag_id] = dict(id=tag_id, expected=tag_id in TAG_IDS,
                                 detection_image=label, corners_px=p.tolist(),
                                 allowed_correction_bits=correction,
                                 center_px=p.mean(axis=0).tolist(),
                                 min_edge_px=float(np.min(np.linalg.norm(p-np.roll(p, 1, axis=0), axis=1))))
    overlay = bgr.copy()
    for item in found.values():
        p = np.array(item['corners_px'], dtype=np.int32)
        cv2.polylines(overlay, [p], True, (0, 255, 0), 2)
        cv2.putText(overlay, str(item['id']), tuple(p[0]), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7, (0, 255, 0), 2)
    return list(found.values()), overlay


def save_inspection(image, path):
    tags, overlay = detect_tags(image)
    if not cv2.imwrite(str(path), image):
        raise OSError(f'Could not save {path}')
    if not cv2.imwrite(str(path.with_name(path.stem + '_tags.png')), overlay):
        raise OSError(f'Could not save overlay {path}')
    return dict(image=str(path), brightness=brightness(image), tags=tags)


def properties(device, ob):
    out = {}
    for name in ['COLOR_AUTO_EXPOSURE_BOOL', 'COLOR_EXPOSURE_INT', 'COLOR_GAIN_INT',
                 'COLOR_AUTO_WHITE_BALANCE_BOOL', 'COLOR_WHITE_BALANCE_INT']:
        prop = getattr(ob.OBPropertyID, 'OB_PROP_' + name)
        try:
            if device.is_property_supported(prop, ob.OBPermissionType.PERMISSION_READ):
                getter = device.get_bool_property if name.endswith('BOOL') else device.get_int_property
                out[name] = getter(prop)
        except Exception as exc:
            out[name] = {'error': str(exc)}
    return out


def capture(args):
    import pyorbbecsdk as ob
    ob.Context.set_logger_to_console(ob.OBLogLevel.ERROR)
    if not Path('/dev/bus/usb').exists():
        raise RuntimeError('USB devices are hidden from this execution environment.')
    ctx = ob.Context()
    devices = ctx.query_devices()
    if devices.get_count() != 2:
        raise RuntimeError(f'Expected two cameras, found {devices.get_count()}')
    stop = threading.Event()
    streams, workers = [], []
    snapshots = []
    controls_locked = False
    report = dict(started_utc=datetime.now(timezone.utc).isoformat(),
                  rgb_only=True, timestamp_note='host_mono_ns is userspace retrieval time; SDK system/global clocks are not assumed monotonic',
                  cameras=[], errors=[])

    def reader(stream):
        try:
            while not stop.is_set():
                fs = stream['pipeline'].wait_for_frames(100)
                host_ns = time.monotonic_ns()
                if fs is None:
                    continue
                frame = fs.get_color_frame()
                if frame is None:
                    continue
                raw = np.frombuffer(frame.get_data(), dtype=np.uint8)
                h, w = frame.get_height(), frame.get_width()
                if frame.get_format() != ob.OBFormat.YUYV:
                    raise RuntimeError('Unexpected format; requested YUYV')
                image = cv2.cvtColor(raw.reshape(h, w, 2), cv2.COLOR_YUV2BGR_YUYV)
                row = dict(serial=stream['serial'], host_mono_ns=host_ns,
                           device_timestamp_us=frame.get_timestamp_us(),
                           system_timestamp_us=frame.get_system_timestamp_us(),
                           frame_index=frame.get_index(),
                           mean=float(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY).mean()))
                try:
                    row['global_timestamp_us'] = frame.get_global_timestamp_us()
                except Exception:
                    row['global_timestamp_us'] = None
                for name in ['EXPOSURE', 'GAIN', 'AUTO_EXPOSURE', 'AUTO_WHITE_BALANCE']:
                    try:
                        key = getattr(ob.OBFrameMetadataType, name)
                        row[name.lower() + '_metadata'] = frame.get_metadata_value(key) if frame.has_metadata(key) else None
                    except Exception:
                        row[name.lower() + '_metadata'] = None
                stream['rows'].append(row)
                stream['last'] = (image, row)
        except Exception as exc:
            report['errors'].append(dict(serial=stream['serial'], error=repr(exc)))
            stop.set()

    try:
        for device_index in range(devices.get_count()):
            device = devices[device_index]
            info = device.get_device_info()
            pipeline = ob.Pipeline(device)
            profile = pipeline.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR).get_video_stream_profile(
                args.width, args.height, ob.OBFormat.YUYV, args.fps)
            intrinsic, distortion = profile.get_intrinsic(), profile.get_distortion()
            meta = dict(serial=info.get_serial_number(), model=info.get_name(), firmware=info.get_firmware_version(),
                        connection=info.get_connection_type(), width=args.width, height=args.height,
                        fps=args.fps, format='YUYV',
                        intrinsic={k: getattr(intrinsic, k) for k in ['fx', 'fy', 'cx', 'cy', 'width', 'height']},
                        distortion={k: getattr(distortion, k) for k in ['k1', 'k2', 'k3', 'k4', 'k5', 'k6', 'p1', 'p2']},
                        distortion_model=str(distortion.model), properties_before=properties(device, ob))
            meta['global_timestamp_supported'] = device.is_global_timestamp_supported()
            if meta['global_timestamp_supported']:
                device.enable_global_timestamp(True)
            config = ob.Config()
            config.enable_stream(profile)
            pipeline.start(config)
            stream = dict(pipeline=pipeline, device=device, serial=meta['serial'], rows=[], last=None, meta=meta)
            streams.append(stream)
            worker = threading.Thread(target=reader, args=(stream,), daemon=True)
            workers.append(worker)
            worker.start()
            print('Streaming', meta['serial'], flush=True)
        started = time.monotonic()
        next_snapshot = started + 3
        ready_announced = False
        while time.monotonic() - started < args.seconds and not stop.is_set():
            if args.lock_auto and not controls_locked and time.monotonic()-started >= 3:
                for stream in streams:
                    device = stream['device']
                    settings = properties(device, ob)
                    stream['meta']['properties_before_lock'] = settings
                    for name in ['COLOR_AUTO_EXPOSURE_BOOL', 'COLOR_AUTO_WHITE_BALANCE_BOOL']:
                        if not isinstance(settings.get(name), bool):
                            raise RuntimeError(f'{name} cannot be read; cannot lock controls')
                        device.set_bool_property(getattr(ob.OBPropertyID, 'OB_PROP_'+name), False)
                    for name in ['COLOR_EXPOSURE_INT', 'COLOR_GAIN_INT', 'COLOR_WHITE_BALANCE_INT']:
                        if isinstance(settings.get(name), int):
                            device.set_int_property(getattr(ob.OBPropertyID, 'OB_PROP_'+name), settings[name])
                    stream['meta']['properties_locked'] = properties(device, ob)
                    stream['meta']['lock_host_mono_ns'] = time.monotonic_ns()
                controls_locked = True
            if not ready_announced and (not args.lock_auto or time.monotonic()-started >= 5):
                print('RECORDING READY: controls locked.' if args.lock_auto else 'RECORDING READY: automatic camera controls unchanged.', flush=True)
                ready_announced = True
            if time.monotonic() >= next_snapshot:
                for stream in streams:
                    latest = stream['last']
                    if latest is not None:
                        snapshots.append((stream['serial'], latest[0].copy(), latest[1].copy()))
                next_snapshot += args.snapshot_interval
            time.sleep(0.05)
    finally:
        stop.set()
        for worker in workers:
            worker.join(2)
        for stream in streams:
            try:
                stream['meta']['properties_after'] = properties(stream['device'], ob)
                if args.lock_auto and 'properties_before_lock' in stream['meta']:
                    original = stream['meta']['properties_before_lock']
                    for name in ['COLOR_EXPOSURE_INT', 'COLOR_GAIN_INT', 'COLOR_WHITE_BALANCE_INT']:
                        if isinstance(original.get(name), int):
                            stream['device'].set_int_property(getattr(ob.OBPropertyID, 'OB_PROP_'+name), original[name])
                    for name in ['COLOR_AUTO_EXPOSURE_BOOL', 'COLOR_AUTO_WHITE_BALANCE_BOOL']:
                        if isinstance(original.get(name), bool):
                            stream['device'].set_bool_property(getattr(ob.OBPropertyID, 'OB_PROP_'+name), original[name])
                    stream['meta']['properties_restored'] = properties(stream['device'], ob)
            except Exception as exc:
                report['errors'].append(dict(serial=stream['serial'], cleanup_error=repr(exc)))
            finally:
                try:
                    stream['pipeline'].stop()
                except Exception as exc:
                    report['errors'].append(dict(serial=stream['serial'], stop_error=repr(exc)))
        report['ended_utc'] = datetime.now(timezone.utc).isoformat()
        for stream in streams:
            meta, rows = stream['meta'], stream['rows']
            meta['frames_received'] = len(rows)
            if len(rows) > 1:
                meta['observed_fps_device'] = (len(rows)-1)*1e6/(rows[-1]['device_timestamp_us']-rows[0]['device_timestamp_us'])
                indices = np.array([r['frame_index'] for r in rows], dtype=np.int64)
                meta['frame_index_gaps'] = int(np.maximum(np.diff(indices)-1, 0).sum())
                meta['duplicate_or_nonincreasing_indices'] = int((np.diff(indices) <= 0).sum())
            if stream['last'] is not None:
                meta['latest'] = save_inspection(stream['last'][0], args.out / (stream['serial'] + '_color.png'))
            with (args.out / (stream['serial'] + '_frames.jsonl')).open('w') as f:
                for row in rows:
                    f.write(json.dumps(row) + '\n')
            report['cameras'].append(meta)
        for i, (serial, image, row) in enumerate(snapshots):
            result = save_inspection(image, args.out / f'{serial}_sample_{i:03d}.png')
            result['frame'] = row
            (args.out / f'{serial}_sample_{i:03d}.json').write_text(json.dumps(result, indent=2))
        (args.out / 'report.json').write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2), flush=True)
    if report['errors'] or any(s['last'] is None for s in streams):
        raise RuntimeError('Capture incomplete; inspect report.json')


def main():
    # Let SIGTERM take the same restoration/cleanup path as Ctrl-C.
    def interrupted(signum, frame):
        raise KeyboardInterrupt(f'Signal {signum}')
    signal.signal(signal.SIGTERM, interrupted)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=12)
    parser.add_argument('--snapshot-interval', type=float, default=3)
    parser.add_argument('--width', type=int, default=848)
    parser.add_argument('--height', type=int, default=530)
    parser.add_argument('--fps', type=int, default=30)
    parser.add_argument('--lock-auto', action='store_true', help='Freeze auto exposure/white balance after 3s warmup, restore on exit')
    parser.add_argument('--images', type=Path, nargs='+', help='Inspect saved images instead of opening cameras')
    args = parser.parse_args()
    if args.seconds <= 0 or args.snapshot_interval <= 0:
        parser.error('Durations must be positive')
    args.out.mkdir(parents=True, exist_ok=False)
    if args.images:
        results = []
        for path in args.images:
            image = cv2.imread(str(path))
            if image is None:
                raise ValueError(f'Unreadable image {path}')
            results.append(save_inspection(image, args.out / path.name))
        (args.out / 'report.json').write_text(json.dumps(results, indent=2))
        print(json.dumps(results, indent=2))
    else:
        capture(args)


if __name__ == '__main__':
    main()
