"""Supervised settled-pose recorder. Only explicit move requests command the arm.

Keeps both RGB streams open. Uses arm_step's bounded controller with activation
forbidden. File requests allow inspection between steps. Does not reset, home,
disable, or command the gripper. Exit leaves the controller holding.
"""
import argparse
from datetime import datetime, timezone
import json
import signal
from pathlib import Path
import socket
import struct
import subprocess
import sys
import threading
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from arm_step import Feedback
from inspect_rgb import detect_tags, properties
from estimate_geometry import tag_poses


def flange_matrix(q):
    from piper_sdk.kinematics.piper_fk import C_PiperForwardKinematics
    fk = C_PiperForwardKinematics(1)
    T = np.eye(4)
    for i, angle in enumerate(np.radians(q)):
        link = fk._C_PiperForwardKinematics__LinkTransformtion(
            fk._alpha[i], fk._a[i], angle+fk._theta[i], fk._d[i])
        T = T @ np.array(link).reshape(4, 4)
    T[:3, 3] /= 1000
    return T


class Session:
    def __init__(self, out, resume=False):
        self.out = out
        out.mkdir(parents=True, exist_ok=resume)
        self.segment=0
        if resume:
            if not (out/'cameras.json').exists() or not list(out.glob('pose_*/sample.json')):
                raise RuntimeError('Resume requires recorded camera metadata and completed samples')
            self.segment=1+len(list(out.glob('segment_*_start.json')))
            # Preserve prior metadata and any pending request for the audit trail.
            if (out/'session_final.json').exists():
                (out/f'segment_{self.segment-1:02d}_final.json').write_text((out/'session_final.json').read_text())
            if (out/'request.json').exists():
                (out/'request.json').rename(out/f'segment_{self.segment:02d}_pending_request_archived.json')
            if (out/'ready.json').exists():
                (out/'ready.json').rename(out/f'segment_{self.segment:02d}_previous_ready.json')
            (out/f'segment_{self.segment:02d}_start.json').write_text(json.dumps(dict(
                utc=datetime.now(timezone.utc).isoformat(),resume=True,previous_final_report_present=(out/'session_final.json').exists(),
                note='Explicit supervised recorder restart after investigated pre-motion query failure; raw/frame logs append, no arm initialization commands.'),indent=2))
        self.stop = threading.Event()
        self.streams = []
        self.threads = []
        self.errors = []
        self.feedback = Feedback('can0')
        self.rawsock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.rawsock.bind(('can0',))
        self.rawsock.settimeout(.1)
        self.rawthread = threading.Thread(target=self.raw_reader, daemon=True)
        self.rawthread.start()
        self.samples = len(list(out.glob('pose_*/sample.json')))
        self.moves = max([int(p.name.split('_')[1]) for p in out.glob('move_*') if p.is_dir()]+[-1])+1
        if resume:
            time.sleep(.3)
            q,_=self.feedback.snapshot(True)
            last=json.loads(sorted(out.glob('pose_*/sample.json'))[-1].read_text())
            if np.max(np.abs(q-np.array(last['q_deg'])))>.2:
                raise RuntimeError('Arm differs from last recorded hold; inspect before resume')

    def raw_reader(self):
        with (self.out/'can_frames.jsonl').open('a', buffering=1) as log:
            while not self.stop.is_set():
                try:
                    packet = self.rawsock.recv(16)
                except socket.timeout:
                    continue
                cid, n, data = struct.unpack('=IB3x8s', packet)
                log.write(json.dumps(dict(host_mono_ns=time.monotonic_ns(), can_id=hex(cid), data=data[:n].hex(),segment=self.segment))+'\n')

    def start_cameras(self):
        import pyorbbecsdk as ob
        ob.Context.set_logger_to_console(ob.OBLogLevel.ERROR)
        ctx = ob.Context()
        self.ctx = ctx
        devices = ctx.query_devices()
        if devices.get_count() != 2:
            raise RuntimeError('Expected both cameras')
        for i in range(2):
            device = devices[i]
            pipeline = ob.Pipeline(device)
            profile = pipeline.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR).get_video_stream_profile(1280, 800, ob.OBFormat.YUYV, 30)
            intr, dist = profile.get_intrinsic(), profile.get_distortion()
            meta = dict(serial=device.get_device_info().get_serial_number(), width=1280, height=800, fps=30,
                        intrinsic={k:getattr(intr,k) for k in ['fx','fy','cx','cy','width','height']},
                        distortion={k:getattr(dist,k) for k in ['k1','k2','p1','p2','k3','k4','k5','k6']},
                        distortion_model=str(dist.model), properties_before=properties(device,ob))
            if meta['distortion_model'] != 'OBCameraDistortionModel.BROWN_CONRADY_K6':
                raise RuntimeError('Unvalidated distortion convention')
            if device.is_global_timestamp_supported():
                device.enable_global_timestamp(True)
            config = ob.Config()
            config.enable_stream(profile)
            pipeline.start(config)
            stream = dict(pipeline=pipeline,device=device,meta=meta,last=None,count=0,gaps=0,previous=None)
            self.streams.append(stream)
            thread = threading.Thread(target=self.camera_reader,args=(stream,ob),daemon=True)
            self.threads.append(thread)
            thread.start()
        started=time.monotonic()
        while time.monotonic()-started<12:
            self.feedback.snapshot(True)
            fresh=all(s['last'] is not None and time.monotonic_ns()-s['last'][1]['host_mono_ns']<200_000_000 for s in self.streams)
            if self.errors or (fresh and time.monotonic()-started>=3):break
            time.sleep(.1)
        if self.errors or any(s['last'] is None for s in self.streams):
            raise RuntimeError('Camera startup incomplete: '+str(self.errors))
        current=[s['meta'] for s in self.streams]
        if self.segment:
            old={m['serial']:m for m in json.loads((self.out/'cameras.json').read_text())}
            for m in current:
                if m['serial'] not in old or any(m[k]!=old[m['serial']][k] for k in ['width','height','intrinsic','distortion']):
                    raise RuntimeError('Camera profile/intrinsics changed across restart')
        else:(self.out/'cameras.json').write_text(json.dumps(current,indent=2))
        (self.out/f'cameras_segment_{self.segment:02d}.json').write_text(json.dumps(current,indent=2))

    def camera_reader(self,s,ob):
        try:
            with (self.out/(s['meta']['serial']+'_frames.jsonl')).open('a',buffering=1) as log:
                while not self.stop.is_set():
                    fs=s['pipeline'].wait_for_frames(100)
                    if fs is None: continue
                    frame=fs.get_color_frame()
                    if frame is None: continue
                    now=time.monotonic_ns()
                    image=cv2.cvtColor(np.frombuffer(frame.get_data(),dtype=np.uint8).reshape(800,1280,2),cv2.COLOR_YUV2BGR_YUYV)
                    row=dict(host_mono_ns=now,segment=self.segment,frame_index=frame.get_index(),device_timestamp_us=frame.get_timestamp_us(),
                             system_timestamp_us=frame.get_system_timestamp_us(),global_timestamp_us=frame.get_global_timestamp_us())
                    for name in ['EXPOSURE','GAIN','AUTO_EXPOSURE','AUTO_WHITE_BALANCE']:
                        key=getattr(ob.OBFrameMetadataType,name)
                        row[name.lower()]=frame.get_metadata_value(key) if frame.has_metadata(key) else None
                    s['count']+=1
                    if s['previous'] is not None:s['gaps']+=max(0,row['frame_index']-s['previous']-1)
                    s['previous']=row['frame_index']
                    s['last']=(image,row)
                    log.write(json.dumps(row)+'\n')
        except Exception as exc:
            self.errors.append(repr(exc))

    def sample(self,label):
        # Stop-and-observe avoids mixing camera clock mappings with robot timing.
        q0,_=self.feedback.snapshot(True)
        time.sleep(1.5)
        qs=[]
        for _ in range(25):
            q,_=self.feedback.snapshot(True)
            qs.append(q)
            time.sleep(.02)
        if np.max(np.ptp(qs,axis=0))>.15 or np.max(np.abs(qs[-1]-q0))>.2:
            raise RuntimeError('Arm not settled for sample')
        if self.errors:raise RuntimeError(str(self.errors))
        path=self.out/f'pose_{self.samples:03d}'
        path.mkdir()
        result=dict(label=label,utc=datetime.now(timezone.utc).isoformat(),q_deg=np.mean(qs,axis=0).tolist(),
                    joint_peak_to_peak_deg=np.ptp(qs,axis=0).tolist(),cameras=[],
                    T_base_flange=flange_matrix(np.mean(qs,axis=0)).tolist())
        for s in self.streams:
            observations=[]
            previous=None
            for k in range(6):
                before=time.monotonic_ns()
                qb,_=self.feedback.snapshot(True)
                image,row=s['last']
                if before-row['host_mono_ns']>200_000_000:raise RuntimeError('Stale camera frame')
                if row['frame_index']==previous:
                    time.sleep(.08)
                    image,row=s['last']
                previous=row['frame_index']
                qa,_=self.feedback.snapshot(True)
                if max(np.max(np.abs(qa-qb)),np.max(np.abs(qa-q0)))>.2:raise RuntimeError('Movement during image sample')
                tags,overlay=detect_tags(image)
                for t in tags:
                    if t['expected']:
                        t['pose_candidates']=tag_poses(t['corners_px'],s['meta']['intrinsic'],s['meta']['distortion'],.08)
                name=s['meta']['serial']+f'_{k:02d}'
                cv2.imwrite(str(path/(name+'.png')),image)
                if k==0:cv2.imwrite(str(path/(name+'_tags.png')),overlay)
                observations.append(dict(frame=row,tags=tags,q_before_deg=qb.tolist(),q_after_deg=qa.tolist(),
                                         snapshot_before_ns=before,snapshot_after_ns=time.monotonic_ns(),image=str(path/(name+'.png'))))
                time.sleep(.08)
            result['cameras'].append(dict(serial=s['meta']['serial'],observations=observations))
        (path/'sample.json').write_text(json.dumps(result,indent=2))
        self.samples+=1
        return dict(sample=str(path/'sample.json'),q_deg=result['q_deg'],
                    detections={c['serial']:[[t['id'] for t in o['tags']] for o in c['observations']] for c in result['cameras']})

    def move(self,target):
        self.feedback.snapshot(True)
        if self.errors:raise RuntimeError(str(self.errors))
        output=self.out/f'move_{self.moves:03d}'
        self.moves+=1
        cmd=[sys.executable,str(Path(__file__).with_name('arm_step.py')),'--target',*[str(x) for x in target],
             '--speed','0.5','--require-enabled','--execute','--out',str(output)]
        with output.with_suffix('.log').open('w') as log:
            subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT,check=True)
        return json.loads((output/'final.json').read_text())

    def close(self):
        import pyorbbecsdk as ob
        self.stop.set()
        for t in self.threads:t.join(2)
        meta=[]
        for s in self.streams:
            s['meta'].update(frames_received=s['count'],frame_index_gaps=s['gaps'],properties_after=properties(s['device'],ob))
            meta.append(s['meta'])
            s['pipeline'].stop()
        self.rawthread.join(2)
        self.rawsock.close()
        try:
            q,enabled=self.feedback.snapshot(True)
            final=dict(q_deg=q.tolist(),motors_enabled=enabled,verified_utc=datetime.now(timezone.utc).isoformat())
        except Exception as exc:final=dict(error=repr(exc))
        self.feedback.close()
        (self.out/'session_final.json').write_text(json.dumps(dict(cameras=meta,final_arm=final,samples=self.samples,moves=self.moves,errors=self.errors,
            camera_counts_scope='current recording segment only; appended frame logs retain all segments',segment=self.segment),indent=2))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--resume',action='store_true',help='Explicit restart with matching existing camera profile and enabled recorded hold')
    args=p.parse_args()
    def interrupted(signum,frame):raise KeyboardInterrupt(f'Signal {signum}')
    signal.signal(signal.SIGTERM,interrupted)
    session=Session(args.out,args.resume)
    failed=False
    try:
        session.start_cameras()
        (args.out/'ready.json').write_text(json.dumps(dict(ready=True,q_deg=session.feedback.snapshot(True)[0].tolist())))
        print('READY',flush=True)
        while True:
            inbox=args.out/'request.json'
            if not inbox.exists():
                time.sleep(.1)
                continue
            request=json.loads(inbox.read_text())
            inbox.unlink()
            rid=request['id']
            try:
                if request['op']=='finish':break
                if failed:raise RuntimeError('Session blocked after failed request; finish and investigate')
                if request['op']=='move':result=session.move(request['target'])
                elif request['op']=='sample':result=session.sample(request.get('label',rid))
                else:raise ValueError('Unknown operation')
                reply=dict(id=rid,ok=True,result=result)
            except Exception as exc:
                failed=True
                reply=dict(id=rid,ok=False,error=repr(exc))
            (args.out/(rid+'_reply.json')).write_text(json.dumps(reply,indent=2))
            print(json.dumps(reply),flush=True)
    finally:
        session.close()


if __name__=='__main__':main()
