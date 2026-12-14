"""Execute an explicitly supplied, previously inspected local calibration plan.

Checks predicted target visibility and flange height, in addition to arm_step's
live guards. These are conservative local guards, not full collision planning.
"""
import argparse
import json
from pathlib import Path
import numpy as np
from handeye_request import request
from collect_handeye import flange_matrix
from solve_handeye import project,camera_params,WRIST


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('directory',type=Path)
    p.add_argument('plan',type=Path)
    p.add_argument('--geometry',type=Path,required=True)
    args=p.parse_args()
    directory=args.directory
    plan=json.loads(args.plan.read_text())
    geometry=json.loads(args.geometry.read_text())
    X,Y=np.array(geometry['T_flange_wrist_camera']),np.array(geometry['T_base_tag0'])
    K,D=camera_params(geometry['cameras'][WRIST])
    samples=sorted(directory.glob('pose_*/sample.json'))
    prev=np.array(json.loads(samples[-1].read_text())['q_deg'])
    for item in plan:
        rid=item['id'];target=np.array(item['target'])
        if np.max(np.abs(target-prev))>7:raise RuntimeError('Batch step >7 degrees')
        for q in np.linspace(prev,target,20):
            G=flange_matrix(q)
            C=np.linalg.inv(X)@np.linalg.inv(G)@Y
            px=project(C,K,D)
            if C[2,3]<=0 or G[2,3]<.19 or px[:,0].min()<50 or px[:,0].max()>1230 or px[:,1].min()<50 or px[:,1].max()>750:
                raise RuntimeError('Batch predicted clearance/view guard')
        request(directory,rid+'_move','move',target=target.tolist())
        reply=request(directory,rid+'_sample','sample',label=rid)
        if sum(0 in ids for ids in reply['result']['detections'][WRIST])<4:
            raise RuntimeError('Target not reliably detected; batch stopped')
        prev=np.array(reply['result']['q_deg'])


if __name__=='__main__':main()
