"""Provisional tabletop-tag and camera-relative poses from a static RGB capture.

This does not solve hand-eye calibration or locate either camera in robot base.
All output lengths are metres, conditional on the supplied black-square size.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from inspect_rgb import detect_tags


def tag_poses(corners, intrinsic, distortion, size):
    k = np.array([[intrinsic['fx'], 0, intrinsic['cx']],
                  [0, intrinsic['fy'], intrinsic['cy']], [0, 0, 1]], dtype=np.float64)
    coeff = np.array([distortion[name] for name in ['k1', 'k2', 'p1', 'p2', 'k3', 'k4', 'k5', 'k6']], dtype=np.float64)
    h = size/2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)
    image = np.array(corners, dtype=np.float64).reshape(4, 2)
    ok, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj, image, k, coeff, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    result = []
    if ok:
        for rvec, tvec in zip(rvecs, tvecs):
            rotation = cv2.Rodrigues(rvec)[0]
            if ((rotation@obj.T+tvec)[2] <= 0).any():
                continue
            projection = cv2.projectPoints(obj, rvec, tvec, k, coeff)[0].reshape(4, 2)
            rms = float(np.sqrt(np.mean(np.sum((projection-image)**2, axis=1))))
            transform = np.eye(4)
            transform[:3, :3], transform[:3, 3] = rotation, tvec.ravel()
            result.append(dict(T_camera_tag=transform.tolist(), reprojection_rms_px=rms))
    return sorted(result, key=lambda item: item['reprojection_rms_px'])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('capture_report', type=Path)
    p.add_argument('--tag-size-m', type=float, default=.08)
    p.add_argument('--tag-size-confirmed', action='store_true', help='The outer black square, excluding the white margin, has been measured')
    p.add_argument('--out', type=Path, required=True)
    args = p.parse_args()
    if not 0 < args.tag_size_m < 1:
        p.error('Supply a positive tag side length in metres')
    report = json.loads(args.capture_report.read_text())
    output = dict(status='provisional_static_geometry_not_hand_eye_calibration',
                  tag_black_square_m=args.tag_size_m, tag_size_confirmed=args.tag_size_confirmed,
                  tag_size_source='user_measured_black_square' if args.tag_size_confirmed else 'unconfirmed_input',
                  metric_size_independently_verified=False,
                  convention='T_A_B maps coordinates in B into A; translations in metres; tag x right, y up on printed pattern, z out of pattern',
                  warnings=['Planar pose ambiguity retained as candidate solutions',
                            'Raw snapshots are asynchronous; use only with stationary cameras/targets',
                            'Metric pose accuracy has not been independently validated'], cameras=[])
    if not args.tag_size_confirmed:
        output['warnings'].append('Confirm the measured outer black-square size before trusting metric distances')
    poses = {}
    for camera in report['cameras']:
        if camera['distortion_model'] != 'OBCameraDistortionModel.BROWN_CONRADY_K6':
            raise ValueError('This tool requires the validated Brown-Conrady K6 distortion convention')
        image_path = Path(camera['latest']['image'])
        image = cv2.imread(str(image_path))
        if image is None:
            raise ValueError(f'Cannot read {image_path}; run from the project directory')
        tags, _ = detect_tags(image)
        result = dict(serial=camera['serial'], tags=[])
        poses[camera['serial']] = {}
        for tag in tags:
            if not tag['expected']:
                continue
            candidates = tag_poses(tag['corners_px'], camera['intrinsic'], camera['distortion'], args.tag_size_m)
            result['tags'].append(dict(detection=tag, pose_candidates=candidates))
            poses[camera['serial']][tag['id']] = candidates
        output['cameras'].append(result)
    context, wrist = 'CV2L7610012F', 'CV2L7610005W'
    if context in poses and wrist in poses:
        shared = set(poses[context]) & set(poses[wrist])
        output['camera_relative_hypotheses'] = []
        for tag_id in sorted(shared):
            for a in poses[context][tag_id]:
                for b in poses[wrist][tag_id]:
                    transform = np.array(a['T_camera_tag']) @ np.linalg.inv(np.array(b['T_camera_tag']))
                    output['camera_relative_hypotheses'].append(dict(
                        shared_tag_id=tag_id, T_context_wrist_at_capture=transform.tolist(),
                        combined_reprojection_rms_px=a['reprojection_rms_px']+b['reprojection_rms_px']))
        output['camera_relative_hypotheses'].sort(key=lambda item: item['combined_reprojection_rms_px'])
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open('x') as f:
        json.dump(output, f, indent=2)
    for camera in output['cameras']:
        print(camera['serial'], [(t['detection']['id'], [round(c['reprojection_rms_px'], 3) for c in t['pose_candidates']]) for t in camera['tags']])
    print('Saved provisional geometry:', args.out)


if __name__ == '__main__':
    main()
