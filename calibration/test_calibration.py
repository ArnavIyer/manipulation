"""Offline checks for timing sign, tag IDs, geometry, and feedback fault guards."""
import threading
import time
import unittest

import cv2
import numpy as np

from analyze_timing import estimate
from arm_step import Feedback
from diagnose_arm import decode
from estimate_geometry import tag_poses
from inspect_rgb import detect_tags


class CalibrationChecks(unittest.TestCase):
    def test_diagnostic_status_bytes_match_installed_sdk(self):
        from piper_sdk.piper_msgs.msg_v2.feedback.arm_feedback_status import ArmMsgFeedbackStatus
        for raw in [bytes.fromhex('010501000000003f'), bytes.fromhex('0004000000000600')]:
            decoded = decode(0x2a1, raw)
            sdk = ArmMsgFeedbackStatus()
            sdk.err_code = decoded['error_code']
            self.assertEqual(decoded['communication_fault_joints'],
                             [j for j in range(1, 7) if getattr(sdk.err_status, f'communication_status_joint_{j}')])
            self.assertEqual(decoded['angle_limit_fault_joints'],
                             [j for j in range(1, 7) if getattr(sdk.err_status, f'joint_{j}_angle_limit')])

    def test_diagnostic_driver_voltage_and_enable_byte(self):
        # Archived driver frame: 23.0 V, 24 C driver, 19 C motor, disabled.
        decoded = decode(0x263, bytes.fromhex('00e6001813000000'))
        self.assertEqual(decoded['voltage_v'], 23.)
        self.assertEqual(decoded['driver_temp_c'], 24)
        self.assertEqual(decoded['motor_temp_c'], 19)
        self.assertFalse(decoded['enabled'])
        # Enable is byte 5 bit 6; bytes 6/7 are bus current, not enable state.
        decoded = decode(0x263, bytes.fromhex('00e6001813400040'))
        self.assertTrue(decoded['enabled'])
        self.assertEqual(decoded['fault_bits'], 0)
        self.assertEqual(decoded['bus_current_a'], .064)

    def test_timing_sign_with_irregular_light_changes(self):
        t = np.arange(0, 15, 1/30)
        transitions = np.array([1.1, 2.3, 3.4, 5.0, 6.2, 7.8, 8.6, 10.2, 11.5, 12.9])
        signal = 30*(np.searchsorted(transitions, t) % 2)+50
        for lag in [.067, -.041]:
            result, _, _ = estimate(t, signal, t+lag, signal*1.7+3)
            self.assertLess(abs(result['correlation_lag_ms']-lag*1000), 3)
            self.assertGreater(len(result['matched_events']), 7)

    def test_flat_brightness_rejected(self):
        t = np.arange(0, 10, 1/30)
        with self.assertRaisesRegex(ValueError, 'flat'):
            estimate(t, np.ones(len(t)), t, np.ones(len(t)))

    def test_expected_apriltag_ids_and_corner_order(self):
        d = cv2.aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11)
        for tag_id in [0, 43, 432]:
            marker = cv2.aruco.drawMarker(d, tag_id, 160)
            marker = cv2.copyMakeBorder(marker, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255)
            tags, _ = detect_tags(cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR))
            self.assertEqual([tag['id'] for tag in tags], [tag_id])
            self.assertEqual(tags[0]['allowed_correction_bits'], 0)

    def test_planar_pose_uses_metres_and_rational_distortion(self):
        intrinsic = dict(fx=600., fy=610., cx=424., cy=265.)
        distortion = {name: 0. for name in ['k1', 'k2', 'p1', 'p2', 'k3', 'k4', 'k5', 'k6']}
        h = .04
        points = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], float)
        k = np.array([[600., 0, 424.], [0, 610., 265.], [0, 0, 1.]])
        rvec, tvec = np.array([2.8, .1, .2]), np.array([.03, .02, .5])
        corners = cv2.projectPoints(points, rvec, tvec, k, np.zeros(8))[0]
        solutions = tag_poses(corners, intrinsic, distortion, .08)
        self.assertTrue(solutions)
        self.assertLess(solutions[0]['reprojection_rms_px'], 1e-5)
        np.testing.assert_allclose(np.array(solutions[0]['T_camera_tag'])[:3, 3], tvec, atol=1e-6)

    def feedback(self):
        f = Feedback.__new__(Feedback)
        f.lock = threading.Lock()
        now = time.monotonic()
        f.joints = {0x2a5: (now, np.array([1., 2.])), 0x2a6: (now, np.array([3., 4.])),
                    0x2a7: (now, np.array([5., 6.]))}
        f.motors = {i: (now, 0x40) for i in range(0x261, 0x267)}
        f.status = (now, 0, 0)
        return f

    def test_feedback_requires_every_pair_fresh(self):
        f = self.feedback()
        q, enabled = f.snapshot(True)
        np.testing.assert_array_equal(q, [1, 2, 3, 4, 5, 6])
        self.assertTrue(enabled)
        f.joints[0x2a5] = (time.monotonic()-1, np.array([1., 2.]))
        with self.assertRaisesRegex(RuntimeError, 'Stale'):
            f.snapshot(True)

    def test_arm_fault_and_disabled_motor_rejected(self):
        f = self.feedback()
        f.status = (time.monotonic(), 5, 63)
        with self.assertRaisesRegex(RuntimeError, 'Arm fault'):
            f.snapshot(True)
        f = self.feedback()
        f.motors[0x261] = (time.monotonic(), 0)
        with self.assertRaisesRegex(RuntimeError, 'disabled'):
            f.snapshot(True)


if __name__ == '__main__':
    unittest.main()
