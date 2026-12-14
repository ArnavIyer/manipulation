"""Offline regressions for stopping the relative controller without releasing support."""
import threading
import time
import tempfile
from pathlib import Path
import unittest

import numpy as np

from arm_step import Feedback
from gello_relative import (
    CommandLatch,
    Leader,
    StallGuard,
    advance,
    advance_ramped,
    gripper_aperture_mm,
    workspace_target,
    read_reference,
)


class PiperSpy:
    def __init__(self):
        self.calls = []

    def JointCtrl(self, *target):
        self.calls.append(('joint', target))

    def MotionCtrl_2(self, *mode):
        self.calls.append(('mode', mode))

    def MotionCtrl_1(self, *args):
        raise AssertionError('Software stop must not quick-stop/reset the arm')

    def GripperCtrl(self, *args):
        self.calls.append(('gripper', args))


class RelativeChecks(unittest.TestCase):
    def test_timeout_freezes_last_target_without_mode_change_or_restart(self):
        piper = PiperSpy()
        latch = CommandLatch(piper, [0, 0, 0, 0, 0, 72])
        latch.send([1, 2, -3, 4, 5, 72])
        piper.calls.clear()
        latch.freeze('Stale motor-status feedback')
        self.assertEqual(piper.calls, [('joint', (1000, 2000, -3000, 4000, 5000, 72000))])
        self.assertFalse(latch.send([9]*6))
        latch.freeze('second failure')
        self.assertEqual(len(piper.calls), 1)

    def test_normal_stop_cancels_remaining_target_error(self):
        piper = PiperSpy()
        latch = CommandLatch(piper, [1, 2, -3, 4, 5, 72])
        measured = [.9, 1.9, -2.9, 3.9, 4.9, 72]
        latch.freeze('normal stop', measured=measured)
        self.assertEqual(piper.calls, [('joint', (900, 1900, -2900, 3900, 4900, 72000))])

    def test_enabled_flags_do_not_allow_start_from_standby(self):
        f = Feedback.__new__(Feedback)
        f.lock = threading.Lock()
        now = time.monotonic()
        f.joints = {i: (now, np.zeros(2)) for i in range(0x2a5, 0x2a8)}
        f.motors = {i: (now, 0x40) for i in range(0x261, 0x267)}
        f.status = (now, 0, 0)
        f.mode = (0, 1, 0)
        with self.assertRaisesRegex(RuntimeError, 'Active CAN MOVE-J'):
            f.snapshot(True, require_can=True)
        f.mode = (1, 1, 0)
        f.snapshot(True, require_can=True)
        f.motors[0x261] = (now-1, 0x40)
        with self.assertRaisesRegex(RuntimeError, '0x261'):
            f.snapshot(True, require_can=True)

    def test_delayed_control_cycle_cannot_jump_to_far_target(self):
        q = np.array([0, 0, 0, 0, 0, 72.])
        np.testing.assert_array_equal(advance(q, q, 1, .05), q)
        advanced = advance(q, q+10, 1, 5)
        self.assertLessEqual(float(np.max(advanced-q)), .050000001)

    def test_faster_mode_accelerates_and_caps_delayed_steps(self):
        q = np.zeros(6)
        v = np.zeros(6)
        for _ in range(20):
            next_q, next_v = advance_ramped(q, v, np.full(6, 100.), 8, 20, .05)
            self.assertLessEqual(float(np.max(abs(next_q-q))), .400000001)
            self.assertLessEqual(float(np.max(abs(next_v-v))), 1.000000001)
            self.assertLessEqual(float(np.max(abs(next_v))), 8.000000001)
            q, v = next_q, next_v
        delayed, _ = advance_ramped(q, v, np.full(6, 100.), 8, 20, 5)
        self.assertLessEqual(float(np.max(delayed-q)), .400000001)
        latch = CommandLatch(PiperSpy(), q, speed_percent=100)
        latch.send(q)
        self.assertEqual(latch.piper.calls[0], ('mode', (1, 1, 100, 0)))

    def test_ramp_settles_without_crossing_stationary_target(self):
        q = np.zeros(6)
        v = np.zeros(6)
        target = np.full(6, 2.)
        for _ in range(100):
            q, v = advance_ramped(q, v, target, 8, 20, .05)
            self.assertTrue((q <= target+1e-12).all())
        np.testing.assert_allclose(q, target, atol=1e-9)

    def test_direct_target_accepts_lag_but_rejects_stall(self):
        guard = StallGuard()
        target = np.full(6, 30.)
        guard.check(np.zeros(6), target, 0)
        guard.check(np.full(6, 10.), target, 1.6)
        guard.check(np.full(6, 20.), target, 3.2)
        with self.assertRaisesRegex(RuntimeError, 'No tracking progress'):
            guard.check(np.full(6, 20.), target, 4.8)

    def test_direct_tracking_reversal_restarts_progress_window(self):
        guard = StallGuard()
        guard.check(np.zeros(6), np.full(6, 30.), 0)
        guard.check(np.zeros(6), np.full(6, -30.), 1.4)
        guard.check(np.full(6, -10.), np.full(6, -30.), 2)

    def test_direct_fault_cancels_far_target_using_verified_position(self):
        piper = PiperSpy()
        latch = CommandLatch(piper, np.full(6, 100.), speed_percent=100)
        measured = np.full(6, 5.)
        latch.freeze('feedback timeout', measured=measured)
        self.assertEqual(piper.calls, [('joint', (5000,)*6)])
        self.assertFalse(latch.send(np.full(6, 100.)))

    def test_gripper_endpoints_and_physical_units(self):
        self.assertEqual(gripper_aperture_mm(110, 100), 100)
        self.assertEqual(gripper_aperture_mm(57, 100), 0)
        self.assertEqual(gripper_aperture_mm(83.5, 100), 50)
        self.assertEqual(gripper_aperture_mm(200, 100), 100)
        self.assertEqual(gripper_aperture_mm(-50, 100), 0)
        piper = PiperSpy()
        latch = CommandLatch(piper, np.zeros(6), gripper_mm=.3)
        latch.send(np.zeros(6), gripper_mm=100)
        self.assertIn(('gripper', (100000, 500, 1, 0)), piper.calls)
        latch.freeze('timeout', measured=np.zeros(6), gripper_measured=30)
        self.assertEqual(piper.calls[-1], ('gripper', (30000, 500, 1, 0)))

    def test_gripper_feedback_faults_and_staleness(self):
        f = Feedback.__new__(Feedback)
        f.lock = threading.Lock()
        f.gripper = (time.monotonic(), 99.2, 0xc0, .1)
        self.assertEqual(f.gripper_snapshot(True)['aperture_mm'], 99.2)
        f.gripper = (time.monotonic(), 99.2, 0x41, .1)
        with self.assertRaisesRegex(RuntimeError, 'fault flags'):
            f.gripper_snapshot(True)
        f.gripper = (time.monotonic()-1, 99.2, 0x40, .1)
        with self.assertRaisesRegex(RuntimeError, 'stale'):
            f.gripper_snapshot(True)

    def test_low_target_holds_but_later_safe_target_resumes(self):
        from piper_sdk.kinematics.piper_fk import C_PiperForwardKinematics
        fk = C_PiperForwardKinematics(1)
        height = lambda q: fk.CalFK(np.radians(q).tolist())[-1][2]
        held = np.array([39.735, 86.858, -28.981, 7.523, 5.458, 71.887])
        low = held.copy()
        low[1] += 2
        self.assertGreater(height(held), 140)
        self.assertLess(height(low), 140)
        result, blocked = workspace_target(held, low, height)
        self.assertTrue(blocked)
        np.testing.assert_array_equal(result, held)
        raised = held.copy()
        raised[1] -= 5
        result, blocked = workspace_target(held, raised, height)
        self.assertFalse(blocked)
        np.testing.assert_array_equal(result, raised)

    def test_restart_reuses_mapping_instead_of_recapturing_current_pose(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'reference.json'
            original_q = np.array([0, 0, 0, 0, 0, 72.])
            original_g = np.array([180, 160, 5, 180, 255, 175, 110.])
            read_reference(path, original_q, original_g)
            q, g = read_reference(path, original_q+80, original_g-30)
            np.testing.assert_array_equal(q, original_q)
            np.testing.assert_array_equal(g, original_g[:6])

    def _make_fake_leader(self, packets):
        class FakeReader:
            def __init__(self, seq):
                self._seq = list(seq)
                self._idx = 0
                self._cur = None

            def txRxPacket(self):
                if self._idx >= len(self._seq):
                    leader.stop.set()
                    return 1
                self._cur = self._seq[self._idx]
                self._idx += 1
                return self._cur['status']

            def isAvailable(self, servo_id, addr, length):
                return servo_id not in self._cur.get('missing', ())

            def getData(self, servo_id, addr, length):
                return self._cur['values'][servo_id - 1]

        leader = Leader.__new__(Leader)
        leader.success = 0
        leader.lock = threading.Lock()
        leader.stop = threading.Event()
        leader.error = None
        leader.latest = None
        leader.max_consecutive_failures = 5
        leader.reader = FakeReader(packets)
        return leader

    def test_leader_recovers_from_transient_group_read_and_missing_servo(self):
        ok = {'status': 0, 'values': [1024] * 7}
        fail = {'status': -1}
        missing = {'status': 0, 'missing': {3}, 'values': [1024] * 7}
        packets = [ok] + [fail] * 4 + [ok] + [missing] * 4 + [{'status': 0, 'values': [1030] * 7}]
        leader = self._make_fake_leader(packets)
        leader.read()
        self.assertIsNone(leader.error)
        snap = leader.snapshot()
        np.testing.assert_allclose(snap, np.full(7, 1030 * 360 / 4096))

    def test_leader_fails_closed_after_consecutive_read_failures(self):
        ok = {'status': 0, 'values': [1024] * 7}
        fail = {'status': -1}
        leader = self._make_fake_leader([ok] + [fail] * 5 + [ok])
        leader.read()
        self.assertIn('Leader group read failed', leader.error)
        with self.assertRaisesRegex(RuntimeError, 'Leader group read failed'):
            leader.snapshot()

    def test_leader_fails_immediately_on_large_discontinuity(self):
        ok1 = {'status': 0, 'values': [1024] * 7}
        jump = {'status': 0, 'values': [2048] * 7}
        leader = self._make_fake_leader([ok1, jump, ok1])
        leader.read()
        self.assertIn('discontinuity', leader.error)


if __name__ == '__main__':
    unittest.main()
