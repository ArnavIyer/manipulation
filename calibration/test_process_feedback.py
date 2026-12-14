"""Shared-state decoding and failure guards for the passive receiver process."""
import threading
import time
from types import SimpleNamespace
import unittest

import numpy as np

from arm_step import Feedback
from process_feedback import ProcessFeedback, IDS, N, Q, M, MODE, GRIP, HEARTBEAT, SIZE


class ProcessFeedbackChecks(unittest.TestCase):
    def receiver(self):
        p = ProcessFeedback.__new__(ProcessFeedback)
        p.shared = [0.]*SIZE
        p.shared_lock = threading.Lock()
        p.lock = threading.Lock()
        p.error = SimpleNamespace(value=b'')
        p.worker = SimpleNamespace(pid=1234, is_alive=lambda: True)
        p.local = Feedback.__new__(Feedback)
        p.local.lock = threading.Lock()
        now = time.monotonic()
        p.shared[:N] = [now]*N
        p.shared[N:2*N] = [1.]*N
        p.shared[Q:Q+6] = [1, 2, -3, 4, 5, 72]
        p.shared[M:M+6] = [64.]*6
        p.shared[MODE:MODE+3] = [1., 1., 0.]
        p.shared[GRIP:GRIP+3] = [50., 192., .1]
        p.shared[HEARTBEAT] = now
        return p

    def test_shared_flags_decode_as_integers_and_positions_remain_physical(self):
        p = self.receiver()
        q, enabled = p.snapshot(True, require_can=True)
        np.testing.assert_array_equal(q, [1, 2, -3, 4, 5, 72])
        self.assertTrue(enabled)
        self.assertEqual(p.gripper_snapshot(True)['aperture_mm'], 50)
        self.assertEqual(p.diagnostics()['receiver_process_pid'], 1234)

    def test_worker_exit_and_stale_shared_state_fail_closed(self):
        p = self.receiver()
        p.worker.is_alive = lambda: False
        with self.assertRaisesRegex(RuntimeError, 'receiver process exited'):
            p.snapshot(True)
        p = self.receiver()
        p.shared[HEARTBEAT] -= 1
        with self.assertRaisesRegex(RuntimeError, 'heartbeat stale'):
            p.snapshot(True)

    def test_per_motor_freshness_threshold_is_preserved(self):
        p = self.receiver()
        p.shared[IDS.index(0x264)] -= .3
        with self.assertRaisesRegex(RuntimeError, '0x264'):
            p.snapshot(True)
