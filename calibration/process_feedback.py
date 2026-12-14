"""Isolate passive CAN reception from SDK/serial Python thread contention.

Only latest values and diagnostics cross shared memory; no unbounded queues and
no robot commands. Freshness checks remain those of arm_step.Feedback.
"""
import multiprocessing as mp
import os
import threading
import time

import numpy as np

from arm_step import Feedback


IDS = [0x2a1, 0x2a5, 0x2a6, 0x2a7, 0x2a8, *range(0x261, 0x267)]
N = len(IDS)
Q = 3*N
M = Q+6
STATUS = M+6
MODE = STATUS+2
GRIP = MODE+3
DROPS = GRIP+3
HEARTBEAT = DROPS+1
SIZE = HEARTBEAT+1


def receive_worker(interface, shared, shared_lock, error, stop, parent_pid):
    source = None
    try:
        source = Feedback(interface)
        while not stop.is_set() and os.getppid() == parent_pid:
            values = np.zeros(SIZE)
            with source.lock:
                for index, can_id in enumerate(IDS):
                    values[index] = source.seen.get(can_id, 0)
                    values[N+index] = source.counts.get(can_id, 0)
                    values[2*N+index] = source.max_gaps.get(can_id, 0)
                for i, can_id in enumerate([0x2a5, 0x2a6, 0x2a7]):
                    if can_id in source.joints:
                        values[Q+2*i:Q+2*i+2] = source.joints[can_id][1]
                for i, can_id in enumerate(range(0x261, 0x267)):
                    if can_id in source.motors:
                        values[M+i] = source.motors[can_id][1]
                if source.status is not None:
                    values[STATUS:STATUS+2] = source.status[1:]
                    values[MODE:MODE+3] = source.mode
                if source.gripper is not None:
                    values[GRIP:GRIP+3] = source.gripper[1:]
                values[DROPS] = source.rx_drops
                if source.read_error:
                    raise RuntimeError(source.read_error)
            values[HEARTBEAT] = time.monotonic()
            with shared_lock:
                shared[:] = values
            stop.wait(.005)
    except BaseException as exc:
        error.value = repr(exc).encode()[:511]
    finally:
        if source is not None:
            source.close()


class ProcessFeedback:
    def __init__(self, interface):
        ctx = mp.get_context('spawn')
        self.shared = ctx.RawArray('d', SIZE)
        self.shared_lock = ctx.Lock()
        self.error = ctx.RawArray('c', 512)
        self.stop = ctx.Event()
        self.lock = threading.Lock()
        self.local = Feedback.__new__(Feedback)
        self.local.lock = threading.Lock()
        self.worker = ctx.Process(target=receive_worker,
            args=(interface, self.shared, self.shared_lock, self.error, self.stop, os.getpid()),
            name='gello-passive-can', daemon=True)
        self.worker.start()
        deadline = time.monotonic()+5
        while time.monotonic() < deadline:
            with self.shared_lock:
                started = self.shared[HEARTBEAT] > 0
            if started:
                return
            if self.error.value or not self.worker.is_alive():
                break
            time.sleep(.01)
        message = self.error.value.decode() or 'Passive receiver process did not start'
        self.close()
        raise RuntimeError(message)

    def refresh(self):
        with self.shared_lock:
            values = np.array(self.shared[:])
        f = self.local
        f.seen = {can_id: values[i] for i, can_id in enumerate(IDS) if values[i] > 0}
        f.counts = {can_id: int(values[N+i]) for i, can_id in enumerate(IDS) if values[i] > 0}
        f.max_gaps = {can_id: values[2*N+i] for i, can_id in enumerate(IDS) if values[i] > 0}
        f.joints = {can_id: (f.seen[can_id], values[Q+2*i:Q+2*i+2])
                    for i, can_id in enumerate([0x2a5, 0x2a6, 0x2a7]) if can_id in f.seen}
        f.motors = {can_id: (f.seen[can_id], int(values[M+i]))
                    for i, can_id in enumerate(range(0x261, 0x267)) if can_id in f.seen}
        f.status = (f.seen[0x2a1], int(values[STATUS]), int(values[STATUS+1])) if 0x2a1 in f.seen else None
        f.mode = tuple(int(x) for x in values[MODE:MODE+3]) if f.status else None
        f.gripper = (f.seen[0x2a8], float(values[GRIP]), int(values[GRIP+1]),
                     float(values[GRIP+2])) if 0x2a8 in f.seen else None
        f.rx_drops = int(values[DROPS])
        f.read_error = self.error.value.decode() or None
        self.shared_age = time.monotonic()-values[HEARTBEAT]
        if not self.worker.is_alive():
            f.read_error = f.read_error or 'Passive receiver process exited'
        elif self.shared_age > .15:
            f.read_error = f'Passive receiver heartbeat stale: {self.shared_age:.3f}s'

    def snapshot(self, require_enabled=False, require_can=False):
        with self.lock:
            self.refresh()
            return self.local.snapshot(require_enabled, require_can)

    def gripper_snapshot(self, require_enabled=False):
        with self.lock:
            self.refresh()
            if self.local.read_error:
                raise RuntimeError(self.local.read_error)
            return self.local.gripper_snapshot(require_enabled)

    def diagnostics(self):
        with self.lock:
            self.refresh()
            return dict(**self.local.diagnostics(), receiver_process_pid=self.worker.pid,
                        receiver_alive=self.worker.is_alive(), shared_state_age_s=self.shared_age)

    def close(self):
        self.stop.set()
        self.worker.join(1)
        if self.worker.is_alive():
            self.worker.terminate()
            self.worker.join(1)
