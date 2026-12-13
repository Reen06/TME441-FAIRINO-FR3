"""Replay the v3.9.7 manual jog status sequence with bounded simulated joint motion."""

import unittest
from dataclasses import replace
from unittest.mock import Mock, patch

from driver import IDENTITY, FairinoDriver, Feedback

ORIGIN = (18.26972, -165.14474, 72.76604, -139.52615, -29.52037, 37.79884)
IDLE = Feedback(172, 1, 1, 0, 0, 1, 0, 1, 0, 0, 0, 0, ORIGIN, (0.0,) * 6, 1)


class JogBench:
    """Run the real driver synchronously with a controlled clock and feedback stream."""

    def __init__(self):
        self.time = 10.0
        self.count = IDLE.count
        self.calls = []
        self.before_dispatch = None
        self.before_ack = None
        controller = Mock()
        controller.rpc.side_effect = self.rpc
        controller.feedback.side_effect = [replace(IDLE, count=self.count - 1), IDLE]
        self.driver = FairinoDriver(
            controller, lease_factory=Mock, clock=lambda: self.time
        )
        with patch.object(self.driver, "_watch"):
            self.driver.arm(confirmed=True)

    def rpc(self, method, *args, before_send=None):
        if method == "GetSoftwareVersion":
            return [0, *IDENTITY]
        if method not in ("StartJOG", "StopJOG"):
            raise AssertionError(method)
        if method == "StartJOG" and self.before_dispatch:
            self.before_dispatch()
        if before_send is not None:
            before_send()
        self.calls.append((method, args))
        if method == "StartJOG" and self.before_ack:
            self.before_ack()
        return 0

    def frame(self, progress=0.0, *, program=1, state=1, done=1, j1_drift=0.0, **flags):
        self.time += 0.01
        self.count = (self.count + 1) % 256
        joints = list(ORIGIN)
        joints[0] += j1_drift
        joints[1] += progress
        sample = replace(
            IDLE,
            count=self.count,
            joints=tuple(joints),
            program=program,
            state=state,
            done=done,
            **flags,
        )
        self.driver.heartbeat()
        self.driver._observe(sample, self.time)

    def settle(self, progress):
        for _ in range(15):
            self.frame(progress)

    def start(self, sign=1, distance=0.5):
        self.driver.start("joint", 2, sign, 1.0, distance=distance)

    def methods(self):
        return [method for method, _ in self.calls]


class ManualJogTests(unittest.TestCase):
    def setUp(self):
        journal = patch("driver._write_feedback_diagnostic")
        journal.start()
        self.addCleanup(journal.stop)

    def bench(self):
        bench = JogBench()
        self.addCleanup(bench.driver.close)
        return bench

    def test_two_successive_increments_follow_v397_manual_jog_status(self):
        b = self.bench()
        # Program/state/done ordering from the recorded native J2 jog.
        # Positions here follow Station's deliberately much smaller command.
        b.before_ack = lambda: b.frame(program=2, state=1, done=1)
        b.start()
        self.assertFalse(b.driver.complete())
        b.frame()
        b.frame(state=1, done=0)
        b.frame(0.002, program=2, state=2, done=1)
        for distance in (0.06, 0.13, 0.25, 0.39, 0.49):
            b.frame(distance, program=2, state=2, done=0, j1_drift=0.005)
        b.frame(0.5, state=1, done=0)
        b.frame(0.5)
        self.assertFalse(b.driver.complete(), "One idle frame cannot confirm the stop")
        b.settle(0.5)
        self.assertTrue(b.driver.complete())

        b.before_ack = None
        b.start(sign=-1, distance=0.08)
        b.frame(0.49, program=2, state=2, done=1)
        b.frame(0.45, program=2, state=2, done=0)
        b.settle(0.42)
        self.assertTrue(b.driver.complete())
        self.assertEqual(
            b.calls,
            [
                ("StartJOG", (0, 2, 1, 1.0, 100.0, 0.5)),
                ("StartJOG", (0, 2, 0, 1.0, 100.0, 0.08)),
            ],
        )

    def test_motion_done_without_measured_travel_never_completes_a_jog(self):
        b = self.bench()
        b.start()
        b.frame(program=2, state=2)
        for _ in range(15):
            try:
                b.frame()
            except RuntimeError:
                break  # A declared failure also prevents a second increment.
            self.assertFalse(b.driver.complete())
        self.assertEqual(b.methods(), ["StartJOG"])

    def test_signed_joint_corridor_is_checked_on_every_moving_frame(self):
        for first, violation, j1 in (
            (0.0, -0.13, 0.0),
            (0.1, 0.65, 0.0),
            (0.12, 0.17, -0.15),
            (0.35, 0.15, 0.0),
        ):
            with self.subTest(first=first, next=violation, j1=j1):
                b = self.bench()
                b.start()
                b.frame(first, program=2, state=2, done=0)
                with self.assertRaises(RuntimeError):
                    b.frame(violation, program=2, state=2, done=0, j1_drift=j1)

    def test_no_running_program_permission_before_dispatch_or_after_completion(self):
        for phase in ("idle", "completed"):
            with self.subTest(phase=phase):
                b = self.bench()
                position = 0.0
                if phase == "completed":
                    b.start()
                    position = 0.5
                    b.frame(0.22, program=2, state=2, done=0)
                    b.settle(position)
                    self.assertTrue(b.driver.complete())
                with self.assertRaises(RuntimeError):
                    b.frame(position, program=2, state=2, done=1)
                self.assertNotIn("StopJOG", b.methods())

    def test_native_motion_between_button_and_wire_cannot_be_claimed_by_station(self):
        b = self.bench()
        b.before_dispatch = lambda: b.frame(0.01, program=2, state=2, done=0)
        with self.assertRaises(RuntimeError):
            b.start()
        self.assertEqual(b.calls, [])

    def test_owned_movement_still_respects_mode_and_all_controller_interlocks(self):
        for flags in (
            {"mode": 0},
            {"program": 3},
            {"state": 4},
            {"queue": 1},
            {"drives_enabled": 0},
            {"collision": 1},
            {"main": 2},
            {"sub": 1},
            {"si0": 1},
            {"si1": 1},
            {"estop": 1},
        ):
            with self.subTest(flags=flags):
                b = self.bench()
                b.start()
                values = {"program": 2, "state": 2, "done": 0, **flags}
                with self.assertRaises(RuntimeError):
                    b.frame(0.05, **values)

    def test_release_allows_measured_deceleration_once_and_does_not_restart(self):
        b = self.bench()
        b.start()
        b.frame(0.18, program=2, state=2, done=0)
        b.driver.stop()
        b.frame(0.20, program=2, state=2, done=0)
        b.frame(0.21, program=1, state=1, done=0)
        b.settle(0.21)
        b.driver.stop()
        self.assertEqual(b.methods(), ["StartJOG", "StopJOG"])
        with self.assertRaises(RuntimeError):
            b.frame(0.21, program=2, state=2, done=0)

    def test_idle_flags_during_measured_coasting_cannot_clear_release_barrier(self):
        b = self.bench()
        b.start()
        b.frame(0.03, program=2, state=2, done=0)
        b.driver.stop()
        for i in range(1, 13):
            b.frame(0.03 + 0.025 * i)
            self.assertFalse(b.driver.complete())
        b.settle(0.33)
        self.assertTrue(b.driver.complete())
        self.assertEqual(b.methods(), ["StartJOG", "StopJOG"])

    def test_queue_recovery_after_release_never_rearms_or_dispatches_a_next_step(self):
        for error in (None, TimeoutError("queue readback lost")):
            with self.subTest(error=error):
                b = self.bench()
                b.start()
                b.frame(0.03, program=2, state=2, done=0)
                b.driver.stop()
                # Put the queue indication on the reader's first sample after
                # the release. Exercise its actual stop and recovery handling.
                b.driver.controller.feedback.side_effect = [
                    replace(b.driver.feedback, count=b.count + 1, queue=1)
                ]
                with patch(
                    "driver.clear_owned_queue",
                    return_value="cleared",
                    side_effect=error,
                ) as recover:
                    b.driver._watch()
                    recover.assert_called_once_with(b.driver.controller, 1)
                    self.assertFalse(b.driver.armed)
                    with self.assertRaises(RuntimeError):
                        b.start()
                self.assertEqual(b.methods(), ["StartJOG", "StopJOG"])
