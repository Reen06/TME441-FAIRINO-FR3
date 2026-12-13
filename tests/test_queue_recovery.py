import unittest
from dataclasses import replace
from unittest.mock import patch

from driver import Feedback
from queue_recovery import clear_owned_queue

ZERO = (0.0,) * 6
IDLE = Feedback(0, 1, 1, 0, 0, 1, 0, 1, 0, 0, 0, 0, ZERO, ZERO, 1)
BLOCKED = replace(IDLE, queue=1, done=0)


class FeedbackFixture:
    def __init__(self, before, after=None, clear_reply=0):
        self.streams = [before, after]
        self.connects = self.closes = self.clears = self.reads = 0
        self.t = 0.0
        self.count = 251
        self.clear_reply = clear_reply
        self.clear_at = None

    def close(self):
        self.closes += 1

    def connect(self):
        self.index = 0
        self.frames = self.streams[self.connects]
        self.connects += 1
        assert self.frames

    def feedback(self):
        value = self.frames[min(self.index, len(self.frames) - 1)]
        self.index += 1
        self.reads += 1
        if isinstance(value, Exception):
            raise value
        step, count_step, sample = (
            value if isinstance(value, tuple) else (0.01, 1, value)
        )
        self.t += step
        self.count = (self.count + count_step) % 256
        return replace(sample, count=self.count)

    def clear_motion_queue(self, *, before_send=None):
        if before_send is not None:
            before_send()
        self.clears += 1
        self.clear_at = self.t
        if isinstance(self.clear_reply, Exception):
            raise self.clear_reply
        return self.clear_reply

    def run(self, mode=1, **kwargs):
        with patch("queue_recovery.time.monotonic", side_effect=lambda: self.t):
            return clear_owned_queue(self, mode, **kwargs)


class QueueRecoveryTests(unittest.TestCase):
    def test_operator_clear_requires_stationary_program_from_first_feedback(self):
        moving_joints = [replace(BLOCKED, joints=(i * .025, 0, 0, 0, 0, 0)) for i in range(7)]
        for frames in ([replace(BLOCKED, program=2, state=2), BLOCKED], [replace(BLOCKED, program=3)],
                       [replace(BLOCKED, program=2)], moving_joints):
            c = FeedbackFixture(frames, [IDLE])
            with self.subTest(frames=frames), self.assertRaises(RuntimeError):
                c.run(stationary_only=True, authorize_before_clear=lambda: None)
            self.assertEqual(c.clears, 0)

    def test_operator_cancellation_at_dispatch_and_empty_noop(self):
        def cancelled():
            raise PermissionError("Operator cancelled")
        c = FeedbackFixture([BLOCKED], [IDLE])
        with self.assertRaisesRegex(PermissionError, "Operator cancelled"):
            c.run(stationary_only=True, authorize_before_clear=cancelled)
        self.assertEqual(c.clears, 0)
        c = FeedbackFixture([IDLE])
        self.assertEqual(c.run(stationary_only=True, authorize_before_clear=cancelled), "already_empty")
        self.assertEqual(c.clears, 0)

    def test_decels_then_clears_stationary_blocked_queue_and_proves_empty_after_ack(
        self,
    ):
        moving = replace(BLOCKED, program=2, state=2)
        c = FeedbackFixture([moving, moving, BLOCKED, BLOCKED], [BLOCKED, IDLE])
        self.assertEqual(c.run(), "cleared")
        self.assertEqual((c.clears, c.connects, c.closes), (1, 2, 2))
        self.assertGreaterEqual(c.clear_at, 0.04)
        self.assertGreaterEqual(c.t - c.clear_at, 0.1)

    def test_self_draining_stop_does_not_send_clear(self):
        c = FeedbackFixture([replace(BLOCKED, state=2, program=2), BLOCKED, IDLE])
        self.assertEqual(c.run(), "already_empty")
        self.assertEqual((c.clears, c.connects), (0, 1))
        self.assertGreaterEqual(c.reads, 11)

    def test_stopped_unfinished_motion_then_empty_stays_stopped_for_full_window(self):
        c = FeedbackFixture(
            [replace(IDLE, mode=0, done=0)] * 8 + [replace(IDLE, mode=0)]
        )
        self.assertEqual(c.run(0), "already_empty")
        self.assertGreaterEqual(c.reads, 17)

    def test_indeterminate_states_or_growing_queue_never_write(self):
        for frames in (
            [replace(BLOCKED, estop=1)],
            [replace(BLOCKED, collision=1)],
            [replace(BLOCKED, program=3)],
            [replace(BLOCKED, state=4)],
            [replace(BLOCKED, state=77)],
            [replace(BLOCKED, mode=0)],
            [replace(BLOCKED, queue=-1)],
            [IDLE, BLOCKED],
            [BLOCKED, (0.01, 0, BLOCKED)],
            [BLOCKED, (0.12, 1, BLOCKED)],
            [replace(BLOCKED, program=2, state=2)],
        ):
            with self.subTest(frames=frames):
                c = FeedbackFixture(frames)
                with self.assertRaises(RuntimeError):
                    c.run()
                self.assertEqual(c.clears, 0)

    def test_uncertain_or_rejected_clear_never_retries(self):
        for reply in (7, False, TimeoutError("late")):
            c = FeedbackFixture([BLOCKED], [IDLE], reply)
            with (
                self.subTest(reply=reply),
                self.assertRaisesRegex(RuntimeError, "acknowledge"),
            ):
                c.run()
            self.assertEqual((c.clears, c.connects), (1, 1))

    def test_clear_ack_alone_and_motion_restarting_do_not_confirm_recovery(self):
        for after in (
            [BLOCKED],
            [IDLE, replace(IDLE, program=2, state=2)],
            [IDLE, BLOCKED],
            [IDLE, (0.01, 0, IDLE)],
            [IDLE, OSError("disconnected")],
        ):
            with self.subTest(after=after):
                c = FeedbackFixture([BLOCKED], after)
                with self.assertRaises((RuntimeError, OSError)):
                    c.run()
                self.assertEqual((c.clears, c.connects), (1, 2))

    def test_moving_pose_cannot_satisfy_postclear_standstill(self):
        changing = [replace(IDLE, joints=(i * 0.02, 0, 0, 0, 0, 0)) for i in range(100)]
        c = FeedbackFixture([BLOCKED], changing)
        with self.assertRaisesRegex(RuntimeError, "standstill"):
            c.run()
        self.assertEqual(c.clears, 1)
