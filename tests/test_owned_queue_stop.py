"""Exercise the real threaded stop, XML-RPC dispatch, clear and verification."""

import queue
import threading
import time
import unittest
from contextlib import nullcontext
from dataclasses import replace
from unittest.mock import Mock, patch

from driver import IDENTITY, Controller, FairinoDriver, Feedback


class BenchFeedback:
    """In-memory feedback connections; XML-RPC calls still use production dispatch."""

    def configure(self, mode):
        zero = (0.0,) * 6
        self.idle = Feedback(0, 1, 1, 0, 0, mode, 0, 1, 0, 0, 0, 0, zero, zero, 1)
        self.blocked = replace(self.idle, queue=1, done=0)
        self.frames = queue.Queue()
        self.before_clear = [self.blocked]
        self.after_clear = [self.idle]
        self.connections = 0
        self.count = 240
        self.frames_per_stream = []

    def connect(self):
        self.connections += 1
        self.frames_per_stream.append(0)

    def close(self):
        pass

    def feedback(self):
        index = self.frames_per_stream[-1]
        if self.connections == 1 and index < 2:
            value = self.idle
        elif self.connections == 1:
            value = self.frames.get(timeout=0.75)
        else:
            time.sleep(0.01)
            stream = self.after_clear if self.wire.cleared else self.before_clear
            value = stream[min(index, len(stream) - 1)]
        self.count = (self.count + 1) % 256
        self.frames_per_stream[-1] += 1
        return replace(value, count=self.count)


class JogController(BenchFeedback, Controller):
    pass


class BenchWire:
    """A fake XML-RPC peer. Each method is called by its actual wire name."""

    def __init__(self):
        self.calls = []
        self.start_reply = self.stop_reply = self.clear_reply = 0
        self.start_sent = threading.Event()
        self.hold_reply = None
        self.cleared = False

    def GetSoftwareVersion(self):
        return [0, *IDENTITY]

    def GetJointSoftLimitDeg(self, flag):
        return [0, *([-170.0, 170.0] * 6)]

    def GetForwardKin(self, q):
        return [0, *q]

    def _move(self, name):
        self.calls.append(name)
        self.start_sent.set()
        if self.hold_reply:
            assert self.hold_reply.wait(1.0)
        return self.start_reply

    def StartJOG(self, *args):
        return self._move("StartJOG")

    def MoveJ(self, *args):
        return self._move("MoveJ")

    def StopJOG(self, reference):
        self.calls.append("StopJOG")
        return self.stop_reply

    def StopMotion(self):
        self.calls.append("StopMotion")
        return self.stop_reply

    def MotionQueueClear(self):
        self.calls.append("MotionQueueClear")
        self.cleared = True
        return self.clear_reply


def set_up_bench(case, controller, driver_type, mode):
    controller.configure(mode)
    wire = controller.wire = BenchWire()
    case.enterContext(
        patch(
            "driver.xmlrpc.client.ServerProxy",
            side_effect=lambda *a, **k: nullcontext(wire),
        )
    )
    case.enterContext(patch("traffic_writer.emit"))
    case.enterContext(patch("driver._write_feedback_diagnostic"))
    driver = driver_type(controller, lease_factory=Mock)

    def cleanup():
        controller.frames.put(controller.idle)
        driver.close()

    case.addCleanup(cleanup)
    return driver, wire


def start_one(driver):
    driver.start("joint", 1, 1, 1.0, distance=0.5)


def close_with_advancing_feedback(driver, controller):
    # Release the current reader only once close has started. The queued item
    # first appears on the fresh post-stop connection.
    def release_reader():
        if driver.closing.wait(0.5):
            controller.frames.put(controller.idle)

    release = threading.Thread(target=release_reader)
    release.start()
    try:
        driver.close()
    finally:
        release.join(0.6)


class OwnedJogQueueTests(unittest.TestCase):
    def setUp(self):
        self.ctrl = JogController()
        self.driver, self.wire = set_up_bench(self, self.ctrl, FairinoDriver, 1)
        self.driver.arm(confirmed=True)

    def trip_queue(self, sample):
        self.ctrl.frames.put(sample)
        self.driver.thread.join(1.6)
        self.assertFalse(self.driver.thread.is_alive())
        self.assertFalse(self.driver.armed)

    def test_watchdog_matches_stop_then_clear_and_stable_feedback(self):
        start_one(self.driver)
        self.ctrl.before_clear = [
            replace(self.ctrl.blocked, program=2, state=2),
            self.ctrl.blocked,
        ]
        self.trip_queue(self.ctrl.blocked)
        self.assertEqual(self.wire.calls, ["StartJOG", "StopJOG", "MotionQueueClear"])
        self.assertIn("Standstill confirmed", self.driver.fault)
        self.assertEqual(self.ctrl.connections, 3)
        self.assertGreaterEqual(self.ctrl.frames_per_stream[-1], 2)
        with self.assertRaises(RuntimeError):
            start_one(self.driver)
        self.assertEqual(self.wire.calls, ["StartJOG", "StopJOG", "MotionQueueClear"])

    def test_unowned_queue_issues_no_stop_or_clear(self):
        self.trip_queue(self.ctrl.blocked)
        self.assertEqual(self.wire.calls, [])
        self.assertEqual(self.ctrl.connections, 1)

    def test_closing_jog_discovers_queue_in_post_stop_feedback(self):
        start_one(self.driver)
        close_with_advancing_feedback(self.driver, self.ctrl)
        self.assertEqual(self.wire.calls, ["StartJOG", "StopJOG", "MotionQueueClear"])
        self.assertIn("Standstill confirmed", self.driver.fault)
        self.assertEqual(self.ctrl.connections, 3)
        self.assertIsNone(self.driver.lease)

    def test_rejected_start_with_racing_queue_owns_no_commands(self):
        errors = []
        self.wire.hold_reply = threading.Event()
        self.wire.start_reply = 7

        def start_and_collect():
            try:
                start_one(self.driver)
            except RuntimeError as error:
                errors.append(str(error))

        starter = threading.Thread(target=start_and_collect)
        starter.start()
        self.assertTrue(self.wire.start_sent.wait(0.3))
        self.ctrl.frames.put(self.ctrl.blocked)
        self.assertTrue(self.driver.reader_finished.wait(0.3))
        self.wire.hold_reply.set()
        starter.join(0.6)
        self.driver.thread.join(0.6)
        self.assertTrue(errors)
        self.assertEqual(self.wire.calls, ["StartJOG"])

    def test_definite_stop_refusal_never_clears(self):
        self.wire.stop_reply = 12
        start_one(self.driver)
        self.trip_queue(self.ctrl.blocked)
        self.assertEqual(self.wire.calls, ["StartJOG", "StopJOG"])
        self.assertIn("unconfirmed", self.driver.fault.lower())

    def test_positive_queue_after_clear_expires_without_retry(self):
        self.ctrl.after_clear = [self.ctrl.blocked]
        start_one(self.driver)
        self.trip_queue(self.ctrl.blocked)
        self.assertEqual(self.wire.calls, ["StartJOG", "StopJOG", "MotionQueueClear"])
        self.assertIn("unconfirmed", self.driver.fault.lower())
        self.assertNotIn("Standstill confirmed", self.driver.fault)
