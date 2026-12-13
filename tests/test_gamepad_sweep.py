"""Real held-gesture path with in-memory control-box I/O."""
from dataclasses import replace
import threading
import time
import unittest
from unittest.mock import Mock, patch

from core import PadState, Session, default_profile
from driver import Feedback, IDENTITY
from gamepad_sweep import JointSweep, SweepController


class SweepTests(unittest.TestCase):
    def setUp(self):
        self.clock = 10.
        self.zero = (0.,) * 6
        self.idle = Feedback(1, 1, 1, 0, 0, 1, 0, 1, 0, 0, 0, 0, self.zero, self.zero, 1)
        self.ctrl = SweepController()
        self.ctrl._rpc = Mock(side_effect=lambda method, *args: [0, *IDENTITY] if method == 'GetSoftwareVersion' else 0)
        self.ctrl.require_disconnect_stop = Mock()
        self.ctrl.connect = Mock()
        self.ctrl.feedback = Mock(side_effect=[self.idle, replace(self.idle, count=2)])
        self.driver = JointSweep(self.ctrl, clock=lambda: self.clock, lease_factory=Mock)
        with patch('xmlrpc.client.ServerProxy') as proxy, patch.object(self.driver, '_watch'):
            proxy.return_value.__enter__.return_value.GetJointSoftLimitDeg.return_value = [0, *([-55, 65] * 6)]
            self.driver.arm(True)
        self.ctrl._rpc.reset_mock()
        self.ctrl.require_disconnect_stop.reset_mock()
        self.addCleanup(self.driver.close)
        self.session = Session(default_profile(), self.driver, joint_sweep=True)

    def poll(self, held=True, direction=1., history=()):
        self.clock += .001
        self.driver._observe(replace(self.idle, count=(self.driver.feedback.count+1) % 256), self.clock)
        axes = (direction, 0., 0., 0., 0., 0., 0., 0.)
        buttons = (False,) * 4 + (held,) + (False,) * 5
        return self.session.update(PadState(axes, buttons, history), now=self.clock)

    def gesture(self):
        self.poll(False, 0.)
        self.poll(True, 0.)
        self.poll()

    def until(self, condition, direction=1.):
        deadline = time.monotonic() + 1.
        while not condition() and time.monotonic() < deadline:
            self.poll(direction=direction)
            time.sleep(.001)
        self.assertTrue(condition(), self.driver.fault)

    def test_one_native_start_for_sweep_no_repeat_and_release_requests_stop(self):
        self.gesture()
        self.until(lambda: self.ctrl._rpc.called and not self.driver.worker.is_alive())
        self.ctrl._rpc.assert_called_once_with('StartJOG', 0, 1, 1, 2., 100., 64.94)
        self.ctrl.require_disconnect_stop.assert_called_once_with(64.94)
        for _ in range(4):
            self.poll()
        self.poll(False, 0.)
        self.assertEqual([c.args[0] for c in self.ctrl._rpc.call_args_list], ['StartJOG', 'StopJOG'])

    def test_half_full_and_quarter_during_same_hold_wait_for_measured_stop(self):
        self.session.speed_percent = 1.
        self.poll(False, 0.); self.poll(True, 0.); self.poll(direction=.5)
        self.until(lambda: self.ctrl._rpc.called and not self.driver.worker.is_alive(), .5)
        self.poll(direction=.505)
        self.assertEqual(self.ctrl._rpc.call_count, 1)
        for pull, expected_speed in ((1., 1.), (.25, .25)):
            prior = self.ctrl._rpc.call_count
            self.poll(direction=pull)
            self.assertEqual(self.session.phase, "retiming")
            self.assertEqual(self.ctrl._rpc.call_args.args[0], "StopJOG")
            for _ in range(60):
                self.poll(direction=pull)
            self.assertEqual(self.ctrl._rpc.call_count, prior + 1)
            self.until(lambda: self.ctrl._rpc.call_count == prior + 2 and not self.driver.worker.is_alive(), pull)
            self.assertEqual(self.ctrl._rpc.call_args.args[4], expected_speed)
        self.assertEqual([c.args[4] for c in self.ctrl._rpc.call_args_list if c.args[0] == "StartJOG"], [.5, 1., .25])
        self.poll(direction=.75)
        self.poll(False, 0.)
        for _ in range(110):
            self.poll(False, 0.)
        self.assertEqual(self.ctrl._rpc.call_count, 6)

    def test_stick_relaxes_during_preflight_dispatches_latest_lower_speed(self):
        self.session.speed_percent = 25.
        entering, proceed = threading.Event(), threading.Event()
        def readback(_distance):
            entering.set()
            self.assertTrue(proceed.wait(.5))
        self.ctrl.require_disconnect_stop.side_effect = readback
        self.gesture()
        try:
            self.until(entering.is_set)
            self.poll(direction=.5)
        finally:
            proceed.set()
        self.until(lambda: self.ctrl._rpc.called and not self.driver.worker.is_alive(), .5)
        self.poll(direction=.5)
        self.ctrl._rpc.assert_called_once_with("StartJOG", 0, 1, 1, 12.5, 100., 64.94)

    def test_release_during_watchdog_readback_prevents_delayed_start(self):
        reading, unlock = threading.Event(), threading.Event()
        def guard(_distance):
            reading.set()
            unlock.wait(.07)
        self.ctrl.require_disconnect_stop.side_effect = guard
        self.gesture()
        self.until(reading.is_set)
        timer = threading.Timer(.01, unlock.set)
        timer.start()
        try:
            self.poll(False, 0.)
        finally:
            unlock.set()
            timer.join()
        self.driver.worker.join(.5)
        self.ctrl._rpc.assert_not_called()
        self.assertTrue(self.driver.armed)
        self.assertFalse(self.driver.fault)

    def test_triggers_switch_joints_on_one_live_driver_after_standstill(self):
        profile = dict(default_profile(), version=2, layout="selected_joint", bank=None, deadman=None,
                       axes=[{"button_pos":7, "button_neg":6}])
        session = Session(profile, self.driver, joint_sweep=True, selected_joint=1)
        def poll(*buttons):
            self.clock += .001
            self.driver._observe(replace(self.idle, count=(self.driver.feedback.count+1) % 256), self.clock)
            sample = PadState(self.zero + (0.,0.), tuple(i in buttons for i in range(12)))
            session.update(sample, now=self.clock)
        def dispatch(trigger):
            poll(trigger)
            deadline = time.monotonic() + .5
            while self.driver.worker.is_alive() and time.monotonic() < deadline:
                poll(trigger)
                time.sleep(.001)
            self.assertFalse(self.driver.worker.is_alive())
        poll()
        dispatch(7)
        session.select_joint(2)
        session.select_joint(3)
        for _ in range(120):
            poll(7)
        self.assertEqual([c.args[0] for c in self.ctrl._rpc.call_args_list], ["StartJOG","StopJOG"])
        poll()
        dispatch(6)
        poll()
        self.assertEqual([c.args[2:4] for c in self.ctrl._rpc.call_args_list if c.args[0]=="StartJOG"],
                         [(1,1), (3,0)])
        self.assertTrue(self.driver.armed)
        self.assertIsNone(self.driver.fault)

    def test_selected_stick_resamples_a_changing_input_all_the_way_to_dispatch(self):
        profile = dict(default_profile(), version=2, layout="selected_joint", bank=None, deadman=None,
                       axes=[{"button_pos": 7, "button_neg": 6}, {"axis": 0, "sign": 1}])
        profile["speed"]["percent"] = 5
        self.session = Session(profile, self.driver, joint_sweep=True, selected_joint=3)
        self.poll(False, 0.)
        self.poll(False, .25)
        self.until(lambda: self.ctrl._rpc.called and not self.driver.worker.is_alive(), .5)
        self.assertEqual(self.ctrl._rpc.call_args.args[1:5], (0, 3, 1, 2.5))
        self.poll(False, .75)
        self.assertEqual(self.ctrl._rpc.call_args.args, ("StopJOG", 1))
        for i in range(60):
            self.poll(False, .75 + i / 500.)
        self.until(lambda: self.ctrl._rpc.call_count == 3 and not self.driver.worker.is_alive(), 1.)
        self.assertEqual(self.ctrl._rpc.call_args.args[1:5], (0, 3, 1, 5.))
        self.poll(False, 0.)
        self.assertTrue(self.driver.armed)

    def test_lost_fresh_gamepad_polls_prevent_first_start(self):
        self.gesture()
        self.driver.worker.join(.5)
        self.ctrl._rpc.assert_not_called()
        self.assertIn('expired', self.driver.fault)

    def test_release_while_native_start_ack_is_outstanding(self):
        in_flight, acknowledge = threading.Event(), threading.Event()
        def wire(method, *_args):
            if method == 'StartJOG':
                in_flight.set()
                acknowledge.wait(.1)
            return 0
        self.ctrl._rpc.side_effect = wire
        self.gesture()
        self.until(in_flight.is_set)
        timer = threading.Timer(.010, acknowledge.set)
        timer.start()
        try:
            self.poll(False, 0.)
        finally:
            acknowledge.set()
            timer.join()
        self.driver.worker.join(.5)
        self.assertEqual([item.args[0] for item in self.ctrl._rpc.call_args_list], ['StartJOG', 'StopJOG'])

    def test_sweep_wire_rejects_base_oversized_or_fast_at_dispatch(self):
        for args in [(2, 1, 1, 2., 100., 4.), (0, 1, 1, 101., 100., 3.), (0, 1, 1, 2., 100., 121.), (0, 1, 1, 5., 5., 3.)]:
            self.assertFalse(self.ctrl._valid_jog_request(args, lambda: None))
