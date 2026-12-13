import os
import struct
import unittest
from unittest.mock import Mock, patch

from core import PadState, PreviewDriver, Session, default_profile, validate_profile
from reader import EVENT, Joystick, xbox_joint_profile


def pad(*buttons, axes=None, history=()):
    a = [0.] * 8
    for i, v in (axes or {}).items():
        a[i] = v
    return PadState(tuple(a), tuple(i in buttons for i in range(16)), history)


class Gestures(unittest.TestCase):
    def f310(self, layout):
        device = Joystick.__new__(Joystick)
        device.usb_id, device.layout_id = ("046d", "c216"), "a"*64
        device.axis_codes = bytes([0, 1, 2, 5, 16, 17])
        device.button_codes = tuple(range(0x120, 0x12c))
        return device.f310_profile(layout)

    def test_mouse_selection_triggers_both_directions_at_full_speed(self):
        profile = self.f310("selected_joint")
        profile["speed"]["percent"] = 100
        output = Mock()
        self.session = Session(profile, output)
        self.tick(); self.tick(7)
        output.start.assert_not_called()
        for joint in range(1, 7):
            self.session.select_joint(joint)
            for trigger, sign in ((6, -1), (7, 1)):
                self.tick(); self.tick(trigger)
                output.start.assert_called_with("joint", joint, sign, 100)
        self.assertEqual(output.start.call_count, 12)

    def test_switch_stops_old_joint_and_requires_neutral_standstill_and_fresh_press(self):
        output = Mock()
        output.complete.return_value = True
        self.session = Session(self.f310("selected_joint"), output, selected_joint=1, joint_sweep=True)
        self.tick(7); self.tick(); self.tick(7)
        self.session.select_joint(2)
        self.tick(7); self.tick(6); self.tick(7, 6)
        self.session.select_joint(3)
        output.complete.return_value = False
        self.tick(); self.tick(6)
        output.complete.return_value = True
        self.tick(6)
        self.assertEqual(output.start.call_count, 1)
        self.tick(); self.tick(6)
        output.start.assert_called_with("joint", 3, -1, 5)
        self.tick(7, 6); self.tick(7)
        self.tick(6, history=(pad(), pad(7)))
        self.assertEqual(output.start.call_count, 2)
        self.tick(); self.tick(7, history=(pad(7),pad()))
        self.assertEqual(output.start.call_count, 2)
        self.tick(); self.tick(7)
        self.assertEqual(output.start.call_count, 3)

    def test_live_manual_retime_coalesces_increases_but_decelerates_immediately(self):
        profile = self.f310("selected_joint")
        out = Mock()
        out.complete.return_value = True
        self.session = Session(profile, out, joint_sweep=True, selected_joint=1)
        self.tick()
        self.tick(axes={1: -.25})
        out.complete.return_value = False
        self.tick(axes={1: -.45})
        self.assertEqual(self.session.phase, "retiming")
        out.complete.return_value = True
        self.tick(axes={1: -.5})
        out.complete.return_value = False
        for pull in (.55, .65, .70, .80):
            self.tick(axes={1: -pull})
            self.assertEqual(self.session.phase, "stroke")
        self.tick(axes={1: -.3})
        self.assertEqual(self.session.phase, "retiming")
        self.assertEqual(out.stop_for_speed_change.call_count, 2)
        out.complete.return_value = True
        self.tick(axes={1: -.27})
        self.assertEqual(out.start.call_args.args[-1], 5 * .27)
        self.tick()
        self.assertEqual(self.session.phase, "ready")

    def test_optional_hold_is_restricted_to_selected_joint_button_pair(self):
        for profile in [default_profile(), self.f310("hand_xyz")]:
            profile["deadman"] = None
            with self.assertRaises(ValueError):
                validate_profile(profile)
        profile = self.f310("selected_joint")
        profile["axes"] = [{"axis": 0, "sign": 1}]
        with self.assertRaises(ValueError):
            validate_profile(profile)

    def test_selected_stick_ramp_releases_and_prevents_trigger_handover(self):
        profile = self.f310("selected_joint")
        profile["speed"]["percent"] = 25
        clock = [0.]
        out = PreviewDriver(joint_sweep=True, clock=lambda: clock[0])
        self.session = Session(profile, out, joint_sweep=True, selected_joint=2)
        self.tick()
        for pull in (.25, .5, .85, 1., .65, .30):
            clock[0] += .025
            self.tick(axes={1: -pull})
            self.assertEqual(self.session.phase, "stroke")
            self.assertEqual(out.active[:4], ("joint", 1, 1, 25 * pull))
        self.tick(7, axes={1: -.3})
        self.assertIsNone(out.active)
        self.tick(7)
        self.assertIsNone(out.active)
        self.tick()
        self.tick(axes={1: .5})
        self.assertEqual(out.active[:4], ("joint", 1, -1, 12.5))
        self.tick(axes={1: .5}, history=(pad(),))
        self.assertIsNone(out.active)
        self.tick()
        self.tick(7)
        self.assertEqual(out.active[:4], ("joint", 1, 1, 25))
        self.session.select_joint(4)
        self.tick(axes={1: .5})
        self.assertIsNone(out.active)
        self.tick()
        self.tick(axes={1: .5})
        self.assertEqual(out.active[:4], ("joint", 3, -1, 12.5))

    def test_hand_uses_base_xyz_with_lt_and_bumpers(self):
        output = Mock()
        self.session = Session(self.f310("hand_xyz"), output)
        for buttons, axes, axis, sign in [((5,), {}, 3, 1), ((4,), {}, 3, -1),
                                          ((), {0:1}, 1, 1), ((), {1:-1}, 2, 1)]:
            self.tick(); self.tick(6); self.tick(6, *buttons, axes=axes)
            output.start.assert_called_with("base", axis, sign, 5)
            self.tick()
        for unused in (7, 8, 9, 10, 11):
            self.tick(6); self.tick(6, unused); self.tick()
        self.assertEqual(output.start.call_count, 4)

    def test_stick_fraction_scales_limit_both_directions_from_calibrated_center(self):
        profile = self.f310("hand_xyz")
        profile["speed"]["percent"] = 25
        profile["axes"][0]["center"] = .125
        output = Mock()
        self.session = Session(profile, output, repeat_while_held=True)
        self.tick(); self.tick(6)
        self.tick(6, axes={0:.14})
        output.start.assert_not_called()
        for raw, direction, expected in ((.5625, 1, 12.5), (1., 1, 25.), (-.4375, -1, 12.5), (-1., -1, 25.)):
            self.tick(); self.tick(6); self.tick(6, axes={0:raw})
            output.start.assert_called_with("base", 1, direction, expected)
            self.assertEqual(self.session.requested_speed, expected)

    def test_repeat_resamples_half_to_full_then_quarter_within_one_hold(self):
        profile = self.f310("hand_xyz")
        profile["speed"]["percent"] = 1
        output = Mock()
        self.session = Session(profile, output, repeat_while_held=True)
        self.tick(); self.tick(6); self.tick(6, axes={1:-.5})
        output.complete.return_value = False
        self.tick(6, axes={1:-1})
        self.assertEqual(output.start.call_count, 1)
        output.complete.return_value = True
        self.tick(6, axes={1:-1}); self.tick(6, axes={1:-.25})
        self.assertEqual([c.args for c in output.start.call_args_list],
                         [("base", 2, 1, .5), ("base", 2, 1, 1.), ("base", 2, 1, .25)])

    def test_preview_displacement_scales_with_jog_speed_and_stops_at_endpoint(self):
        t = [0.]
        out = PreviewDriver(timed_steps=True, clock=lambda: t[0])
        out.start("base", 1, 1, 5.)
        t[0] += .04
        out.heartbeat()
        out.stop()
        out.start("base", 2, -1, 10.)
        t[0] += .04
        out.heartbeat()
        self.assertAlmostEqual(out.positions["base"][0], .2)
        self.assertAlmostEqual(out.positions["base"][1], -.4)
        t[0] += .1
        out.heartbeat()
        self.assertTrue(out.complete())
        self.assertEqual(out.positions["base"][1], -1.)

    def test_f310_directinput_and_standard_gamepad_mappings(self):
        axes = bytes([0, 1, 2, 5, 16, 17])
        buttons = tuple(range(0x120, 0x12c))
        profile = xbox_joint_profile(axes, buttons, ("046d", "c216"))
        self.assertEqual((profile["deadman"], profile["bank"]), (4, 5))
        self.assertEqual([b["axis"] for b in profile["axes"]], [0, 1, 3])
        self.assertEqual(profile["speed"]["up"], {"kind":"hat", "index":5, "sign":-1})
        self.assertEqual(profile["speed"]["axis"], 2)
        with self.assertRaises(ValueError):
            xbox_joint_profile(axes, buttons, ("0000", "0000"))
        buttons = (0x137, 0x221, 0x136, 0x220)
        p = xbox_joint_profile(bytes([4, 3, 0, 1]), buttons, ("045e", "0000"))
        self.assertEqual((p["deadman"], p["bank"]), (2, 0))
        self.assertEqual([b["axis"] for b in p["axes"]], [2, 3, 0])
        self.assertEqual(p["speed"]["up"], {"kind":"button", "index":3, "sign":1})
        with self.assertRaises(ValueError):
            xbox_joint_profile(bytes([4, 3, 0, 1, 1]), buttons, ("045e", "0000"))

    def setUp(self):
        self.profile = default_profile()
        self.preview = PreviewDriver()
        self.session = Session(self.profile, self.preview)
        self.t = 0.

    def tick(self, *buttons, **kwargs):
        self.t += .025
        return self.session.update(pad(*buttons, **kwargs), now=self.t)

    def gesture(self):
        self.tick()
        self.tick(4)
        self.tick(4, axes={0: 1})

    def test_fresh_enable_then_one_stroke_per_release(self):
        for _ in range(5):
            self.tick(4, axes={0: 1})
        self.assertEqual(self.preview.positions['joint'][0], 0)
        self.gesture()
        self.tick(4, axes={0: 1})
        self.tick(4)
        self.tick(4, axes={0: 1})
        self.assertEqual(self.preview.positions['joint'][0], .5)
        self.gesture()
        self.assertEqual(self.preview.positions['joint'][0], 1)

    def test_bank_requires_release_and_speed_edges(self):
        self.tick()
        self.tick(5)
        self.tick(5)
        self.tick()
        self.assertEqual(self.session.bank, 1)
        self.tick(axes={7: -1})
        self.tick(axes={7: -1})
        self.tick()
        self.assertEqual(self.session.speed_percent, 3)
        self.gesture()
        self.assertEqual(self.preview.positions['joint'][3], .5)

    def test_repeat_uses_completed_feedback_and_allows_one_request_per_fresh_tick(self):
        out = Mock()
        out.complete.return_value = False
        self.profile['speed'].update(mode='axis')
        self.session = Session(self.profile, out, repeat_while_held=True)
        self.gesture()
        for _ in range(4):
            self.tick(4, axes={0:1})
        self.assertEqual(out.start.call_count, 1)
        out.complete.return_value = True
        self.tick(4, axes={0:1, 2:1})
        self.assertEqual(out.start.call_count, 2)
        out.start.assert_called_with('joint', 1, 1, 100)
        self.tick(4, axes={0:1}, history=(pad(),))
        self.tick(4, axes={0:1})
        self.assertEqual(self.session.phase, 'neutral')
        self.assertEqual(out.start.call_count, 2)

    def test_repeat_drops_reversals_bank_and_stale_backlog(self):
        for interrupted in (pad(4, axes={0:-1}), pad(4, 5, axes={0:1}),
                            pad(4, axes={0:1, 1:1}), pad(4)):
            with self.subTest(interrupted=interrupted):
                out = Mock()
                out.complete.return_value = True
                self.session = Session(self.profile, out, repeat_while_held=True)
                self.gesture()
                self.tick(4, axes={0:1}, history=(interrupted,))
                self.assertEqual(out.start.call_count, 1)
                self.assertEqual(self.session.phase, 'neutral')
        self.gesture()
        self.t += 1.0
        self.tick(4, axes={0:1})
        self.assertEqual(out.start.call_count, 2)
        self.assertEqual(self.session.phase, 'closed')
        with self.assertRaises(ValueError):
            Session(self.profile, out, repeat_while_held='false')

    def test_generic_button_pair_trigger_speed_applied_in_same_report(self):
        self.profile.update(frame='base')
        self.profile['axes'][0] = dict(button_neg=1, button_pos=2)
        self.profile['speed'].update(mode='axis', up=None, down=None)
        out = Mock()
        self.session = Session(self.profile, out)
        self.tick()
        self.tick(4, axes={2:-1})
        self.tick(4, 1, axes={2:1})
        out.start.assert_called_once_with('base', 1, -1, 100)

    def test_multiple_axes_or_transient_release_end_gesture(self):
        self.tick()
        self.tick(4)
        self.tick(4, axes={0:1, 1:1})
        self.tick(4, axes={0:1})
        self.assertEqual(self.preview.positions['joint'][0], 0)
        self.tick()
        self.tick(4)
        self.tick(4, axes={0:1}, history=(pad(),))
        self.assertEqual(self.preview.positions['joint'][0], 0)
        self.gesture()
        self.tick(4, axes={0:1}, history=(pad(4),))
        self.assertEqual(self.session.phase, 'neutral')

    def test_late_or_unfocused_input_never_replays(self):
        self.gesture()
        self.t += .3
        self.tick(4, axes={0:-1})
        self.gesture()
        self.assertEqual(self.preview.positions['joint'][0], .5)
        self.assertEqual(self.session.phase, 'closed')
        session = Session(self.profile, self.preview)
        session.update(pad(), True, 0)
        session.update(pad(4), False, .02)
        self.assertEqual(session.phase, 'closed')

    def test_bad_calibration_binding_or_nonfinite_sample(self):
        p = self.profile
        p['axes'][0]['center'] = .4
        with self.assertRaises(ValueError):
            validate_profile(p)
        p['axes'][0]['center'] = .1
        p['deadman'] = p['bank']
        with self.assertRaises(ValueError):
            validate_profile(p)
        with self.assertRaises(ValueError):
            self.tick(axes={0:float('nan')})
        self.assertEqual(self.session.phase, 'closed')

    def test_disconnect_read_errors_and_initial_snapshot(self):
        r = Joystick.__new__(Joystick)
        r.fd = 42
        r.axis_count, r.button_count = 1, 1
        r.axes, r.buttons, r.initialized = [None], [None], False
        init = EVENT.pack(0, 0, 0x82, 0) + EVENT.pack(0, 1, 0x81, 0)
        with patch.object(os, 'read', side_effect=[init, BlockingIOError()]):
            self.assertEqual(r.poll(), PadState((0.,), (True,)))
        release_press = EVENT.pack(1, 0, 1, 0) + EVENT.pack(2, 1, 1, 0)
        with patch.object(os, 'read', side_effect=[release_press, BlockingIOError()]):
            self.assertEqual(r.poll().history, (PadState((0.,), (False,)),))
        for data in (init, b'', b'bad'):
            with self.subTest(data=data), patch.object(os, 'read', return_value=data), self.assertRaises(OSError):
                r.poll()


if __name__ == '__main__':
    unittest.main()
