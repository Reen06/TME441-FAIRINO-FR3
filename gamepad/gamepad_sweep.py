"""Optional local gamepad entry using the plan release's bounded Manual jog adapter."""
import threading

from core import JogInputReleased, MAX_INPUT_GAP_S, polarity, valid_gamepad_speed
from driver import GAMEPAD_JOG_ACCELERATION, FairinoDriver, _load_identity
from plan import PlanController, PlanJogDriver, TOLERANCE


class SweepController(PlanController):
    client = 'gamepad'
    valid_speed = staticmethod(valid_gamepad_speed)

    def __init__(self):
        super().__init__(manual_acceleration=GAMEPAD_JOG_ACCELERATION)
        self.dispatched_speed = None

    def _authorize_jog_speed(self, requested):
        # The UI has checked the same joint, source, direction and configured
        # ceiling again. Dispatch its latest deflection after the watchdog readback.
        self.dispatched_speed = self.authorize()
        return self.dispatched_speed


class JointSweep(PlanJogDriver):
    """One bounded native jog per held gesture. UI polling continues during every RPC."""

    def __init__(self, controller, **kwargs):
        super().__init__(controller, **kwargs)
        self.gesture = threading.Condition()
        self.held = False
        self.input_sequence = 0
        self.requested_speed = None
        self.worker = None
        controller.authorize = self._fresh_hold

    @classmethod
    def from_commissioning(cls):
        _load_identity()
        return cls(SweepController())

    def _identify(self):
        super()._identify()
        self.controller.limits()
        self.controller.require_disconnect_stop()

    def _observe(self, sample, received):
        # Only the real UI may refresh the pad heartbeat. The independent
        # feedback reader must still trip if a desktop event loop freezes.
        FairinoDriver._observe(self, sample, received)

    def _fresh_hold(self):
        # PlanController checks again after disconnect-stop readback. Require
        # another physical input poll each time, including after a blocked RPC.
        with self.gesture:
            sequence = self.input_sequence
            fresh = self.gesture.wait_for(lambda: not self.held or self.input_sequence != sequence,
                                          timeout=MAX_INPUT_GAP_S)
            if not self.held:
                raise JogInputReleased()
            if not fresh:
                raise RuntimeError('Joint sweep input expired')
            return self.requested_speed

    def _valid_jog_speed(self, frame, speed):
        return frame == "joint" and valid_gamepad_speed(speed)

    def track_sweep_speed(self, requested):
        with self.gesture:
            self.requested_speed = requested
            return self.controller.dispatched_speed

    def stop_for_speed_change(self):
        # Let an in-flight start finish its fresh-input checks and acknowledgement.
        # A release still goes directly through stop(), even during dispatch.
        with self.gesture:
            if self.worker and self.worker.is_alive():
                return False
        self.stop()
        return True

    def start(self, frame, axis, direction, speed):
        if frame != 'joint' or type(axis) is not int or not 1 <= axis <= 6 or not polarity(direction) or not valid_gamepad_speed(speed):
            raise ValueError('Sweep needs one joint direction and a positive jog speed up to 100%')
        with self.lock:
            self._check()
            self.feedback.check(True)
            origin = self.feedback.joints
            remaining = self.controller.joint_travel(axis, direction, origin)
            distance = remaining - TOLERANCE
            if distance < .001:
                raise RuntimeError('Joint is at the controller travel limit')
            target = origin[axis - 1] + direction * distance

        def dispatch():
            try:
                super(JointSweep, self).start('joint', axis, direction, speed, distance=distance, target_deg=target)
            except JogInputReleased:
                return
            except Exception as exc:
                if not self.fault:
                    self._trip(str(exc) or 'Joint sweep failed')

        with self.gesture:
            if self.held or (self.worker and self.worker.is_alive()):
                raise RuntimeError('Release and center before another joint sweep')
            self.requested_speed = speed
            self.controller.dispatched_speed = None
            self.held = True
            self.worker = threading.Thread(target=dispatch, daemon=True, name='FR3-held-joint-sweep')
            self.worker.start()

    def complete(self):
        # Session calls this only after checking held button, one unchanged
        # direction and every intermediate Linux input event in the last poll.
        with self.gesture:
            self.input_sequence += 1
            self.gesture.notify_all()
            dispatching = self.worker is not None and self.worker.is_alive()
        complete = super().complete()
        return complete and not dispatching

    def stop(self):
        with self.gesture:
            self.held = False
            self.gesture.notify_all()
        super().stop()
