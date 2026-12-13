"""Local joystick mapping and finite, single-axis jog gestures. No hardware imports."""
from copy import deepcopy
from dataclasses import dataclass
from math import isfinite
import re
from time import monotonic


MAX_INPUT_GAP_S = .12
MAX_JOG_SPEED = 100
# Allow a resumed native Manual sweep to make progress during a rising stick ramp.
MIN_RETIME_INCREASE_INTERVAL_S = .15


class JogInputReleased(Exception):
    """A deliberate hold ended before a motion command was dispatched."""


def default_profile():
    return {
        "version": 1, "frame": "joint", "deadman": 4, "bank": 5,
        "axes": [{"axis": 0, "sign": 1}, {"axis": 1, "sign": -1}, {"axis": 3, "sign": -1}],
        "deadzone": .20,
        "speed": {"mode": "manual", "percent": 2, "axis": 2, "sign": 1,
                  "up": {"kind": "hat", "index": 7, "sign": -1},
                  "down": {"kind": "hat", "index": 7, "sign": 1}}
    }


def number(value, lo, hi):
    return type(value) in (int, float) and isfinite(value) and lo <= value <= hi


def valid_gamepad_speed(value):
    # The smallest configurable stick dead zone is 5% and the lowest ceiling is 1%.
    return number(value, .05, MAX_JOG_SPEED)


def index(value):
    return type(value) is int and 0 <= value < 64


def polarity(value):
    return type(value) is int and value in (-1, 1)


def validate_profile(profile):
    """Reject ambiguous bindings, unknown versions, malformed values and overlaps."""
    def require(condition, error):
        if not condition:
            raise ValueError(error)

    p = deepcopy(profile)
    require(isinstance(p, dict) and type(p.get("version")) is int and p["version"] in (1, 2),
            "Invalid gamepad profile version")
    fields = set(default_profile())
    layout = "banked"
    if p["version"] == 2:
        fields.add("layout")
        layout = p.get("layout")
        require(layout in ("selected_joint", "hand_xyz"), "Unknown gamepad layout")
    require(set(p) - {"layout_id"} == fields, "Invalid gamepad profile fields")
    if "layout_id" in p:
        require(isinstance(p["layout_id"], str) and re.fullmatch("[a-f0-9]{64}", p["layout_id"]),
                "Invalid controller layout identity")
    require(p["frame"] in ("joint", "base"), "Choose Joint or Base")
    require(number(p["deadzone"], .05, .45), "Dead zone must be between 5% and 45%")
    direct = layout == "selected_joint" and p["deadman"] is None
    require(direct or index(p["deadman"]), "Choose a hold button")
    buttons, axes = ([] if direct else [p["deadman"]]), []
    if layout == "banked":
        require(index(p["bank"]), "Choose a bank button")
        buttons.append(p["bank"])
    else:
        require(p["bank"] is None and p["frame"] == ("joint" if layout == "selected_joint" else "base"),
                "Unexpected frame or bank for this layout")
    counts = (1, 2) if direct else (1,) if layout == "selected_joint" else (3,)
    require(isinstance(p["axes"], list) and len(p["axes"]) in counts,
            "Wrong number of jog bindings")
    for slot, b in enumerate(p["axes"]):
        if isinstance(b, dict) and set(b) == {"button_pos", "button_neg"}:
            require(not direct or slot == 0, "The alternate jog input must be a stick axis")
            require(all(index(v) for v in b.values()), "Invalid jog button")
            buttons.extend(b.values())
        else:
            require(not direct or slot == 1, "Direct joint jogging requires a pair of direction buttons")
            require(isinstance(b, dict) and set(b) in ({"axis", "sign"}, {"axis", "sign", "center"})
                    and index(b["axis"]) and polarity(b["sign"])
                    and number(b.get("center", 0), -.20, .20), "Invalid jog axis or center")
            axes.append(b["axis"])
    s = p["speed"]
    require(isinstance(s, dict) and set(s) == set(default_profile()["speed"])
            and s["mode"] in ("manual", "axis") and number(s["percent"], 1, MAX_JOG_SPEED)
            and index(s["axis"]) and polarity(s["sign"]), "Invalid speed configuration")
    if s["mode"] == "axis":
        axes.append(s["axis"])
    hats = []
    for b in (s["up"], s["down"]):
        if b is None:
            continue
        require(isinstance(b, dict) and set(b) == {"kind", "index", "sign"}
                and b["kind"] in ("hat", "button") and index(b["index"]) and polarity(b["sign"]),
                "Invalid speed button or D-pad direction")
        if b["kind"] == "hat":
            hats.append((b["index"], b["sign"]))
        else:
            buttons.append(b["index"])
    require(len(set(buttons)) == len(buttons) and len(set(axes)) == len(axes)
            and len(set(hats)) == len(hats) and not set(axes).intersection(i for i, _ in hats),
            "Each input must have a distinct assignment")
    return p


@dataclass(frozen=True)
class PadState:
    axes: tuple
    buttons: tuple
    # Frames before the last event in this read. Never replay them as commands.
    history: tuple = ()


def axis_value(pad, binding):
    if "axis" in binding:
        center = binding.get("center", 0)
        offset = pad.axes[binding["axis"]] - center
        span = 1 - center if offset >= 0 else 1 + center
        return offset / span * binding["sign"]
    plus, minus = pad.buttons[binding["button_pos"]], pad.buttons[binding["button_neg"]]
    if plus and minus:
        raise ValueError("Opposing jog buttons pressed")
    return int(plus) - int(minus)


def selected_input(profile, pad):
    """Return (binding, direction) and magnitude, with () neutral and None conflicting."""
    buttons, *alternate = profile["axes"]
    plus, minus = pad.buttons[buttons["button_pos"]], pad.buttons[buttons["button_neg"]]
    stick = axis_value(pad, alternate[0]) if alternate else 0.
    moving_stick = abs(stick) > profile["deadzone"]
    if (plus and minus) or ((plus or minus) and moving_stick):
        return None, 0.
    if plus or minus:
        return (0, 1 if plus else -1), 1.
    if moving_stick:
        return (1, 1 if stick > 0 else -1), abs(stick)
    return (), 0.


def speed_ceiling(profile, pad, manual):
    speed = profile["speed"]
    if speed["mode"] == "axis":
        return 1 + (MAX_JOG_SPEED - 1) * (1 + pad.axes[speed["axis"]] * speed["sign"]) / 2
    return manual


def increment(frame, axis):
    return 1.0 if frame == "base" and axis <= 3 else .5


class PreviewDriver:
    def __init__(self, *, joint_sweep=False, timed_steps=False, clock=monotonic):
        self.joint_sweep = joint_sweep
        self.timed_steps = timed_steps
        self.clock = clock
        self.active = None
        self.positions = {"joint": [0.] * 6, "base": [0.] * 6}

    def start(self, frame, axis, direction, speed):
        distance = increment(frame, axis)
        sweep = self.joint_sweep and frame == "joint"
        if sweep or self.timed_steps:
            remaining = None if sweep else distance
            self.active = (frame, axis - 1, direction, speed, self.clock(), remaining)
        else:
            self.positions[frame][axis - 1] += direction * distance

    def heartbeat(self):
        if self.active:
            frame, axis, direction, speed, previous, remaining = self.active
            now = self.clock()
            # Illustrative input preview without the controller's velocity limits or override.
            travel = speed * min(MAX_INPUT_GAP_S, max(0., now - previous))
            if remaining is not None:
                travel = min(travel, remaining)
                remaining -= travel
            self.positions[frame][axis] += direction * travel
            self.active = None if remaining == 0 else (frame, axis, direction, speed, now, remaining)

    def track_sweep_speed(self, requested):
        self.heartbeat()
        if self.active:
            frame, axis, direction, _, stamp, remaining = self.active
            self.active = (frame, axis, direction, requested, stamp, remaining)
            return requested
        return None

    def stop_for_speed_change(self):
        self.stop()
        return True

    def complete(self):
        return self.active is None

    def stop(self):
        self.active = None

    def close(self):
        pass


class Session:
    def __init__(self, profile, output, *, repeat_while_held=False, joint_sweep=False, selected_joint=None):
        if type(repeat_while_held) is not bool:
            raise ValueError("Repeat while held requires a boolean setting")
        self.profile = validate_profile(profile)
        self.phase = "neutral"
        self.output = output
        self.selected_joint = None
        if selected_joint is not None:
            self.select_joint(selected_joint)
        if type(joint_sweep) is not bool or joint_sweep and (repeat_while_held or self.profile["frame"] != "joint"):
            raise ValueError("A smooth sweep requires one joint gesture")
        self.joint_sweep = joint_sweep
        self.repeat_while_held = repeat_while_held
        self.speed_percent = self.profile["speed"]["percent"]
        self.bank = 0
        self.last_at = None
        self.last_buttons = (False, False, False)
        self.status = "Release hold and center jog inputs"
        self.stroke = None
        self.input_slot = None
        self.resumed_at = None
        self.stroke_speed = 0.
        self.requested_speed = 0.

    def cancel(self, reason="Stopped"):
        self.phase = "closed"
        self.status = reason
        self.output.stop()

    def select_joint(self, joint):
        if self.profile.get("layout") != "selected_joint" or type(joint) is not int or not 1 <= joint <= 6:
            raise ValueError("Select a joint from J1 to J6")
        if self.phase == "closed":
            raise ValueError("The jog session is closed")
        if self.selected_joint == joint:
            return
        if self.selected_joint is not None and self.profile["deadman"] is None:
            self.output.stop()
            self.requested_speed = 0.
            self.stroke = None
        elif self.phase not in ("neutral", "ready"):
            raise ValueError("Release the jog controls before selecting a joint")
        self.selected_joint = joint
        self.phase = "neutral"

    def _intent(self, pad):
        values = [axis_value(pad, b) for b in self.profile["axes"]]
        moves = [(self.selected_joint or i + 1 + 3 * self.bank, 1 if v > 0 else -1)
                 for i, v in enumerate(values) if abs(v) > self.profile["deadzone"]]
        return tuple(moves)

    def _start_stroke(self):
        self.resumed_at = self.last_at if self.phase == "retiming" else None
        speed = self.output.start(self.profile["frame"], *self.stroke, self.requested_speed)
        # The live adapter samples the stick again after verifying the local seat.
        self.stroke_speed = speed if valid_gamepad_speed(speed) else self.requested_speed
        self.phase = "stroke"

    def _speed_button(self, pad, binding):
        if binding is None:
            return False
        if binding["kind"] == "button":
            return pad.buttons[binding["index"]]
        return pad.axes[binding["index"]] * binding["sign"] > .6

    def _adjust_speed(self, up, down, prev_up, prev_down):
        if self.profile["speed"]["mode"] == "manual" and up != down:
            if (up and not prev_up) or (down and not prev_down):
                self.speed_percent = max(1., min(MAX_JOG_SPEED, self.speed_percent + (1 if up else -1)))

    def _continue_stroke(self):
        if self.joint_sweep and self.phase == "stroke":
            dispatched = self.output.track_sweep_speed(self.requested_speed)
            if valid_gamepad_speed(dispatched):
                self.stroke_speed = dispatched
        complete = self.output.complete()
        if self.phase == "retiming":
            if complete:
                self._start_stroke()
                self.status = "Jogging toward joint limit · release to stop"
        elif complete:
            if self.repeat_while_held:
                self._start_stroke()
            else:
                result = "Sweep complete" if self.joint_sweep else "Increment complete"
                self.status = result + " · release and center for another jog"
        elif self.joint_sweep:
            # StartJOG takes velocity at dispatch. Ignore small input jitter;
            # coalesce changed requests until measured standstill before restarting.
            delta = self.requested_speed - self.stroke_speed
            material = abs(delta) >= .02 * self.speed_percent
            at_limit = self.requested_speed == self.speed_percent and delta > 1e-6
            if delta > 0 and self.resumed_at is not None and self.last_at - self.resumed_at < MIN_RETIME_INCREASE_INTERVAL_S:
                return
            if (material or at_limit) and self.output.stop_for_speed_change():
                self.phase = "retiming"
                self.status = "Changing jog speed · release to stop"

    def _selected_jog(self, pad, up, down, prev_up, prev_down):
        history = [selected_input(self.profile, sample)[0] for sample in pad.history]
        intent, magnitude = selected_input(self.profile, pad)
        intents = [*history, intent]
        self.requested_speed = self.speed_percent * magnitude
        if self.phase in ("stroke", "retiming") and all(
                item == (self.input_slot, self.stroke[1]) for item in intents):
            self._continue_stroke()
            return self.status
        if self.phase == "ready" and intent:
            # Only neutral may precede this press in the same Linux event batch.
            first = next(i for i, item in enumerate(intents) if item != ())
            if all(item == intent for item in intents[first:]):
                self.input_slot, direction = intent
                self.stroke = (self.selected_joint, direction)
                self._start_stroke()
                self.status = f"Jogging J{self.selected_joint} · release to stop"
                return self.status
        self.output.stop()
        self.requested_speed = 0.
        self.phase = "neutral"
        self.status = "Release both triggers and center the jog stick"
        if intent == ():
            self._adjust_speed(up, down, prev_up, prev_down)
            if self.output.complete():
                self.phase = "ready"
                self.status = f"J{self.selected_joint} ready"
            else:
                self.status = "Waiting for standstill · keep controls neutral"
        return self.status

    def update(self, pad, focused=True, now=None):
        if self.phase == "closed":
            return self.status
        now = monotonic() if now is None else now
        if not focused or (self.last_at is not None and not 0 <= now - self.last_at <= .15):
            self.cancel("Input interrupted. Reopen the control session")
            return self.status
        self.last_at = now
        try:
            self.output.heartbeat()
            return self._update(pad)
        except JogInputReleased:
            self.output.stop()
            self.phase = "neutral"
            self.requested_speed = 0.
            self.status = "Release the jog controls and center the stick"
            return self.status
        except Exception:
            self.cancel("Input or controller fault. Reopen the control session")
            raise

    def _update(self, pad):
        if not isinstance(pad, PadState) or any(not number(v, -1, 1) for v in pad.axes) or any(
                type(v) is not bool for v in pad.buttons):
            raise ValueError("Invalid gamepad sample")
        p = self.profile
        speed = p["speed"]
        bank = p["bank"] is not None and pad.buttons[p["bank"]]
        if p.get("layout") == "selected_joint" and self.selected_joint is None:
            self.status = "Select J1–J6 on the Jog tab"
            return self.status
        up, down = (self._speed_button(pad, speed[k]) for k in ("up", "down"))
        prev_bank, prev_up, prev_down = self.last_buttons
        self.last_buttons = (bank, up, down)
        self.speed_percent = speed_ceiling(p, pad, self.speed_percent)
        if p["deadman"] is None:
            return self._selected_jog(pad, up, down, prev_up, prev_down)
        hold = pad.buttons[p["deadman"]]
        moves = self._intent(pad)
        self.requested_speed = 0.
        if hold and len(moves) == 1 and not bank:
            axis = moves[0][0]
            binding = p["axes"][0 if self.selected_joint else (axis - 1) % 3]
            self.requested_speed = self.speed_percent * abs(axis_value(pad, binding))
        # A short release/repress or reversal can be buried in a single Linux read.
        # A fresh snapshot may permit a new gesture only after the release handshake.
        if self.phase in ("held", "stroke", "retiming") and any(
            not h.buttons[p["deadman"]] or (p["bank"] is not None and h.buttons[p["bank"]])
            or (self.phase in ("stroke", "retiming") and self._intent(h) != (self.stroke,))
            for h in pad.history
        ):
            self.output.stop()
            self.phase = "neutral"
            self.status = "Release hold and center jog inputs"
            return self.status
        if not hold and not moves:
            self.output.stop()
            if bank and not prev_bank and self.phase != "neutral":
                self.bank = 1 - self.bank
            self._adjust_speed(up, down, prev_up, prev_down)
            self.phase = "neutral" if bank else "ready"
            self.status = "Release bank selector" if bank else "Ready · hold enable, then choose one axis"
        elif self.phase == "ready" and hold and not moves and not bank:
            self.phase = "held"
            self.status = "Hold active · choose one axis"
        elif self.phase == "held" and hold and len(moves) == 1 and not bank:
            # Do not execute a transient gesture collected while the UI was busy.
            if any(self._intent(h) not in ((), moves) for h in pad.history):
                self.phase = "neutral"
                self.status = "Ambiguous input · release and center"
                return self.status
            self.stroke = moves[0]
            self._start_stroke()
            self.status = ("Repeating while held · release to stop" if self.repeat_while_held
                           else "One increment requested · release and center for another")
            if self.joint_sweep:
                self.status = "Jogging toward joint limit · release to stop"
        elif self.phase in ("stroke", "retiming") and hold and moves == (self.stroke,) and not bank:
            self._continue_stroke()
        elif self.phase == "held" and hold and not moves and not bank:
            pass
        else:
            self.output.stop()
            self.phase = "neutral"
            self.status = "Release hold and center jog inputs"
        return self.status
