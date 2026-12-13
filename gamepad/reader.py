"""Read a single local Linux joydev device. Reconnecting always needs a new session."""
import fcntl
import hashlib
import os
from pathlib import Path
import re
import stat
import struct

try:
    from .core import PadState, default_profile, validate_profile
except ImportError:
    from core import PadState, default_profile, validate_profile


EVENT = struct.Struct("=IhBB")
# Read-only Linux joydev ioctls from linux/joystick.h.
JSIOCGAXMAP = 0x80406A32
JSIOCGBTNMAP = 0x84006A34
ABS_X, ABS_Y, ABS_RX, ABS_RY, ABS_HAT0Y = 0, 1, 3, 4, 0x11
BTN_TL, BTN_TR, BTN_DPAD_UP, BTN_DPAD_DOWN = 0x136, 0x137, 0x220, 0x221
F310_DIRECTINPUT = ("046d", "c216")
F310_BUTTONS = ("X", "A", "B", "Y", "LB", "RB", "LT", "RT", "Back", "Start", "LS click", "RS click")
F310_PROFILES = {"selected_joint": "F310 Selected Joint", "hand_xyz": "F310 Hand XYZ"}


def xbox_joint_profile(axis_codes, button_codes, usb_id):
    """Resolve Xbox-style controls by Linux event code, in this device's joydev order."""
    def position(codes, code, label):
        if codes.count(code) != 1:
            raise ValueError(f"Cannot identify {label} uniquely. Use the individual binding controls.")
        return codes.index(code)

    # 046d:c216 uses the legacy Dual Action HID report in DirectInput mode.
    # Other controllers use the standard Linux gamepad event codes.
    dual_action = usb_id == F310_DIRECTINPUT
    left_bumper, right_bumper = (0x124, 0x125) if dual_action else (BTN_TL, BTN_TR)
    right_x, right_y = (2, 5) if dual_action else (ABS_RX, ABS_RY)
    profile = default_profile()
    profile["deadman"] = position(button_codes, left_bumper, "the left bumper")
    profile["bank"] = position(button_codes, right_bumper, "the right bumper")
    profile["axes"] = [
        {"axis": position(axis_codes, ABS_X, "left stick X"), "sign": 1},
        {"axis": position(axis_codes, ABS_Y, "left stick Y"), "sign": -1},
        {"axis": position(axis_codes, right_y, "right stick Y"), "sign": -1},
    ]
    speed = profile["speed"]
    speed["percent"] = 1
    speed["axis"] = position(axis_codes, right_x, "right stick X")
    if ABS_HAT0Y in axis_codes:
        hat = position(axis_codes, ABS_HAT0Y, "vertical D-pad")
        speed["up"] = {"kind": "hat", "index": hat, "sign": -1}
        speed["down"] = {"kind": "hat", "index": hat, "sign": 1}
    else:
        for key, code in (("up", BTN_DPAD_UP), ("down", BTN_DPAD_DOWN)):
            speed[key] = {"kind": "button", "index": position(button_codes, code, f"D-pad {key}"), "sign": 1}
    return validate_profile(profile)


class Joystick:
    @staticmethod
    def devices():
        return sorted(str(p) for p in Path("/dev/input").glob("js*") if re.fullmatch(r"js[0-9]+", p.name))

    def __init__(self, path):
        if not re.fullmatch(r"/dev/input/js[0-9]+", str(path)):
            raise ValueError("Choose a local gamepad")
        self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW | os.O_CLOEXEC)
        try:
            if not stat.S_ISCHR(os.fstat(self.fd).st_mode):
                raise ValueError("Expected a gamepad device")
            self.name = fcntl.ioctl(self.fd, 0x80806A13, bytes(128)).split(b"\0", 1)[0].decode(errors="replace")
            self.axis_count = fcntl.ioctl(self.fd, 0x80016A11, b"\0")[0]
            self.button_count = fcntl.ioctl(self.fd, 0x80016A12, b"\0")[0]
            if not 0 <= self.axis_count <= 64 or not 1 <= self.button_count <= 64:
                raise ValueError("Unsupported number of gamepad inputs")
            self.axes = [None] * self.axis_count
            self.buttons = [None] * self.button_count
            self.initialized = False
            self.layout_id = None
            try:
                dev = os.fstat(self.fd).st_rdev
                ids = Path(f"/sys/dev/char/{os.major(dev)}:{os.minor(dev)}/device/id")
                self.usb_id = tuple((ids / k).read_text().strip() for k in ("vendor", "product"))
                axes = fcntl.ioctl(self.fd, JSIOCGAXMAP, bytes(64))
                buttons = fcntl.ioctl(self.fd, JSIOCGBTNMAP, bytes(1024))
                self.axis_codes = axes[:self.axis_count]
                self.button_codes = struct.unpack("=512H", buttons)[:self.button_count]
                identity = (":".join(self.usb_id).encode() + bytes((self.axis_count, self.button_count))
                            + self.axis_codes + buttons[:2 * self.button_count])
                self.layout_id = hashlib.sha256(identity).hexdigest()
            except OSError:
                pass  # Individual binding and preview still work without a driver layout.
        except BaseException:
            self.close()
            raise

    def xbox_profile(self):
        if self.layout_id is None:
            raise ValueError("Linux did not provide a device layout. Use individual bindings.")
        profile = xbox_joint_profile(self.axis_codes, self.button_codes, self.usb_id)
        profile["layout_id"] = self.layout_id
        return profile

    def f310_profile(self, layout):
        if getattr(self, "usb_id", None) != F310_DIRECTINPUT or layout not in F310_PROFILES:
            raise ValueError("Connect an F310 in DirectInput mode to use this layout.")
        profile = self.xbox_profile()
        # These are the F310's HID button codes. Resolve the stick and D-pad
        # with the connected driver's map, just as for the banked joint profile.
        if len(set(self.button_codes)) != len(self.button_codes):
            raise ValueError("Ambiguous controller button map")
        lt, rt = (self.button_codes.index(code) for code in (0x126, 0x127))
        lb, rb = profile["deadman"], profile["bank"]
        profile.update(version=2, layout=layout, bank=None)
        profile["speed"]["percent"] = 5
        if layout == "selected_joint":
            profile["deadman"] = None
            profile["axes"] = [{"button_pos": rt, "button_neg": lt}, profile["axes"][1]]
        else:
            profile.update(frame="base", deadman=lt)
            profile["axes"][2] = {"button_pos": rb, "button_neg": lb}
        return validate_profile(profile)

    def poll(self):
        history = []
        count = 0
        while True:
            try:
                data = os.read(self.fd, EVENT.size * 64)
            except BlockingIOError:
                break
            if not data or len(data) % EVENT.size:
                raise OSError("Gamepad disconnected or returned a partial event")
            for _, value, kind, i in EVENT.iter_unpack(data):
                count += 1
                if count > 192 or (self.initialized and kind & 0x80):
                    raise OSError("Gamepad input overrun. Reconnect the control session")
                code = kind & 0x7f
                if code == 1 and i < self.button_count and value in (0, 1):
                    self.buttons[i] = bool(value)
                elif code == 2 and i < self.axis_count:
                    self.axes[i] = max(-1., min(1., value / 32767.))
                else:
                    raise OSError("Unexpected gamepad input")
                if self.initialized:
                    history.append(PadState(tuple(self.axes), tuple(self.buttons)))
        if None in self.axes or None in self.buttons:
            raise OSError("Gamepad initialization incomplete. Reconnect it")
        self.initialized = True
        return PadState(tuple(self.axes), tuple(self.buttons), tuple(history[:-1]))

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None
