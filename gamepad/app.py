"""Local FR3 gamepad desk. The window always opens in input preview."""
from __future__ import annotations

import json
import os
from pathlib import Path
import re
import subprocess
import tempfile
import threading
import time
import tkinter as tk
from tkinter import ttk

if __package__:
    from . import core, driver, reader
else:
    import core
    import driver
    import reader


PROFILE_DIR = Path.home() / ".config" / "tme441-fr3" / "gamepad" / "profiles"
BG, PANEL, BORDER = "#161b22", "#202731", "#40505e"
TEXT, MUTED, ACCENT = "#edf1f3", "#b3c1cc", "#8bd8ce"
AMBER = "#ffc77e"
POLL_MS = 25
MAX_GAP = core.MAX_INPUT_GAP_S


def profile_name(value):
    value = value.strip()
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9 _-]{0,47}", value):
        raise ValueError("Use a profile name of 1–48 letters, digits, spaces, dashes or underscores.")
    return value


def atomic_text(path, value):
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False, encoding="utf-8") as f:
        temp = Path(f.name)
        try:
            f.write(value)
            f.flush()
            os.fsync(f.fileno())
            f.close()
            os.replace(temp, path)
        finally:
            temp.unlink(missing_ok=True)


def read_profile(directory, name):
    path = directory / (profile_name(name) + ".json")
    if path.stat().st_size > 32768:
        raise ValueError("Profile exceeds the supported size.")
    profile = core.validate_profile(json.loads(path.read_text(encoding="utf-8")))
    # Migrate the named F310 preset only. Keep operator speed, calibration and
    # remapped input direction. Other named profiles keep their original layout.
    if (name == reader.F310_PROFILES["selected_joint"] and profile.get("layout") == "selected_joint"
            and profile["deadman"] in (4, None) and len(profile["axes"]) == 1):
        primary = profile["axes"][0]
        triggers = {"button_pos": 7, "button_neg": 6}
        if primary == triggers or "axis" in primary and profile["deadman"] == 4:
            stick = primary if "axis" in primary else {"axis": 1, "sign": -1}
            try:
                return core.validate_profile(dict(profile, deadman=None, axes=[triggers, stick]))
            except ValueError:
                # Respect older mappings that already use these inputs for speed.
                if primary == triggers:
                    return core.validate_profile(dict(profile, deadman=None))
    return profile


def local_seat(timeout=0.8):
    """Resolve the actual process session. An SSH process cannot borrow a seat ID."""
    if os.getuid() == 0 or any(os.environ.get(k) for k in ("SSH_CONNECTION", "SSH_CLIENT", "SSH_TTY")):
        return False, "Live jog requires the Pi’s signed-in desktop."
    display = os.environ.get("DISPLAY", "")
    if not re.fullmatch(r":[0-9]+(?:\.[0-9]+)?", display):
        return False, "Open this window on the Pi’s local display."
    try:
        result = subprocess.run(
            ["loginctl", "show-session", "self", "--property=Active", "--property=Remote",
             "--property=Seat", "--property=Type", "--property=LockedHint", "--property=Display",
             "--property=User"], capture_output=True, text=True, timeout=timeout, check=True)
    except (OSError, subprocess.SubprocessError):
        return False, "The local desktop seat could not be verified."
    fields = dict(line.split("=", 1) for line in result.stdout.splitlines() if "=" in line)
    valid = (fields.get("Active") == "yes" and fields.get("Remote") == "no"
             and fields.get("LockedHint") == "no" and fields.get("Seat") == "seat0"
             and fields.get("User") == str(os.getuid()) and fields.get("Type") in ("wayland", "x11"))
    if fields.get("Type") == "x11":
        valid = valid and fields.get("Display", "").split(".")[0] == display.split(".")[0]
    return valid, "Pi desktop verified" if valid else "Live jog requires the unlocked local Pi desktop."


class LocalOutput:
    """Recheck local authority and the actual device immediately before each StartJOG."""

    def __init__(self, desk, output):
        self.desk = desk
        self.output = output

    def start(self, frame, axis, direction, speed):
        desk = self.desk
        ok, detail = local_seat(timeout=0.08)
        now = time.monotonic()
        if not ok:
            raise RuntimeError(detail)
        if now - desk.last_poll >= MAX_GAP or desk.gate_reason(now, neutral=False):
            raise RuntimeError("Local input authorization expired before the jog")
        latest = desk.device.poll()
        original = desk.pad
        controls = desk.profile["axes"]
        direct = desk.profile["deadman"] is None
        for sample in latest.history + (latest,):
            if direct:
                intent, _ = core.selected_input(desk.profile, sample)
                if intent != (desk.session.input_slot, direction):
                    raise core.JogInputReleased()
            else:
                if sample.buttons != original.buttons:
                    raise RuntimeError("Button changed during the local check. Release and rearm.")
                for binding in controls:
                    before = core.axis_value(original, binding)
                    after = core.axis_value(sample, binding)
                    zone = desk.profile["deadzone"]
                    if ((before > zone) != (after > zone) or (before < -zone) != (after < -zone)):
                        raise RuntimeError("Jog direction changed during the local check. Release and rearm.")
        if time.monotonic() - desk.last_poll >= MAX_GAP:
            raise RuntimeError("Fresh local input required before jogging")
        slot = desk.session.input_slot if direct else (0 if desk.session.selected_joint else (axis - 1) % 3)
        ceiling = core.speed_ceiling(desk.profile, latest, desk.session.speed_percent)
        speed = ceiling * abs(core.axis_value(latest, controls[slot]))
        self.output.start(frame, axis, direction, speed)
        return speed

    def track_sweep_speed(self, requested):
        return self.output.track_sweep_speed(requested)

    def stop_for_speed_change(self):
        return self.output.stop_for_speed_change()

    def heartbeat(self):
        self.output.heartbeat()

    def stop(self):
        self.output.stop()

    def close(self):
        self.output.close()

    def complete(self):
        return self.output.complete()


class ReadinessJob:
    """Only readiness runs off the UI thread. A retired result cannot install a driver."""

    def __init__(self, factory=None):
        self.lock = threading.Lock()
        self.cancelled = self.done = False
        self.result = None
        self.message = ""
        self.factory = factory or driver.FairinoDriver.from_commissioning
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        output = None
        try:
            output = self.factory()
            output.arm(confirmed=True)
            message = "Controller ready."
            with self.lock:
                if not self.cancelled:
                    self.result, self.message, self.done = output, message, True
                    output = None
        except Exception as exc:
            with self.lock:
                self.message, self.done = str(exc) or type(exc).__name__, True
                self.cancelled = True
        finally:
            if output is not None:
                output.close()

    def cancel(self):
        with self.lock:
            self.cancelled = True
            output, self.result = self.result, None
        if output is not None:
            output.close()

    def take(self):
        with self.lock:
            if not self.done:
                return None
            output, self.result = self.result, None
            return not self.cancelled, output, self.message


def setup_style(root):
    style = ttk.Style(root)
    style.theme_use("clam")
    root.configure(bg=BG)
    root.option_add("*Font", "{DejaVu Sans} 10")
    root.option_add("*TCombobox*Listbox.background", PANEL)
    root.option_add("*TCombobox*Listbox.foreground", TEXT)
    style.configure(".", background=BG, foreground=TEXT, fieldbackground=PANEL,
                    bordercolor=BORDER, lightcolor=BORDER, darkcolor=BORDER, focuscolor=ACCENT)
    style.configure("Title.TLabel", font=("DejaVu Sans", 16, "bold"))
    style.configure("Mode.TLabel", foreground=ACCENT, font=("DejaVu Sans", 10, "bold"))
    style.configure("Muted.TLabel", foreground=MUTED)
    style.configure("TLabelframe", borderwidth=1, relief="solid")
    style.configure("TLabelframe.Label", foreground=ACCENT, font=("DejaVu Sans", 10, "bold"))
    style.configure("TButton", background=PANEL, padding=(7, 4))
    style.map("TButton", background=[("active", "#3a4b57")], foreground=[("disabled", "#82909c")])
    style.configure("TCombobox", padding=3, arrowcolor=TEXT)
    style.map("TCombobox", fieldbackground=[("readonly", PANEL)], foreground=[("readonly", TEXT)])
    style.configure("TNotebook.Tab", padding=(12, 6), background=PANEL)
    style.map("TNotebook.Tab", background=[("selected", "#34464e")], foreground=[("selected", ACCENT)])
    style.map("TCheckbutton", background=[("active", BG)])
    style.configure("TScale", troughcolor=PANEL)
    style.configure("Vertical.TScrollbar", background=BORDER, troughcolor=BG, arrowsize=11)


class Page:
    def __init__(self, notebook, name):
        self.tab = ttk.Frame(notebook)
        notebook.add(self.tab, text=name)
        self.canvas = tk.Canvas(self.tab, background=BG, highlightthickness=0, width=1, height=1)
        bar = ttk.Scrollbar(self.tab, orient="vertical", command=self.canvas.yview)
        self.canvas.configure(yscrollcommand=bar.set)
        self.canvas.pack(side="left", expand=True, fill="both")
        bar.pack(side="right", fill="y")
        self.body = ttk.Frame(self.canvas, padding=(9, 6, 9, 10))
        self.body.columnconfigure(0, weight=1)
        window = self.canvas.create_window(0, 0, window=self.body, anchor="nw")
        self.body.bind("<Configure>", lambda _: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        self.canvas.bind("<Configure>", lambda e: self.canvas.itemconfigure(window, width=e.width))


def group(parent, row, title):
    area = ttk.LabelFrame(parent, text=title, padding=(9, 5, 9, 7))
    area.grid(row=row, column=0, sticky="ew", pady=(2, 5))
    return area


def wrapped(parent, variable=None, text=None, muted=False):
    label = ttk.Label(parent, text=text, textvariable=variable, justify="left",
                      style="Muted.TLabel" if muted else "TLabel", wraplength=440)
    label.bind("<Configure>", lambda e: label.configure(wraplength=max(100, e.width - 4))
               if e.width > 8 and int(label.cget("wraplength")) != e.width - 4 else None)
    return label


def button(parent, label, callback, **grid):
    widget = ttk.Button(parent, text=label, command=callback)
    widget.grid(sticky="ew", padx=2, pady=2, **grid)
    return widget


def binding_text(binding):
    if isinstance(binding, int):
        return f"Button {binding}"
    if binding is None:
        return "Unassigned"
    if "button_pos" in binding:
        return f"+B{binding['button_pos']} / −B{binding['button_neg']}"
    sign = "+" if binding.get("sign", 1) == 1 else "−"
    if "axis" in binding:
        return f"Axis {binding['axis']}  {sign}"
    if binding["kind"] == "button":
        return f"Button {binding['index']}"
    return f"Axis {binding['index']}  {sign}"


def pad_button_name(device, index):
    codes = getattr(device, "button_codes", ())
    if getattr(device, "usb_id", None) == reader.F310_DIRECTINPUT and index < len(codes):
        offset = codes[index] - 0x120
        if 0 <= offset < len(reader.F310_BUTTONS):
            return f"{reader.F310_BUTTONS[offset]} (B{index})"
    return f"B{index}"


def neutral_problem(profile, pad, calibrating=False):
    if pad is None:
        return "Connect a controller."
    if any(pad.buttons):
        return "Release all buttons."
    for item in profile["axes"]:
        if "axis" in item:
            center = 0 if calibrating else item.get("center", 0)
            limit = 0.20 if calibrating else min(0.20, profile["deadzone"])
            if abs(pad.axes[item["axis"]] - center) > limit:
                return f"Center jog axis {item['axis']}."
    for key in ("up", "down"):
        item = profile["speed"].get(key)
        if item and item["kind"] == "hat" and abs(pad.axes[item["index"]]) > 0.25:
            return "Release the speed direction pad."
    return ""


def device_problem(profile, pad, device=None):
    try:
        core.validate_profile(profile)
    except ValueError as exc:
        return str(exc)
    if "layout_id" in profile and profile["layout_id"] != getattr(device, "layout_id", None):
        return "This profile belongs to a different controller layout. Map this pad under Bindings."
    axes = [item["axis"] for item in profile["axes"] if "axis" in item]
    buttons = [] if profile["deadman"] is None else [profile["deadman"]]
    if profile["bank"] is not None:
        buttons.append(profile["bank"])
    for item in profile["axes"]:
        if "button_pos" in item:
            buttons.extend((item["button_pos"], item["button_neg"]))
    speed = profile["speed"]
    if speed["mode"] == "axis":
        axes.append(speed["axis"])
    for key in ("up", "down"):
        item = speed.get(key)
        if item:
            (buttons if item["kind"] == "button" else axes).append(item["index"])
    if any(i >= len(pad.axes) for i in axes) or any(i >= len(pad.buttons) for i in buttons):
        return "Bindings exceed the inputs on this controller. Rebind them under Bindings."
    return ""


class Desk:
    def __init__(self, root, profile_dir=PROFILE_DIR, *, sweep_factory=None, stream_factory=None):
        self.root, self.profile_dir = root, profile_dir
        self.sweep_factory, self.stream_factory = sweep_factory, stream_factory
        self.joint_method = tk.StringVar(root, value="Manual jog")
        root.title("FR3 Gamepad · Course preview")
        root.geometry(f"{min(690, root.winfo_screenwidth() - 12)}x{min(650, root.winfo_screenheight() - 58)}")
        root.minsize(440, 300)
        setup_style(root)
        self.profile = core.default_profile()
        self.device = self.pad = self.session = self.output = None
        self.live = self.calibrated = self.closed = False
        self.job = self.learning = self.calibration = None
        self.last_poll = time.monotonic()
        self.seat_data = (False, "Checking local desktop…", 0.0)
        self.seat_stop = threading.Event()
        self.vars = {}
        for name, value in (
                ("mode", "INPUT PREVIEW"), ("message", "Connect a USB or paired Bluetooth controller."),
                ("device", ""), ("device_name", "Disconnected"), ("raw", "No input samples."),
                ("profile_name", "Xbox default"), ("speed_mode", "Manual"), ("frame", "Joint"),
                ("speed", "2"), ("deadzone", "0.20"), ("controls", ""), ("motion", "Waiting for input."),
                ("values", ""), ("speed_label", ""), ("gate", ""), ("neutral", "Neutral capture required.")):
            self.vars[name] = tk.StringVar(root, value=value)
        self.joint_choice = tk.IntVar(root, value=0)
        self.binding_rows = {}
        self.binding_labels = {}
        self.binding_vars = {}
        self.selected = "Xbox default"
        self.dirty = False
        self.syncing = False
        self._build()
        self._restore()
        self.refresh_devices()
        self._render_profile()
        # Distinguish leaving this whole window from moving between its children.
        # An actual departure retires authority even if focus immediately returns.
        focus_command = root.register(self._focus_out)
        root.tk.call("bind", str(root), "<FocusOut>", focus_command + " %W %d")
        self.root.bind("<Unmap>", self._on_unmap)
        self.root.bind("<Escape>", lambda _: self.disarm("Session cancelled."))
        self.tabs.bind("<<NotebookTabChanged>>", self._tab_changed)
        self.root.bind("<Button-4>", lambda e: self._wheel(e, -1))
        self.root.bind("<Button-5>", lambda e: self._wheel(e, 1))
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        threading.Thread(target=self._seat_monitor, daemon=True).start()
        self.timer = self.root.after(POLL_MS, self.tick)

    def _build(self):
        root = self.root
        root.columnconfigure(0, weight=1)
        root.rowconfigure(1, weight=1)
        header = ttk.Frame(root, padding=(12, 8, 12, 4))
        header.grid(row=0, sticky="ew")
        header.columnconfigure(0, weight=1)
        ttk.Label(header, text="FR3 Gamepad · Preview", style="Title.TLabel").grid(row=0, column=0, sticky="w")
        self.mode_label = ttk.Label(header, textvariable=self.vars["mode"], style="Mode.TLabel")
        self.mode_label.grid(row=0, column=1, sticky="e")
        self.tabs = ttk.Notebook(root)
        self.tabs.grid(row=1, sticky="nsew", padx=6, pady=3)
        self.pages = [Page(self.tabs, name) for name in ("Controller", "Bindings", "Jog")]
        self._device_page(self.pages[0].body)
        self._bindings_page(self.pages[1].body)
        self._jog_page(self.pages[2].body)
        foot = ttk.Frame(root, padding=(12, 3, 8, 7))
        foot.grid(row=2, sticky="ew")
        foot.columnconfigure(0, weight=1)
        wrapped(foot, self.vars["message"]).grid(row=0, column=0, sticky="ew", padx=(0, 8))
        self.arm_button = button(foot, "Arm", self.toggle_arm, row=0, column=1)

    def _device_page(self, body):
        area = group(body, 0, "Controller connection")
        area.columnconfigure(0, weight=1)
        self.devices = ttk.Combobox(area, state="readonly", textvariable=self.vars["device"], width=15)
        self.devices.grid(row=0, column=0, sticky="ew", padx=2)
        button(area, "Refresh", self.refresh_devices, row=0, column=1)
        button(area, "Connect", self.connect, row=0, column=2)
        self.disconnect_button = button(area, "Disconnect", lambda: self.disconnect("Controller disconnected."),
                                        row=1, column=2)
        wrapped(area, self.vars["device_name"]).grid(row=1, column=0, columnspan=2, sticky="ew")
        area = group(body, 1, "Input monitor")
        area.columnconfigure(0, weight=1)
        wrapped(area, self.vars["raw"]).grid(row=0, sticky="ew", pady=4)
        area = group(body, 2, "Neutral calibration")
        area.columnconfigure(0, weight=1)
        wrapped(area, text="Release the buttons and let the jog sticks rest. Capture their centers after choosing your bindings.",
                muted=True).grid(row=0, column=0, columnspan=2, sticky="ew", pady=3)
        wrapped(area, self.vars["neutral"]).grid(row=1, column=0, sticky="ew")
        button(area, "Capture neutral", self.begin_calibration, row=1, column=1)
        area = group(body, 3, "Pair a Bluetooth controller")
        area.columnconfigure(0, weight=1)
        wrapped(area, text="On the Pi desktop, open Bluetooth → Add Device. Hold the controller’s pairing button until its light flashes, select it, then return here and choose Refresh.",
                muted=True).grid(row=0, sticky="ew")
        button(body, "Open bindings", lambda: self.tabs.select(1), row=4, column=0)

    def _bindings_page(self, body):
        area = group(body, 0, "Mapping profile")
        area.columnconfigure(0, weight=1)
        self.profiles = ttk.Combobox(area, textvariable=self.vars["profile_name"], width=16)
        self.profiles.grid(row=0, column=0, sticky="ew", padx=2)
        button(area, "Load", self.load, row=0, column=1)
        button(area, "Save", self.save, row=0, column=2)
        button(area, "Map Xbox / F310", self.map_xbox, row=1, column=2)
        wrapped(area, text="Enter a new name to save a separate profile.", muted=True).grid(
            row=1, column=0, columnspan=2, sticky="ew")
        button(area, "F310 selected joint", lambda: self.map_f310("selected_joint"), row=2, column=0)
        button(area, "F310 hand XYZ", lambda: self.map_f310("hand_xyz"), row=2, column=1, columnspan=2)
        area = group(body, 1, "Input bindings")
        area.columnconfigure(1, weight=1)
        for row, (key, label) in enumerate((("deadman", "Hold to jog"), ("bank", "Switch bank"),
                                           ("j0", "Jog 1 / 4"), ("j1", "Jog 2 / 5"), ("j2", "Jog 3 / 6"),
                                           ("axis", "Speed axis"), ("up", "Speed +"), ("down", "Speed −"))):
            self.binding_labels[key] = ttk.Label(area, text=label)
            self.binding_labels[key].grid(row=row, column=0, sticky="w", padx=(0, 6))
            self.binding_vars[key] = tk.StringVar()
            ttk.Label(area, textvariable=self.binding_vars[key]).grid(row=row, column=1, sticky="w")
            if key.startswith("j"):
                axis_button = button(area, "Axis", lambda k=key: self.learn(k, "axis"), row=row, column=2)
                if key == "j0":
                    self.first_axis_button = axis_button
                pair_button = button(area, "+/− buttons", lambda k=key: self.learn(k, "pair"), row=row, column=3)
                if key == "j1":
                    self.second_pair_button = pair_button
                button(area, "Invert", lambda k=key: self.invert(k), row=row, column=4)
            else:
                kind = "button" if key in ("deadman", "bank") else "axis" if key == "axis" else "step"
                button(area, "Learn", lambda k=key, t=kind: self.learn(k, t), row=row, column=2)
                if key == "axis":
                    button(area, "Invert", lambda: self.invert("axis"), row=row, column=4)
                elif key in ("up", "down"):
                    button(area, "Clear", lambda k=key: self.clear_step(k), row=row, column=4)
            self.binding_rows[key] = area.grid_slaves(row=row)
        area = group(body, 2, "Stick dead zone")
        area.columnconfigure(0, weight=1)
        wrapped(area, text="A larger zone allows more stick drift at rest.", muted=True).grid(row=0, column=0, sticky="ew")
        zone = ttk.Combobox(area, textvariable=self.vars["deadzone"], values=("0.10", "0.15", "0.20", "0.25", "0.30", "0.35"),
                            state="readonly", width=6)
        zone.grid(row=0, column=1)
        zone.bind("<<ComboboxSelected>>", lambda _: self.edit_setting("deadzone", float(self.vars["deadzone"].get())))

    def _jog_page(self, body):
        area = group(body, 0, "Jog controls")
        area.columnconfigure(1, weight=1)
        ttk.Label(area, text="Frame").grid(row=0, column=0, sticky="w")
        self.frame_choice = frame = ttk.Combobox(area, textvariable=self.vars["frame"], state="readonly", values=("Joint", "Base"), width=10)
        frame.grid(row=0, column=1, sticky="w")
        frame.bind("<<ComboboxSelected>>", lambda _: self.edit_setting("frame", self.vars["frame"].get().lower()))
        methods = ("Manual jog", "Continuous · ServoJ") if self.stream_factory else ("Manual jog",)
        self.method_choice = ttk.Combobox(area, textvariable=self.joint_method, values=methods,
                                         state="readonly" if self.stream_factory else "disabled", width=20)
        self.method_choice.grid(row=0, column=2, sticky="e")
        self.method_choice.bind("<<ComboboxSelected>>", lambda _: self.disarm("Joint control method changed."))
        self.joint_picker = ttk.Frame(area)
        self.joint_picker.grid(row=1, column=0, columnspan=3, sticky="ew")
        for i in range(1, 7):
            self.joint_picker.columnconfigure(i-1, weight=1)
            ttk.Radiobutton(self.joint_picker, text=f"J{i}", variable=self.joint_choice, value=i,
                            command=self.pick_joint).grid(row=0, column=i-1, sticky="ew")
        wrapped(area, self.vars["controls"], muted=True).grid(row=5, column=0, columnspan=3, sticky="ew", pady=(4, 0))
        wrapped(area, self.vars["motion"]).grid(row=2, column=0, columnspan=3, sticky="ew", pady=3)
        wrapped(area, self.vars["values"], muted=True).grid(row=3, column=0, columnspan=3, sticky="ew")
        area = group(body, 1, "Jog speed")
        area.columnconfigure(1, weight=1)
        mode = ttk.Combobox(area, state="readonly", textvariable=self.vars["speed_mode"],
                            values=("Manual", "Mapped axis"), width=13)
        mode.grid(row=0, column=0, sticky="w")
        mode.bind("<<ComboboxSelected>>", lambda _: self.change_speed_mode())
        ttk.Label(area, textvariable=self.vars["speed_label"]).grid(row=0, column=1, columnspan=4, sticky="e")
        self.slider = ttk.Scale(area, from_=1, to=core.MAX_JOG_SPEED, orient="horizontal", command=self.slide)
        self.slider.grid(row=1, column=0, columnspan=5, sticky="ew", pady=6)
        for col, n in enumerate((5, 25, 50, 75, 100)):
            area.columnconfigure(col, weight=1)
            button(area, f"{n}%", lambda value=n: self.set_speed(value), row=2, column=col).configure(width=4)
        area = group(body, 2, "Input preview")
        area.columnconfigure(0, weight=1)
        area.columnconfigure(1, weight=1)
        wrapped(area, self.vars["gate"]).grid(row=3, column=0, columnspan=2, sticky="ew", pady=4)

    def msg(self, message):
        self.vars["message"].set(str(message))

    def focused(self):
        try:
            return self.root.winfo_viewable() and self.root.focus_displayof() is not None
        except (KeyError, tk.TclError):
            return False

    def _seat_monitor(self):
        while not self.seat_stop.is_set():
            ok, detail = local_seat()
            self.seat_data = ok, detail, time.monotonic()
            self.seat_stop.wait(0.9)

    def _focus_out(self, widget, detail):
        if self.closed or widget != str(self.root) or detail == "NotifyInferior":
            return
        self.learning = self.calibration = None
        if self.job or self.live:
            self.disarm("Window lost focus. Arm again.")

    def _on_focus(self):
        if not self.closed and not self.focused():
            self.learning = self.calibration = None
            if self.job or self.live:
                self.disarm("Window lost focus. Return to preview and arm again.")

    def _on_unmap(self, event):
        if event.widget is self.root and not self.closed:
            self._on_focus()
            if self.job or self.live:
                self.disarm("Window hidden. Live jog disarmed.")

    def _wheel(self, event, delta):
        page = self.pages[self.tabs.index("current")]
        if page.body.winfo_height() > page.canvas.winfo_height():
            page.canvas.yview_scroll(delta, "units")

    def _tab_changed(self, _=None):
        if self.closed:
            return
        self.learning = None
        if self.job or self.live:
            self.disarm("View changed. Live jog disarmed.")
        else:
            self._preview()

    def refresh_devices(self):
        try:
            paths = reader.Joystick.devices()
        except OSError as exc:
            self.msg(exc)
            return
        self.devices.configure(values=paths)
        if self.vars["device"].get() not in paths:
            self.vars["device"].set(paths[0] if paths else "")
        if not paths:
            self.msg("No gamepad found. Connect USB or pair via Bluetooth, then refresh.")

    def connect(self):
        path = self.vars["device"].get()
        self.disconnect("Select a connected gamepad.")
        if not path:
            return
        try:
            self.device = reader.Joystick(path)
            self.pad = self.device.poll()
            self.last_poll = time.monotonic()
        except (OSError, ValueError) as exc:
            self.disconnect(f"Connection failed. {exc}")
            return
        self.vars["device_name"].set(f"{self.device.name}  ·  {self.device.axis_count} axes  ·  {self.device.button_count} buttons")
        self.msg("Controller connected. Verify the inputs and capture neutral.")
        self._preview()
        self.begin_calibration()

    def disconnect(self, reason):
        self.disarm(reason, restart=False)
        if self.device:
            self.device.close()
        self.device = self.pad = None
        self.learning = self.calibration = None
        self.calibrated = False
        self.vars["device_name"].set("Disconnected")
        self.vars["raw"].set("No input samples.")
        self.vars["neutral"].set("Neutral capture required.")
        self.vars["motion"].set("Waiting for input.")
        self.vars["values"].set("")

    def _preview(self):
        if self.live:
            return
        self.session, self.output = None, None
        if self.pad is None:
            return
        reason = device_problem(self.profile, self.pad, self.device)
        if reason:
            self.vars["motion"].set(reason)
            self.vars["values"].set("")
        else:
            self.output = core.PreviewDriver(joint_sweep=self.smooth_joint, timed_steps=True)
            self.session = core.Session(self.profile, self.output, repeat_while_held=not self.smooth_joint,
                                        joint_sweep=self.smooth_joint, selected_joint=self.chosen_joint())

    def chosen_joint(self):
        return (self.joint_choice.get() or None) if self.profile.get("layout") == "selected_joint" else None

    def pick_joint(self):
        joint = self.chosen_joint()
        if self.live:
            try:
                if self.profile["deadman"] is None:
                    if self.session.selected_joint == joint:
                        return
                    self.session.select_joint(joint)
                    self.pad = self.device.poll()
                    self.session.update(self.pad, focused=self.focused())
                else:
                    pad = self.device.poll()
                    if any(neutral_problem(self.profile, sample) for sample in (*pad.history, pad)):
                        raise ValueError("Release the controls before changing joints.")
                    self.session.select_joint(joint)
            except (OSError, RuntimeError, ValueError) as exc:
                self.disarm(f"Joint changed; jog disarmed. {exc}")
        elif self.job:
            self.disarm("Joint selection changed. Arm again.")
        else:
            self._preview()
        self._control_help(0)

    @property
    def continuous_joint(self):
        return self.stream_factory is not None and self.profile["frame"] == "joint" and self.joint_method.get() == "Continuous · ServoJ"

    @property
    def smooth_joint(self):
        return self.continuous_joint or bool(self.sweep_factory and self.profile["frame"] == "joint")

    def disarm(self, reason, restart=True):
        error = ""
        if self.job:
            try:
                self.job.cancel()
            except Exception as exc:
                error = str(exc)
            self.job = None
        session, output = self.session, self.output
        self.session = self.output = None
        self.live = False
        self.vars["mode"].set("INPUT PREVIEW")
        self.mode_label.configure(foreground=ACCENT)
        try:
            if session:
                session.cancel(reason)
        except Exception as exc:
            error = str(exc)
        finally:
            try:
                if output:
                    output.close()
            except Exception as exc:
                error = str(exc)
        if restart:
            self._preview()
        if error:
            self.msg(f"Stop unconfirmed. Use the physical stop and verify the arm. {error}")
        else:
            self.msg(reason)

    def _restore(self):
        pointer = self.profile_dir / ".selected"
        if pointer.exists():
            try:
                name = profile_name(pointer.read_text(encoding="utf-8"))
                self.profile = read_profile(self.profile_dir, name)
                self.selected = name
            except (OSError, ValueError) as exc:
                self.msg(f"Saved profile unavailable. Using Xbox defaults. {exc}")
        self.vars["profile_name"].set(self.selected)
        self._list_profiles()

    def _list_profiles(self):
        try:
            saved = [p.stem for p in self.profile_dir.glob("*.json") if
                     re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9 _-]{0,47}", p.stem)]
        except OSError:
            saved = []
        self.profiles.configure(values=sorted(set(["Xbox default", *saved]), key=str.casefold))

    def load(self):
        try:
            name = profile_name(self.vars["profile_name"].get())
            if name == "Xbox default" and not (self.profile_dir / (name + ".json")).exists():
                self.defaults()
                return
            profile = read_profile(self.profile_dir, name)
            atomic_text(self.profile_dir / ".selected", name)
        except (OSError, ValueError) as exc:
            self.msg(f"Could not load profile. {exc}")
            return
        self.profile, self.selected = profile, name
        self.joint_choice.set(0)
        self.changed(f"Loaded {name}.")
        self.dirty = False

    def save(self):
        try:
            name = profile_name(self.vars["profile_name"].get())
            profile = core.validate_profile(self.profile)
            atomic_text(self.profile_dir / (name + ".json"), json.dumps(profile, indent=2) + "\n")
            atomic_text(self.profile_dir / ".selected", name)
        except (OSError, ValueError) as exc:
            self.msg(f"Could not save profile. {exc}")
            return
        self.selected, self.dirty = name, False
        self.vars["profile_name"].set(name)
        self._list_profiles()
        self.msg(f"Saved {name}. It will open in preview next time.")

    def map_xbox(self):
        if self.device is None:
            self.msg("Connect your controller first.")
            return
        if self.live or self.job:
            self.msg("Disarm before mapping the controller.")
            return
        try:
            profile = self.device.xbox_profile()
        except (OSError, ValueError) as exc:
            self.msg(f"Xbox mapping unavailable. {exc}")
            return
        self.profile = profile
        self.vars["profile_name"].set("F310 DirectInput" if self.device.usb_id == ("046d", "c216") else "Xbox joint jog")
        self.changed("LB holds jog. RB switches banks. Left stick and right stick up/down jog. "
                     "D-pad changes speed. Verify in preview, capture neutral and save.")

    def defaults(self):
        self.profile = core.default_profile()
        self.vars["profile_name"].set("Xbox default")
        self.changed("Loaded Xbox defaults. Save to use them next time.")

    def map_f310(self, layout):
        if self.device is None or self.live or self.job:
            self.msg("Connect the F310 in input preview before choosing a layout.")
            return
        try:
            self.profile = self.device.f310_profile(layout)
        except (OSError, ValueError) as exc:
            self.msg(str(exc))
            return
        self.vars["profile_name"].set(reader.F310_PROFILES[layout])
        self.joint_choice.set(0)
        self.changed("Profile ready in preview. Capture neutral and test under Jog.")

    def changed(self, text, requires_calibration=True):
        self.learning = self.calibration = None
        if self.job or self.live:
            self.disarm("Settings changed. Live jog disarmed.", restart=False)
        self.dirty = True
        if requires_calibration:
            self.calibrated = False
            self.vars["neutral"].set("Neutral capture required.")
        self._render_profile()
        self._preview()
        try:
            core.validate_profile(self.profile)
        except ValueError as exc:
            text += " " + str(exc)
        self.msg(text)

    def _render_profile(self):
        p = self.profile
        self.syncing = True
        try:
            self.vars["frame"].set(p["frame"].title())
            layout = p.get("layout")
            self.frame_choice.configure(state="disabled" if layout else "readonly")
            if (self.sweep_factory or self.stream_factory) and p["frame"] == "joint":
                self.method_choice.grid()
            else:
                self.method_choice.grid_remove()
            if layout == "selected_joint":
                self.joint_picker.grid()
            else:
                self.joint_picker.grid_remove()
            labels = (("Direction triggers", "Jog stick") if layout == "selected_joint" and len(p["axes"]) == 2 else
                      ("Selected joint",) if layout == "selected_joint" else
                      ("Base X", "Base Y", "Base Z") if layout == "hand_xyz" else
                      ("Jog 1 / 4", "Jog 2 / 5", "Jog 3 / 6"))
            for key in ("bank", "j0", "j1", "j2"):
                show = p["bank"] is not None if key == "bank" else int(key[1]) < len(labels)
                for widget in self.binding_rows[key]:
                    if show:
                        widget.grid()
                    else:
                        widget.grid_remove()
            for widget in self.binding_rows["deadman"]:
                if p["deadman"] is None:
                    widget.grid_remove()
                else:
                    widget.grid()
            self.first_axis_button.state(["disabled"] if p["deadman"] is None else ["!disabled"])
            self.second_pair_button.state(["disabled"] if p["deadman"] is None else ["!disabled"])
            for i, label in enumerate(labels):
                self.binding_labels[f"j{i}"].configure(text=label)
            self.vars["deadzone"].set(f"{p['deadzone']:.2f}")
            self.vars["speed_mode"].set("Manual" if p["speed"]["mode"] == "manual" else "Mapped axis")
            self.slider.set(p["speed"]["percent"])
            self.slider.state(["!disabled"] if p["speed"]["mode"] == "manual" else ["disabled"])
            for k in ("deadman", "bank"):
                self.binding_vars[k].set(binding_text(p[k]))
            for i, item in enumerate(p["axes"]):
                self.binding_vars[f"j{i}"].set(binding_text(item))
            for k in ("up", "down"):
                self.binding_vars[k].set(binding_text(p["speed"].get(k)))
            self.binding_vars["axis"].set(binding_text({"axis": p["speed"]["axis"], "sign": p["speed"]["sign"]}))
            self.vars["speed_label"].set(f"{p['speed']['percent']:g}% of jog speed")
            self._control_help(0)
        finally:
            self.syncing = False

    def _control_help(self, bank):
        p = self.profile
        names = (("J1 / J2 / J3", "J4 / J5 / J6") if p["frame"] == "joint" else
                 ("X / Y / Z", "Rx / Ry / Rz"))
        if p.get("layout"):
            target = f"J{self.chosen_joint()}" if self.chosen_joint() else "Select a joint"
            if p["layout"] == "hand_xyz":
                target = "Base X / Y / Z"
            bindings = [
                f"{pad_button_name(self.device,b['button_pos'])} + / {pad_button_name(self.device,b['button_neg'])} −"
                if "button_pos" in b else binding_text(b) for b in p["axes"]
            ]
            if p["deadman"] is not None:
                bindings.insert(0, f"Hold {pad_button_name(self.device, p['deadman'])} first")
            value = "  ·  ".join([target, *bindings])
        else:
            value = f"{names[bank]}  ·  Hold B{p['deadman']} to jog. Switch bank with B{p['bank']} while released."
        if self.vars["controls"].get() != value:
            self.vars["controls"].set(value)

    def edit_setting(self, key, value):
        if self.profile.get(key) != value:
            self.profile[key] = value
            self.changed(f"{key.title()} updated.", requires_calibration=(key == "deadzone"))

    def change_speed_mode(self):
        self.profile["speed"]["mode"] = "manual" if self.vars["speed_mode"].get() == "Manual" else "axis"
        self.changed("Speed source updated.", requires_calibration=False)

    def slide(self, value):
        if self.syncing:
            return
        n = round(float(value))
        if n != self.profile["speed"]["percent"]:
            self.set_speed(n)

    def set_speed(self, value):
        rearm = self.live or self.job
        speed = self.profile["speed"]
        speed["mode"], speed["percent"] = "manual", value
        self.changed(f"Manual speed set to {value}%." + (" Arm again." if rearm else ""),
                     requires_calibration=False)

    def clear_step(self, key):
        self.profile["speed"][key] = None
        self.changed("Optional speed adjustment cleared.")

    def invert(self, key):
        item = self.profile["speed"] if key == "axis" else self.profile["axes"][int(key[1])]
        if "axis" in item:
            item["sign"] *= -1
        else:
            item["button_pos"], item["button_neg"] = item["button_neg"], item["button_pos"]
        self.changed("Direction inverted.")

    def learn(self, key, kind):
        if self.pad is None:
            self.msg("Connect a controller before learning an input.")
            return
        if any(self.pad.buttons):
            self.msg("Release all buttons, then select Learn.")
            return
        self.learning = {"key": key, "kind": kind, "origin": self.pad, "expires": time.monotonic() + 12,
                         "positive": None, "wait_release": False}
        self.msg({"axis": "Move the desired axis in its positive direction.",
                  "pair": "Press the button for positive jog.",
                  "step": "Press a button or move the D-pad in the desired direction.",
                  "button": "Press the desired button."}[kind])

    def _learn_sample(self, now):
        task, pad = self.learning, self.pad
        if now >= task["expires"]:
            self.learning = None
            self.msg("Learning timed out. Select Learn to try again.")
            return
        keys = [i for i, down in enumerate(pad.buttons) if down]
        if task["wait_release"]:
            if not keys:
                task["wait_release"] = False
                self.msg("Press the button for negative jog.")
            return
        moved = [(i, v - base) for i, (v, base) in enumerate(zip(pad.axes, task["origin"].axes))
                 if abs(v - base) >= .60]
        kind, key = task["kind"], task["key"]
        if len(keys) > 1 or (kind in ("axis", "step") and (len(moved) > 1 or (keys and moved))):
            self.learning = None
            self.msg("Several inputs moved. Release and repeat using one control.")
            return
        if kind == "button" and keys:
            self.profile[key] = keys[0]
        elif kind == "pair" and keys:
            if task["positive"] is None:
                task["positive"], task["wait_release"] = keys[0], True
                self.msg("Release the positive jog button.")
                return
            if keys[0] == task["positive"]:
                self.msg("Choose a different button for negative jog.")
                return
            self.profile["axes"][int(key[1])] = {"button_pos": task["positive"], "button_neg": keys[0]}
        elif kind == "axis" and moved and not keys:
            i, delta = moved[0]
            item = {"axis": i, "sign": 1 if delta > 0 else -1}
            if key == "axis":
                self.profile["speed"].update(item)
            else:
                self.profile["axes"][int(key[1])] = item
        elif kind == "step" and (keys or moved):
            self.profile["speed"][key] = ({"kind": "button", "index": keys[0], "sign": 1} if keys else
                                          {"kind": "hat", "index": moved[0][0], "sign": 1 if moved[0][1] > 0 else -1})
        else:
            return
        self.changed("Input learned. Test the mapping, then save the profile.")

    def begin_calibration(self):
        if self.live or self.job:
            return
        if not self.device:
            self.msg("Connect a controller first.")
            return
        try:
            self.pad = self.device.poll()
            self.last_poll = time.monotonic()
        except (OSError, ValueError) as exc:
            self.disconnect(f"Controller lost. {exc}")
            return
        reason = device_problem(self.profile, self.pad, self.device) or neutral_problem(self.profile, self.pad, True)
        if reason:
            self.msg(reason)
            return
        items = [b["axis"] for b in self.profile["axes"] if "axis" in b]
        self.calibration = (self.last_poll, tuple(self.pad.axes[i] for i in items))
        self.calibrated = False
        self.msg("Capturing neutral. Leave the jog inputs at rest.")

    def _calibrate_sample(self, now):
        started, initial = self.calibration
        bindings = [b for b in self.profile["axes"] if "axis" in b]
        samples = self.pad.history + (self.pad,)
        for sample in samples:
            reason = neutral_problem(self.profile, sample, True)
            if reason or any(abs(sample.axes[b["axis"]] - v) > .035 for b, v in zip(bindings, initial)):
                self.calibration = None
                self.msg(reason or "Jog input moved. Capture neutral again.")
                return
        if now - started >= .65:
            for b in bindings:
                b["center"] = round(self.pad.axes[b["axis"]], 5)
            self.calibrated = True
            self.vars["neutral"].set("Neutral verified for this connection.")
            self.changed("Neutral captured. Test the mapping under Jog.", requires_calibration=False)

    def gate_reason(self, now, neutral=True):
        if driver.PREVIEW_ONLY:
            return "Course preview only. No motion commands are sent."
        if self.tabs.index("current") != 2 or not self.focused():
            return "Keep the Jog tab active on the Pi."
        if self.pad is None:
            return "Connect a controller first."
        if self.profile.get("layout") == "selected_joint" and not self.chosen_joint():
            return "Select J1–J6 on the Jog tab."
        reason = device_problem(self.profile, self.pad, self.device)
        if reason:
            return reason
        if not self.calibrated:
            return "Release the controls for neutral capture."
        ok, detail, stamp = self.seat_data
        if not ok or now - stamp > 2.5:
            return detail if not ok else "Local desktop verification expired."
        if neutral:
            for sample in self.pad.history + (self.pad,):
                reason = neutral_problem(self.profile, sample)
                if reason:
                    return reason
        return ""

    def toggle_arm(self):
        now = time.monotonic()
        if self.live or self.job:
            self.disarm("Disarmed locally.")
            return
        try:
            if self.device:
                self.pad = self.device.poll()
            reason = self.gate_reason(now)
        except (OSError, ValueError) as exc:
            self.disconnect(f"Controller connection lost. {exc}")
            return
        if reason:
            self.msg(reason)
            return
        factory = self.sweep_factory if self.smooth_joint else None
        if self.continuous_joint:
            factory = self.stream_factory
        self.job = ReadinessJob(factory)
        self.msg("Checking the controller. Keep the gamepad neutral.")

    def _check_job(self, now):
        reason = self.gate_reason(now)
        if reason:
            self.disarm(f"Readiness cancelled. {reason}")
            return
        result = self.job.take()
        if result is None:
            return
        success, output, message = result
        self.job = None
        if not success:
            self.disarm(f"Controller check failed. {message}")
            return
        self.output = LocalOutput(self, output)
        try:
            self.session = core.Session(self.profile, self.output, repeat_while_held=not self.smooth_joint,
                                        joint_sweep=self.smooth_joint, selected_joint=self.chosen_joint())
            self.live = True
            self.vars["mode"].set("LIVE JOG ARMED")
            if self.continuous_joint:
                self.vars["mode"].set(output.mode_label)
            self.mode_label.configure(foreground=AMBER)
            self.msg("Armed. Use one jog input at a time." if self.profile["deadman"] is None
                     else "Armed locally. Hold enable, then select one jog direction.")
        except Exception as exc:
            self.disarm(f"Could not open jog session. {exc}")

    def _set_var(self, key, value):
        if self.vars[key].get() != value:
            self.vars[key].set(value)

    def _draw(self, now):
        self.disconnect_button.state(["!disabled"] if self.device else ["disabled"])
        reason = self.gate_reason(now, neutral=not self.live)
        self.arm_button.configure(text="Preview only" if driver.PREVIEW_ONLY else ("Disarm" if self.live or self.job else "Arm"))
        self.arm_button.state(["!disabled"] if self.live or self.job or not reason else ["disabled"])
        if self.pad is not None:
            nums = "   ".join(f"A{i} {v:+.2f}" for i, v in enumerate(self.pad.axes))
            buttons = ", ".join(pad_button_name(self.device,i) for i, d in enumerate(self.pad.buttons) if d)
            self._set_var("raw", f"Axes   {nums or 'None'}\nPressed   {buttons or 'None'}")
        if self.tabs.index("current") != 2:
            return
        if self.job:
            text = "Controller check in progress. Keep controls neutral."
        elif self.live:
            text = ("Center the stick or release the trigger to stop. Click J1–J6 to change joints."
                    if self.profile["deadman"] is None else "Armed. Release hold and center after every gesture.")
        else:
            text = reason or "Course preview only. No motion commands are sent."
        self._set_var("gate", text)
        if self.session:
            if self.profile["speed"]["mode"] == "manual" and self.profile["speed"]["percent"] != self.session.speed_percent:
                self.profile["speed"]["percent"] = self.session.speed_percent
                self.dirty = True
                self.syncing = True
                try:
                    self.slider.set(self.session.speed_percent)
                finally:
                    self.syncing = False
            self._set_var("speed_label", f"Limit {self.session.speed_percent:g}%   ·   Requested {self.session.requested_speed:.2f}%")
            self._control_help(self.session.bank)
            if self.live:
                detail = ("streaming joint position · speed follows stick" if self.continuous_joint else
                          "held to release or joint limit" if self.session.joint_sweep
                          else "maximum 1 mm translation or 0.5° rotation per step")
                self._set_var("values", f"Local controller output  ·  {detail}")
            else:
                frame = self.profile["frame"]
                labels = ("X", "Y", "Z", "Rx", "Ry", "Rz") if frame == "base" else tuple(f"J{i}" for i in range(1, 7))
                parts = [f"{label} {v:+g}{' mm' if frame == 'base' and i < 3 else '°'}" for i, (label, v)
                         in enumerate(zip(labels, self.output.positions[frame]))]
                self._set_var("values", "Preview offsets   " + "   ".join(parts))

    def tick(self):
        if self.closed:
            return
        try:
            now = time.monotonic()
            gap = now - self.last_poll > MAX_GAP
            self.last_poll = now
            if gap and (self.live or self.job):
                self.disarm("Input processing paused. Live jog disarmed.")
            if self.device:
                try:
                    self.pad = self.device.poll()
                except (OSError, ValueError) as exc:
                    self.disconnect(f"Controller lost. {exc}")
                if self.pad:
                    if self.learning:
                        self._learn_sample(now)
                    elif (not self.calibration and not self.calibrated and not self.job and not self.live
                          and self.tabs.index("current") == 2 and self.focused()
                          and not device_problem(self.profile, self.pad, self.device)
                          and not any(neutral_problem(self.profile, sample, True) for sample in (*self.pad.history, self.pad))):
                        self.begin_calibration()
                    elif self.calibration:
                        if gap:
                            self.calibration = None
                            self.msg("Input processing paused. Capture neutral again.")
                        else:
                            self._calibrate_sample(now)
            if self.job:
                self._check_job(now)
            if self.live:
                reason = self.gate_reason(now, neutral=False)
                if reason:
                    self.disarm(reason)
            if self.session and self.tabs.index("current") == 2 and self.focused():
                status = self.session.update(self.pad, now=now)
                self._set_var("motion", status)
                if self.session.phase == "closed":
                    if self.live:
                        self.disarm(status)
                    else:
                        self._preview()
            self._draw(now)
        except Exception as exc:
            self.disarm(f"Session ended. {exc}", restart=False)
        finally:
            if not self.closed:
                self.timer = self.root.after(POLL_MS, self.tick)

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.seat_stop.set()
        self.root.after_cancel(self.timer)
        try:
            self.disconnect("Window closed.")
        finally:
            self.root.destroy()


def main(sweep_factory=None, stream_factory=None):
    root = tk.Tk()
    desk = Desk(root, sweep_factory=sweep_factory, stream_factory=stream_factory)
    try:
        root.mainloop()
    finally:
        if not desk.closed:
            desk.close()


if __name__ == '__main__':
    from gamepad_sweep import JointSweep
    main(sweep_factory=JointSweep.from_commissioning)
