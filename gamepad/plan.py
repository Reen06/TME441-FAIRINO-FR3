"""Reviewed FR3 waypoints and single-joint, endpoint-to-endpoint execution."""

from dataclasses import dataclass
import json
import math
import time
from urllib.parse import parse_qsl, urlsplit
import xmlrpc.client

from driver import Controller, FairinoDriver, IDENTITY, SingleRequestTransport, ADDRESS, DEFAULT_JOG_ACCELERATION
from traffic_writer import completed_leg, observed_call

SCHEMA = {"version": 1, "robot": "fairino-fr3-v6", "frame": "fr3_base", "unit": "rad"}
TOLERANCE = 0.06  # joint degrees, measured at rest
UNGUARDED_JOINT_DEG = 0.5  # previously qualified single command without the port watchdog
MAX_DISCONNECT_MS = 100
DEFAULT_JOINT_SPEEDS = (1.0,) * 6
TARGET_METHODS = ("auto", "wave", "manual", "servoj")


def valid_joint_speed(value):
    return type(value) in (int, float) and 1 <= value <= 100


def validate_joint_speeds(values):
    """Return reviewed FAIRINO velocity percentages in J1–J6 order."""
    if (not isinstance(values, (list, tuple)) or len(values) != 6
            or not all(valid_joint_speed(v) for v in values)):
        raise ValueError("Set all six joint speeds between 1% and 100%.")
    return tuple(map(float, values))


def validate_manual_acceleration(value):
    if type(value) not in (int, float) or not 1 <= value <= 100:
        raise ValueError("Manual jog acceleration must be between 1% and 100%.")
    return float(value)


@dataclass(frozen=True)
class Waypoint:
    name: str
    degrees: tuple
    joint_speed_pct: tuple = DEFAULT_JOINT_SPEEDS
    manual_accel_pct: float = DEFAULT_JOG_ACCELERATION


def parse_handoff(uri):
    if type(uri) is not str or len(uri) > 32768:
        raise ValueError("Plan is too large")
    u = urlsplit(uri)
    if (u.scheme, u.netloc, u.path, u.fragment) != ("aethr-fr3-plan", "", "open", ""):
        raise ValueError("Unknown plan link")
    fields = parse_qsl(
        u.query, keep_blank_values=True, strict_parsing=True, max_num_fields=2
    )
    params = dict(fields)
    if len(params) != len(fields) or set(params) not in ({"data"}, {"data", "method"}):
        raise ValueError("Invalid plan link fields")
    method = params.get("method", "wave")
    if method not in TARGET_METHODS:
        raise ValueError("Unrecognized target control method")
    return parse_data(json.loads(params["data"])), method


def parse_uri(uri):
    """Read just the waypoints from a current or legacy Station link."""
    return parse_handoff(uri)[0]


def parse_rehearsal(uri):
    from motion_profile import validate_profile

    if type(uri) is not str or len(uri) > 512:
        raise ValueError("Invalid policy rehearsal link")
    u = urlsplit(uri)
    fields = parse_qsl(u.query, keep_blank_values=True, strict_parsing=True, max_num_fields=1)
    if ((u.scheme, u.netloc, u.path, u.fragment) != ("aethr-fr3-plan", "", "rehearse", "")
            or len(fields) != 1 or fields[0][0] != "data"):
        raise ValueError("Invalid policy rehearsal link")
    profile = json.loads(fields[0][1])
    validate_profile(profile)
    return profile


def parse_data(data):
    if not isinstance(data, dict) or type(data.get("version")) is not int:
        raise ValueError("Expected a versioned FR3 V6 joint plan")
    version = data["version"]
    fields = set(SCHEMA) | {"waypoints"}
    if version in (2, 3):
        fields.add("joint_speed_pct")
    if version == 3:
        fields.add("manual_accel_pct")
    if (version not in (1, 2, 3) or set(data) != fields
            or any(data[k] != v for k, v in SCHEMA.items() if k != "version")):
        raise ValueError("Expected an FR3 V6 joint plan in base-frame radians")
    speeds = validate_joint_speeds(data.get("joint_speed_pct", DEFAULT_JOINT_SPEEDS))
    acceleration = validate_manual_acceleration(data.get("manual_accel_pct", DEFAULT_JOG_ACCELERATION))
    raw = data["waypoints"]
    if not isinstance(raw, list) or not 1 <= len(raw) <= 32:
        raise ValueError("A plan must contain 1–32 positions")
    points = []
    for item in raw:
        if not isinstance(item, dict) or set(item) != {"name", "position_rad"}:
            raise ValueError("Invalid waypoint fields")
        name, q = item["name"], item["position_rad"]
        if (
            not isinstance(name, str)
            or not 1 <= len(name.strip()) <= 48
            or not name.isprintable()
        ):
            raise ValueError("Each waypoint needs a printable name up to 48 characters")
        if (
            not isinstance(q, list)
            or len(q) != 6
            or any(
                type(v) not in (int, float) or not -2 * math.pi <= v <= 2 * math.pi
                for v in q
            )
        ):
            raise ValueError("Expected six finite joint positions in radians")
        points.append(Waypoint(name.strip(), tuple(math.degrees(v) for v in q), speeds, acceleration))
    return tuple(points)


def parse_file(data):
    return parse_file_handoff(data)[0]


def parse_file_handoff(data):
    """Projects can carry an explicit target method; legacy point files use the current selection."""
    if isinstance(data, dict) and data.get("format") == "aethr.fr3-workcell-project":
        required = {
            "format",
            "version",
            "mode",
            "name",
            "robot",
            "frame",
            "unit",
            "target_rad",
            "waypoints",
        }
        if (
            not required.issubset(data)
            or type(data["version"]) is not int
            or data["mode"] not in ("simple", "waypoint")
            or not isinstance(data["name"], str)
        ):
            raise ValueError("Choose a saved Simple move or Waypoint project")
        points = (
            data["waypoints"]
            if data["mode"] == "waypoint"
            else [{"name": "Target", "position_rad": data["target_rad"]}]
        )
        plan = {**{k: data[k] for k in SCHEMA}, "waypoints": points}
        for setting in ("joint_speed_pct", "manual_accel_pct"):
            if setting in data:
                plan[setting] = data[setting]
        method = None
        if data["version"] == 4:
            from motion_profile import validate_profile

            method = data.get("target_method")
            if method not in TARGET_METHODS:
                raise ValueError("Choose a supported target control method")
            validate_profile(data.get("policy_profile"))
            plan["version"] = 3  # Joint plan fields retain the v3 units and layout.
        elif "target_method" in data or "policy_profile" in data:
            raise ValueError("Motion method settings require a version 4 project")
        return parse_data(plan), method
    return parse_data(data), None


class PlanJogDriver(FairinoDriver):
    """Joint-only velocity settings for the reviewed Pi plan runner."""

    def _valid_jog_speed(self, frame, speed):
        return frame == "joint" and valid_joint_speed(speed)

    def _jog_limit(self, frame, axis, direction, origin=None):
        return self.controller.joint_travel(axis, direction, origin)

    def start(self, frame, axis, direction, speed, *, distance=None, target_deg=None):
        return self._start_jog(frame, axis, direction, speed, distance, target_deg)

    def _observe(self, sample, received):
        # The local pointer is sampled independently of the XML-RPC worker.
        # Read it here too while an in-flight request is waiting for a reply.
        self.controller.authorize()
        self.last_ui = received
        super()._observe(sample, received)

    @property
    def jog_acceleration(self):
        return self.controller.manual_acceleration


class PlanController(Controller):
    client = "waypoints"
    valid_speed = staticmethod(valid_joint_speed)

    def require_disconnect_stop(self, distance=None):
        """Always check for servo sessions; finite jogs have a qualified short-stroke exception."""
        if distance is not None:
            if type(distance) not in (int, float) or not math.isfinite(distance) or distance < 0:
                raise ValueError("Invalid joint travel for disconnect-stop verification.")
            if distance <= UNGUARDED_JOINT_DEG + 1e-9:
                return
        try:
            with xmlrpc.client.ServerProxy(
                "http://" + ADDRESS + ":20003", transport=SingleRequestTransport()
            ) as rpc:
                raw = rpc.GetRobotStopOnComDisc([3])
        except (OSError, xmlrpc.client.Error) as exc:
            raise RuntimeError("Cannot verify FAIRINO's port 20004 disconnect stop.") from exc
        if (not isinstance(raw, (list, tuple)) or len(raw) != 3
                or any(type(v) is not int for v in raw) or tuple(raw[:2]) != (0, 1)
                or not 0 <= raw[2] <= MAX_DISCONNECT_MS):
            raise RuntimeError("Long joint moves require FAIRINO's port 20004 disconnect stop "
                               "to be enabled with a detection delay of 100 ms or less.")

    def __init__(self, authorize=None, *, manual_acceleration=DEFAULT_JOG_ACCELERATION):
        super().__init__()
        self.authorize = authorize
        self.manual_acceleration = validate_manual_acceleration(manual_acceleration)
        self._bounds = None

    def joint_travel(self, axis, direction, origin=None):
        if self._bounds is None:
            # The original short-stroke range remains valid for legacy callers.
            return UNGUARDED_JOINT_DEG
        low, high = self._bounds[axis - 1]
        if origin is None:
            return high - low
        if any(not lo <= value <= hi for value, (lo, hi) in zip(origin, self._bounds, strict=True)):
            raise RuntimeError("Measured starting pose is outside controller joint limits")
        return high - origin[axis - 1] if direction > 0 else origin[axis - 1] - low

    def _valid_jog_request(self, args, before_send):
        if len(args) != 6:
            return False
        ref, axis, direction, speed, accel, distance = args
        return (self.authorize is not None and callable(before_send)
                and type(ref) is int and ref == 0 and type(axis) is int and 1 <= axis <= 6
                and type(direction) is int and direction in (0, 1) and self.valid_speed(speed)
                and type(accel) in (int, float) and accel == self.manual_acceleration
                and type(distance) in (int, float) and 0.001 <= distance <= self.joint_travel(axis, direction))

    def _authorize_jog_speed(self, requested):
        self.authorize()
        return requested

    def rpc(self, method, *args, before_send=None):
        if method in ("StartJOG", "StopJOG") and self.authorize is None:
            raise RuntimeError("This controller connection is observation-only")
        if method == "StartJOG":
            self.authorize()
            if self._valid_jog_request(args, before_send):
                self.require_disconnect_stop(args[-1])
                args = (*args[:3], self._authorize_jog_speed(args[3]), *args[4:])
                # A jog uses relative travel. Resolve the reviewed absolute end
                # against the last stationary frame after the disconnect check.
                travel = before_send()
                if travel is not None:
                    if (type(travel) not in (int, float) or abs(travel - args[-1]) > TOLERANCE
                            or (args[-1] <= UNGUARDED_JOINT_DEG + 1e-9 and travel > UNGUARDED_JOINT_DEG + 1e-9)):
                        raise ValueError("Measured jog no longer matches the reviewed travel.")
                    args = (*args[:-1], travel)
                if not self._valid_jog_request(args, before_send):
                    raise ValueError("Invalid measured travel to reviewed joint target")
                return observed_call(self.client, method, args, lambda: self._rpc(method, *args))
        if before_send is not None:
            return super().rpc(method, *args, before_send=before_send)
        return super().rpc(method, *args)

    def clear_motion_queue(self, *, before_send=None):
        if self.authorize is None:
            raise RuntimeError("This controller connection is observation-only")
        return super().clear_motion_queue(before_send=before_send)

    def limits(self):
        # The v3.9.7 raw result is success code followed by min/max pairs, in degrees.
        self._bounds = None
        with xmlrpc.client.ServerProxy(
            "http://" + ADDRESS + ":20003", transport=SingleRequestTransport()
        ) as rpc:
            raw = rpc.GetJointSoftLimitDeg(1)
        if (
            not isinstance(raw, (tuple, list))
            or len(raw) != 13
            or type(raw[0]) is not int
            or raw[0] != 0
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in raw[1:])
        ):
            raise ValueError("Controller joint limits unavailable")
        bounds = list(zip(raw[1::2], raw[2::2]))
        if any(not -360 <= a < b <= 360 for a, b in bounds):
            raise ValueError("Controller joint limits unrecognized")
        self._bounds = tuple(bounds)
        return bounds


def validate_limits(points, bounds):
    for point in points:
        for index, (v, (lo, hi)) in enumerate(
            zip(point.degrees, bounds, strict=True), 1
        ):
            if not lo <= v <= hi:
                raise ValueError(
                    f"{point.name} exceeds J{index} controller limits ({lo:g}° to {hi:g}°)"
                )


def reason(sample, leased=False, check_sample=None):
    if sample.state == 4:
        return "Hand guiding active. End drag teaching before local motion."
    if sample.drives_enabled != 1:
        return "Drives disabled or unconfirmed"
    try:
        if check_sample is None:
            sample.check(True)
        else:
            check_sample(sample, idle=True)
    except RuntimeError as error:
        return str(error)
    if leased:
        return "Another local control session holds the arm"
    return ""


def verify_controller_identity(controller):
    response = controller.rpc("GetSoftwareVersion")
    if (not isinstance(response, (list, tuple)) or not response
            or type(response[0]) is not int or tuple(response) != (0, *IDENTITY)):
        raise ValueError("Unrecognized controller identity")


def measured_status(controller, leased=False, *, check_sample=None):
    verify_controller_identity(controller)
    limits = controller.limits()
    controller.connect()
    try:
        first, last = controller.feedback(), controller.feedback()
    finally:
        controller.close()
    if not 1 <= (last.count - first.count) % 256 <= 5:
        raise ValueError("Controller frames are not advancing")
    state = reason(last, leased, check_sample)
    if not state and reason(first, check_sample=check_sample):
        state = "Controller status is changing"
    return {
        "mode": {0: "automatic", 1: "manual"}.get(last.mode, "unknown"),
        "program": {1: "stopped", 2: "running", 3: "paused"}.get(
            last.program, "unknown"
        ),
        "drives_enabled": last.drives_enabled == 1,
        "ready": not state,
        "fresh": True,
        "reason": state or "Drives enabled, stationary and stops clear",
        "limits_deg": limits,
        "joints_deg": list(last.joints),
    }


class Sequence:
    """Send each joint its reviewed endpoint once and verify arrival before continuing."""

    def __init__(self, points, origin, *, method=None, clock=time.monotonic, global_speed_pct=None):
        self.points = points
        self.index = 0
        self.rest = tuple(origin)
        self.pending = None
        self.failed = False
        self.method = method
        self.clock = clock
        self.timing_context = {}
        if global_speed_pct is not None:
            self.timing_context["global_speed_pct"] = global_speed_pct
        if method == "manual" and points and points[0].manual_accel_pct != DEFAULT_JOG_ACCELERATION:
            self.timing_context["accel_pct"] = points[0].manual_accel_pct

    def tick(self, driver):
        if self.failed:
            raise RuntimeError("Interrupted plan needs a new review")
        try:
            return self._tick(driver)
        except Exception:
            self.failed = True
            raise

    def _tick(self, driver):
        driver.heartbeat()
        timing = None
        command = None
        with driver.lock:
            sample = driver.feedback
            if sample.drives_enabled != 1:
                raise RuntimeError("Drives disabled or unconfirmed")
            measured = sample.joints
            if self.pending:
                axis, origin, step, started = self.pending
                expected = origin[axis] + step
                # An unexpected movement or a reversal invalidates the route.
                for i, (start, current) in enumerate(zip(origin, measured)):
                    lo, hi = sorted((start, expected if i == axis else start))
                    if not lo - TOLERANCE <= current <= hi + TOLERANCE:
                        raise RuntimeError(f"Unexpected measured movement of J{i + 1}")
                if not driver.complete():
                    return False
                if abs(measured[axis] - expected) > TOLERANCE:
                    raise RuntimeError(
                        f"J{axis + 1} did not reach its reviewed target"
                    )
                self.pending = None
                self.rest = tuple(measured)
                if self.method is not None:
                    timing = (self.method, axis + 1, 1 if step > 0 else -1,
                              self.points[self.index].joint_speed_pct[axis], abs(step),
                              (self.clock() - started) * 1000)
            if max(abs(a - b) for a, b in zip(measured, self.rest)) > TOLERANCE:
                raise RuntimeError("Measured start changed. Review the plan again")
            while self.index < len(self.points):
                target = self.points[self.index].degrees
                for i, (current, desired) in enumerate(zip(measured, target)):
                    gap = desired - current
                    if abs(gap) <= TOLERANCE:
                        continue
                    command = (i + 1, 1 if gap > 0 else -1, abs(gap), desired)
                    break
                else:
                    self.index += 1
                    continue
                break
        # This is observation only. Publish after releasing the driver's feedback lock.
        if timing is not None:
            completed_leg(*timing, **self.timing_context)
        if command is None:
            return True
        axis, sign, distance, desired = command
        speed = self.points[self.index].joint_speed_pct[axis - 1]
        started = self.clock()
        driver.start("joint", axis, sign, speed, distance=distance, target_deg=desired)
        self.pending = (axis - 1, tuple(measured), sign * distance, started)
        return False
