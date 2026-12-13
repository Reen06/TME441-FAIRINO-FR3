"""Dedicated FR3 jog adapter. No listener, enable, program, credential or mode API."""
from dataclasses import dataclass
import array
import fcntl
import http.client
from math import isfinite
import termios
import json
import os
from pathlib import Path
import socket
import stat
import struct
import threading
import time
import xmlrpc.client

try:
    from .core import JogInputReleased, increment, number, polarity, valid_gamepad_speed
    from .jog_geometry import jog_progress, jog_tolerance
    from .queue_recovery import clear_owned_queue, joint_speeds_at_rest
    from .traffic_writer import emit, observed_call
except ImportError:
    from core import JogInputReleased, increment, number, polarity, valid_gamepad_speed
    from jog_geometry import jog_progress, jog_tolerance
    from queue_recovery import clear_owned_queue, joint_speeds_at_rest
    from traffic_writer import emit, observed_call


# The course copy retains the lab driver for inspection and fake-controller tests.
# It has no commissioned controller address, identity file or live launcher.
PREVIEW_ONLY = True
ADDRESS = '192.0.2.2'
IDENTITY = ('FR3-V1-001(V6.0)', 'v3.9.7', 'V3.9.33-QX')
CONFIG = Path('/etc/tme441-fr3/gamepad.json')
FRAME_SIZE = 1236
IO_TIMEOUT = .12
UI_TIMEOUT = .15
STROKE_TIMEOUT = 3.
REST_TIME = .08
DEFAULT_JOG_ACCELERATION = 5.0  # FAIRINO StartJOG acceleration percentage
GAMEPAD_JOG_ACCELERATION = 100.0


class DeadlineConnection(http.client.HTTPConnection):
    def __init__(self, host, transport):
        super().__init__(host, timeout=transport.timeout_s)
        self.transport = transport

    def connect(self):
        super().connect()
        with self.transport.guard:
            if self.transport.expired:
                self.close()
                raise TimeoutError('Controller connection timed out')
            # HTTP/1.0 can detach HTTPConnection.sock as soon as headers arrive.
            # Retain the actual socket until the body has been consumed.
            self.transport.active_socket = self.sock


class SingleRequestTransport(xmlrpc.client.Transport):
    """Send once; a fixed wall-clock deadline also covers trickling reply bodies."""
    def __init__(self, *, timeout_s=IO_TIMEOUT):
        super().__init__()
        if type(timeout_s) not in (int, float) or not 0 < timeout_s <= IO_TIMEOUT:
            raise ValueError('Invalid local controller RPC deadline')
        self.timeout_s = timeout_s
        self.guard = threading.Lock()
        self.active_socket = None
        self.expired = False

    def _expire(self):
        with self.guard:
            self.expired = True
            if self.active_socket:
                try:
                    self.active_socket.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass

    def request(self, host, handler, request_body, verbose=False):
        end = time.monotonic() + self.timeout_s
        deadline = threading.Timer(self.timeout_s, self._expire)
        deadline.daemon = True
        deadline.start()
        try:
            result = self.single_request(host, handler, request_body, verbose)
            if time.monotonic() >= end:
                raise TimeoutError('Controller acknowledgement timed out')
            return result
        finally:
            deadline.cancel()
            deadline.join()
            with self.guard:
                self.active_socket = None

    def make_connection(self, host):
        connection = DeadlineConnection(host, self)
        self._connection = (host, connection)
        return connection


class Controller:
    client = 'gamepad'

    def __init__(self):
        self.stream = None
        self.next_observed_feedback = 0.

    def _valid_jog_request(self, args, before_send):
        if len(args) != 6 or not callable(before_send):
            return False
        ref, axis, direction, speed, accel, distance = args
        return (type(ref) is int and ref in (0, 2) and type(axis) is int and 1 <= axis <= 6
                and type(direction) is int and direction in (0, 1) and valid_gamepad_speed(speed)
                and number(accel, GAMEPAD_JOG_ACCELERATION, GAMEPAD_JOG_ACCELERATION)
                and number(distance, .001, increment('joint' if ref == 0 else 'base', axis)))

    def rpc(self, method, *args, before_send=None):
        if method == 'StartJOG' and not self._valid_jog_request(args, before_send):
            raise ValueError('Jog exceeds the commissioned input range')
        def send():
            if before_send is not None:
                before_send()
            return self._rpc(method, *args)
        return observed_call(self.client, method, args, send)

    def clear_motion_queue(self, *, before_send=None):
        with xmlrpc.client.ServerProxy('http://' + ADDRESS + ':20003', transport=SingleRequestTransport()) as rpc:
            def send():
                if before_send is not None:
                    before_send()
                return rpc.MotionQueueClear()
            return observed_call(self.client, 'MotionQueueClear', (), send)

    def _rpc(self, method, *args):
        with xmlrpc.client.ServerProxy('http://' + ADDRESS + ':20003', transport=SingleRequestTransport()) as rpc:
            if method == 'GetSoftwareVersion':
                return rpc.GetSoftwareVersion()
            if method == 'StartJOG':
                return rpc.StartJOG(*args)
            if method == 'StopJOG':
                return rpc.StopJOG(*args)
            raise ValueError('Unsupported controller call')

    def connect(self):
        self.stream = socket.create_connection((ADDRESS, 20004), IO_TIMEOUT)

    def feedback(self):
        unread = array.array('i', [0])
        fcntl.ioctl(self.stream, termios.FIONREAD, unread, True)
        if unread[0] > 2 * FRAME_SIZE:
            raise RuntimeError('Controller feedback backlog. Reopen the session')
        data = bytearray()
        end = time.monotonic() + IO_TIMEOUT
        while len(data) < FRAME_SIZE:
            remaining = end - time.monotonic()
            if remaining <= 0:
                raise TimeoutError('Timed out waiting for controller telemetry')
            self.stream.settimeout(remaining)
            partial = self.stream.recv(FRAME_SIZE - len(data))
            if not partial:
                raise ConnectionError('Controller telemetry disconnected')
            data.extend(partial)
        sample = Feedback.decode(data)
        now = time.monotonic()
        if self.client and now >= self.next_observed_feedback:
            self.next_observed_feedback = now + 1
            emit(self.client, 'Feedback', 'response', {
                'joints_deg': [round(n, 3) for n in sample.joints], 'frame': sample.count,
                'mode': sample.mode, 'program': sample.program, 'main_fault': sample.main,
                'sub_fault': sample.sub, 'motion_done': sample.done})
        return sample

    def close(self):
        if self.stream:
            self.stream.close()
            self.stream = None


@dataclass(frozen=True)
class Feedback:
    count: int
    program: int
    state: int
    main: int
    sub: int
    mode: int
    estop: int
    done: int
    queue: int
    collision: int
    si0: int
    si1: int
    joints: tuple = ()
    tcp: tuple = ()
    drives_enabled: int | None = None
    joint_velocity_deg_s: tuple = ()
    joint_acceleration_deg_s2: tuple = ()

    @classmethod
    def decode(cls, packet):
        # Verified v3.9.7 legacy 20004 layout, little endian packed. These fields
        # precede the extended axis section, whose layout differs in CNDE.
        if (len(packet) != FRAME_SIZE or packet[:2] != b'ZZ'
                or int.from_bytes(packet[3:5], 'little') != FRAME_SIZE - 7
                or sum(packet[:-2]) & 65535 != int.from_bytes(packet[-2:], 'little')):
            raise ValueError('Unrecognized or corrupt FR3 feedback frame')
        fields = struct.unpack_from('<BBiiB', packet, 5)
        estop, done, _, queue, collision, _, si0, si1 = struct.unpack_from('<BiBiBiBB', packet, 549)
        joints, tcp = struct.unpack_from('<6d', packet, 16), struct.unpack_from('<6d', packet, 64)
        if not all(isfinite(v) for v in joints + tcp):
            raise ValueError('Invalid measured FR3 pose')
        # Legacy fixed 1236-byte state, not the configurable CNDE structure.
        drives = struct.unpack_from('<i', packet, 771)[0]
        # v3.9.7 RobotStatePkg.actual_qd follows six joint, six TCP and six flange angles/coordinates.
        velocities, accelerations = struct.unpack_from('<6d', packet, 160), struct.unpack_from('<6d', packet, 208)
        return cls(packet[2], *fields, estop, done, queue, collision, si0, si1,
                   joints, tcp, drives, velocities, accelerations)

    def check_stops(self):
        if self.estop or self.si0 or self.si1 or self.collision or self.main or self.sub:
            active = [f'{name}={value}' for name, value in (
                ('E-stop', self.estop), ('protective input 0', self.si0), ('protective input 1', self.si1),
                ('collision', self.collision), ('main fault', self.main), ('subfault', self.sub)) if value]
            raise RuntimeError('Controller stop or fault. ' + ', '.join(active))

    def check(self, idle, *, owned_jog=False):
        self.check_stops()
        program_ok = self.program == 1 or (owned_jog and not idle and self.program == 2)
        if not program_ok or self.mode != 1:
            if (self.program, self.state, self.mode) == (2, 2, 1):
                raise RuntimeError('Manual mode is active. The FR3 reports both motion and program status '
                                   'as running (2). This firmware gives the same reading during a manual jog.')
            requirements = []
            if self.program != 1:
                requirements.append('a stopped native program')
            if self.mode != 1:
                requirements.append('Manual mode')
            program = {1: 'stopped', 2: 'running', 3: 'paused'}.get(self.program, 'unknown')
            mode = {0: 'automatic', 1: 'manual'}.get(self.mode, 'unknown')
            raise RuntimeError(f"Jog requires {' and '.join(requirements)}. "
                               f'Controller reports program {program} ({self.program}), mode {mode} ({self.mode}).')
        if self.state not in (1, 2) or self.done not in (0, 1) or self.queue != 0:
            raise RuntimeError(f'Controller motion unavailable. Motion state {self.state}, '
                               f'motion done {self.done}, queue length {self.queue}.')
        if idle and (self.state != 1 or self.done != 1):
            raise RuntimeError(f'Controller must be stationary. Motion state {self.state}, motion done {self.done}.')
        if self.drives_enabled != 1:
            raise RuntimeError('Enable the drives on the FAIRINO controller')

    def diagnostic_fields(self):
        return {name: getattr(self, name) for name in (
            'count', 'program', 'mode', 'state', 'done', 'queue', 'drives_enabled',
            'estop', 'si0', 'si1', 'collision', 'main', 'sub')}


def _write_feedback_diagnostic(record):
    # A local nonblocking syslog datagram. Logging cannot hold up a stop or
    # fail the runner when the journal is unavailable or its socket is full.
    try:
        payload = json.dumps(record, allow_nan=False, separators=(',', ':'))
        message = f'<12>aethr-fr3-hold[{os.getpid()}]: {payload}'.encode()
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM | socket.SOCK_NONBLOCK) as writer:
            writer.sendto(message, '/dev/log')
    except (OSError, ValueError, TypeError):
        pass


def _load_identity():
    if PREVIEW_ONLY:
        raise PermissionError("The course copy only supports gamepad preview")
    for parent in (CONFIG.parent.parent, CONFIG.parent):
        info = parent.lstat()
        if not stat.S_ISDIR(info.st_mode) or info.st_uid != 0 or info.st_mode & 0o022:
            raise PermissionError('Controller identity directory must be administrator-managed')
    fd = os.open(CONFIG, os.O_RDONLY | os.O_CLOEXEC | os.O_NOFOLLOW)
    with os.fdopen(fd, 'rb') as source:
        info = os.fstat(source.fileno())
        if not stat.S_ISREG(info.st_mode) or info.st_uid != 0 or info.st_mode & 0o022 or info.st_size > 2048:
            raise PermissionError('Controller identity must be administrator-managed')
        expected = dict(version=1, controller=ADDRESS, model=IDENTITY[0], firmware=IDENTITY[1],
                        controller_firmware=IDENTITY[2])
        contents = json.load(source)
        if contents != expected or type(contents.get('version')) is not int:
            raise ValueError('Installed identity does not match this approved FR3 adapter')


def _local_lease():
    # Binding an abstract local socket provides one kernel-released owner on the Pi.
    # Nothing listens on it and no network address or filesystem endpoint is created.
    lease = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    try:
        lease.bind('\0aethr.fr3.gamepad.jog.v1')
    except OSError as e:
        lease.close()
        raise RuntimeError('Another gamepad session owns this FR3') from e
    return lease


def _accepted(result, label):
    if type(result) is not int or result != 0:
        raise RuntimeError(f'{label} rejected by controller ({result!r})')


class FairinoDriver:
    jog_acceleration = GAMEPAD_JOG_ACCELERATION

    def __init__(self, controller, lease_factory=_local_lease, clock=time.monotonic):
        self.controller = controller
        self.acquire = lease_factory
        self.clock = clock
        self.lock = threading.RLock()
        # Wire writes are serialized, but the feedback reader never waits for an RPC.
        self.writes = threading.Lock()
        self.closing = threading.Event()
        self.thread = None
        self.lease = None
        self.armed = False
        self.closed = False
        self.fault = None
        self.feedback = None
        self.last_feedback = self.last_ui = self.started = 0.
        self.pending = None
        self.request_speed = 1.0
        self.idle_after = None
        self.acknowledged = None
        self.stroke = None
        self.stop_waiting = False
        self._rejected_feedback = None
        self.reader_finished = threading.Event()
        self.queue_recovery_mode = None
        self.stop_acknowledged = False
        self.origin_pose = self.rest_joints = None
        self.peak_progress = 0.
        self.settled_at = None
        self.settle_joints = None

    @classmethod
    def from_commissioning(cls):
        _load_identity()
        return cls(Controller())

    def _identify(self):
        reply = self.controller.rpc('GetSoftwareVersion')
        if not isinstance(reply, (list, tuple)) or len(reply) != 4 or type(reply[0]) is not int or tuple(reply) != (0, *IDENTITY):
            raise RuntimeError('Controller or firmware differs from the installed FR3 identity')

    def _ready(self):
        first = self.controller.feedback()
        first.check(True)
        first_at = self.clock()
        second = self.controller.feedback()
        second.check(True)
        if not 1 <= (second.count - first.count) % 256 <= 5 or not 0 <= self.clock() - first_at <= .06:
            raise RuntimeError('Controller telemetry is not advancing')
        if any(abs(a-b) > jog_tolerance('joint', 1) for a,b in zip(first.joints, second.joints, strict=True)):
            raise RuntimeError('Starting joint position is changing')
        self.rest_joints = tuple(second.joints)
        return second

    def preflight(self):
        if self.armed or self.closed:
            raise RuntimeError('Readiness check needs a fresh session')
        self._identify()
        self.controller.connect()
        try:
            self._ready()
        finally:
            self.controller.close()
        return ['FR3 identity and firmware verified', 'Manual mode, program stopped and robot idle',
                'Emergency and protective stops clear; no collision, fault or queued movement']

    def arm(self, confirmed=False):
        if confirmed is not True or self.closed or self.lease or self.fault:
            raise RuntimeError('Confirm exclusive local control, physical safeguards and clearance first')
        self.lease = self.acquire()
        try:
            self._identify()
            self.controller.connect()
            self.feedback = self._ready()
            self.last_feedback = self.last_ui = self.clock()
            self.armed = True
            self.thread = threading.Thread(target=self._watch, daemon=True, name='FR3-jog-supervisor')
            self.thread.start()
        except BaseException:
            self.close()
            raise

    def _watch(self):
        failure = None
        try:
            while not self.closing.is_set():
                sample = self.controller.feedback()
                received = self.clock()
                with self.lock:
                    if self.closing.is_set():
                        break
                    try:
                        self._observe(sample, received)
                    except Exception:
                        self.armed = False
                        raise
        except Exception as e:
            with self.lock:
                if not self.closing.is_set():
                    self.armed = False
                    self.fault = failure = str(e) or 'Controller feedback unavailable'
        finally:
            self.reader_finished.set()
        if failure:
            self._trip(failure)

    def _check_frame_timing(self, sample, received):
        # The passive stream is ~100 Hz. Reject backwards, duplicated, stale
        # and excessively skipped frames, including while Start/Stop awaits ACK.
        if (not 0 <= received - self.last_feedback <= .06
                or not 1 <= (sample.count - self.feedback.count) % 256 <= 5):
            raise RuntimeError('Controller feedback stalled or skipped')
        if received - self.last_ui > UI_TIMEOUT:
            raise RuntimeError('Local gamepad heartbeat expired')

    def _observe(self, sample, received):
        self._check_frame_timing(sample, received)
        owned = self.pending is not None or self.stop_waiting or self.idle_after is not None
        try:
            if owned:
                self._note_queue(sample, 1)
            sample.check(idle=not owned, owned_jog=owned and self.origin_pose is not None)
            if owned:
                self._observe_jog(sample, received)
            elif self.rest_joints is not None and any(abs(a - b) > jog_tolerance('joint', 1)
                    for a,b in zip(self.rest_joints, sample.joints, strict=True)):
                raise RuntimeError('Joint position changed without a local jog')
        except RuntimeError as e:
            self._rejected_feedback = self._feedback_diagnostic(sample, received, str(e))
            raise
        self.feedback, self.last_feedback = sample, received

    def _observe_jog(self, sample, received):
        frame, axis, direction, _ = self.stroke
        measured = sample.joints if frame == 'joint' else sample.tcp
        progress = jog_progress(frame, axis, direction, self.stroke_distance, self.origin_pose, measured,
                                travel_limit=self._jog_limit(frame, axis, direction))
        tol = jog_tolerance(frame, axis)
        if progress < self.peak_progress - tol:
            raise RuntimeError('Jog reversed direction during the requested increment')
        self.peak_progress = max(self.peak_progress, progress)
        standby = sample.program == 1 and sample.state == 1 and sample.done == 1 and joint_speeds_at_rest(sample)
        if self.pending is not None:
            if self.stroke_distance > increment(frame, axis) or self.request_speed < 1:
                self._check_leg_progress(progress, received)
            elif received - self.started > STROKE_TIMEOUT:
                raise RuntimeError('Jog target or standstill unconfirmed. Review the measured position.')
            # A brief done flag, or zero travel on a short command, cannot finish a jog.
            target_reached = progress >= min(self.stroke_distance / 2, .005) and abs(progress - self.stroke_distance) <= tol
            standby = standby and self.acknowledged is not None and target_reached
        else:
            standby = standby and self.idle_after is not None
            if self.idle_after is not None and received - self.idle_after > .6:
                raise RuntimeError('Controller has not confirmed a stop')
        if not standby:
            self.settled_at = None
        elif self.settled_at is None or any(abs(a-b) > jog_tolerance('joint',1)
                for a,b in zip(sample.joints, self.settle_joints, strict=True)):
            self.settled_at = received
            self.settle_joints = tuple(sample.joints)
        elif received - self.settled_at >= REST_TIME:
            self.pending = self.idle_after = self.origin_pose = None
            self.rest_joints = tuple(sample.joints)

    def _feedback_diagnostic(self, rejected, received, reason):
        if self.stop_waiting:
            phase = 'awaiting_stop_ack'
        elif self.idle_after is not None:
            phase = 'awaiting_standstill'
        elif self.pending is not None:
            phase = 'awaiting_start_ack' if self.acknowledged is None else 'jog_acknowledged'
        else:
            phase = 'idle'
        record = {
            'event': 'feedback_rejected', 'client': getattr(self.controller, 'client', None),
            'phase': phase, 'reason': reason, 'received_monotonic_s': received,
            'stop_rpc': 'none_after_rejection',
            'frame_interval_ms': round((received - self.last_feedback) * 1000, 3),
            'ui_age_ms': round((received - self.last_ui) * 1000, 3),
            'previous': self.feedback.diagnostic_fields(), 'rejected': rejected.diagnostic_fields(),
        }
        if self.stroke and phase != 'idle':
            frame, axis, direction, _ = self.stroke
            record['jog'] = {
                'frame': frame, 'reference': 0 if frame == 'joint' else 2, 'axis': axis,
                'direction': direction, 'distance': self.stroke_distance,
                'unit': 'mm' if frame == 'base' and axis <= 3 else 'deg',
                'since_start_ms': round((received - self.started) * 1000, 3),
                'since_start_ack_ms': None if self.acknowledged is None else
                                      round((received - self.acknowledged) * 1000, 3),
            }
        return record

    def _report_rejected_feedback(self):
        with self.lock:
            record, self._rejected_feedback = self._rejected_feedback, None
            if record is None:
                return
            record['final_fault'] = self.fault
            if 'jog' in record:
                record['start_ack_observed'] = self.acknowledged is not None
        _write_feedback_diagnostic(record)

    def _check(self):
        if self.fault or not self.armed or self.closed:
            raise RuntimeError(self.fault or 'Gamepad session is disarmed')
        now = self.clock()
        if now - self.last_ui > UI_TIMEOUT or now - self.last_feedback > .06:
            raise RuntimeError('Controller or local input is stale')

    def heartbeat(self):
        try:
            with self.lock:
                self._check()
                self.last_ui = self.clock()
        except RuntimeError as e:
            self._trip(str(e))
            raise

    def _valid_jog_speed(self, frame, speed):
        return valid_gamepad_speed(speed)

    def _jog_limit(self, frame, axis, direction, origin=None):
        return increment(frame, axis)

    def _begin_progress_watch(self, started):
        self.progress_mark = 0.
        self.progress_at = started

    def _check_leg_progress(self, progress, received):
        # Long legs can take minutes at a low override. Check measured advance
        # across many frames; stationary jitter must not refresh the deadline.
        if received - self.progress_at > STROKE_TIMEOUT:
            raise RuntimeError('Joint target or standstill unconfirmed; no measured progress for three seconds.')
        if progress >= self.progress_mark + .005:
            self.progress_mark = progress
            self.progress_at = received

    def start(self, frame, axis, direction, speed, *, distance=None):
        return self._start_jog(frame, axis, direction, speed, distance, None)

    def _start_jog(self, frame, axis, direction, speed, distance, target_deg):
        if frame not in ('joint', 'base') or type(axis) is not int or not 1 <= axis <= 6 or not polarity(direction) or not self._valid_jog_speed(frame, speed):
            raise ValueError('Jog exceeds the commissioned input range')
        limit = self._jog_limit(frame, axis, direction)
        distance = increment(frame, axis) if distance is None else distance
        if not number(distance, 0.001, limit):
            raise ValueError('Distance exceeds the finite jog increment')
        if target_deg is not None and (frame != 'joint' or not number(target_deg, -360., 360.)):
            raise ValueError('Expected a reviewed joint endpoint in degrees')
        ref = 0 if frame == 'joint' else 2
        try:
            def before_send():
                with self.lock:
                    self._check()
                    if self.pending is not None or self.idle_after is not None or self.stop_waiting:
                        raise RuntimeError('Wait for confirmation of the previous jog stop')
                    self.feedback.check(True)
                    values = self.feedback.joints if frame == 'joint' else self.feedback.tcp
                    travel = distance
                    if target_deg is not None:
                        travel = direction * (target_deg - values[axis - 1])
                        if (abs(travel - distance) > jog_tolerance(frame, axis)
                                or travel < .001
                                or (distance <= increment(frame, axis) and travel > increment(frame, axis) + 1e-9)):
                            raise RuntimeError('Measured starting joint changed. Review the target again.')
                    if travel > self._jog_limit(frame, axis, direction, values):
                        raise RuntimeError('Requested jog exceeds the controller joint limits from the measured start.')
                    self.stroke = (frame, axis, direction, values[axis - 1])
                    self.origin_pose = tuple(values)
                    self.request_speed = float(speed)
                    self.stroke_distance = travel
                    self.pending, self.started = ref, self.clock()
                    self._begin_progress_watch(self.started)
                    self.acknowledged = None
                    self.settled_at, self.peak_progress = None, 0.
                    self.stop_acknowledged = False
                    return travel
            with self.writes:
                # The wire order differs from the public SDK wrapper signature.
                result = self.controller.rpc('StartJOG', ref, axis, int(direction > 0),
                                             float(speed), self.jog_acceleration, float(distance), before_send=before_send)
                with self.lock:
                    if type(result) is int and result != 0:
                        # A definite rejection never grants us ownership of a jog.
                        self.pending = self.origin_pose = self.queue_recovery_mode = None
                        raise RuntimeError(f'Jog rejected by controller ({result})')
                    _accepted(result, 'Jog')
                    self.acknowledged = self.clock()
                    if self.fault:
                        raise RuntimeError(self.fault)
        except JogInputReleased:
            # Raised only by the local authorization check before ownership/dispatch.
            raise
        except Exception as e:
            self._trip(str(e))
            raise RuntimeError(self.fault) from e

    def _trip(self, reason):
        with self.lock:
            if not self.fault:
                self.fault = reason
            self.armed = False
            self.closing.set()
        try:
            self.stop()
        except Exception:
            pass  # stop() records its separate outcome in self.fault.
        finally:
            self._report_rejected_feedback()

    def stop(self):
        # A watchdog racing a Start waits for the one bounded start request to
        # finish, then examines its outcome. A definite rejection owns no motion.
        with self.writes:
            try:
                self._stop_jog()
            finally:
                self._recover_queue()

    def _stop_jog(self):
        with self.lock:
            if self.pending is None:
                return
            ref, self.pending = self.pending, None
            self.stop_waiting = True
        acknowledged = False
        try:
            _accepted(self.controller.rpc('StopJOG', ref + 1), 'Stop')
            acknowledged = True
        except Exception as e:
            with self.lock:
                self.fault = f'Stop unconfirmed ({e}). Use the physical stop'
                self.armed = False
                self.closing.set()
            raise RuntimeError(self.fault) from e
        finally:
            with self.lock:
                self.stop_waiting = False
                self.idle_after = self.clock()
                self.settled_at = None
                self.stop_acknowledged = acknowledged
                if self._rejected_feedback is not None:
                    self._rejected_feedback['stop_rpc'] = 'acknowledged' if acknowledged else 'unconfirmed'

    def _note_queue(self, sample, mode):
        sample.check_stops()
        if (sample.queue > 0 and self.lease is not None and sample.mode == mode
                and sample.program in (1, 2) and sample.state in (1, 2) and sample.drives_enabled == 1):
            self.queue_recovery_mode = mode

    def _recover_queue(self):
        with self.lock:
            mode, self.queue_recovery_mode = self.queue_recovery_mode, None
            queue_seen = mode is not None
            # A closing GUI stops the normal reader. Finish the post-StopJOG
            # barrier here, even if the queue appeared only after its last frame.
            if not queue_seen and not (self.closing.is_set() and self.stop_acknowledged
                                       and self.idle_after is not None and self.lease is not None):
                return
            if mode is None:
                mode = 1
            self.idle_after = None
            self.armed = False
            self.closing.set()
            reason = self.fault or ('Unexpected queue during local motion' if queue_seen else 'Local jog stopped')
        try:
            if not self.stop_acknowledged:
                raise RuntimeError('Stop not acknowledged')
            if not self.reader_finished.wait(IO_TIMEOUT + .15):
                raise RuntimeError('Original feedback reader did not finish')
            outcome = clear_owned_queue(self.controller, mode)
            detail = 'Controller queue cleared' if outcome == 'cleared' else 'Controller queue already empty'
            if queue_seen or outcome == 'cleared':
                self.fault = f'{reason}. {detail}. Standstill confirmed. Review before restarting.'
        except Exception as error:
            self.fault = f'{reason}. Queue clearance unconfirmed ({error}). Check the controller and physical stop.'
        if self._rejected_feedback is not None:
            self._rejected_feedback['queue_outcome'] = self.fault or 'Queue empty and standstill confirmed'

    def complete(self):
        with self.lock:
            self._check()
            return self.pending is None and self.idle_after is None and not self.stop_waiting

    def close(self):
        try:
            with self.lock:
                self.closed = True
                self.armed = False
                self.closing.set()
            self.stop()
        finally:
            self._report_rejected_feedback()
            if self.thread and self.thread is not threading.current_thread():
                self.thread.join(timeout=.25)
            self.controller.close()
            if self.lease:
                self.lease.close()
                self.lease = None
