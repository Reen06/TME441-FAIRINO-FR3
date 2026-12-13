"""Verify standstill and discard residual commands after stopping our own motion."""

import time
from math import isfinite


REST_SPEED_DEG_S = .2


def joint_speeds_at_rest(sample):
    """Use native actual_qd whenever the feedback provider exposes it."""
    speeds = getattr(sample, "joint_velocity_deg_s", ())
    return not speeds or (len(speeds) == 6 and all(abs(v) <= REST_SPEED_DEG_S for v in speeds))


def _frames(controller, mode, deadline):
    # The caller has joined the normal reader. Reopening discards any samples
    # buffered before the stop or clear acknowledgement. feedback() checks the
    # firmware-specific frame length and checksum and bounds its socket reads.
    controller.close()
    controller.connect()
    previous_count = previous_at = None
    while time.monotonic() < deadline:
        sample = controller.feedback()
        now = time.monotonic()
        if now >= deadline:
            break
        if previous_count is not None and (
            not 1 <= (sample.count - previous_count) % 256 <= 5
            or not 0 <= now - previous_at <= 0.06
        ):
            raise RuntimeError("Stop feedback stalled or skipped")
        if sample.mode != mode:
            raise RuntimeError("Controller mode changed during the stop")
        sample.check_stops()
        if sample.program not in (1, 2) or sample.state not in (1, 2):
            raise RuntimeError(
                f"Unexpected program or motion state ({sample.program}, {sample.state})"
            )
        if (
            type(sample.queue) is not int
            or sample.queue < 0
            or sample.done not in (0, 1)
        ):
            raise RuntimeError("Unrecognized queue or motion-done feedback")
        if len(sample.joints) != 6 or not all(isfinite(j) for j in sample.joints):
            raise RuntimeError("Invalid joint position while confirming stop")
        previous_count, previous_at = sample.count, now
        yield sample, now
    raise RuntimeError("Timed out waiting for confirmed standstill and an empty queue")


def clear_owned_queue(controller, mode, *, stationary_only=False, authorize_before_clear=None):
    """Called under the local lease after a stop ACK or explicit local selection.

    Returns 'cleared' or 'already_empty'. On failure the caller must disarm.
    The final feedback connection is left open for the caller to close.
    """
    if type(mode) is not int or mode not in (0, 1):
        raise ValueError("Expected a commissioned controller mode")
    if stationary_only and not callable(authorize_before_clear):
        raise ValueError("Operator confirmation required for a stationary queue clear")
    deadline = time.monotonic() + 0.9
    frames = _frames(controller, mode, deadline)
    previous_queue = previous_rest = empty_since = None
    initial_rest = None
    cleared = False
    while True:
        sample, now = next(frames)
        if stationary_only:
            if sample.program != 1 or sample.state != 1 or not joint_speeds_at_rest(sample):
                raise RuntimeError("Queue clear requires a stopped program and stationary arm")
            if initial_rest is None:
                initial_rest = now, sample.joints
            if max(abs(a - b) for a, b in zip(initial_rest[1], sample.joints)) > 0.06:
                raise RuntimeError("The arm moved during the queue check")
        if previous_queue is not None and sample.queue > previous_queue:
            raise RuntimeError("New queued motion appeared after stop")
        previous_queue = sample.queue
        if sample.state != 1 or sample.program != 1 or not joint_speeds_at_rest(sample):
            if previous_rest is not None or cleared:
                raise RuntimeError("Program or motion restarted while confirming stop")
            # Give our stopped increment time to decelerate. No clear is sent
            # while the controller reports motion or an executing program.
            continue
        stable_pair = (
            previous_rest is not None
            and max(abs(a - b) for a, b in zip(previous_rest, sample.joints)) <= 0.06
        )
        previous_rest = sample.joints
        if stable_pair and sample.queue > 0 and not cleared:
            if stationary_only and now - initial_rest[0] < 0.1:
                continue
            # Two advancing, stationary frames and a stopped program. done can
            # still be zero while residual commands are blocking completion.
            try:
                code = (controller.clear_motion_queue(before_send=authorize_before_clear)
                        if stationary_only else controller.clear_motion_queue())
            except PermissionError:
                raise
            except Exception as error:
                raise RuntimeError(
                    f"Queue clear acknowledgement unavailable ({error}); check the controller"
                ) from error
            if type(code) is not int or code != 0:
                raise RuntimeError(f"Queue clear was not acknowledged (reply {code!r})")
            cleared = True
            previous_rest = empty_since = None
            frames = _frames(controller, mode, deadline)
            continue
        if sample.queue or sample.done != 1:
            empty_since = None
        elif (
            empty_since is None
            or max(abs(a - b) for a, b in zip(empty_since[1], sample.joints)) > 0.06
        ):
            empty_since = now, sample.joints
        elif now - empty_since[0] >= 0.08:
            return "cleared" if cleared else "already_empty"
