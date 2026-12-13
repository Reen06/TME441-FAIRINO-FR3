"""Check a measured FR3 joint or base-frame TCP pose against one finite jog."""

from math import atan2, copysign, cos, degrees, hypot, isfinite, radians, sin

if __package__:
    from .core import increment, number, polarity
else:
    from core import increment, number, polarity

ANGLE_TOLERANCE_DEG = 0.06
POSITION_TOLERANCE_MM = 0.10


def jog_tolerance(frame, axis):
    return (
        POSITION_TOLERANCE_MM if frame == "base" and axis <= 3 else ANGLE_TOLERANCE_DEG
    )


def _quaternion(rpy_deg):
    # FAIRINO feedback is fixed-axis X/Y/Z roll, pitch, yaw: Rz * Ry * Rx.
    roll, pitch, yaw = (radians(angle) / 2 for angle in rpy_deg)
    cr, cp, cy = cos(roll), cos(pitch), cos(yaw)
    sr, sp, sy = sin(roll), sin(pitch), sin(yaw)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def _base_rotation(origin, measured):
    # q_current * conjugate(q_start) expresses the relative rotation in the
    # base frame, including when the Euler representation changes branches.
    a, x, y, z = _quaternion(origin)
    b, u, v, w = _quaternion(measured)
    scalar = b * a + u * x + v * y + w * z
    vector = (
        -b * x + u * a - v * z + w * y,
        -b * y + u * z + v * a - w * x,
        -b * z - u * y + v * x + w * a,
    )
    length = hypot(*vector)
    if length == 0:
        return (0.0, 0.0, 0.0)
    angle = degrees(2 * atan2(length, abs(scalar)))
    scale = copysign(angle / length, scalar)
    return tuple(value * scale for value in vector)


def jog_progress(frame, axis, direction, distance, origin, measured, *, travel_limit=None):
    """Return progress (mm or degrees) along the requested direction, or fail closed."""
    if (
        frame not in ("joint", "base")
        or type(axis) is not int
        or not 1 <= axis <= 6
        or not polarity(direction)
        or not number(distance, 0.001, increment(frame, axis) if travel_limit is None else travel_limit)
    ):
        raise ValueError("Invalid bounded jog")
    for pose in (origin, measured):
        if len(pose) != 6 or not all(
            type(v) in (int, float) and isfinite(v) for v in pose
        ):
            raise RuntimeError("Invalid measured pose during jog")
    index = axis - 1
    delta = [b - a for a, b in zip(origin, measured)]
    if frame == "base":
        delta[3:] = _base_rotation(origin[3:], measured[3:])
        travel_error = hypot(*(v for i, v in enumerate(delta[:3]) if i != index))
        turn_error = hypot(*(v for i, v in enumerate(delta[3:], 3) if i != index))
        if travel_error > POSITION_TOLERANCE_MM or turn_error > ANGLE_TOLERANCE_DEG:
            raise RuntimeError(
                f"TCP moved off the commanded base axis "
                f"({travel_error:.3f} mm, {turn_error:.3f}°)"
            )
    else:
        for i, value in enumerate(delta):
            if i != index and abs(value) > ANGLE_TOLERANCE_DEG:
                raise RuntimeError(f"Uncommanded movement of J{i + 1} ({value:.3f}°)")
    progress = direction * delta[index]
    tolerance = jog_tolerance(frame, axis)
    if not -tolerance <= progress <= distance + tolerance:
        unit = "mm" if frame == "base" and axis <= 3 else "°"
        raise RuntimeError(
            f"Jog moved outside its commanded range ({progress:.3f} of {distance:g} {unit})"
        )
    return progress
