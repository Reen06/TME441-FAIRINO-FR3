"""Best-effort observation from a local FR3 client. Never waits for a reader."""
import json
import socket
import time
import uuid

INGEST = '\0aethr.fr3.traffic.ingest.v1'


def emit(client, method, direction, fields, call_id=None):
    if client not in ('gamepad', 'waypoints'):
        return
    try:
        packet = json.dumps({'source': client, 'method': method, 'direction': direction,
                             'fields': fields, 'call_id': call_id}, allow_nan=False).encode()
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM | socket.SOCK_NONBLOCK) as writer:
            writer.sendto(packet, INGEST)
    except (OSError, TypeError, ValueError):
        # A disabled or overloaded monitor cannot change a control request.
        pass


def _completed(event, method, axis, direction, speed, distance, cycle_ms, global_speed_pct, accel_pct):
    fields = {
        'method':method, 'axis':axis, 'direction':direction, 'speed_pct':speed,
        'distance_deg':distance, 'cycle_ms':round(cycle_ms, 3),
    }
    if global_speed_pct is not None:
        fields['global_speed_pct'] = global_speed_pct
    if accel_pct is not None:
        fields['accel_pct'] = accel_pct
    emit('waypoints', event, 'response', fields)


def completed_leg(method, axis, direction, speed, distance, cycle_ms, *, global_speed_pct=None, accel_pct=None):
    """Time from dispatch to verified standstill for one whole reviewed joint movement."""
    _completed('LegComplete', method, axis, direction, speed, distance, cycle_ms, global_speed_pct, accel_pct)


def completed_step(method, axis, direction, speed, distance, cycle_ms, *, global_speed_pct=None, accel_pct=None):
    """Report one increment from a runner using a subdivided route."""
    _completed('StepComplete', method, axis, direction, speed, distance, cycle_ms, global_speed_pct, accel_pct)


def observed_call(client, method, args, send):
    if client not in ('gamepad', 'waypoints'):
        return send()
    call = uuid.uuid4().hex
    fields = {}
    if method == 'StartJOG' and len(args) == 6:
        fields = dict(zip(('reference', 'axis', 'direction_bit', 'speed_percent', 'accel_percent', 'max_step'), args))
        fields['step_unit'] = 'mm' if args[0] == 2 and args[1] <= 3 else 'deg'
    elif method == 'StopJOG' and len(args) == 1:
        fields['reference'] = args[0]
    elif method == 'MoveJ' and len(args) == 11:
        fields = {'target_joints_deg': args[0], 'speed_percent': args[4], 'blend_ms': args[8]}
    elif method == 'GetForwardKin' and len(args) == 1:
        fields['target_joints_deg'] = args[0]
    emit(client, method, 'request', fields, call)
    start = time.monotonic()
    try:
        reply = send()
    except Exception as error:
        emit(client, method, 'error', {'error_type': type(error).__name__}, call)
        raise
    code = reply[0] if isinstance(reply, (list, tuple)) and reply else reply
    emit(client, method, 'response', {'controller_code': code if type(code) is int else None,
                                      'elapsed_ms': round((time.monotonic() - start) * 1000, 2)}, call)
    return reply
