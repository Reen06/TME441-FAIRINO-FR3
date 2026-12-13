"""Bounded local history of messages handed to or accepted from the ROS transport."""
from collections import deque
from datetime import datetime, timezone
from threading import Lock

JOINT_TOPIC = '/fr3/joint_states'
OBSERVATION_TOPIC = '/fr3/station/observations'
RECEIPT_TOPIC = '/fr3/edge/receipt'
TOPICS = {
    JOINT_TOPIC: 'sensor_msgs/msg/JointState',
    OBSERVATION_TOPIC: 'std_msgs/msg/String',
    RECEIPT_TOPIC: 'std_msgs/msg/String',
}


class Traffic:
    limit = 12

    def __init__(self, role, clock):
        self.role = role
        self.clock = clock
        self.lock = Lock()
        self.history = {topic: deque(maxlen=self.limit) for topic in TOPICS}
        self.count = dict.fromkeys(TOPICS, 0)

    def record(self, topic, fields):
        # Callers supply a newly constructed projection of the actual ROS message.
        # No field from signed policy envelopes or arbitrary ROS traffic is copied.
        with self.lock:
            self.count[topic] += 1
            self.history[topic].append((self.clock(), {
                'id': self.count[topic],
                'time': datetime.now(timezone.utc).isoformat(timespec='milliseconds'),
                'fields': fields,
            }))

    def joints(self, message):
        stamp = message.header.stamp
        self.record(JOINT_TOPIC, {
            'header': {'stamp': {'sec': stamp.sec, 'nanosec': stamp.nanosec},
                       'frame_id': message.header.frame_id},
            'name': list(message.name), 'position': list(message.position),
            'velocity': list(message.velocity), 'effort': list(message.effort),
        })

    def observation(self, message, valid_metric):
        # Incoming observations have already passed the station's schema validator.
        fields = {key: message[key] for key in (
            'schema', 'session', 'sequence', 'received_at', 'joint_names', 'position_rad',
            'frame', 'age_s', 'robot_error_codes', 'query_duration_ms', 'metrics_at',
        ) if key in message}
        if type(message.get('fresh')) is bool:
            fields['fresh'] = message['fresh']
        fields['metrics'] = {key: values for key, values in message.get('metrics', {}).items()
                             if valid_metric(key, values)}
        self.record(OBSERVATION_TOPIC, fields)

    def receipt(self, message):
        fields = {key: message[key] for key in ('schema', 'source_session', 'source_sequence')}
        self.record(RECEIPT_TOPIC, fields)

    def read(self, topic):
        if topic not in TOPICS:
            return None
        with self.lock:
            series = self.history[topic]
            available = self.role == 'pi' or topic != JOINT_TOPIC
            published = (self.role == 'pi') == (topic != RECEIPT_TOPIC)
            duration = series[-1][0] - series[0][0] if len(series) > 1 else 0
            return {
                'topic': topic, 'type': TOPICS[topic], 'role': self.role,
                'direction': ('published' if published else 'received') if available else None,
                'limit': self.limit, 'total': self.count[topic],
                'age_s': max(0, self.clock() - series[-1][0]) if series else None,
                'rate_hz': round((len(series) - 1) / duration, 2) if duration else None,
                'samples': [sample for _, sample in series],
            }
