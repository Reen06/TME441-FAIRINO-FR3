#!/usr/bin/env python3
"""Local FR3 observation/ROS bridge. There is deliberately no actuation API."""
import ipaddress
import policy
import ros_messages
import copy
from datetime import datetime, timezone
import json
import math
import threading
import time
import uuid
import xmlrpc.client

SCHEMA = 'aethr.fr3.observation.v1'
JOINTS = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
GETTERS = frozenset({'GetSoftwareVersion', 'GetActualJointPosDegree', 'GetRobotErrorCode'})


METRICS = {
    'speed_deg_s': ('GetActualJointSpeedsDegree', (1,), 6),
    'torque_nm': ('GetJointTorques', (1,), 6),
    'tcp_mm_deg': ('GetActualTCPPose', (1,), 6),
    'tool_id': ('GetActualTCPNum', (1,), 1),
    'workpiece_id': ('GetActualWObjNum', (1,), 1),
    'motion_done': ('GetRobotMotionDone', (), 1),
}


def valid_metric(key, values):
    if key not in METRICS or not isinstance(values, (list, tuple)) or len(values) != METRICS[key][2]:
        return False
    if key == 'motion_done':
        return type(values[0]) is int and values[0] in (0, 1)
    if key in ('tool_id', 'workpiece_id'):
        return type(values[0]) is int and values[0] >= 0
    return all(type(v) in (int, float) and math.isfinite(v) for v in values)


class TimeoutTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 1.0
        return connection


class ReadOnlyRobot:
    def __init__(self, address):
        # Hardware address is installation configuration, never a request field.
        # Startup configuration only. The ROS data path cannot set the endpoint.
        ip = ipaddress.IPv4Address(address)
        if not any(ip in ipaddress.ip_network(block) for block in
                   ('192.168.0.0/16', '172.16.0.0/12', '10.0.0.0/8')):
            raise ValueError('Expected a private lab address')
        self.url = f'http://{address}:20003'

    def read(self, method, *args):
        if method not in GETTERS:
            raise ValueError('Only reviewed status getters are available')
        with xmlrpc.client.ServerProxy(self.url, transport=TimeoutTransport()) as proxy:
            result = getattr(proxy, method)(*args)
        if not isinstance(result, (list, tuple)) or not result or result[0] != 0:
            raise ValueError('Controller rejected status query')
        return result[1:]


def joint_radians(values):
    if len(values) != 6 or any(isinstance(v, bool) or not isinstance(v, (int, float))
                               or not math.isfinite(v) for v in values):
        raise ValueError('Expected six finite measured joint angles')
    return [math.radians(v) for v in values]


class State:
    def __init__(self, role, clock=time.monotonic, key=None, replay=False):
        self.clock = clock
        self.traffic = ros_messages.Traffic(role, clock)
        self.lock = threading.Lock()
        self.runtime = policy.PolicyRuntime(key, clock)
        self.remote_policy = None
        self.policy_report_seq = 0
        self.last_policy_report = None
        self.selection = None
        self.selection_deadline = 0
        self.discovery = None
        self.discovery_at = None
        self.last_metrics = None
        self.session = str(uuid.uuid4())
        self.last_robot = None
        self.last_edge = None
        self.pending = {}
        self.source_session = None
        self.source_sequence = 0
        self.value = {'schema': SCHEMA, 'role': role, 'mode': 'REPLAY' if replay else 'LIVE_READ_ONLY',
                      'session': self.session, 'sequence': 0, 'connected': False,
                      'joint_names': JOINTS, 'position_rad': None,
                      'frame': 'fr3_base', 'timestamp_source': 'pi_receive_time',
                      'controller_version': None, 'robot_error_codes': None,
                      'robot_message': 'Waiting for controller', 'edge': {},
                      'actuation_enabled': False, 'aethr_required': False,
                      'models_loaded': [], 'station_version': '0.6.0', 'metrics': {}}

    def measured(self, position, error_codes, duration_ms, sample_age_s=0.0, received_at=None):
        with self.lock:
            # Time spent reading other fields must not make old joints look new.
            self.last_robot = self.clock() - sample_age_s
            self.value.update(connected=True, position_rad=position,
                              robot_error_codes=error_codes, robot_message='Receiving measured joints',
                              received_at=received_at or datetime.now(timezone.utc).isoformat(),
                              query_duration_ms=round(duration_ms, 2))

    def failed(self):
        with self.lock:
            self.value.update(connected=False, robot_message='Controller unavailable; retaining last reading')

    def snapshot(self, local_timing=False):
        with self.lock:
            result = copy.deepcopy(self.value)
            now = self.clock()
            age = None if self.last_robot is None else max(0, now - self.last_robot)
            result['age_s'] = age
            if local_timing and result['role'] == 'pi':
                result['joint_sample_mono_s'] = self.last_robot
            result['metrics_age_s'] = None if self.last_metrics is None else max(0, now-self.last_metrics)
            result['policy_catalog'] = policy.CATALOG
            result['policy'] = copy.deepcopy(self.remote_policy if result['role']=='pi' else self.runtime.status())
            result['policy_verified'] = result['role'] == 'jetson' or (self.last_policy_report is not None and now-self.last_policy_report <= 3)
            runtime = result.get('policy')
            result['models_loaded'] = [runtime['model_hash']] if result['policy_verified'] and runtime and runtime.get('model_hash') else []
            result['policy_pending'] = self.selection is not None and now < self.selection_deadline
            result['fresh'] = bool(result['connected'] and age is not None and age <= 3)
            result['edge']['online'] = self.last_edge is not None and now - self.last_edge <= 3
            return result

    def discover(self, node):
        # Use named endpoints reported by DDS. Count-only middleware cannot
        # identify owners, and shared node names cannot identify instances.
        def full_name(name, namespace):
            if (not name or not namespace.startswith('/') or '/' in name or
                    name == '_CREATED_BY_BARE_DDS_APP_'):
                return None
            result = namespace.rstrip('/') + '/' + name
            return result if len(result) <= 256 else None

        def endpoints(topic, get_info, count_only):
            try:
                infos = get_info(topic)
                counts = {}
                for info in infos:
                    owner = full_name(info.node_name, info.node_namespace)
                    if owner:
                        key = (owner, info.topic_type[:256])
                        counts[key] = counts.get(key, 0) + 1
                entries = [{'node': owner, 'type': typ, 'count': count}
                           for (owner, typ), count in sorted(counts.items())[:64]]
                return len(infos), entries, len(counts) > 64
            except Exception:
                # A topic can disappear during discovery; keep the other topics.
                try:
                    return int(count_only(topic)), [], False
                except Exception:
                    return None, [], False

        try:
            instances = {}
            for name, namespace in node.get_node_names_and_namespaces():
                owner = full_name(name, namespace)
                if owner:
                    instances[owner] = instances.get(owner, 0) + 1
            discovered_topics = sorted(node.get_topic_names_and_types())
            names = set(instances)
            topics = []
            truncated = len(discovered_topics) > 64
            for name, types in discovered_topics[:64]:
                if len(name) > 256:
                    truncated = True
                    continue
                pubs, sources, pub_limit = endpoints(
                    name, node.get_publishers_info_by_topic, node.count_publishers)
                subs, sinks, sub_limit = endpoints(
                    name, node.get_subscriptions_info_by_topic, node.count_subscribers)
                names.update(endpoint['node'] for endpoint in sources + sinks)
                topics.append({'name': name, 'types': sorted(types)[:8],
                               'publishers': pubs, 'subscribers': subs,
                               'sources': sources, 'sinks': sinks})
                truncated |= pub_limit or sub_limit or len(types) > 8
            visible = sorted(names)[:64]
            allowed = set(visible)
            for topic in topics:
                for direction in ('sources', 'sinks'):
                    topic[direction] = [e for e in topic[direction] if e['node'] in allowed]
            graph = {'nodes': visible, 'topics': topics,
                     'node_instances': {n: instances[n] for n in visible if n in instances},
                     'endpoint_only': sorted(allowed - set(instances)),
                     'truncated': truncated or len(names) > 64}
        except Exception:
            # Age the previous graph if the middleware temporarily disappears.
            return
        with self.lock:
            self.discovery = graph
            self.discovery_at = self.clock()

    def topology(self):
        with self.lock:
            if self.discovery is None:
                return None
            return {**self.discovery, 'age_s': max(0, self.clock() - self.discovery_at)}

    def observation(self):
        with self.lock:
            self.value['sequence'] += 1
            sequence = self.value['sequence']
            self.pending[sequence] = self.clock()
            self.pending = {k: v for k, v in self.pending.items() if sequence - k < 16}
        data = self.snapshot()
        with self.lock:
            if self.selection and self.clock() < self.selection_deadline:
                data['policy_command'] = self.selection
        return data

    def select_policy(self, active, epoch, revision, model=None, action=None):
        with self.lock:
            now = self.clock()
            status = self.remote_policy
            if (self.value['role'] != 'pi' or not self.runtime.key or not status
                    or self.last_policy_report is None or now-self.last_policy_report > 3
                    or epoch != status['epoch'] or revision != status['revision']
                    or (self.selection is not None and now < self.selection_deadline)):
                return False
            self.selection = policy.signed(self.runtime.key, 'selection', {
                'session': self.session, 'epoch': epoch, 'revision': revision,
                'ticket': status['ticket'], 'active': active, 'model': model, 'action': action})
            self.selection_deadline = now+3
            return True

    def receipt(self, payload):
        if (not isinstance(payload, dict) or payload.get('schema') != 'aethr.fr3.edge-receipt.v1'
                or payload.get('source_session') != self.session
                or type(payload.get('source_sequence')) is not int):
            return False
        with self.lock:
            sent = self.pending.pop(payload['source_sequence'], None)
            if sent is None or not 0 <= self.clock() - sent <= 3:
                return False
            info = policy.verified(self.runtime.key, 'receipt', payload.get('policy_report'))
            if (info and info.get('session') == self.session and info.get('sequence') == payload['source_sequence']
                    and info['sequence'] > self.policy_report_seq):
                self.policy_report_seq = info['sequence']
                self.last_policy_report = self.clock()
                self.remote_policy = info['status']
                if self.selection:
                    command = self.selection['body']
                    if (command['revision'] != self.remote_policy['revision'] or
                            command['epoch'] != self.remote_policy['epoch']):
                        self.selection = None
                    elif self.clock() < self.selection_deadline and command['ticket'] != self.remote_policy['ticket']:
                        self.selection = policy.signed(self.runtime.key, 'selection',
                            {**command, 'ticket': self.remote_policy['ticket']})
            self.last_edge = self.clock()
            self.value['edge'] = {'online': True, 'node': 'fr3-jetson',
                                  'round_trip_ms': round((self.last_edge - sent) * 1000, 2),
                                  'mode': 'Observation receiver'}
            return True

    def accept_observation(self, observation):
        """Validate received telemetry, preserving its reported sample age."""
        if (not isinstance(observation, dict) or observation.get('schema') != SCHEMA
                or observation.get('mode') != self.value['mode']
                or observation.get('role') != 'pi'
                or observation.get('joint_names') != JOINTS
                or observation.get('frame') != 'fr3_base'
                or type(observation.get('sequence')) is not int
                or observation['sequence'] <= 0
                or not isinstance(observation.get('session'), str)
                or not 1 <= len(observation['session']) <= 64):
            return False
        position = observation.get('position_rad')
        age = observation.get('age_s')
        if position is not None:
            if (not isinstance(position, list) or len(position) != 6
                    or any(type(v) not in (int, float) or not math.isfinite(v) for v in position)
                    or type(age) not in (int, float) or not math.isfinite(age) or age < 0):
                return False
        elif age is not None:
            return False
        errors = observation.get('robot_error_codes')
        version = observation.get('controller_version')
        if errors is not None and (not isinstance(errors, list) or len(errors) != 2
                                   or any(type(v) is not int for v in errors)):
            return False
        if version is not None and (not isinstance(version, list) or len(version) != 3
                                    or any(not isinstance(v, str) or len(v) > 200 for v in version)):
            return False
        duration = observation.get('query_duration_ms')
        if duration is not None and (type(duration) not in (int, float) or not math.isfinite(duration) or duration < 0):
            return False
        for field in ('received_at','metrics_at'):
            stamp = observation.get(field)
            if stamp is not None:
                if not isinstance(stamp,str) or len(stamp) > 40 or not stamp[:4].isdigit():
                    return False
                try:
                    if datetime.fromisoformat(stamp).tzinfo is None:
                        return False
                except ValueError:
                    return False
        try:
            if str(uuid.UUID(observation['session'])) != observation['session']:
                return False
        except ValueError:
            return False
        raw_metrics = observation.get('metrics', {})
        if not isinstance(raw_metrics, dict):
            return False
        metrics = {k:v for k,v in raw_metrics.items() if valid_metric(k,v)}
        with self.lock:
            if observation['session'] == self.source_session and observation['sequence'] <= self.source_sequence:
                return False
            self.runtime.observe({**observation, 'fresh': observation.get('fresh') is True and age is not None and age <= 3})
            metric_age = observation.get('metrics_age_s')
            self.last_metrics = self.clock()-metric_age if type(metric_age) in (float,int) and math.isfinite(metric_age) and metric_age >= 0 else None
            self.source_session = observation['session']
            self.source_sequence = observation['sequence']
            self.last_edge = self.clock()
            self.last_robot = None if age is None else self.last_edge - age
            self.value.update(source_session=self.source_session, source_sequence=self.source_sequence,
                              position_rad=position, robot_error_codes=errors, controller_version=version,
                              received_at=observation.get('received_at'), query_duration_ms=duration,
                              metrics=metrics, metrics_at=observation.get('metrics_at'),
                              connected=observation.get('fresh') is True,
                              robot_message='Receiving measured joints from Pi' if observation.get('fresh') is True
                              else 'Pi reports controller unavailable or stale; retaining last reading',
                              edge={'node': 'fr3-pi5', 'mode': 'Pi observation link'})
            return True


def poll_robot(state, robot):
    next_version_check = 0.0
    while True:
        start = time.monotonic()
        try:
            if start >= next_version_check:
                version = robot.read('GetSoftwareVersion')
                with state.lock:
                    state.value['controller_version'] = version
                next_version_check = start + 60
            values = joint_radians(robot.read('GetActualJointPosDegree', 1))
            joints_received = time.monotonic()
            received_at = datetime.now(timezone.utc).isoformat()
            errors = robot.read('GetRobotErrorCode')
            if len(errors) != 2 or any(type(v) is not int for v in errors):
                raise ValueError('Invalid error status')
            state.measured(values, errors, (time.monotonic() - start) * 1000,
                           time.monotonic() - joints_received, received_at)
        except (OSError, ValueError, TypeError, xmlrpc.client.Error):
            state.failed()
        # No catch-up loop or queued requests after a slow/unavailable controller.
        time.sleep(max(.1, .5 - (time.monotonic() - start)))
