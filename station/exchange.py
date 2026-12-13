"""The ROS and offline paths share the same conversion, selection and receipt logic."""
import json
from pathlib import Path

import policy
from station import JOINTS, joint_radians

EXAMPLES = Path(__file__).resolve().parents[1] / 'examples'


def example(name):
    return json.loads((EXAMPLES / name).read_text(encoding='utf-8'))


def replay_sample(pi):
    sample = example('reading.json')
    if sample['joint_names'] != JOINTS or sample['frame'] != 'fr3_base':
        raise ValueError('Unexpected recording layout')
    pi.measured(joint_radians(sample['reconstructed_degrees']),
                sample['robot_error_codes'], 0, received_at=sample['received_at'])


def joint_message(snapshot, message_type, stamp):
    if not snapshot['fresh']:
        return None
    msg = message_type()
    msg.header.stamp = stamp
    msg.header.frame_id = snapshot['frame']
    msg.name = snapshot['joint_names']
    msg.position = snapshot['position_rad']
    return msg


def edge_reply(edge, observation):
    if not edge.accept_observation(observation):
        return None
    with edge.lock:
        report = policy.signed(edge.runtime.key, 'receipt', {
            'session': observation['session'], 'sequence': observation['sequence'],
            'status': edge.runtime.status()})
    return {'policy_report': report, 'schema': 'aethr.fr3.edge-receipt.v1',
            'source_session': observation['session'],
            'source_sequence': observation['sequence']}


def select_example(pi):
    """Use a fresh, verified Jetson challenge to request the course classifier."""
    snapshot = pi.snapshot()
    status = snapshot['policy']
    if not snapshot['policy_verified'] or not status or snapshot['policy_pending']:
        return False
    model = example('classifier.json')
    if not policy.valid_model(model):
        raise ValueError('Invalid example model')
    if status['active'] is not None:
        return False
    return pi.select_policy(policy.LINEAR, status['epoch'], status['revision'],
                            model=model, action='course-example')
