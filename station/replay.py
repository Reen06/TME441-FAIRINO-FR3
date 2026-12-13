"""Replay one archived measurement and a separate synthetic input, without ROS or I/O devices."""
import csv
import json
from secrets import token_bytes
from statistics import median
from types import SimpleNamespace

from exchange import EXAMPLES, edge_reply, example, joint_message, replay_sample, select_example
from station import State


def roundtrip(pi, edge):
    # Serialize both ways to avoid sharing mutable state between the two roles.
    obs = json.loads(json.dumps(pi.observation(), allow_nan=False))
    receipt = edge_reply(edge, obs)
    if not receipt or not pi.receipt(json.loads(json.dumps(receipt, allow_nan=False))):
        raise RuntimeError('Receipt rejected')
    result = pi.snapshot()
    if not result['policy_verified'] or pi.policy_report_seq != obs['sequence']:
        raise RuntimeError('No matching classifier report')
    return obs, result['policy']['result']


def isolation():
    with (EXAMPLES / 'isolation.csv').open(newline='') as source:
        rows = list(csv.DictReader(source))
    for role in ('pi', 'jetson'):
        samples = [r for r in rows if r['board'] == role]
        good = sum(r['fresh'] == r['edge_online'] == '1' for r in samples)
        print(f'{role}: {good}/{len(samples)} fresh and linked')
    times = [float(r['receipt_rtt_ms']) for r in rows if r['board'] == 'pi']
    print(f'Pi receipt RTT: median {median(times):.2f} ms, maximum {max(times):.2f} ms')


def main():
    print('OFFLINE | archived pose, in-memory exchange, no ROS transport or robot')
    key = token_bytes(32)
    pi, edge = State('pi', key=key, replay=True), State('jetson', key=key, replay=True)
    replay_sample(pi)
    roundtrip(pi, edge)
    if not select_example(pi):
        raise RuntimeError('Could not select the example classifier')
    obs, result = roundtrip(pi, edge)
    msg = joint_message(obs, lambda: SimpleNamespace(header=SimpleNamespace()), None)
    print(f"J1: {example('reading.json')['reconstructed_degrees'][0]:.5f} deg -> {msg.position[0]:.6f} rad")
    print(msg.header.frame_id, ' '.join(f'{n}={v:.6f}' for n,v in zip(msg.name, msg.position)))
    print('Archived pose | sign of J1:', result)
    synthetic = msg.position.copy()
    synthetic[0] *= -1
    pi.measured(synthetic, [0, 0], 0)
    print('Synthetic reversed J1:', roundtrip(pi, edge)[1])
    pi.failed()
    obs, result = roundtrip(pi, edge)
    if obs['fresh'] or result is not None or not pi.snapshot()['edge']['online']:
        raise RuntimeError('A lost sensor must invalidate the result even with a working link')
    print('Simulated loss | link online, joint publication suppressed, no result')
    print('Recorded Wi-Fi isolation checks | 19 November 2026')
    isolation()


if __name__ == '__main__':
    main()
