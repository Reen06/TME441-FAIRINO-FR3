"""Course export of our two ROS 2 nodes. No controller write methods or web server."""
import argparse
import json
from pathlib import Path
import threading

from exchange import edge_reply, joint_message, replay_sample, select_example
from ros_messages import JOINT_TOPIC, OBSERVATION_TOPIC, RECEIPT_TOPIC
from station import State, ReadOnlyRobot, poll_robot, valid_metric


def topics(replay):
    prefix = '/replay' if replay else ''
    return tuple(prefix + t for t in (JOINT_TOPIC, OBSERVATION_TOPIC, RECEIPT_TOPIC))


def run(role, source, key, address=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    replay = source == 'replay'
    state = State(role, key=key, replay=replay)
    robot = ReadOnlyRobot(address) if role == 'pi' and not replay else None
    joint_topic, obs_topic, receipt_topic = topics(replay)
    rclpy.init(args=[])
    node = Node('fr3_station' if role == 'pi' else 'fr3_edge', start_parameter_services=False)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                     history=HistoryPolicy.KEEP_LAST)
    node.create_timer(5.0, lambda: state.discover(node))

    def send(publisher, value):
        publisher.publish(String(data=json.dumps(value, allow_nan=False)))

    if role == 'pi':
        if robot:
            threading.Thread(target=poll_robot, args=(state, robot), daemon=True).start()
        observations = node.create_publisher(String, obs_topic, qos)
        joints = node.create_publisher(JointState, joint_topic, qos)

        def publish():
            if replay:
                replay_sample(state)
            snapshot = state.observation()
            send(observations, snapshot)
            state.traffic.observation(snapshot, valid_metric)
            joint = joint_message(snapshot, JointState, node.get_clock().now().to_msg())
            if joint is not None:
                joints.publish(joint)
                state.traffic.joints(joint)
                print(source, 'published', snapshot['sequence'], list(joint.position), flush=True)
            else:
                print(source, 'no fresh joints', flush=True)

        def receive(message):
            if len(message.data) > 4096:
                return
            try:
                receipt = json.loads(message.data)
                if not state.receipt(receipt):
                    return
                state.traffic.receipt(receipt)
                if state.policy_report_seq != receipt['source_sequence']:
                    print('Transport receipt only. Check pairing.', flush=True)
                    return
                select_example(state)
                print(source, 'verified receipt', state.policy_report_seq,
                      state.snapshot()['policy']['result'], flush=True)
            except (ValueError, TypeError, KeyError, AttributeError):
                return

        node.create_timer(.5, publish)
        node.create_subscription(String, receipt_topic, receive, qos)
    else:
        receipts = node.create_publisher(String, receipt_topic, qos)

        def receive(message):
            if len(message.data) > 16384:
                return
            try:
                observation = json.loads(message.data)
                receipt = edge_reply(state, observation)
                if receipt is None:
                    return
                state.traffic.observation(observation, valid_metric)
                send(receipts, receipt)
                state.traffic.receipt(receipt)
                print(source, 'accepted', observation['sequence'],
                      state.snapshot()['policy']['result'], flush=True)
            except (ValueError, TypeError, AttributeError, KeyError, OverflowError):
                return

        node.create_subscription(String, obs_topic, receive, qos)
    print(role, source, topics(replay), flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--role', choices=['pi', 'jetson'], required=True)
    parser.add_argument('--source', choices=['replay', 'live'], default='replay')
    parser.add_argument('--controller')
    args = parser.parse_args()
    if bool(args.controller) != (args.role == 'pi' and args.source == 'live'):
        parser.error('Only the live Pi requires a controller address')
    key = Path('/run/fr3/pair.key').read_bytes()
    if len(key) != 32:
        parser.error('Expected a 32-byte pairing key')
    run(args.role, args.source, key, args.controller)
