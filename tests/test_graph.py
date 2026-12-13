"""Endpoint-level ROS discovery from the passive RMW graph."""
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock

from station import State


def endpoint(name, namespace='/', kind='std_msgs/msg/String'):
    return SimpleNamespace(node_name=name, node_namespace=namespace, topic_type=kind)


class GraphTests(TestCase):
    def test_endpoint_owners_direction_multiplicity_and_namespace(self):
        r = Mock()
        r.get_node_names_and_namespaces.return_value = [('node', '/a'), ('node', '/a'), ('node', '/b')]
        r.get_topic_names_and_types.return_value = [('/wire', ['std_msgs/msg/String'])]
        r.get_publishers_info_by_topic.return_value = [endpoint('node', '/a'), endpoint('node', '/a')]
        r.get_subscriptions_info_by_topic.return_value = [endpoint('node', '/b'), endpoint('other'),
                                                         endpoint('_CREATED_BY_BARE_DDS_APP_', '/')]
        station = State('pi')
        station.discover(r)
        graph = station.topology()
        self.assertEqual(graph['nodes'], ['/a/node', '/b/node', '/other'])
        self.assertEqual(graph['node_instances'], {'/a/node': 2, '/b/node': 1})
        self.assertEqual(graph['endpoint_only'], ['/other'])
        t = graph['topics'][0]
        self.assertEqual((t['publishers'], t['subscribers']), (2, 3))
        self.assertEqual(t['sources'], [{'node': '/a/node', 'count': 2, 'type': 'std_msgs/msg/String'}])
        self.assertEqual([e['node'] for e in t['sinks']], ['/b/node', '/other'])
        self.assertFalse(graph['truncated'])
        self.assertNotIn('ros_graph', station.observation())

    def test_count_only_and_failed_discovery_never_fabricate_edges(self):
        now = [0]
        station = State('jetson', clock=lambda: now[0])
        r = Mock()
        r.get_node_names_and_namespaces.return_value = [('station', '/')]
        r.get_topic_names_and_types.return_value = [('/channel', ['demo/msg/A'])]
        r.get_publishers_info_by_topic.side_effect = NotImplementedError()
        r.count_publishers.return_value = 5
        r.get_subscriptions_info_by_topic.side_effect = RuntimeError('disappeared')
        r.count_subscribers.side_effect = RuntimeError('unsupported')
        station.discover(r)
        t = station.topology()['topics'][0]
        self.assertEqual((t['publishers'], t['sources']), (5, []))
        self.assertEqual((t['subscribers'], t['sinks']), (None, []))
        r.get_node_names_and_namespaces.side_effect = RuntimeError('gone')
        now[0] = 13
        station.discover(r)
        self.assertEqual(station.topology()['age_s'], 13)

    def test_limits_omit_unresolved_wires_but_preserve_totals(self):
        r = Mock()
        r.get_node_names_and_namespaces.return_value = []
        r.get_topic_names_and_types.return_value = [('/many', ['T'])]
        r.get_publishers_info_by_topic.return_value = [endpoint('n'+str(i)) for i in range(80)]
        r.get_subscriptions_info_by_topic.return_value = []
        station = State('pi')
        station.discover(r)
        graph = station.topology()
        self.assertTrue(graph['truncated'])
        self.assertEqual(len(graph['nodes']), 64)
        self.assertEqual(len(graph['topics'][0]['sources']), 64)
        self.assertEqual(graph['topics'][0]['publishers'], 80)


class LiveMessageTests(TestCase):
    def test_publish_receive_roles_and_traffic_stays_out_of_ros_observations(self):
        from ros_messages import JOINT_TOPIC, OBSERVATION_TOPIC, RECEIPT_TOPIC
        for role, directions in [('pi', ['published', 'published', 'received']),
                                 ('jetson', [None, 'received', 'published'])]:
            state = State(role)
            for name, direction in zip((JOINT_TOPIC, OBSERVATION_TOPIC, RECEIPT_TOPIC), directions):
                self.assertEqual(state.traffic.read(name)['direction'], direction)
            self.assertIsNone(state.traffic.read('/rosout'))
            snapshot = state.observation()
            self.assertNotIn('traffic', snapshot)
            self.assertNotIn('samples', snapshot)

    def test_inspected_observation_and_receipt_exclude_auth_commands_and_unknown_fields(self):
        import json
        from station import valid_metric
        from ros_messages import OBSERVATION_TOPIC, RECEIPT_TOPIC
        state = State('pi')
        src = state.observation()
        src.update({'policy': {'ticket': 'private-token'}, 'policy_command': {'body': 'private-model'},
                    'unknown': 'private-value', 'metrics': {'fault_private': [9], 'tool_id': [1]}})
        state.traffic.observation(src, valid_metric)
        row = state.traffic.read(OBSERVATION_TOPIC)['samples'][0]['fields']
        self.assertEqual(row['metrics'], {'tool_id': [1]})
        self.assertEqual((row['sequence'], row['session']), (src['sequence'], src['session']))
        self.assertNotIn('private', json.dumps(row))
        state.traffic.receipt({'schema':'aethr.fr3.edge-receipt.v1', 'source_session': 'session',
                               'source_sequence': 12, 'policy_report': {'sig':'private-token'}})
        row = state.traffic.read(RECEIPT_TOPIC)['samples'][0]['fields']
        self.assertEqual(set(row), {'schema', 'source_session', 'source_sequence'})

    def test_real_joint_header_bounded_window_rate_and_stale_age(self):
        from ros_messages import JOINT_TOPIC
        now = [20.]
        state = State('pi', clock=lambda: now[0])
        data = SimpleNamespace(header=SimpleNamespace(frame_id='fr3_base', stamp=SimpleNamespace(sec=51, nanosec=15)),
                               name=['j1'], position=[.25], velocity=[], effort=[])
        for _ in range(21):
            state.traffic.joints(data)
            now[0] += .5
        data.position[0] = 123.
        now[0] += 8
        observed = state.traffic.read(JOINT_TOPIC)
        self.assertEqual(observed['samples'][0]['id'], 10)
        self.assertEqual((observed['total'], len(observed['samples']), observed['rate_hz'], observed['age_s']),
                         (21, 12, 2, 8.5))
        self.assertEqual(observed['samples'][-1]['fields']['header']['stamp'], {'sec':51,'nanosec':15})
        self.assertEqual(observed['samples'][-1]['fields']['position'], [.25])
