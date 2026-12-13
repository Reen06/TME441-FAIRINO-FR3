import math
import unittest
from unittest.mock import Mock, patch

import station as s


class StationTests(unittest.TestCase):
    def test_only_reviewed_reads(self):
        robot = s.ReadOnlyRobot('192.168.10.2')
        with patch.object(s.xmlrpc.client, 'ServerProxy') as proxy:
            for name in ['MoveJ', 'RobotEnable', 'ProgramRun', 'StopMotion', '__getattr__']:
                with self.assertRaises(ValueError): robot.read(name)
            proxy.assert_not_called()

    def test_units_and_invalid_values(self):
        self.assertAlmostEqual(s.joint_radians([180]*6)[0], math.pi)
        for values in [[0]*5, [True]*6, [float('nan')]*6, [float('inf')]*6, ['0']*6]:
            with self.assertRaises(ValueError): s.joint_radians(values)

    def test_stale_and_reconnection(self):
        now = [10.0]; state = s.State('pi', lambda: now[0])
        state.measured([0]*6, [0, 0], 4)
        self.assertTrue(state.snapshot()['fresh'])
        now[0] += 4
        self.assertFalse(state.snapshot()['fresh'])
        self.assertEqual(state.snapshot()['position_rad'], [0]*6)
        state.failed(); state.measured([1]*6, [0, 0], 5)
        self.assertTrue(state.snapshot()['fresh'])

    def test_slow_status_query_does_not_refresh_joint_age(self):
        state = s.State('pi', lambda: 10.0)
        state.measured([0]*6, [0, 0], 4000, sample_age_s=4)
        self.assertFalse(state.snapshot()['fresh'])
        self.assertEqual(state.snapshot()['age_s'], 4)

    def test_receipt_session_deduplication_and_timeout(self):
        now = [0.0]; state = s.State('pi', lambda: now[0])
        obs = state.observation()
        receipt = {'schema':'aethr.fr3.edge-receipt.v1', 'source_session':obs['session'], 'source_sequence':obs['sequence']}
        self.assertFalse(state.receipt({**receipt, 'source_session':'old'}))
        now[0] = .02
        self.assertTrue(state.receipt(receipt))
        self.assertFalse(state.receipt(receipt))
        obs = state.observation(); now[0] += 4
        self.assertFalse(state.receipt({**receipt,'source_sequence':obs['sequence']}))
        self.assertFalse(state.snapshot()['edge']['online'])
        for _ in range(50): state.observation()
        self.assertLessEqual(len(state.pending),16)

    def test_discovery_reflects_ros_endpoints_and_ages_on_error(self):
        now = [1.0]
        state = s.State('pi', lambda: now[0])
        node = Mock()
        node.get_node_names_and_namespaces.return_value = [('camera', '/lab'), ('fr3_station', '/')]
        node.get_topic_names_and_types.return_value = [('/lab/depth', ['sensor_msgs/msg/Image'])]
        node.count_publishers.return_value = 1
        node.count_subscribers.return_value = 2
        self.assertIsNone(state.topology())
        state.discover(node)
        graph = state.topology()
        self.assertEqual(graph['nodes'], ['/fr3_station', '/lab/camera'])
        self.assertEqual(graph['topics'][0]['subscribers'], 2)
        self.assertNotIn('ros_graph', state.observation())
        now[0] += 13
        node.get_node_names_and_namespaces.side_effect = RuntimeError('discovery offline')
        state.discover(node)
        self.assertEqual(state.topology()['age_s'], 13)

    def test_edge_receives_measured_joints_without_refreshing_stale_data(self):
        now = [10.0]
        pi = s.State('pi', lambda: now[0]); edge = s.State('jetson', lambda: now[0])
        pi.measured([.1]*6, [0, 0], 3)
        observation = pi.observation()
        self.assertTrue(edge.accept_observation(observation))
        self.assertEqual(edge.snapshot()['position_rad'], [.1]*6)
        self.assertTrue(edge.snapshot()['fresh'])
        self.assertFalse(edge.accept_observation(observation))
        now[0] += 4
        self.assertFalse(edge.snapshot()['fresh'])
        self.assertFalse(edge.snapshot()['edge']['online'])
        self.assertTrue(edge.accept_observation(pi.observation()))
        self.assertFalse(edge.snapshot()['fresh'])
        self.assertTrue(edge.snapshot()['edge']['online'])
        for patch in [{'frame': 'wrong'}, {'position_rad': [float('nan')]*6}, {'age_s': -1},
                      {'controller_version': [2]}, {'robot_error_codes': ['0', '0']}]:
            self.assertFalse(edge.accept_observation({**pi.observation(), **patch}))
