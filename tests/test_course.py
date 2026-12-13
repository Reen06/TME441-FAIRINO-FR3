"""Checks for the teaching copy. No ROS installation, sockets or devices required."""
from contextlib import redirect_stdout
import csv
import io
import json
import sys
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import patch
from xml.etree import ElementTree

from containers import run as launcher
import driver
from exchange import EXAMPLES, example, joint_message, replay_sample
from replay import main
import ros_bridge
from station import State


class ReplayTests(unittest.TestCase):
    def test_archived_values_and_expiry(self):
        clock = [0]
        pi = State('pi', clock=lambda: clock[0], key=b'x'*32, replay=True)
        replay_sample(pi)
        sample = example('reading.json')
        obs = pi.observation()
        self.assertEqual(obs['mode'], 'REPLAY')
        self.assertEqual(obs['joint_names'], sample['joint_names'])
        self.assertEqual(obs['received_at'], sample['received_at'])
        for actual, expected in zip(obs['position_rad'], sample['position_rad'], strict=True):
            self.assertAlmostEqual(actual, expected, places=12)
        self.assertFalse(State('jetson', key=b'x'*32).accept_observation(obs))
        clock[0] = 3.01
        self.assertIsNone(joint_message(pi.observation(), None, None))

    def test_results_and_archive(self):
        with redirect_stdout(io.StringIO()) as output:
            main()
        for term in ('Nonnegative', "'Negative'", 'no result', '1.95 ms', '2.25 ms'):
            self.assertIn(term, output.getvalue())
        self.assertEqual(output.getvalue().count('22/22'), 2)
        with (EXAMPLES / 'feedback-loss.csv').open() as file:
            rows = list(csv.DictReader(file))
        for board in ('pi', 'jetson'):
            self.assertEqual([(r['fresh'], r['edge_online']) for r in rows if r['board'] == board],
                             [('1', '1'), ('0', '1'), ('1', '1')])

    def test_course_driver_has_no_commissioning(self):
        self.assertTrue(driver.PREVIEW_ONLY)
        with self.assertRaises(PermissionError):
            driver._load_identity()

    def test_ros_callbacks_with_synchronous_test_bus(self):
        joints, subscribers, timers = [], {}, {}
        joint, obs, receipt = ros_bridge.topics(True)
        self.assertTrue(all(t.startswith('/replay/') for t in (joint, obs, receipt)))
        subscribers[joint] = joints.append

        class Node:
            def __init__(self, name, **kwargs):
                self.name = name

            def create_timer(self, delay, callback):
                timers[self.name, delay] = callback

            def create_publisher(self, cls, topic, qos):
                return Obj(publish=lambda msg: subscribers[topic](msg))

            def create_subscription(self, cls, topic, callback, qos):
                subscribers[topic] = callback

            def get_clock(self):
                return Obj(now=lambda: Obj(to_msg=lambda: Obj(sec=42, nanosec=0)))

            def destroy_node(self):
                pass

        def spin(node):
            if node.name == 'fr3_edge':
                ros_bridge.run('pi', 'replay', b'x'*32)
            else:
                for _ in range(3):
                    timers[node.name, .5]()

        modules = {
            'rclpy': Obj(init=lambda **kw: None, spin=spin, try_shutdown=lambda: None),
            'rclpy.node': Obj(Node=Node),
            'rclpy.executors': Obj(ExternalShutdownException=KeyboardInterrupt),
            'rclpy.qos': Obj(QoSProfile=Obj, ReliabilityPolicy=Obj(BEST_EFFORT=1),
                             HistoryPolicy=Obj(KEEP_LAST=1)),
            'sensor_msgs.msg': Obj(JointState=lambda: Obj(header=Obj(), velocity=[], effort=[])),
            'std_msgs.msg': Obj(String=Obj),
        }
        with patch.dict(sys.modules, modules), patch.object(ros_bridge, 'ReadOnlyRobot') as robot:
            with redirect_stdout(io.StringIO()) as output:
                ros_bridge.run('jetson', 'replay', b'x'*32)
            robot.assert_not_called()
        self.assertEqual(len(joints), 3)
        self.assertEqual(joints[0].header.stamp.sec, 42)
        self.assertEqual(joints[0].name, example('reading.json')['joint_names'])
        self.assertIn("verified receipt 3 {'label': 'Nonnegative'", output.getvalue())


class ContainerTests(unittest.TestCase):
    def setUp(self):
        self.board = json.loads((launcher.ROOT / 'config/board.example.json').read_text())

    def test_role_and_source_boundaries(self):
        for role in ('pi', 'jetson'):
            for source in ('replay', 'live'):
                b = dict(self.board, role=role, source=source)
                launcher.validate(b, [{'ifname': launcher.INTERFACES[role],
                                       'addr_info': [{'local': b[role], 'prefixlen': 24}]}])
                xml = launcher.profile(b)
                ElementTree.fromstring(xml)
                for address in (b['pi'], b['jetson']):
                    self.assertIn(address, xml)
                self.assertNotIn('@', xml)
                cmd = launcher.command(b, '/example.xml', '1000:1000')
                self.assertIn('--pull=never', cmd)
                self.assertIn('--read-only', cmd)
                self.assertEqual(b['controller'] in cmd, role == 'pi' and source == 'live')

    def test_inactive_ethernet_and_address_conflicts(self):
        b = self.board
        nic = [{'ifname': 'eth0', 'addr_info': [{'local': b['pi'], 'prefixlen': 24}]}]
        for change in (dict(pi='192.168.10.22'), dict(controller=b['pi']),
                       dict(jetson='192.168.11.101'), dict(image='latest'), dict(domain=True)):
            with self.assertRaises(ValueError):
                launcher.validate({**b, **change}, nic)
