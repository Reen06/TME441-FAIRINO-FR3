from dataclasses import replace
import http.client
import json
import queue
import socket
import struct
import threading
import time
import unittest
from unittest.mock import Mock, patch
from xmlrpc.client import ServerProxy

from driver import (Feedback, FairinoDriver, FRAME_SIZE, IDENTITY, IO_TIMEOUT,
                    SingleRequestTransport, _write_feedback_diagnostic)


def idle(count=1):
    return Feedback(count, 1, 1, 0, 0, 1, 0, 1, 0, 0, 0, 0, (0.,)*6, (0.,)*6, 1)


class Fake:
    def __init__(self):
        self.calls = []
        self.count = 0
        self.return_code = 0
        self.stop_code = 0
        self.states = queue.Queue()
        self.start_ack = self.stop_ack = None
        self.stopping = threading.Event()
        self.started = threading.Event()

    def connect(self):
        pass

    def close(self):
        pass

    def rpc(self, method, *args, before_send=None):
        if before_send:
            before_send()
        self.calls.append((method, args))
        if method == 'GetSoftwareVersion':
            return [0, *IDENTITY]
        if method == 'StartJOG':
            self.started.set()
            if self.start_ack:
                self.start_ack.wait(.3)
            if isinstance(self.return_code, Exception):
                raise self.return_code
            return self.return_code
        if method == 'StopJOG':
            self.stopping.set()
            if self.stop_ack:
                self.stop_ack.wait(.3)
            return self.stop_code
        raise AssertionError(method)

    def feedback(self):
        if self.count < 2:
            self.count += 1
            return idle(self.count)
        return self.states.get(timeout=.16)


class DriverTests(unittest.TestCase):
    def setUp(self):
        self.fake = Fake()
        self.clock_value = 1.
        self.d = FairinoDriver(self.fake, lease_factory=Mock, clock=lambda:self.clock_value)
        journal = patch('driver._write_feedback_diagnostic')
        self.report = journal.start()
        self.addCleanup(journal.stop)
        self.addCleanup(self.close)

    def close(self):
        self.fake.states.put(idle(99))
        self.d.close()

    def test_identity_stopped_state_and_explicit_arm(self):
        self.assertEqual(len(self.d.preflight()), 3)
        self.assertEqual(self.fake.calls, [('GetSoftwareVersion', ())])
        with self.assertRaises(RuntimeError):
            self.d.arm(False)
        self.fake.count = 0
        self.d.arm(True)
        self.d.close()
        self.assertTrue(all(m == 'GetSoftwareVersion' for m, _ in self.fake.calls))

    def test_vendor_order_each_frame_and_unguarded_invalid_values(self):
        self.d.arm(True)
        for args in [('joint', 0, 1, 2), ('base', 6, 3, 2), ('base', 6, 1, float('inf'))]:
            with self.assertRaises(ValueError):
                self.d.start(*args)
        self.d.start('base', 2, 1, 100)
        self.assertEqual(self.fake.calls[-1], ('StartJOG', (2, 2, 1, 100., 100., 1.)))
        self.d.stop()
        self.d.stop()
        self.assertEqual(self.fake.calls[-1], ('StopJOG', (3,)))
        self.assertEqual(sum(m=='StopJOG' for m,a in self.fake.calls),1)

    def test_ambiguous_reply_stops_and_never_retries(self):
        self.d.arm(True)
        self.fake.return_code = ConnectionResetError('lost reply')
        with self.assertRaises(RuntimeError):
            self.d.start('joint', 6, -1, 1.)
        with self.assertRaises(RuntimeError):
            self.d.start('joint', 6, -1, 1.)
        self.assertEqual(self.fake.calls[1:], [('StartJOG',(0,6,0,1.,100.,.5)),('StopJOG',(1,))])

    def test_definitively_rejected_start_owns_no_global_stop(self):
        self.d.arm(True)
        self.fake.return_code = 13
        with self.assertRaisesRegex(RuntimeError,'rejected'):
            self.d.start('joint', 6, -1, 1)
        self.assertEqual([m for m, _ in self.fake.calls], ['GetSoftwareVersion','StartJOG'])

    def test_blocked_ack_does_not_hide_motion_or_clear_barrier(self):
        self.d.arm(True)
        self.fake.start_ack = threading.Event()
        run = threading.Thread(target=self.d.start,args=('joint',1,1,1))
        run.start()
        self.assertTrue(self.fake.started.wait(.1))
        self.deliver(idle(3), .01)
        self.deliver(replace(idle(4),state=2,done=0), .01)
        self.deliver(idle(5), .01)
        self.assertIsNone(self.d.acknowledged)
        self.assertIsNotNone(self.d.pending)
        self.fake.start_ack.set()
        run.join(.2)
        self.deliver(replace(idle(6), joints=(.5,0.,0.,0.,0.,0.)), .04)
        self.assertFalse(self.d.complete())
        self.deliver(replace(idle(7), joints=(.5,0.,0.,0.,0.,0.)), .05)
        self.d.heartbeat()
        self.deliver(replace(idle(8), joints=(.5,0.,0.,0.,0.,0.)), .04)
        self.assertTrue(self.d.complete())

    def deliver(self, sample, advance):
        self.clock_value += advance
        self.fake.states.put(sample)
        end = time.monotonic() + .12
        while self.d.feedback.count != sample.count and not self.d.fault and time.monotonic() < end:
            time.sleep(.001)
        self.assertEqual(self.d.feedback.count, sample.count, self.d.fault)

    def test_moving_and_idle_before_stop_reply_cannot_clear_post_stop_barrier(self):
        self.d.arm(True)
        self.d.start('joint', 1, 1, 1.)
        self.fake.stop_ack = threading.Event()
        stop = threading.Thread(target=self.d.stop)
        stop.start()
        self.assertTrue(self.fake.stopping.wait(.1))
        self.deliver(idle(3), .01)
        self.deliver(replace(idle(4), state=2, done=0), .01)
        self.deliver(idle(5), .01)
        self.assertTrue(self.d.stop_waiting)
        self.fake.stop_ack.set()
        stop.join(.2)
        self.deliver(idle(6), .05)
        self.assertIsNotNone(self.d.idle_after)
        self.deliver(idle(7), .04)
        self.d.heartbeat()
        self.deliver(idle(8), .05)
        self.assertIsNone(self.d.idle_after)
        self.d.start('base', 1, -1, 1.)
        self.assertEqual(self.fake.calls[-1], ('StartJOG', (2, 1, 0, 1., 100., 1.)))

    def test_intermediate_protective_stop_while_start_ack_pending(self):
        self.d.arm(True)
        self.fake.start_ack = threading.Event()
        errors = []
        def start():
            try:
                self.d.start('base',1,1,1)
            except RuntimeError as e:
                errors.append(e)
        thread = threading.Thread(target=start)
        thread.start()
        self.assertTrue(self.fake.started.wait(.1))
        self.fake.states.put(replace(idle(3), si0=1))
        end=time.monotonic()+.12
        while not self.d.fault and time.monotonic()<end:
            time.sleep(.001)
        self.assertIn('stop', self.d.fault)
        self.fake.start_ack.set()
        thread.join(.2)
        self.assertEqual(len(errors),1)
        self.assertEqual([m for m,_ in self.fake.calls], ['GetSoftwareVersion','StartJOG','StopJOG'])

    def test_stale_input_cannot_resume_and_skipped_sequence_fails(self):
        self.d.arm(True)
        self.d.start('joint', 1, 1, 1)
        self.clock_value += .2
        with self.assertRaisesRegex(RuntimeError,'stale'):
            self.d.heartbeat()
        self.assertFalse(self.d.armed)
        self.assertEqual(self.fake.calls[-1],('StopJOG',(1,)))
        with self.assertRaisesRegex(RuntimeError,'skipped'):
            self.d._observe(idle(22), self.clock_value)

    def test_program_and_mode_report_each_rejected_value(self):
        cases = (
            (2, 1, 'requires a stopped native program.', 'program running (2), mode manual (1)'),
            (1, 0, 'requires Manual mode.', 'program stopped (1), mode automatic (0)'),
            (3, 8, 'requires a stopped native program and Manual mode.', 'program paused (3), mode unknown (8)'),
        )
        for program, mode, requirement, flags in cases:
            with self.subTest(program=program, mode=mode), self.assertRaises(RuntimeError) as failure:
                replace(idle(), program=program, mode=mode).check(False)
            self.assertIn(requirement, str(failure.exception))
            self.assertIn(flags, str(failure.exception))

    def test_running_flags_without_confirmed_dispatch_are_rejected(self):
        # The two status bytes alone still cannot grant ownership of an external jog.
        self.d.feedback = replace(idle(66), drives_enabled=1)
        self.d.last_ui = self.d.last_feedback = self.clock_value
        self.d.pending, self.d.started = 0, self.clock_value
        self.d.stroke, self.d.stroke_distance = ('joint', 2, 1, -165.146), .08049
        self.d.acknowledged = self.clock_value + .004
        rejected = replace(self.d.feedback, count=68, program=2, state=2)
        with self.assertRaisesRegex(RuntimeError, 'Manual mode is active'):
            self.d._observe(rejected, self.clock_value + .01)
        record = self.d._rejected_feedback
        self.assertEqual(record['previous']['count'], 66)
        self.assertEqual(record['rejected']['count'], 68)
        self.assertEqual(record['phase'], 'jog_acknowledged')
        self.assertEqual(record['rejected']['done'], 1)
        self.d.pending = None

    def test_exact_rejected_frame_survives_pending_ack_and_failed_stop(self):
        self.d.arm(True)
        self.fake.start_ack = threading.Event()
        self.fake.stop_ack = threading.Event()
        self.fake.stop_code = 7
        errors = []
        def move():
            try:
                self.d.start('joint', 3, 1, 1)
            except RuntimeError as e:
                errors.append(str(e))
        submit = threading.Thread(target=move)
        submit.start()
        self.assertTrue(self.fake.started.wait(.1))
        self.clock_value += .01
        rejected = replace(idle(3), program=2, mode=0, state=2, done=0)
        self.fake.states.put(rejected)
        self.assertTrue(self.d.closing.wait(.12))
        self.assertEqual(self.d.feedback, idle(2))
        self.report.assert_not_called()
        self.fake.start_ack.set()
        self.assertTrue(self.fake.stopping.wait(.12))
        self.report.assert_not_called()
        self.fake.stop_ack.set()
        submit.join(.3)
        self.d.thread.join(.3)
        self.d.close()
        self.assertEqual(len(errors), 1)
        self.assertEqual([m for m,_ in self.fake.calls], ['GetSoftwareVersion', 'StartJOG', 'StopJOG'])
        self.report.assert_called_once()
        record = self.report.call_args.args[0]
        self.assertEqual(record['phase'], 'awaiting_start_ack')
        self.assertEqual(record['previous'], idle(2).diagnostic_fields())
        self.assertEqual(record['rejected'], rejected.diagnostic_fields())
        self.assertIn('program running (2), mode automatic (0)', record['reason'])
        self.assertEqual(record['jog'], {'reference': 0, 'frame': 'joint', 'axis': 3, 'direction': 1,
                          'distance': .5, 'unit': 'deg', 'since_start_ms': 10., 'since_start_ack_ms': None})
        self.assertTrue(record['start_ack_observed'])
        self.assertEqual(record['stop_rpc'], 'unconfirmed')
        self.assertIn('Use the physical stop', record['final_fault'])
        self.assertEqual(record['final_fault'], self.d.fault)

    def test_guard_after_ack_records_queue_and_successful_stop(self):
        self.d.arm(True)
        self.d.start('base', 2, -1, 1)
        self.deliver(replace(idle(3), state=2, done=0), .01)
        self.report.assert_not_called()
        self.clock_value += .01
        self.fake.states.put(replace(idle(4), state=2, done=0, queue=2))
        self.assertTrue(self.d.closing.wait(.12))
        self.d.thread.join(.3)
        self.report.assert_called_once()
        record = self.report.call_args.args[0]
        self.assertEqual(record['phase'], 'jog_acknowledged')
        self.assertEqual(record['previous']['count'], 3)
        self.assertEqual(record['rejected']['queue'], 2)
        self.assertEqual(record['jog']['reference'], 2)
        self.assertEqual(record['jog']['since_start_ack_ms'], 20.)
        self.assertEqual(record['stop_rpc'], 'acknowledged')
        self.assertEqual([m for m, _ in self.fake.calls], ['GetSoftwareVersion', 'StartJOG', 'StopJOG'])

    def test_checksum_mode_program_collision_and_queue(self):
        raw = bytearray(FRAME_SIZE)
        raw[:2] = b'ZZ'
        struct.pack_into('<H',raw,3,FRAME_SIZE-7)
        struct.pack_into('<BBiiB',raw,5,1,1,0,0,1)
        struct.pack_into('<i',raw,550,1)
        struct.pack_into('<i',raw,771,1)
        struct.pack_into('<H',raw,FRAME_SIZE-2,sum(raw[:-2]) & 65535)
        Feedback.decode(raw).check(True)
        raw[113] ^= 1
        with self.assertRaises(ValueError):
            Feedback.decode(raw)
        for field, value in [('mode',0),('state',2),('program',3),('estop',1),('si0',1),
                             ('si1',1),('collision',1),('queue',1),('done',0),('main',1)]:
            with self.subTest(field=field), self.assertRaises(RuntimeError):
                replace(idle(), **{field:value}).check(True)


class TransportTests(unittest.TestCase):
    def test_private_nonblocking_journal_datagram_tolerates_full_socket(self):
        with patch('driver.socket.socket') as factory:
            writer = factory.return_value.__enter__.return_value
            _write_feedback_diagnostic({'phase': 'idle'})
            factory.assert_called_once_with(socket.AF_UNIX, socket.SOCK_DGRAM | socket.SOCK_NONBLOCK)
            raw, dest = writer.sendto.call_args.args
            self.assertEqual(dest, '/dev/log')
            self.assertTrue(raw.startswith(b'<12>aethr-fr3-hold['))
            self.assertEqual(json.loads(raw.split(b']: ', 1)[1]), {'phase': 'idle'})
            writer.sendto.side_effect = BlockingIOError
            _write_feedback_diagnostic({'phase': 'idle'})

    def test_trickling_response_has_a_total_rpc_deadline(self):
        with socket.socket() as listener:
            listener.bind(('127.0.0.1', 0))
            listener.listen()
            def trickle():
                client, _ = listener.accept()
                try:
                    with client, client.makefile('rb') as stream:
                        stream.readline()
                        headers = http.client.parse_headers(stream)
                        stream.read(int(headers['Content-Length']))
                        client.sendall(b'HTTP/1.0 200 OK\r\nContent-Length: 2000\r\n\r\n')
                        for _ in range(40):
                            client.sendall(b' ')
                            time.sleep(IO_TIMEOUT / 4)
                except OSError:
                    pass
            worker = threading.Thread(target=trickle, daemon=True)
            worker.start()
            url = 'http://127.0.0.1:' + str(listener.getsockname()[1])
            before = time.monotonic()
            with ServerProxy(url, transport=SingleRequestTransport()) as proxy, self.assertRaises(Exception):
                proxy.StartJOG(0, 1, 0, 1., 5., .5)
            self.assertLess(time.monotonic() - before, IO_TIMEOUT * 2.5)
            worker.join(.3)

    def test_lost_http_ack_transmits_only_once_over_tcp(self):
        received = []
        host = socket.socket()
        self.addCleanup(host.close)
        host.bind(('127.0.0.1', 0))
        host.listen()
        host.settimeout(.4)
        def drop_after_reading():
            try:
                while True:
                    client,_ = host.accept()
                    with client, client.makefile('rb') as stream:
                        request = stream.readline()
                        headers = http.client.parse_headers(stream)
                        received.append((request,stream.read(int(headers['Content-Length']))))
            except TimeoutError:
                return
        worker=threading.Thread(target=drop_after_reading)
        worker.start()
        address = 'http://127.0.0.1:' + str(host.getsockname()[1])
        with ServerProxy(address, transport=SingleRequestTransport()) as proxy, self.assertRaises(OSError):
            proxy.StartJOG(0,1,1,1.,5.,.5)
        worker.join(1)
        self.assertEqual(len(received),1)
        self.assertIn(b'<methodName>StartJOG</methodName>',received[0][1])


if __name__ == '__main__':
    unittest.main()
