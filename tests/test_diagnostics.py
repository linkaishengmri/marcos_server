"""Linux host regression tests; starts only a loopback hardware-stub server."""
import contextlib
import os
from pathlib import Path
import select
import socket
import struct
import subprocess
import sys
import tempfile
import time
import unittest

import msgpack

BINARY = str(Path(sys.argv.pop(1)).resolve())
LIMIT = 128 * 1024


def packet(data, kind=0):
    return msgpack.packb([kind, 17, 0, 0x10007, data], use_bin_type=True)


def receive(connection):
    parser = msgpack.Unpacker(raw=False)
    while True:
        data = connection.recv(65536)
        if not data:
            raise EOFError('Server closed without a reply')
        parser.feed(data)
        for reply in parser:
            return reply


class DiagnosticsTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory(prefix='marcos-diagnostics-')
        self.addCleanup(self.directory.cleanup)
        self.log = Path(self.directory.name) / 'errors.log'
        self.env = dict(os.environ, MARCOS_ERROR_LOG=str(self.log))

    def text(self):
        return self.log.read_text() if self.log.exists() else ''

    def fixture(self, mode, env=None):
        result = subprocess.run([BINARY, mode], env=env or self.env,
                                capture_output=True, timeout=20)
        self.assertEqual(result.returncode, 0, result.stderr)
        return result

    @contextlib.contextmanager
    def server(self):
        with socket.socket() as reserve:
            reserve.bind(('127.0.0.1', 0))
            port = reserve.getsockname()[1]
        process = subprocess.Popen([BINARY, 'server', str(port)], env=self.env,
                                   stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        def connect():
            return socket.create_connection(('127.0.0.1', port), timeout=4)
        try:
            self.assertTrue(select.select([process.stdout], [], [], 10)[0], 'Server startup timed out')
            self.assertEqual(process.stdout.readline(), b'READY\n')
            yield connect, process
            with connect() as connection:
                connection.sendall(packet({}, kind=2))
                receive(connection)
            stdout, stderr = process.communicate(timeout=5)
            self.assertEqual(process.returncode, 0, stderr)
            self.assertEqual(stderr, b'')
        finally:
            if process.poll() is None:
                process.kill()
            process.communicate()

    def wait_log(self, text):
        deadline = time.monotonic() + 5
        while text not in self.text() and time.monotonic() < deadline:
            time.sleep(.02)
        self.assertIn(text, self.text())

    def test_6000_normal_connections_are_silent_and_reclaimed(self):
        with self.server() as (connect, process):
            def fd_count():
                return len(list(Path(f'/proc/{process.pid}/fd').iterdir()))
            baseline = fd_count()
            for index in range(6000):
                with connect() as connection:
                    if index % 20:  # Also exercise empty connection probes.
                        connection.sendall(packet({'ping': 0}))
                        self.assertEqual(receive(connection)[4], {'ping': 'pong'})
            time.sleep(.05)
            self.assertLessEqual(fd_count(), baseline + 2)
            self.assertFalse(self.log.exists(), self.text())

    def test_multiple_requests_and_partial_read_ahead(self):
        with self.server() as (connect, _):
            with connect() as connection:
                for _ in range(3):
                    connection.sendall(packet({'ping': 0}))
                    receive(connection)
            time.sleep(.05)
            self.assertFalse(self.log.exists(), self.text())
            with connect() as connection:
                connection.sendall(packet({'ping': 0}) + b'\x95')
                receive(connection)
            self.wait_log('incomplete request')

    def test_hardware_error_and_exception_identify_acquisition(self):
        with self.server() as (connect, _):
            for mode in (1, 2):
                with connect() as connection:
                    connection.sendall(packet({'run_seq': {'test': mode, 'acquisition_id': 'test-acq-5201'}}))
                    if mode == 1:
                        self.assertEqual(receive(connection)[5]['errors'], ['injected hardware failure'])
                    else:
                        # The existing MPack teardown may flush an incomplete header.
                        with self.assertRaises(EOFError):
                            receive(connection)
            self.wait_log('injected handler exception')
            for field in ('peer=127.0.0.1:', 'command=run_seq', 'acquisition=test-acq-5201',
                          'packet=17', 'rss_kib=', 'vm_kib=', 'fds=', 'threads=', 'mem_available_kib='):
                self.assertIn(field, self.text())
            with connect() as connection:
                connection.sendall(packet({'ping': 0}))
                self.assertEqual(receive(connection)[4], {'ping': 'pong'})

    def test_invalid_msgpack_logged(self):
        with self.server() as (connect, _):
            with connect() as connection:
                connection.sendall(b'\xc1')
                self.assertEqual(connection.recv(32), b'')
            self.wait_log('event=parse')

    def test_broken_pipe_does_not_kill_process(self):
        self.fixture('write_closed')
        self.assertIn('event=send errno=32', self.text())

    def test_stalled_receiver_and_reset_do_not_disable_stop_or_next_request(self):
        with self.server() as (connect, _):
            connection = connect()
            try:
                connection.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)
                connection.sendall(packet({'run_seq': {'test': 3, 'acquisition_id': 'slow-reader'}}))
                deadline = time.monotonic() + 15
                while 'event=send_stalled' not in self.text() and time.monotonic() < deadline:
                    time.sleep(.05)
                self.assertIn('event=send_stalled', self.text())
                with connect() as stop:
                    stop.sendall(packet({'acquisition_id': 'slow-reader'}, kind=1))
                    self.assertTrue(receive(stop)[4]['emergency_stop']['ok'])
                connection.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack('ii', 1, 0))
            finally:
                connection.close()
            self.wait_log('event=send errno=')
            send_line = next(line for line in self.text().splitlines() if 'event=send errno=' in line)
            self.assertIn('peer=127.0.0.1:', send_line)
            self.assertIn('acquisition=slow-reader', send_line)
            with connect() as healthy:
                healthy.sendall(packet({'ping': 0}))
                self.assertEqual(receive(healthy)[4], {'ping': 'pong'})

    def test_repeated_errors_are_suppressed_but_new_errno_is_preserved(self):
        self.fixture('rate')
        lines = self.text().splitlines()
        self.assertEqual(len(lines), 2)
        self.assertIn('suppressed=1999', lines[1])
        self.assertIn('changed errno', lines[1])

    def test_rotation_is_bounded_and_retained_across_restart(self):
        self.fixture('rate')
        first = self.text()
        self.fixture('rate')
        self.assertTrue(self.text().startswith(first))
        self.fixture('flood')
        paths = list(Path(self.directory.name).iterdir())
        self.assertEqual({p.name for p in paths}, {'errors.log', 'errors.log.1'})
        self.assertTrue(all(p.stat().st_size <= LIMIT for p in paths))
        self.assertTrue(all(len(line) < 1536 for p in paths for line in p.read_text().splitlines()))

    def test_unwritable_log_has_bounded_stderr_fallback(self):
        env = dict(self.env, MARCOS_ERROR_LOG=str(self.log / 'missing' / 'errors.log'))
        result = self.fixture('flood', env)
        self.assertGreater(len(result.stderr), 0)
        self.assertLessEqual(len(result.stderr), 16 * 1024)


if __name__ == '__main__':
    unittest.main(verbosity=2)
