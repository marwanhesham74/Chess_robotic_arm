"""Frame and demultiplex the shared Mega USB serial connection."""

import queue
import threading
import time
import serial


class MegaTransport:
    """Own the USB device and dispatch complete reply lines per robot."""

    def __init__(self, port, baud=115200):
        self.serial = serial.Serial(
            port, baud,
            timeout=0.05,
            write_timeout=0.5,
            exclusive=True
        )

        self.queues = {
            'R1': queue.Queue(maxsize=256),
            'R2': queue.Queue(maxsize=256)
        }

        self.faults = {'R1': False, 'R2': False}
        self.write_lock = threading.Lock()
        self.closed = threading.Event()

        time.sleep(2)
        self.serial.reset_input_buffer()

        self.reader = threading.Thread(
            target=self.read_loop,
            daemon=True
        )
        self.reader.start()

    def read_loop(self):
        """Route replies and latch faults when framing or continuity is lost."""
        pending = bytearray()

        try:
            while not self.closed.is_set():
                data = self.serial.read(
                    min(128, max(1, self.serial.in_waiting))
                )

                pending.extend(data)

                while b'\n' in pending:
                    line, _, rest = pending.partition(b'\n')
                    pending = bytearray(rest)

                    line = line.decode(
                        'ascii', errors='replace'
                    ).strip()

                    if not line:
                        continue

                    if line == 'MEGA READY':
                        raise RuntimeError('Mega reset detected')

                    arm, _, reply = line.partition(' ')

                    if arm not in self.queues:
                        raise RuntimeError(
                            'Invalid Mega reply: ' + line
                        )

                    if reply == 'READY':
                        self.faults[arm] = True

                    self.queues[arm].put_nowait(
                        (reply + '\n').encode()
                    )

                if len(pending) > 256:
                    raise RuntimeError('Mega RX overflow')

        except Exception:
            self.faults['R1'] = True
            self.faults['R2'] = True

    def channel(self, arm):
        return RobotChannel(self, arm)

    def close(self):
        self.closed.set()
        self.reader.join(timeout=1)
        self.serial.close()


class RobotChannel:
    """Expose one arm as a serial-like channel on the shared port."""

    def __init__(self, transport, arm):
        self.transport = transport
        self.arm = arm
        self.pending = bytearray()

    @property
    def in_waiting(self):
        return len(self.pending) or (
            1 if not self.transport.queues[self.arm].empty()
            else 0
        )

    def write(self, data):
        command = data.decode('ascii').strip()

        if '\n' in command or '\r' in command:
            raise ValueError('Multiple commands rejected')

        if self.transport.faults[self.arm]:
            if command not in ('STOP', 'DISABLE'):
                raise RuntimeError(
                    self.arm + ' serial fault; restart required'
                )

        payload = (
            self.arm + ' ' + command + '\n'
        ).encode('ascii')

        with self.transport.write_lock:
            return self.transport.serial.write(payload)

    def read(self, size=1):
        if self.transport.faults[self.arm]:
            raise RuntimeError(
                self.arm + ' reset or communication fault'
            )

        if not self.pending:
            try:
                self.pending.extend(
                    self.transport.queues[self.arm].get(
                        timeout=0.05
                    )
                )
            except queue.Empty:
                return b''

        result = bytes(self.pending[:size])
        del self.pending[:size]
        return result

    def close(self):
        # The shared USB port is closed by MegaTransport.
        pass
