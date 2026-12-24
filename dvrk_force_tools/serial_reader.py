"""Serial connection, sample buffering, and status shared by the sensor drivers."""

import threading
import time
from collections import deque

import serial

from .ports import resolve_port


class SerialReader:
    label = ''
    has_torque = False
    supports_tare = False

    def __init__(self, port, baud):
        self.port, self.baud = port, baud
        self.lock = threading.Lock()
        self.samples = deque(maxlen=2000)
        self.state = 'Connecting'
        self.sample = None
        self.count = 0
        self.last = None
        self.periods = deque(maxlen=1000)
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self.run, name='dvrk-force-serial', daemon=True)

    def snapshot(self):
        with self.lock:
            periods = list(self.periods)
            return dict(state=self.state, count=self.count,
                        force=None if self.sample is None else self.sample[:3],
                        torque=None if self.sample is None or not self.has_torque else self.sample[3:],
                        age=None if self.last is None else time.monotonic() - self.last,
                        hz=1 / (sum(periods) / len(periods)) if periods else 0,
                        minimum=min(periods, default=0), maximum=max(periods, default=0))

    def state_to(self, value):
        with self.lock:
            self.state = value
            if value != 'Streaming':
                self.sample = None
                self.samples.clear()

    def take_samples(self, *, timed=False):
        """Drain values, optionally retaining the host serial-read timestamp."""
        with self.lock:
            result = list(self.samples) if self.state == 'Streaming' else []
            self.samples.clear()
        return result if timed else [sample for sample, _ in result]

    def close(self):
        self.stop_event.set()
        self.thread.join(timeout=3)

    def read_available(self):
        return self.serial.read(min(4096, max(1, self.serial.in_waiting)))

    def stream(self, read_samples, process_requests=None):
        self.state_to('Streaming')
        deadline = time.monotonic() + 2
        while not self.stop_event.is_set():
            if process_requests is not None and process_requests():
                deadline = time.monotonic() + 2
            for sample in read_samples():
                received_ns = time.monotonic_ns()
                now = received_ns / 1e9
                with self.lock:
                    if self.last is not None:
                        self.periods.append(now - self.last)
                    self.last = now
                    self.count += 1
                    if self.state == 'Streaming':
                        self.sample = sample
                        self.samples.append((sample, received_ns))
                deadline = now + 2
            if time.monotonic() > deadline:
                raise RuntimeError('No valid sensor samples for 2 seconds')

    def run(self):
        try:
            with serial.Serial(resolve_port(self.port), self.baud, timeout=.1,
                               write_timeout=1, exclusive=True) as self.serial:
                self.read_stream()
        except Exception as exc:
            self.state_to('Error: ' + str(exc))
        finally:
            if self.stop_event.is_set():
                self.state_to('Stopped')

    def read_stream(self):
        raise NotImplementedError
