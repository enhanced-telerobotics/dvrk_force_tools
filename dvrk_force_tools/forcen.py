"""ForceN ASCII commands, hardware tare, and calibrated force decoding."""

import math
import queue
import re
import time

from .serial_reader import SerialReader


FORCEN_BAUD = 115200


class Framer:
    """Parse ForceN ASCII responses and samples across serial reads."""

    def __init__(self):
        self.buffer = bytearray()
        self.start = None
        self.discarded = 0

    def feed(self, data):
        frames = []
        for byte in data:
            if byte in (ord('U'), ord('<')):
                if self.start is not None:
                    self.discarded += 1
                self.start = byte
                self.buffer.clear()
            elif self.start is not None:
                end = ord('Z') if self.start == ord('U') else ord('>')
                if byte == end:
                    frames.append(bytes(self.buffer))
                    self.start = None
                    self.buffer.clear()
                elif len(self.buffer) >= 8192:
                    self.discarded += 1
                    self.start = None
                    self.buffer.clear()
                else:
                    self.buffer.append(byte)
        return frames


def parse_sample(payload):
    try:
        tokens = payload.replace(b'\x00', b'').decode('ascii').split()
        if not tokens:
            return None
        values = [float(token) for token in tokens]
        return values if all(map(math.isfinite, values)) else None
    except (UnicodeDecodeError, ValueError):
        return None


class ForceNDriver(SerialReader):
    label = 'Forcen Force Sensor'
    supports_tare = True

    def __init__(self, port, baud=FORCEN_BAUD, tare_timeout=60.0):
        super().__init__(port, baud)
        self.tare_timeout = tare_timeout
        self.tare_pending = False
        self.requests = queue.Queue(maxsize=1)
        self.framer = Framer()

    def request_tare(self):
        with self.lock:
            if self.state != 'Streaming' or self.tare_pending:
                return False
            self.tare_pending = True
            self.state = 'Tare requested'
            self.sample = None
            self.samples.clear()
            self.requests.put_nowait('tare')
            return True

    def receive(self):
        return self.framer.feed(self.read_available())

    def command(self, packet, expected=b'e0x1', timeout=2):
        self.serial.write(packet)
        deadline = time.monotonic()+timeout
        while not self.stop_event.is_set() and time.monotonic() < deadline:
            for frame in self.receive():
                if expected is None and re.fullmatch(rb'r0x[0-9a-fA-F]+', frame):
                    return frame[1:]
                if frame == expected:
                    return frame
                # e0x1 acknowledges tare start; e0x4 alone completes it.
                if frame.startswith(b'e') and frame != b'e0x1':
                    raise RuntimeError(f'{packet!r}: unexpected response {frame!r}')
        raise RuntimeError(f'{packet!r}: cancelled or response timeout')

    def configure(self):
        self.command(b'<SDM0>')
        uid = self.command(b'<GI1>', expected=None)
        self.command(b'<SEL'+uid+b'>')
        self.command(b'<TDO2>')
        self.command(b'<TOS0x10>')
        self.command(b'<SDM2>')

    def tare(self):
        self.state_to('Taring: keep sensor unloaded and stationary')
        self.command(b'<SDM0>')
        self.command(b'<SDM3>', expected=b'e0x4', timeout=self.tare_timeout)
        self.command(b'<SDM2>')
        with self.lock:
            self.tare_pending = False
            self.last = None
            self.periods.clear()
        self.state_to('Streaming')

    def process_requests(self):
        try:
            self.requests.get_nowait()
        except queue.Empty:
            return False
        self.tare()
        return True

    def read_samples(self):
        for frame in self.receive():
            if frame == b'e0x1':
                continue
            values = parse_sample(frame)
            if values is None:
                raise RuntimeError(f'Unexpected sensor response: {frame!r}')
            if len(values) != 3:
                raise RuntimeError(f'Expected three calibrated channels; received {len(values)}')
            yield tuple(value * .001 for value in values)

    def read_stream(self):
        try:
            self.configure()
            self.stream(self.read_samples, self.process_requests)
        finally:
            self.serial.write(b'<SDM0>')
