"""Read the Resense HEX10 legacy USB stream in the box's calibrated F/T mode."""

from math import isfinite
from struct import Struct

from .serial_reader import SerialReader


HEX10_BAUD = 2_000_000
HEX10_FRAME = 'HEX10'
PACKET = Struct('<7f')


class Hex10Framer:
    """Keep partial packets across reads of the unframed 28-byte stream."""

    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        complete = len(self.buffer) // PACKET.size * PACKET.size
        packets = self.buffer[:complete]
        del self.buffer[:complete]
        for fx, fy, fz, mx, my, mz, _temperature in PACKET.iter_unpack(packets):
            sample = (fx, fy, fz, mx * .001, my * .001, mz * .001)
            if not all(map(isfinite, sample)):
                raise RuntimeError('Nonfinite HEX10 wrench. Reconnect the serial reader to align the stream.')
            yield sample


class Hex10Driver(SerialReader):
    label = 'Resense HEX10'
    has_torque = True

    def __init__(self, port, baud=HEX10_BAUD):
        super().__init__(port, baud)

    def read_stream(self):
        framer = Hex10Framer()
        self.stream(lambda: framer.feed(self.read_available()))
