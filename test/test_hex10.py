"""Exercise HEX10 byte buffering and ROS publishing with simulated serial I/O."""

import os
import time
from queue import Empty, Queue
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from dvrk_force_tools.hex10 import PACKET, Hex10Framer
from dvrk_force_tools import serial_reader


def test_hex10_fragmented_and_concatenated_packets():
    framer = Hex10Framer()
    first = PACKET.pack(1., -2., 3., 40., -50., 60., 25.)
    second = PACKET.pack(7., 8., 9., 100., 110., -120., 26.)
    assert list(framer.feed(first[:5])) == []
    samples = list(framer.feed(first[5:] + second + first[:11]))
    assert samples[0] == pytest.approx((1., -2., 3., .04, -.05, .06))
    assert samples[1] == pytest.approx((7., 8., 9., .1, .11, -.12))
    assert list(framer.feed(first[11:])) == [samples[0]]


def test_hex10_nonfinite_wrench_is_rejected():
    packet = PACKET.pack(1., 2., 3., 4., float('nan'), 6., 25.)
    with pytest.raises(RuntimeError, match='Nonfinite HEX10 wrench'):
        list(Hex10Framer().feed(packet))


@pytest.mark.parametrize('tool_model, port, expected_port', [
    ('420949', None, '/dev/420949'),
    ('420948', None, '/dev/420948'),
    (None, '/dev/420948', '/dev/420948'),
])
def test_hex10_shared_sensor_node_publishes_si_wrench(tmp_path, monkeypatch,
                                                     tool_model, port, expected_port):
    pytest.importorskip('rclpy')
    from geometry_msgs.msg import WrenchStamped
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node

    from dvrk_force_tools.sensor import Sensor

    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    domain = 100 + os.getpid() % 130
    if domain == int(os.environ.get('ROS_DOMAIN_ID', '0')):
        domain = 99

    incoming = Queue()

    def read(_size):
        try:
            return incoming.get(timeout=.05)
        except Empty:
            return b''

    serial_port = MagicMock(in_waiting=0)
    serial_port.__enter__.return_value = serial_port
    serial_port.read.side_effect = read
    serial_open = MagicMock(return_value=serial_port)
    monkeypatch.setattr(serial_reader.serial, 'Serial', serial_open)

    context = Context()
    context.init(args=[], domain_id=domain)
    executor = SingleThreadedExecutor(context=context)
    listener = Node('test_hex10_listener', context=context)
    messages = []
    listener.create_subscription(WrenchStamped, '/PSM2/shaft/measured_cf', messages.append, 10)
    executor.add_node(listener)
    sensor = None

    def until(predicate):
        deadline = time.monotonic() + 3
        while not predicate() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.05)
        assert predicate()

    try:
        args = SimpleNamespace(port=port, baud=None, frame_id=None, tool_model=tool_model)
        sensor = Sensor(args, namespace='/PSM2/shaft', context=context)
        executor.add_node(sensor)
        until(lambda: sensor.publisher.get_subscription_count() == 1)
        packet = PACKET.pack(1., -2., 3., 40., -50., 60., 25.)
        incoming.put(packet[:13])
        incoming.put(packet[13:])
        until(lambda: bool(messages))
        msg = messages[0]
        assert msg.header.frame_id == 'HEX10'
        assert (msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z) == (1., -2., 3.)
        assert (msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z) == pytest.approx((.04, -.05, .06))
        serial_open.assert_called_once_with(expected_port, 2_000_000, timeout=.1, write_timeout=1, exclusive=True)
        assert sensor.driver.snapshot()['torque'] == pytest.approx((.04, -.05, .06))
        assert '/PSM2/shaft/rebias' not in dict(sensor.get_service_names_and_types_by_node(
            sensor.get_name(), sensor.get_namespace()))
    finally:
        if sensor is not None:
            sensor.driver.close()
            executor.remove_node(sensor)
            sensor.destroy_node()
        executor.remove_node(listener)
        listener.destroy_node()
        executor.shutdown()
        context.shutdown()

    serial_port.write.assert_not_called()
    serial_port.__exit__.assert_called_once()
