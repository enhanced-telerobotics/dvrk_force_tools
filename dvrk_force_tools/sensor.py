"""Publish calibrated serial sensor wrenches and status in ROS 2."""

import argparse
import os
from pathlib import Path
import signal
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import WrenchStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .forcen import FORCEN_BAUD, ForceNDriver
from .hex10 import HEX10_BAUD, Hex10Driver
from .ports import default_port
from .ros import wrench_message
from .tools import (DEFAULT_HEX10_MODEL, HEX10_FRAME, HEX10_MODELS, MEASURED_CF,
                    SHAFT_FRAME, model_id, sensor_node_name)


class Sensor(Node):
    def __init__(self, args, **kwargs):
        super().__init__(sensor_node_name(args.tool_model), **kwargs)
        sensor_type = getattr(args, 'sensor_type', None)
        model = (args.tool_model or '').split('[', 1)[0]
        hex10_model = model in HEX10_MODELS
        default_device = default_port()
        if hex10_model:
            default_device = f'/dev/{model}'
        elif sensor_type == 'hex10':
            default_device = f'/dev/{DEFAULT_HEX10_MODEL}'
        port = self.declare_parameter('serial_port', args.port or default_device).value
        known_hex10 = hex10_model or Path(port).name in HEX10_MODELS
        if known_hex10 and sensor_type == 'forcen':
            raise ValueError(f'{model if hex10_model else port} requires the HEX10 reader')
        use_hex10 = sensor_type == 'hex10' or known_hex10
        default_baud = HEX10_BAUD if use_hex10 else FORCEN_BAUD
        default_frame = HEX10_FRAME if use_hex10 else SHAFT_FRAME
        baud = self.declare_parameter('baud_rate', args.baud if args.baud is not None else default_baud).value
        self.declare_parameter('frame_id', args.frame_id if args.frame_id is not None else default_frame)
        if use_hex10:
            self.driver = Hex10Driver(port, baud)
        else:
            tare_timeout = self.declare_parameter('tare_timeout', 60.0).value
            self.driver = ForceNDriver(port, baud, tare_timeout)
            self.create_service(Trigger, 'rebias', self.rebias)
        self.publisher = self.create_publisher(WrenchStamped, MEASURED_CF, 10)
        self.status = self.create_publisher(String, 'status', 10)
        self.create_timer(.005, self.publish_samples)
        self.create_timer(.2, self.publish_status)
        self.previous_status = None
        self.driver.thread.start()

    def rebias(self, request, response):
        response.success = self.driver.request_tare()
        response.message = ('Hardware tare accepted; monitor status for Streaming or Error'
                            if response.success else 'Sensor not streaming or tare already pending')
        return response

    def publish_samples(self):
        frame = self.get_parameter('frame_id').value
        samples = self.driver.take_samples(timed=True)
        if not samples:
            return
        clock = self.get_clock()
        ros_now = clock.now()
        # Map the host read time to ROS time without adding publisher queue delay.
        offset = ros_now.nanoseconds - time.monotonic_ns()
        for sample, received_ns in samples:
            stamp = ros_now if clock.ros_time_is_active else Time(nanoseconds=offset + received_ns)
            self.publisher.publish(wrench_message(
                sample[:3], frame, stamp.to_msg(), torque=sample[3:] or None))

    def publish_status(self):
        state = self.driver.snapshot()['state']
        self.status.publish(String(data=state))
        if state != self.previous_status:
            self.get_logger().info(state)
            self.previous_status = state


def run_gui(node, model):
    from PyQt5 import QtCore, QtWidgets

    from .gui import Window

    app = QtWidgets.QApplication([sys.argv[0]])
    window = Window(node.driver, namespace=node.get_namespace(), model=model)
    timer = QtCore.QTimer()

    def tick():
        if rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
        else:
            app.quit()

    timer.timeout.connect(tick)
    timer.start(5)
    window.show()
    app.exec_()


def main():
    parser = argparse.ArgumentParser(description='Publish calibrated ForceN or HEX10 measurements')
    parser.add_argument('--sensor-type', choices=('forcen', 'hex10'),
                        help=f'Defaults to HEX10 for device or tool {" or ".join(HEX10_MODELS)}, otherwise ForceN')
    parser.add_argument('-p', '--port',
                        help='Device path, lab alias, or COM port. Defaults to the selected HEX10 tool alias, '
                             f'/dev/{DEFAULT_HEX10_MODEL} for HEX10 without a tool, or {default_port()} for ForceN')
    parser.add_argument('--baud', type=int)
    parser.add_argument('--frame-id')
    parser.add_argument('--tool-model', help='canonical tool ID for the managed sensor identity')
    parser.add_argument('--no-gui', action='store_true')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if args.tool_model is not None and model_id(args.tool_model) != args.tool_model:
        parser.error('--tool-model must be a canonical model ID such as 400872')
    if os.name == 'nt':
        # The manager sends Ctrl+Break to this reader's process group.
        signal.signal(signal.SIGBREAK, signal.default_int_handler)
    rclpy.init(args=sys.argv)
    node = None
    try:
        node = Sensor(args)
        if args.no_gui:
            rclpy.spin(node)
        else:
            run_gui(node, args.tool_model)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.driver.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
