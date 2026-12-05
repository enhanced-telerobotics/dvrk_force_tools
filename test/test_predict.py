"""Exercise the inference topics with a checkpoint and synthetic ROS inputs."""

import os
import time
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

torch = pytest.importorskip('torch')
pytest.importorskip('rclpy')
from geometry_msgs.msg import PoseStamped, WrenchStamped
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from dvrk_force_tools import sensor as sensor_module
from dvrk_force_tools.models import ForcePredictor
from dvrk_force_tools.predict import Predictor, model_directories


def save_checkpoint(path, tool_type='MBF_FORCEN:400872[..]', gain=1., *, sensor_column='fx',
                    sequence_length=1):
    torch.save({
        'format_version': 1,
        'metadata': {
            'model_config': {'model_type': 'ridge'},
            'tool_type': tool_type,
            'input_columns': ['jaw_effort', sensor_column, 'roll_position'],
            'target_frame': 'shaft',
            'target_units': 'N',
            'sequence_length': sequence_length,
            'sample_period_s': 0.01,
        },
        'state_dict': {
            'input_mean': torch.zeros(3),
            'input_std': torch.ones(3),
            'target_mean': torch.zeros(3),
            'target_std': torch.ones(3),
            'affine_weights': torch.tensor([
                [0., 0., gain], [gain, 0., 0.], [0., gain, 0.], [0., 0., 0.],
            ]),
        },
    }, path)


def test_checkpoint_rejects_wrong_tool(tmp_path):
    path = tmp_path / '400972.pt'
    save_checkpoint(path)
    with pytest.raises(ValueError, match='does not match 400972'):
        ForcePredictor(path, '400972')


def test_short_gap_keeps_consistent_grid_and_long_gap_restarts_window(tmp_path):
    path = tmp_path / '400872.pt'
    save_checkpoint(path, sequence_length=16)
    predictor = ForcePredictor(path, '400872')
    epoch = 1_796_427_256
    for i in range(16):
        result = predictor.predict([0., float(i), 0.], epoch + i * .01)
    np.testing.assert_allclose(result, [15., 0., 0.], atol=1e-4)

    # Reproduce the 25.108 ms sensor gap that used to clear the live window.
    result = predictor.predict([0., 17.5108, 0.], epoch + .175108)
    np.testing.assert_allclose(result, [17., 0., 0.], atol=1e-4)
    assert predictor.window_gap_ns is None
    assert abs(predictor.prediction_stamp_ns - (epoch * 10**9 + 170_000_000)) <= 512
    assert predictor.predict([0., 17.55, 0.], epoch + .1755) is None
    assert predictor.predict([0., 23., 0.], epoch + .23) is None
    assert predictor.window_gap_ns > 50_000_000
    for i in range(1, 16):
        result = predictor.predict([0., 23. + i, 0.], epoch + .23 + i * .01)
        if i < 15:
            assert result is None
    np.testing.assert_allclose(result, [38., 0., 0.], atol=1e-4)


def test_tick_drains_the_samples_between_ticks_without_a_window_reset(tmp_path, monkeypatch):
    save_checkpoint(tmp_path / '400872.pt', sequence_length=16)
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    context = Context()
    domain = 100 + os.getpid() % 130
    if domain == int(os.environ.get('ROS_DOMAIN_ID', '0')):
        domain = 99
    context.init(args=[], domain_id=domain)
    predictor = Predictor('PSM1', tmp_path, context=context)
    try:
        predictor.select_model('PSM1', '400872')
        assert predictor.model is not None
        predictor.out_shaft = Mock()
        predictor.model.infer = Mock(wraps=predictor.model.infer)
        gid = (1,)
        predictor.sensor_gid = gid
        reference = 1_796_430_339_431_158_041
        current = reference
        monkeypatch.setattr(predictor, 'get_clock', lambda: SimpleNamespace(
            now=lambda: Time(nanoseconds=current)))

        def receive(ns, force):
            nonlocal current
            current = ns
            stamp = Time(nanoseconds=ns).to_msg()
            arm = JointState(name=['roll', 'yaw', 'pitch'], position=[0., 0., 0.])
            arm.header.stamp = stamp
            predictor.on_arm(arm)
            jaw = JointState(name=['jaw'], effort=[0.])
            jaw.header.stamp = stamp
            predictor.on_jaw(jaw)
            wrench = WrenchStamped()
            wrench.header.stamp = stamp
            wrench.header.frame_id = 'force_n_sensor'
            wrench.wrench.force.x = force
            predictor.on_sensor(wrench, gid)

        for i in range(-15, 1):
            receive(reference + i * 10_000_000, 2.)
            predictor.tick()
        assert predictor.out_shaft.publish.call_count == 1

        # Actual sample timestamps around the captured 30.000741 ms reset.
        for delta in (9_868_036, 19_936_612, 30_000_741):
            receive(reference + delta, 3.)
        predictor.tick()
        assert predictor.out_shaft.publish.call_count == predictor.model.infer.call_count == 2
        assert predictor.model.window_gap_ns is None
        assert not predictor.pending_inputs
        wrench = predictor.out_shaft.publish.call_args.args[0]
        assert wrench.wrench.force.x == pytest.approx(3.)
        assert abs(Time.from_msg(wrench.header.stamp).nanoseconds - reference - 30_000_000) <= 512
        predictor.tick()
        assert predictor.out_shaft.publish.call_count == 2

        # A genuinely stale queue still resets inference without publishing.
        receive(reference + 40_000_000, 4.)
        current += 110_000_000
        predictor.tick()
        assert not predictor.pending_inputs
        assert predictor.model.prediction_stamp_ns is None
        assert predictor.out_shaft.publish.call_count == 2
    finally:
        predictor.destroy_node()
        context.shutdown()


def test_default_model_directories_preserve_existing_checkpoints(tmp_path, monkeypatch):
    config = tmp_path / 'config'
    ros = tmp_path / 'ros'
    monkeypatch.setenv('XDG_CONFIG_HOME', str(config))
    monkeypatch.setenv('ROS_HOME', str(ros))
    default = config / 'dvrk_force_tools' / 'models'
    expected = (default, ros / 'dvrk_force_tools' / 'models',
                config / 'force_n' / 'models', ros / 'force_n' / 'models')
    assert model_directories('') == expected
    assert model_directories(str(default)) == expected
    assert model_directories(tmp_path / 'custom') == (tmp_path / 'custom',)


def test_shaft_and_ecm_output_for_active_tool(tmp_path, monkeypatch):
    save_checkpoint(tmp_path / '400872.pt')
    save_checkpoint(tmp_path / '400972.pt', 'MBF_FORCEN:400972[..]', gain=2.)
    save_checkpoint(tmp_path / '420949.pt', 'CF_HEX10:420949[..]', gain=3., sensor_column='tx')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    domain = 100 + os.getpid() % 130
    if domain == int(os.environ.get('ROS_DOMAIN_ID', '0')):
        domain = 99
    context = Context()
    context.init(args=[], domain_id=domain)
    executor = SingleThreadedExecutor(context=context)
    source = Node('test_force_source', context=context)
    predictor = None
    readers = []
    shaft, ecm = [], []
    monkeypatch.setattr(sensor_module, 'ForceNDriver', Mock())
    monkeypatch.setattr(sensor_module, 'Hex10Driver', Mock())

    def reader_for(model, *, cli_args=None):
        args = SimpleNamespace(port='unused', baud=None, frame_id=None, tool_model=model)
        reader = sensor_module.Sensor(args, namespace='/PSM2/shaft', context=context, cli_args=cli_args)
        readers.append(reader)
        return reader
    try:
        tool = source.create_publisher(
            String, '/PSM2/tool_type', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        initial_reader = reader_for('400872', cli_args=['--ros-args', '-r', '__node:=force_n_400872'])
        sensor = initial_reader.publisher
        assert sensor.topic_name == '/PSM2/shaft/measured_cf'
        outputs = source.get_publisher_names_and_types_by_node(initial_reader.get_name(), '/PSM2/shaft')
        assert {name for name, types in outputs if 'geometry_msgs/msg/WrenchStamped' in types} == {
            '/PSM2/shaft/measured_cf',
        }
        arm = source.create_publisher(JointState, '/PSM2/measured_js', 10)
        jaw = source.create_publisher(JointState, '/PSM2/jaw/measured_js', 10)
        global_pose = source.create_publisher(PoseStamped, '/PSM2/measured_cp', 10)
        local_pose = source.create_publisher(PoseStamped, '/PSM2/local/measured_cp', 10)
        source.create_subscription(WrenchStamped, '/PSM2/shaft/predicted_cf', shaft.append, 10)
        source.create_subscription(WrenchStamped, '/PSM2/measured_cf', ecm.append, 10)
        tool.publish(String(data='MBF_FORCEN:400872[..]'))
        predictor = Predictor('PSM2', tmp_path, context=context)
        executor.add_node(source)
        executor.add_node(predictor)

        def spin_until(predicate, seconds=4):
            deadline = time.monotonic() + seconds
            while not predicate() and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.01)
            assert predicate()

        def publish_samples(global_frame='ECM', *, reader=sensor, sensor_frame='force_n_sensor', torque_x=0.):
            stamp = source.get_clock().now().to_msg()
            wrench = WrenchStamped()
            wrench.header.stamp = stamp
            wrench.header.frame_id = sensor_frame
            wrench.wrench.force.x = 2.
            wrench.wrench.torque.x = torque_x
            joints = JointState(name=['roll', 'yaw', 'pitch'], position=[0., -1.5708, 1.5708])
            joints.header.stamp = stamp
            arm.publish(joints)
            jaw_sample = JointState(name=['jaw'], effort=[3.])
            jaw_sample.header.stamp = stamp
            jaw.publish(jaw_sample)
            local = PoseStamped()
            local.header.stamp = stamp
            local.header.frame_id = 'PSM2_base'
            local.pose.orientation.w = 1.
            local_pose.publish(local)
            registered = PoseStamped()
            registered.header.stamp = stamp
            registered.header.frame_id = global_frame
            registered.pose.orientation.z = registered.pose.orientation.w = 2 ** -0.5
            global_pose.publish(registered)
            def inputs_received():
                keys = ('arm', 'shaft_joints', 'jaw', 'base_pose')
                ready = all(key in predictor.samples and predictor.samples[key].msg.header.stamp == stamp
                            for key in keys)
                if global_frame == 'ECM':
                    pose = predictor.samples.get('ecm_pose')
                    return ready and pose is not None and pose.msg.header.stamp == stamp
                return ready and 'ecm_pose' not in predictor.samples

            spin_until(inputs_received)
            reader.publish(wrench)
            return stamp

        spin_until(lambda: predictor.tools.models['PSM2'] == '400872' and
                   all(pub.get_subscription_count() for pub in (sensor, arm, jaw, global_pose, local_pose)) and
                   predictor.out_shaft.get_subscription_count() and predictor.out_ecm.get_subscription_count())
        stamp = publish_samples()
        spin_until(lambda: shaft and ecm)
        s, c = shaft[-1], ecm[-1]
        assert s.header.frame_id == 'force_n_sensor'
        assert c.header.frame_id == 'ECM'
        assert s.header.stamp == c.header.stamp == stamp
        np.testing.assert_allclose([s.wrench.force.x, s.wrench.force.y, s.wrench.force.z], [2, 0, 3])
        np.testing.assert_allclose([c.wrench.force.x, c.wrench.force.y, c.wrench.force.z], [3, 2, 0], atol=2e-5)
        assert c.wrench.torque.x == c.wrench.torque.y == c.wrench.torque.z == 0.

        publish_samples(global_frame='PSM2_base')
        spin_until(lambda: len(shaft) == 2)
        assert len(ecm) == 1

        tool.publish(String(data='MBF_FORCEN:400972[..]'))
        spin_until(lambda: predictor.tools.models['PSM2'] == '400972' and predictor.sensor_sub is None)
        next_sensor = reader_for('400972').publisher
        publish_samples()
        deadline = time.monotonic() + 0.3
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)
        assert predictor.sensor_sub is None
        assert len(shaft) == 2 and len(ecm) == 1

        initial_reader.destroy_node()
        readers.remove(initial_reader)
        spin_until(lambda: next_sensor.get_subscription_count())
        stamp = publish_samples(reader=next_sensor)
        spin_until(lambda: len(shaft) == 3 and len(ecm) == 2)
        assert shaft[-1].header.stamp == ecm[-1].header.stamp == stamp
        assert shaft[-1].wrench.force.x == 4.

        tool.publish(String(data='CF_HEX10:420949[..]'))
        spin_until(lambda: predictor.tools.models['PSM2'] == '420949' and predictor.sensor_sub is None)
        readers[-1].destroy_node()
        readers.pop()
        hex10 = reader_for('420949')
        hex10_frame = hex10.get_parameter('frame_id').value
        assert hex10_frame == 'HEX10'
        spin_until(lambda: hex10.publisher.get_subscription_count())
        stamp = publish_samples(reader=hex10.publisher, sensor_frame=hex10_frame, torque_x=.5)
        spin_until(lambda: len(shaft) == 4 and len(ecm) == 3)
        assert shaft[-1].header.frame_id == hex10_frame
        assert ecm[-1].header.frame_id == 'ECM'
        assert shaft[-1].header.stamp == ecm[-1].header.stamp == stamp
        np.testing.assert_allclose([shaft[-1].wrench.force.x, shaft[-1].wrench.force.y,
                                    shaft[-1].wrench.force.z], [1.5, 0, 9])
        # dVRK's rounded DH angles leave a small residual on the nominal zero axis.
        np.testing.assert_allclose([ecm[-1].wrench.force.x, ecm[-1].wrench.force.y,
                                    ecm[-1].wrench.force.z], [9, 1.5, 0], atol=5e-5)

        source.destroy_publisher(tool)
        spin_until(lambda: predictor.model is None and predictor.tools.models['PSM2'] is None)
    finally:
        if predictor is not None:
            executor.remove_node(predictor)
            predictor.destroy_node()
        for reader in readers:
            reader.destroy_node()
        executor.remove_node(source)
        source.destroy_node()
        executor.shutdown()
        context.shutdown()
