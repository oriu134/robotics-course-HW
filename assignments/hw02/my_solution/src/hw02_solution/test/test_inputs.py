"""Test first-valid static inputs, latched outputs and visible planning errors."""

import time
from unittest.mock import Mock

from geometry_msgs.msg import PoseStamped
from hw02_solution import planner_inputs as inputs_module
from hw02_solution.planner_inputs import PlannerInputs
from nav_msgs.msg import OccupancyGrid, Path
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray


def map_message():
    message = OccupancyGrid()
    message.header.frame_id = 'map'
    message.info.width, message.info.height = 4, 3
    message.info.resolution = 0.5
    message.info.origin.position.x, message.info.origin.position.y = 1.0, -2.0
    message.info.origin.orientation.w = 1.0
    message.data = [0] * 12
    return message


def target(x=1.75, y=-1.25):
    message = PoseStamped()
    message.header.frame_id = 'map'
    message.pose.position.x, message.pose.position.y = x, y
    return message


def spin_until(executor, condition):
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)
        if condition():
            return
    pytest.fail('Expected ROS callback did not complete within five wall seconds')


@pytest.fixture
def rig():
    rclpy.init()
    source = Node('hw02_test_source')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publishers = {
        'map': source.create_publisher(OccupancyGrid, '/map', qos),
        'start': source.create_publisher(PoseStamped, '/hw02/start', qos),
        'goal': source.create_publisher(PoseStamped, '/hw02/goal', qos),
    }
    publishers['map'].publish(map_message())
    publishers['start'].publish(target())
    publishers['goal'].publish(target(2.25, -1.25))
    node = PlannerInputs(parameter_overrides=[
        Parameter('samples', value=20), Parameter('neighbors', value=5),
        Parameter('max_draws', value=500), Parameter('figure_path', value=''),
    ])
    executor = SingleThreadedExecutor()
    executor.add_node(source)
    executor.add_node(node)
    try:
        yield node, publishers, executor
    finally:
        executor.shutdown()
        node.destroy_node()
        source.destroy_node()
        rclpy.shutdown()


def test_first_inputs_and_late_outputs(rig):
    node, _, executor = rig
    spin_until(executor, lambda: node.planned)
    assert node.path is not None and node.cspace is not None
    assert node.get_parameter('use_sim_time').value is True
    assert node.motion is None
    assert node.path.points[0] == node.targets['start']
    assert node.path.points[-1] == node.targets['goal']
    listener = Node('hw02_late_output_listener')
    executor.add_node(listener)
    latest = {}
    try:
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for name, topic, kind in (
            ('map', '/hw02/cspace', OccupancyGrid), ('graph', '/hw02/roadmap', MarkerArray),
            ('path', '/hw02/planned_path', Path), ('status', '/hw02/planner_status', String),
        ):
            listener.create_subscription(
                kind, topic, lambda msg, key=name: latest.update({key: msg}), qos)
        spin_until(executor, lambda: len(latest) == 4)
        assert latest['map'].info == map_message().info
        assert tuple(latest['map'].data) == node.cspace.data
        assert len(latest['path'].poses) == len(node.path.points)
        assert latest['status'].data == 'path_found'
        for endpoint in (*node.publishers, *node.subscriptions):
            if endpoint.topic_name.startswith('/hw02/') or endpoint.topic_name == '/map':
                assert endpoint.qos_profile.reliability == ReliabilityPolicy.RELIABLE
                assert endpoint.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
        assert node.count_publishers('/hw02/cmd_vel') == 0
    finally:
        executor.remove_node(listener)
        listener.destroy_node()


def test_static_inputs_are_kept_without_replanning(rig, monkeypatch):
    node, publishers, executor = rig
    spin_until(executor, lambda: node.planned)
    snapshot = node.grid, node.cspace, node.roadmap, node.path, node.targets.copy()
    builder = Mock()
    monkeypatch.setattr(inputs_module.prm, 'build_prm', builder)
    changed = map_message()
    changed.data[5] = 100
    publishers['map'].publish(changed)
    publishers['goal'].publish(PoseStamped())
    for _ in range(10):
        executor.spin_once(timeout_sec=0.02)
    assert (node.grid, node.cspace, node.roadmap, node.path, node.targets) == snapshot
    builder.assert_not_called()
    assert node.status == 'path_found'


@pytest.mark.parametrize('name', ['map', 'start', 'goal'])
def test_invalid_first_input_is_logged_then_valid_input_is_accepted(rig, capfd, name):
    node, _, executor = rig
    invalid = map_message() if name == 'map' else target()
    invalid.header.frame_id = 'odom'
    node.on_input(name, invalid)
    assert node.status == 'failed' and not node.planned
    assert node.grid is None if name == 'map' else name not in node.targets
    captured = capfd.readouterr()
    assert f'Rejected {name}' in captured.out + captured.err
    spin_until(executor, lambda: node.planned)
    assert node.status == 'path_found'


@pytest.mark.parametrize('failure', ['sampling', 'export'])
def test_failed_planning_attempt_does_not_retry_or_execute(rig, monkeypatch, capfd, failure):
    node, publishers, executor = rig
    if failure == 'sampling':
        failing = Mock(side_effect=ValueError('Sampling budget exhausted'))
        monkeypatch.setattr(inputs_module.prm, 'build_prm', failing)
    else:
        node.figure_path = 'unused.png'
        failing = Mock(side_effect=OSError('Cannot write figure'))
        monkeypatch.setattr(inputs_module.outputs, 'save_figure', failing)
    spin_until(executor, lambda: node.planned)
    assert node.status == 'failed' and node.path is None
    captured = capfd.readouterr()
    assert 'Planning failed:' in captured.out + captured.err
    publishers['map'].publish(map_message())
    for _ in range(5):
        executor.spin_once(timeout_sec=0.02)
    assert failing.call_count == 1 and node.status == 'failed'


def test_no_path_is_reported_without_movement(rig, monkeypatch):
    node, _, executor = rig
    monkeypatch.setattr(inputs_module.search, 'plan_route', lambda graph: None)
    spin_until(executor, lambda: node.planned)
    assert node.status == 'no_path_found' and node.path is None
    assert node.roadmap is not None and node.motion is None
