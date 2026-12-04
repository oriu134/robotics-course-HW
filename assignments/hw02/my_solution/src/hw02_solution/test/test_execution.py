"""Check only required sequencing, helper failure and cancellation behavior."""

import time

from hw02_interfaces.action import GoTo
from hw02_solution import execution
from hw02_solution.search import Route
import pytest
import rclpy
from rclpy.node import Node
from rclpy.task import Future


class FakeRobot:
    def __init__(self):
        self.available = True
        self.goals = []
        self.futures = []
        self.canceled = 0

    def ready(self):
        return self.available

    def go_to(self, x, y):
        assert not self.futures or self.futures[-1].done()
        self.goals.append((x, y))
        future = Future()
        self.futures.append(future)
        return future

    def cancel(self):
        self.canceled += 1


@pytest.fixture
def rig(monkeypatch):
    rclpy.init()
    node = Node('hw02_execution_test')
    robot = FakeRobot()
    monkeypatch.setattr(execution, 'RobotClient', lambda node: robot)
    reports = []
    follower = execution.WaypointExecutor(
        node, lambda status, text: reports.append((status, text)))
    route = Route(((1.0, 3.0), (1.5, 3.0), (2.0, 3.0)), 1.0)
    follower.start(route)
    try:
        yield follower, robot, reports, route
    finally:
        follower.shutdown()
        node.destroy_node()
        rclpy.shutdown()


def test_waypoints_are_sequential_and_all_successes_complete(rig):
    follower, robot, reports, route = rig
    follower.tick()
    follower.tick()
    assert robot.goals == [route.points[0]]
    for index in range(len(route.points)):
        robot.futures[-1].set_result(GoTo.Result(success=True, message='stopped'))
        follower.tick()
        assert len(robot.goals) == min(index + 2, len(route.points))
    assert follower.state == 'completed' and not follower.pending
    assert [status for status, _ in reports] == ['executing', 'completed']
    follower.tick()
    assert len(robot.goals) == len(route.points)


@pytest.mark.parametrize('failure', ['helper_failure', 'interrupt'])
def test_failure_and_interruption_never_send_a_next_goal(rig, failure):
    follower, robot, reports, _ = rig
    follower.tick()
    if failure == 'helper_failure':
        robot.futures[-1].set_result(GoTo.Result(success=False, message='stale feedback'))
        follower.tick()
    else:
        follower.shutdown()
        assert follower.pending
        robot.futures[-1].set_result(GoTo.Result(success=True, message='late reply'))
        follower.tick()
    assert follower.state == 'failed' and robot.canceled == 1
    assert reports[-1][0] == 'failed'
    follower.tick()
    assert len(robot.goals) == 1


def test_helper_discovery_wait_has_a_finite_deadline(rig):
    follower, robot, reports, _ = rig
    robot.available = False
    follower.tick()
    assert not robot.goals and follower.state == 'waiting'
    follower.deadline = time.monotonic() - 1
    follower.tick()
    assert follower.state == 'failed' and reports[-1][0] == 'failed'
