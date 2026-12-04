"""Execute one route through the supplied helper, with one pending goal."""

from collections.abc import Callable
import time

from hw02_interfaces.action import GoTo
from hw02_sim.robot_client import RobotClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.task import Future

from .search import Route


class WaypointExecutor:
    """Await each helper result before sending the next destination."""

    def __init__(self, node: Node, report: Callable[[str, str], None]) -> None:
        self.node, self.report = node, report
        self.robot = RobotClient(node)
        self.state = 'idle'
        self.points: tuple[tuple[float, float], ...] = ()
        self.index = 0
        self.future: Future[GoTo.Result] | None = None
        self.deadline = 0.0
        self.timer = node.create_timer(
            0.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    @property
    def pending(self) -> bool:
        """Allow shutdown to spin until the cancellation result arrives."""
        return self.future is not None and not self.future.done()

    def start(self, route: Route) -> None:
        """Arm the timer; the planning callback never waits for movement."""
        self.points = route.points
        self.state = 'waiting'
        self.deadline = time.monotonic() + 30

    def cancel(self, reason: str) -> None:
        """Stop the sequence and cancel any accepted or pending request."""
        self.state = 'failed'
        self.robot.cancel()
        self.report('failed', reason)

    def tick(self) -> None:
        """Poll a result without blocking ROS callbacks."""
        if self.state not in ('waiting', 'executing'):
            return
        if self.state == 'waiting':
            if not self.robot.ready():
                if time.monotonic() >= self.deadline:
                    self.cancel('Movement helper unavailable after 30 wall seconds')
                return
            self.state = 'executing'
            self.report('executing', f'Executing {len(self.points)} waypoints.')
        if self.future is not None:
            if not self.future.done():
                return
            result = self.future.result()
            self.future = None
            if result is None or not result.success:
                reason = 'Missing action result' if result is None else result.message
                self.cancel(f'Waypoint {self.index + 1} failed: {reason}')
                return
            self.index += 1
        if self.index == len(self.points):
            self.state = 'completed'
            self.report('completed', 'All waypoints reached; helper stopped the robot.')
            return
        target = self.points[self.index]
        self.node.get_logger().info(f'Waypoint {self.index + 1}/{len(self.points)}: {target}')
        self.future = self.robot.go_to(*target)

    def shutdown(self) -> None:
        """Cancel before the ROS context is destroyed."""
        self.timer.cancel()
        if self.state in ('waiting', 'executing'):
            self.cancel('Execution interrupted; pending movement canceled')
