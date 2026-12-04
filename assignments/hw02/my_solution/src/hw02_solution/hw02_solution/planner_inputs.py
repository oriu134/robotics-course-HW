"""Receive the static HW02 inputs, plan once, and optionally execute the route."""

import math
import signal
import time

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import MapMetaData, OccupancyGrid, Path
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray

from . import outputs
from . import roadmap as prm
from . import search
from .cspace import inflate
from .execution import WaypointExecutor
from .grid import GridMap


INPUT_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def read_grid(message: OccupancyGrid) -> GridMap:
    """Read the supplied axis-aligned map and validate its grid data."""
    if message.header.frame_id != 'map':
        raise ValueError('Map frame must be map')
    info = message.info
    return GridMap(info.width, info.height, info.resolution, info.origin.position.x,
                   info.origin.position.y, tuple(message.data))


def read_target(message: PoseStamped) -> tuple[float, float]:
    """Read a finite two-dimensional target in map coordinates."""
    point = message.pose.position
    if message.header.frame_id != 'map':
        raise ValueError('Target frame must be map')
    if not all(math.isfinite(v) for v in (point.x, point.y, point.z)) or abs(point.z) > 1e-6:
        raise ValueError('Target must have finite coordinates and z=0')
    return point.x, point.y


class PlannerInputs(Node):
    """Use the first valid map/start/goal for one planning and execution attempt."""

    def __init__(self, parameter_overrides: list[Parameter] | None = None) -> None:
        super().__init__('planner_inputs', parameter_overrides=parameter_overrides)
        self.set_parameters([Parameter('use_sim_time', value=True)])
        defaults = {'seed': 0, 'samples': prm.DEFAULT_SAMPLES, 'neighbors': prm.DEFAULT_NEIGHBORS,
                    'max_draws': prm.DEFAULT_MAX_DRAWS, 'figure_path': 'build/hw02/planner.png',
                    'execute': False}
        values = {name: self.declare_parameter(name, value, ParameterDescriptor(read_only=True))
                  .get_parameter_value() for name, value in defaults.items()}
        self.prm_settings = {name: values[name].integer_value
                             for name in ('seed', 'samples', 'neighbors', 'max_draws')}
        self.figure_path = values['figure_path'].string_value
        self.grid: GridMap | None = None
        self.map_info: MapMetaData | None = None
        self.cspace: GridMap | None = None
        self.roadmap: prm.Roadmap | None = None
        self.path: search.Route | None = None
        self.targets: dict[str, tuple[float, float]] = {}
        self.planned = False
        self.status = 'planning'
        self.output_publishers = [
            self.create_publisher(kind, topic, INPUT_QOS)
            for kind, topic in ((OccupancyGrid, '/hw02/cspace'), (MarkerArray, '/hw02/roadmap'),
                                (Path, '/hw02/planned_path'), (String, '/hw02/planner_status'))]
        self.motion = (WaypointExecutor(self, self.report)
                       if values['execute'].bool_value else None)
        self.report('planning', 'Waiting for map, start and goal.')
        for kind, name, topic in ((OccupancyGrid, 'map', '/map'),
                                  (PoseStamped, 'start', '/hw02/start'),
                                  (PoseStamped, 'goal', '/hw02/goal')):
            self.create_subscription(kind, topic,
                                     lambda msg, key=name: self.on_input(key, msg), INPUT_QOS)

    def report(self, status: str, message: str) -> None:
        """Publish status and make failures visible in the terminal."""
        self.status = status
        self.output_publishers[-1].publish(String(data=status))
        logger = self.get_logger()
        if status == 'failed':
            logger.error(message)
        elif status == 'no_path_found':
            logger.warning(message)
        else:
            logger.info(message)

    def publish_outputs(self) -> None:
        """Publish map, graph and path once; they are visualization, not commands."""
        messages = outputs.make_messages(self.map_info, self.cspace, self.roadmap, self.path,
                                         self.get_clock().now().to_msg())
        for publisher, message in zip(self.output_publishers, messages):
            publisher.publish(message)

    def on_input(self, name: str, message: OccupancyGrid | PoseStamped) -> None:
        """Accept each static input once and ignore all subsequent publications."""
        if self.planned or (name == 'map' and self.grid is not None) or name in self.targets:
            return
        try:
            if isinstance(message, OccupancyGrid):
                self.grid, self.map_info = read_grid(message), message.info
            else:
                self.targets[name] = read_target(message)
        except ValueError as error:
            self.report('failed', f'Rejected {name}: {error}')
            return
        if self.grid is not None and len(self.targets) == 2:
            self.plan()

    def plan(self) -> None:
        """Build C-space, PRM and A* once, then publish and optionally execute."""
        if self.grid is None:
            raise RuntimeError('Planning requires the supplied map')
        self.planned = True
        self.report('planning', 'Building configuration space and PRM/A*.')
        started = time.perf_counter()
        try:
            self.cspace = inflate(self.grid)
            self.roadmap = prm.build_prm(
                self.cspace, self.targets['start'], self.targets['goal'], **self.prm_settings)
            self.path = search.plan_route(self.roadmap)
            status = 'path_found' if self.path else 'no_path_found'
            self.get_logger().info(
                f'Plan: {len(self.roadmap.points)} nodes, {self.roadmap.edge_count} edges; '
                f'{time.perf_counter() - started:.3f} s.')
            if self.figure_path:
                filename = outputs.save_figure(
                    self.figure_path, self.grid, self.cspace, self.roadmap, self.path,
                    self.prm_settings['seed'], status)
                self.get_logger().info(f'Figure saved: {filename}')
            self.publish_outputs()
            message = (f'Path found: {len(self.path.points)} waypoints; '
                       f'length={self.path.length:.3f} m.' if self.path
                       else 'No roadmap path found within the sampling budget. No motion.')
            self.report(status, message)
            if self.motion is not None and self.path is not None:
                self.motion.start(self.path)
        except (ValueError, OSError) as error:
            self.path = None
            self.publish_outputs()
            self.report('failed', f'Planning failed: {error}')


def main(args: list[str] | None = None) -> None:
    """Cancel pending movement while ROS is still alive, then shut down."""
    def interrupt(_signum: int, _frame: object) -> None:
        raise KeyboardInterrupt

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    for kind in (signal.SIGINT, signal.SIGTERM):
        signal.signal(kind, interrupt)
    node = PlannerInputs()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for kind in (signal.SIGINT, signal.SIGTERM):
            signal.signal(kind, signal.SIG_IGN)
        try:
            if node.motion is not None:
                node.motion.shutdown()
                deadline = time.monotonic() + 5
                while rclpy.ok() and node.motion.pending and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.05)
                if node.motion.pending:
                    raise RuntimeError('Cancellation not confirmed; stop/restart the simulation')
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
