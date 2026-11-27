"""Receive a map, plan PRM/A*, publish results and optionally execute waypoints."""

from copy import deepcopy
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
from .cspace import inflate, point_is_free
from .execution import WaypointExecutor
from .grid import GridMap


INPUT_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def read_grid(message: OccupancyGrid) -> GridMap:
    """Validate the supplied planar map without changing its raw occupancy."""
    origin, info = message.info.origin, message.info
    q = origin.orientation
    values = (origin.position.z, q.x, q.y, q.z, q.w)
    if message.header.frame_id != 'map':
        raise ValueError('Map frame must be map')
    if not all(math.isfinite(v) for v in values):
        raise ValueError('Map origin pose must be finite')
    if any(abs(v) > 1e-6 for v in values[:-1]) or not math.isclose(abs(q.w), 1, abs_tol=1e-6):
        raise ValueError('Only a planar map with identity origin rotation is supported')
    return GridMap(info.width, info.height, info.resolution, origin.position.x,
                   origin.position.y, tuple(message.data))


def read_target(message: PoseStamped) -> tuple[float, float]:
    """Read a finite map-frame target; heading is handled by the movement helper."""
    point = message.pose.position
    if message.header.frame_id != 'map':
        raise ValueError('Target frame must be map')
    if not all(math.isfinite(v) for v in (point.x, point.y, point.z)):
        raise ValueError('Target coordinates must be finite')
    if abs(point.z) > 1e-6:
        raise ValueError('Target z must be zero')
    return point.x, point.y


class PlannerInputs(Node):
    """Cache one plan per input set; movement remains startup-only opt-in."""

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
        execute = values['execute'].bool_value
        self.grid: GridMap | None = None
        self.cspace: GridMap | None = None
        self.map_info: MapMetaData | None = None
        self.roadmap: prm.Roadmap | None = None
        self.path: search.Route | None = None
        self.targets: dict[str, tuple[float, float]] = {}
        self.ready = False
        self.status = 'planning'
        self.publishers_by_output = [
            self.create_publisher(kind, topic, INPUT_QOS)
            for kind, topic in ((OccupancyGrid, '/hw02/cspace'), (MarkerArray, '/hw02/roadmap'),
                                (Path, '/hw02/planned_path'), (String, '/hw02/planner_status'))]
        self.motion = WaypointExecutor(self, self.on_motion_status) if execute else None
        self.publish_outputs('planning')
        for kind, name, topic in ((OccupancyGrid, 'map', '/map'),
                                  (PoseStamped, 'start', '/hw02/start'),
                                  (PoseStamped, 'goal', '/hw02/goal')):
            self.create_subscription(kind, topic,
                                     lambda msg, key=name: self.on_input(key, msg), INPUT_QOS)
        self.get_logger().info(f'Waiting for map/start/goal; execute={execute}.')

    def clear_plan(self) -> None:
        """Invalidate cached results and cancel an existing mission."""
        self.ready = False
        self.roadmap = self.path = None
        if self.motion is not None:
            self.motion.cancel('Planning inputs changed; restart simulation and node')

    def on_motion_status(self, status: str, message: str) -> None:
        """Publish execution progress without re-rendering the entire roadmap."""
        if status == 'failed':
            self.clear_plan()
            self.get_logger().error(message)
            self.publish_outputs(status)
        else:
            self.status = status
            self.publishers_by_output[-1].publish(String(data=status))
            self.get_logger().info(message)

    def publish_outputs(self, status: str) -> None:
        """Publish a complete snapshot; errors cannot leave a stale selected path."""
        self.status = status
        if status in ('planning', 'failed'):
            try:
                outputs.remove_figure(self.figure_path)
            except (OSError, ValueError) as error:
                self.get_logger().error(f'Cannot clear previous figure: {error}')
                self.status, self.path = 'failed', None
        messages = outputs.make_messages(self.map_info, self.cspace, self.roadmap, self.path,
                                         self.get_clock().now().to_msg())
        for publisher, message in zip(
            self.publishers_by_output, (*messages, String(data=self.status)),
        ):
            publisher.publish(message)

    def on_input(self, name: str, message: OccupancyGrid | PoseStamped) -> None:
        """Validate changed inputs through one invalidation and error path."""
        try:
            if isinstance(message, OccupancyGrid):
                grid = read_grid(message)
                changed, info_changed = grid != self.grid, message.info != self.map_info
                self.grid, self.map_info = grid, deepcopy(message.info)
                if not changed:
                    if info_changed:
                        self.publish_outputs(self.status)
                    return
                self.cspace = None
                self.clear_plan()
                self.cspace = inflate(grid)
            else:
                target = read_target(message)
                if self.targets.get(name) == target:
                    return
                self.targets[name] = target
                self.clear_plan()
        except ValueError as error:
            if name == 'map':
                self.grid = self.cspace = None
            else:
                self.targets.pop(name, None)
            self.clear_plan()
            self.get_logger().error(f'Rejected {name}: {error}')
            self.publish_outputs('failed')
            return
        self.check_ready()

    def check_ready(self) -> None:
        """Validate inputs and run one bounded planning attempt, including no-path."""
        if self.ready or (self.motion is not None and self.motion.state == 'failed'):
            return
        if self.grid is None or self.cspace is None or len(self.targets) != 2:
            self.publish_outputs('failed' if self.status == 'failed' else 'planning')
            return
        stage, started = 'Inputs not ready', time.perf_counter()
        try:
            for point in self.targets.values():
                self.cspace.world_to_grid(*point)
            for name, point in self.targets.items():
                if not point_is_free(self.cspace, point):
                    raise ValueError(f'{name} touches a configuration-space obstacle')
            self.ready = True
            self.publish_outputs('planning')
            if self.status == 'failed':
                return
            stage = 'Roadmap construction failed'
            self.roadmap = prm.build_prm(
                self.cspace, self.targets['start'], self.targets['goal'], **self.prm_settings)
            stage = 'Route planning failed'
            self.path = search.plan_route(self.cspace, self.roadmap)
            status = 'path_found' if self.path else 'no_path_found'
            self.get_logger().info(
                f'Plan: seed={self.prm_settings["seed"]}; {len(self.roadmap.points)} nodes, '
                f'{self.roadmap.edge_count} edges; {time.perf_counter() - started:.3f} s.')
            if self.path:
                self.get_logger().info(
                    f'Path found: {len(self.path.points)} waypoints; '
                    f'length={self.path.length:.3f} m.')
            else:
                self.get_logger().warning(
                    'No roadmap path found in this bounded graph. No motion.')
            stage = 'Figure export failed'
            if self.figure_path:
                filename = outputs.save_figure(
                    self.figure_path, self.grid, self.cspace, self.roadmap, self.path,
                    self.prm_settings['seed'], status)
                self.get_logger().info(f'Figure saved: {filename}')
            self.publish_outputs(status)
            if self.motion is not None and self.path is not None:
                stage = 'Cannot start execution'
                self.motion.start(self.path, self.cspace)
        except (ValueError, OSError) as error:
            self.path = None
            self.get_logger().error(f'{stage}: {error}')
            self.publish_outputs('failed')


def main(args: list[str] | None = None) -> None:
    """Keep ROS alive during cancellation before destroying the node."""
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
                    node.get_logger().error('Cancellation not confirmed; stop/restart simulation')
                    raise RuntimeError('Movement cancellation was not confirmed')
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
