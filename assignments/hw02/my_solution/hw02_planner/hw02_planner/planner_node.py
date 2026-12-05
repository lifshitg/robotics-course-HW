from math import dist
import signal
from time import monotonic, perf_counter

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Header, String
from visualization_msgs.msg import MarkerArray

from .astar import find_path, shortcut_route
from .cspace import build_cspace
from .executor import WaypointExecutor
from .prm import build_roadmap, InvalidQuery
from .visualization import path_message, roadmap_message

MAX_PLANNING_ATTEMPTS = 3
SAMPLE_COUNT = 1500
CANCEL_GRACE = 2.0


class PlannerNode(Node):
    def __init__(self):
        super().__init__(
            'hw02_planner',
            parameter_overrides=[Parameter('use_sim_time', value=True)],
        )

        self.seed = self.declare_parameter('seed', 0).get_parameter_value().integer_value
        execute = self.declare_parameter('execute', True).get_parameter_value().bool_value
        self.shortcut = self.declare_parameter('shortcut', True).get_parameter_value().bool_value
        self.motion = WaypointExecutor(self, self.publish_status) if execute else None
        self.shutting_down = False
        self.raw_map = None
        self.blocked = None
        self.start = None
        self.goal = None

        self.qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.cspace_pub = self.create_publisher(
            OccupancyGrid, '/hw02/cspace', self.qos
        )
        self.roadmap_pub = self.create_publisher(MarkerArray, '/hw02/roadmap', self.qos)
        self.path_pub = self.create_publisher(Path, '/hw02/planned_path', self.qos)
        self.status_pub = self.create_publisher(String, '/hw02/planner_status', self.qos)
        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, self.qos
        )
        self.start_sub = self.create_subscription(
            PoseStamped, '/hw02/start', self.start_callback, self.qos
        )
        self.goal_sub = self.create_subscription(
            PoseStamped, '/hw02/goal', self.goal_callback, self.qos
        )

    def map_callback(self, msg: OccupancyGrid):
        orientation = msg.info.origin.orientation
        if msg.header.frame_id != 'map' or any((orientation.x, orientation.y, orientation.z)):
            self.get_logger().error('The map must be unrotated and in the map frame', once=True)
            return

        previous = self.raw_map
        if (
            previous is not None
            and msg.header.frame_id == previous.header.frame_id
            and msg.info == previous.info
            and msg.data == previous.data
        ):
            return

        info = msg.info
        try:
            blocked = build_cspace(
                msg.data, width=info.width, height=info.height, resolution=info.resolution
            )
        except ValueError as exc:
            self.get_logger().error(f'Cannot build configuration space: {exc}')
            return

        self.raw_map = msg
        self.blocked = blocked
        cspace = OccupancyGrid(
            header=msg.header, info=info, data=(100 * blocked.ravel()).tolist()
        )
        self.cspace_pub.publish(cspace)
        self.get_logger().info(f'Map received: {msg.info.width} × {msg.info.height}')
        self.plan_if_ready()

    def start_callback(self, msg: PoseStamped):
        position = msg.pose.position
        start = (position.x, position.y)
        if start == self.start:
            return
        self.start = start
        self.get_logger().info(f'Start received: {self.start}')
        self.plan_if_ready()

    def goal_callback(self, msg: PoseStamped):
        position = msg.pose.position
        goal = (position.x, position.y)
        if goal == self.goal:
            return
        self.goal = goal
        self.get_logger().info(f'Goal received: {self.goal}')
        self.plan_if_ready()

    def data_ready(self) -> bool:
        return (
            self.raw_map is not None
            and self.start is not None
            and self.goal is not None
        )

    def publish_status(self, status: str):
        self.status_pub.publish(String(data=status))

    def plan_if_ready(self):
        if self.shutting_down or not self.data_ready():
            return
        if self.motion is not None and self.motion.has_started:
            if self.motion.route is not None:
                self.motion.abort(
                    'Planning inputs changed during execution. Restart the simulation.'
                )
            return

        assert self.raw_map is not None and self.blocked is not None
        assert self.start is not None and self.goal is not None
        info = self.raw_map.info
        origin = (info.origin.position.x, info.origin.position.y)
        self.publish_status('planning')
        started = perf_counter()
        roadmap, route = None, None
        status = 'no_path_found'

        for attempt in range(1, MAX_PLANNING_ATTEMPTS + 1):
            seed = self.seed + attempt - 1
            sample_count = SAMPLE_COUNT * 2 ** (attempt - 1)
            try:
                roadmap = build_roadmap(
                    self.blocked, self.start, self.goal,
                    origin=origin, resolution=info.resolution,
                    sample_count=sample_count, seed=seed,
                )
            except InvalidQuery as exc:
                self.get_logger().error(f'No route to plan: {exc}')
                break
            except ValueError as exc:
                status = 'failed'
                self.get_logger().error(f'Cannot plan a route: {exc}')
                break
            route = find_path(roadmap)
            if route is not None:
                status = 'path_found'
                break

        waypoints = (
            [roadmap.points[node] for node in route]
            if roadmap is not None and route is not None
            else []
        )
        if self.shortcut:
            waypoints = shortcut_route(
                self.blocked, waypoints, origin=origin, resolution=info.resolution
            )
        elapsed = perf_counter() - started
        header = Header(
            frame_id=self.raw_map.header.frame_id, stamp=self.get_clock().now().to_msg()
        )
        self.roadmap_pub.publish(roadmap_message(roadmap, header))
        self.path_pub.publish(path_message(waypoints, header))
        self.publish_status(status)
        if route is not None and self.motion is not None:
            self.motion.start(waypoints)
        if roadmap is not None:
            edges = sum(len(neighbors) for neighbors in roadmap.adjacency) // 2
            length, driven = 'none', 'none'
            if route is not None:
                length = f'{sum(roadmap.adjacency[a][b] for a, b in zip(route, route[1:])):.3f}'
                driven = f'{sum(dist(a, b) for a, b in zip(waypoints, waypoints[1:])):.3f}'
            self.get_logger().info(
                f'{status}: seed={self.seed} final_seed={seed} samples={sample_count} '
                f'attempts={attempt} planning_time_s={elapsed:.3f} nodes={len(roadmap.points)} '
                f'edges={edges} path_length_m={length} driven_length_m={driven} '
                f'legs={max(len(waypoints) - 1, 0)}'
            )


def main(args=None):
    stopping = False

    def request_stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    handlers = {
        signum: signal.signal(signum, request_stop)
        for signum in (signal.SIGINT, signal.SIGTERM)
    }
    node = None
    try:
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        node = PlannerNode()
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.shutting_down = True
            pending = node.motion.cancel() if node.motion is not None else None
            deadline = monotonic() + CANCEL_GRACE
            while (
                pending is not None and not pending.done()
                and rclpy.ok() and monotonic() < deadline
            ):
                rclpy.spin_once(node, timeout_sec=0.05)
            node.destroy_node()
        rclpy.try_shutdown()
        for signum, handler in handlers.items():
            signal.signal(signum, handler)
