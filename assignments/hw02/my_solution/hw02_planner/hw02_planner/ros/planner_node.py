"""ROS 2 node: plans on the received /map, publishes the visualisations, and drives the route one waypoint at a time.

Flow: wait for /map, /hw02/start, /hw02/goal -> inflate the map -> plan_route (Halton PRM + A*)
      -> publish cspace / roadmap / planned_path / status -> go_to each waypoint, stop on first failure.
The node never exits by itself, so after `no_path_found` it stays alive and the robot stays stopped.
"""
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from hw02_planner.planner import plan_route
from hw02_planner.prm.cspace import CSpace
from hw02_sim.robot_client import RobotClient

# Reliable + transient local: a subscriber that joins late still receives the last message.
LATCHED_QOS = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
HELPER_WAIT_SECONDS = 60.0      # wall time to wait for the go_to action server before giving up


def cspace_from_msg(msg, inflation_radius):
    """Build a CSpace from the received OccupancyGrid (row-major, data[row * width + col])."""
    info = msg.info
    grid = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
    # The message stores the resolution as float32 (0.02500000037...), which makes floor()
    # fall one cell short exactly on cell borders; rounding recovers 0.025.
    resolution = round(float(info.resolution), 6)
    return CSpace(grid, resolution, (info.origin.position.x, info.origin.position.y), inflation_radius)


def cspace_to_msg(cspace, raw_msg, stamp):
    """Inflated map as an OccupancyGrid with the same metadata as the received map."""
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.header.stamp = stamp
    msg.info = raw_msg.info
    msg.data = cspace.to_occupancy_data()
    return msg


def points_marker(marker_id, namespace, points, size, rgba, stamp):
    marker = Marker()
    marker.header.frame_id = 'map'
    marker.header.stamp = stamp
    marker.ns, marker.id = namespace, marker_id
    marker.type, marker.action = Marker.POINTS, Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.scale.x = marker.scale.y = size
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = rgba
    marker.points = [Point(x=float(x), y=float(y), z=0.02) for x, y in points]
    return marker


def roadmap_to_markers(roadmap, stamp):
    """Kept samples (blue), rejected samples (orange) and accepted edges (blue lines)."""
    edges = Marker()
    edges.header.frame_id = 'map'
    edges.header.stamp = stamp
    edges.ns, edges.id = 'roadmap_edges', 2
    edges.type, edges.action = Marker.LINE_LIST, Marker.ADD
    edges.pose.orientation.w = 1.0
    edges.scale.x = 0.005
    edges.color.r, edges.color.g, edges.color.b, edges.color.a = 0.16, 0.47, 0.84, 0.4
    # LINE_LIST draws one segment per consecutive pair of points.
    edges.points = [Point(x=float(x), y=float(y), z=0.01)
                    for i, j in roadmap.edges for x, y in (roadmap.nodes[i], roadmap.nodes[j])]
    return MarkerArray(markers=[
        points_marker(0, 'roadmap_samples', roadmap.nodes, 0.04, (0.16, 0.47, 0.84, 1.0), stamp),
        points_marker(1, 'rejected_samples', roadmap.rejected_samples, 0.03, (0.92, 0.41, 0.20, 0.7), stamp),
        edges])


def route_to_path(route, stamp):
    """Ordered start-to-goal route as nav_msgs/Path (empty when there is no route)."""
    path = Path()
    path.header.frame_id = 'map'
    path.header.stamp = stamp
    for x, y in route:
        pose = PoseStamped()
        pose.header = path.header
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.w = 1.0
        path.poses.append(pose)
    return path


class PlannerNode(Node):
    def __init__(self):
        super().__init__('hw02_planner',
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.seed = self.declare_parameter('seed', 0).value
        self.samples = self.declare_parameter('samples', 1000).value
        self.k = self.declare_parameter('k', 10).value
        self.max_edge_length = self.declare_parameter('max_edge_length', 2.0).value
        self.max_tries = self.declare_parameter('max_tries', 3).value
        self.shorten = self.declare_parameter('shorten', True).value
        self.inflation_radius = self.declare_parameter('inflation_radius', 0.30).value

        self.map_msg = None
        self.start = None
        self.goal = None
        self.state = 'waiting'                  # waiting -> executing -> finished
        self.route = []
        self.next_waypoint = 1                  # route[0] is the start, where the robot already is
        self.pending = None                     # future of the go_to in flight
        self.wait_started = time.monotonic()
        self.robot = RobotClient(self)

        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED_QOS)
        self.create_subscription(PoseStamped, '/hw02/start', self.on_start, LATCHED_QOS)
        self.create_subscription(PoseStamped, '/hw02/goal', self.on_goal, LATCHED_QOS)
        self.cspace_pub = self.create_publisher(OccupancyGrid, '/hw02/cspace', LATCHED_QOS)
        self.roadmap_pub = self.create_publisher(MarkerArray, '/hw02/roadmap', LATCHED_QOS)
        self.path_pub = self.create_publisher(Path, '/hw02/planned_path', LATCHED_QOS)
        self.status_pub = self.create_publisher(String, '/hw02/planner_status', LATCHED_QOS)
        # A wall-clock timer drives planning and execution; it keeps running while the robot moves.
        self.create_timer(0.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info('waiting for /map, /hw02/start and /hw02/goal')

    # --- inputs --------------------------------------------------------------------------
    def on_map(self, msg):
        self.map_msg = msg

    def on_start(self, msg):
        self.start = (msg.pose.position.x, msg.pose.position.y)

    def on_goal(self, msg):
        self.goal = (msg.pose.position.x, msg.pose.position.y)

    def publish_status(self, text):
        self.status_pub.publish(String(data=text))
        self.get_logger().info(f'status: {text}')

    # --- planning ------------------------------------------------------------------------
    def tick(self):
        if self.state == 'waiting' and self.map_msg and self.start and self.goal:
            self.plan_and_publish()
        elif self.state == 'executing':
            self.execution_step()

    def plan_and_publish(self):
        self.state = 'planning'
        self.publish_status('planning')
        cspace = cspace_from_msg(self.map_msg, self.inflation_radius)
        stamp = self.get_clock().now().to_msg()
        self.cspace_pub.publish(cspace_to_msg(cspace, self.map_msg, stamp))

        plan = plan_route(cspace, self.start, self.goal, self.seed, self.samples, self.k,
                          self.max_edge_length, self.max_tries, self.shorten)
        self.log_plan(plan)
        if plan.roadmap is not None:
            self.roadmap_pub.publish(roadmap_to_markers(plan.roadmap, stamp))
        self.path_pub.publish(route_to_path(plan.route if plan.found else [], stamp))

        if plan.status == 'failed':
            self.get_logger().error(plan.message)
            self.finish('failed')
        elif not plan.found:
            self.finish('no_path_found')       # never drive a partial route: the robot stays stopped
        else:
            self.publish_status('path_found')
            self.route = plan.route
            self.wait_started = time.monotonic()
            self.state = 'executing'
            self.publish_status('executing')

    def log_plan(self, plan):
        line = (f'seed={self.seed} samples={self.samples} k={self.k} max_edge_length={self.max_edge_length} '
                f'max_tries={self.max_tries} | {plan.message} | tries={plan.tries} time={plan.planning_time:.2f}s')
        if plan.roadmap is not None:
            line += f' nodes={len(plan.roadmap.nodes)} edges={len(plan.roadmap.edges)}'
        if plan.found:
            line += (f' astar_waypoints={len(plan.astar_route)} route_waypoints={len(plan.route)} '
                     f'length={plan.length:.2f}m')
        self.get_logger().info(line)

    # --- execution -----------------------------------------------------------------------
    def execution_step(self):
        if self.pending is None:
            if self.next_waypoint >= len(self.route):
                self.finish('completed')
                return
            if not self.robot.ready():
                if time.monotonic() - self.wait_started > HELPER_WAIT_SECONDS:
                    self.get_logger().error('go_to action server not available')
                    self.finish('failed')
                return
            x, y = self.route[self.next_waypoint]
            self.get_logger().info(f'go_to waypoint {self.next_waypoint}/{len(self.route) - 1}: ({x:.2f}, {y:.2f})')
            self.pending = self.robot.go_to(float(x), float(y))       # ONE destination at a time
            return
        if not self.pending.done():
            return
        result = self.pending.result()
        self.pending = None
        if not result.success:
            self.get_logger().error(f'waypoint {self.next_waypoint} failed: {result.message}')
            self.finish('failed')                                       # stop the whole sequence
            return
        self.next_waypoint += 1
        self.wait_started = time.monotonic()

    def finish(self, status):
        self.state = 'finished'
        self.publish_status(status)

    def stop_motion(self):
        """On Ctrl+C: cancel a go_to that is still running."""
        if self.pending is not None and not self.pending.done():
            self.robot.cancel()
            self.publish_status('failed')
            self.get_logger().warn('interrupted, movement cancelled')


def main():
    # Handle Ctrl+C ourselves so ROS is still up while the movement is cancelled.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.stop_motion()
        for _ in range(10):                      # let the cancel request go out before shutting down
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()