import time
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import String
from hw02_sim.robot_client import RobotClient

from .cspace import build_cspace
from .prm import build_prm
from .astar import astar
from .plot_results import save_figure


class PlannerNode(Node):

    def __init__(self):
        super().__init__('planner_node')

        # Store the received map, start and goal
        self.map_msg = None
        self.start = None
        self.goal = None

        # Planning parameters
        self.declare_parameter('seed', 0)
        self.declare_parameter('run_name', 'test')
        self.seed = self.get_parameter('seed').value
        self.run_name = self.get_parameter('run_name').value

        self.num_samples = 500
        self.k = 15
        self.max_distance = 1.2
        self.max_attempts = 3

        # Robot movement variables
        self.robot = RobotClient(self)
        self.waypoints = []
        self.waypoint_index = 0
        self.future = None
        self.stopping = False

        # QoS for static maps and targets
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        # Subscribers
        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, qos)

        self.start_sub = self.create_subscription(
            PoseStamped, '/hw02/start', self.start_callback, qos)

        self.goal_sub = self.create_subscription(
            PoseStamped, '/hw02/goal', self.goal_callback, qos)

        # Publishers
        self.cspace_pub = self.create_publisher(
            OccupancyGrid, '/hw02/cspace', qos)

        self.roadmap_pub = self.create_publisher(
            MarkerArray, '/hw02/roadmap', qos)

        self.path_pub = self.create_publisher(
            Path, '/hw02/planned_path', qos)

        self.status_pub = self.create_publisher(
            String, '/hw02/planner_status', qos)

        # Wait for all required information
        self.timer = self.create_timer(0.5, self.plan)

        self.get_logger().info('Waiting for map, start and goal...')

    def map_callback(self, msg):
        self.map_msg = msg

    def start_callback(self, msg):
        self.start = (msg.pose.position.x, msg.pose.position.y)

    def goal_callback(self, msg):
        self.goal = (msg.pose.position.x, msg.pose.position.y)

    def publish_status(self, status):

        msg = String()
        msg.data = status

        self.status_pub.publish(msg)
        self.get_logger().info(status)

    def plan(self):

        # Wait for map, start and goal
        if (self.map_msg is None or self.start is None
                or self.goal is None):
            return

        # Plan only once
        self.timer.cancel()

        self.publish_status('planning')
        planning_start = time.perf_counter()

        # Read map information and convert to a 2D matrix
        info = self.map_msg.info
        resolution = info.resolution

        origin = (
            info.origin.position.x,
            info.origin.position.y
        )

        raw_map = np.array(self.map_msg.data).reshape(
            info.height, info.width)

        # Build and publish the configuration space
        cspace = build_cspace(raw_map, resolution)

        msg = OccupancyGrid()
        msg.header = self.map_msg.header
        msg.info = info
        msg.data = cspace.flatten().tolist()

        self.cspace_pub.publish(msg)

        # Build PRM and search with A* (at most three attempts)
        path = None

        for attempt in range(self.max_attempts):

            samples = self.num_samples * (attempt + 1)
            seed = self.seed + attempt

            self.get_logger().info(
                f'Attempt {attempt + 1}: {samples} samples, seed={seed}')

            try:
                nodes, graph = build_prm(
                    cspace,
                    resolution,
                    origin,
                    self.start,
                    self.goal,
                    num_samples=samples,
                    k=self.k,
                    max_distance=self.max_distance,
                    seed=seed
                )

            except ValueError as error:
                self.get_logger().error(str(error))
                self.publish_status('failed')
                return

            path = astar(nodes, graph)

            if path is not None:
                break

        # Measure planning time before drawing or saving figures
        planning_time = time.perf_counter() - planning_start

        edges = sum(len(n) for n in graph) // 2

        self.get_logger().info(f'Nodes: {len(nodes)}')
        self.get_logger().info(f'Edges: {edges}')
        self.get_logger().info(
            f'Planning time: {planning_time:.3f} seconds')

        # Publish the roadmap and path (empty if no path was found)
        self.publish_roadmap(nodes, graph)
        self.publish_path(nodes, path if path is not None else [])

        # Save a figure for both successful and blocked runs
        try:
            filename = save_figure(
                raw_map,
                cspace,
                nodes,
                graph,
                path,
                resolution,
                origin,
                self.run_name
            )

            self.get_logger().info(f'Figure saved: {filename}')

        except Exception as error:
            self.get_logger().error(f'Could not save figure: {error}')
            self.publish_status('failed')
            return

        # Do not move if the roadmap has no path to the goal
        if path is None:
            self.publish_status('no_path_found')
            return

        # Calculate the length of the selected path
        length = 0.0

        for i in range(len(path) - 1):
            length += graph[path[i]][path[i + 1]]

        self.get_logger().info(f'Waypoints: {len(path)}')
        self.get_logger().info(
            f'Path length: {length:.3f} meters')

        self.publish_status('path_found')

        # Skip the start because the simulation was restarted there
        self.waypoints = [nodes[i] for i in path[1:]]

        if not self.robot.ready():
            self.get_logger().error('Movement helper is not ready')
            self.publish_status('failed')
            return

        self.publish_status('executing')
        self.move_next()

    def move_next(self):

        # Do not send new requests during shutdown
        if self.stopping:
            return

        # Check if all waypoints were completed
        if self.waypoint_index >= len(self.waypoints):
            self.publish_status('completed')
            return

        # Send one waypoint and wait asynchronously for its result
        x, y = self.waypoints[self.waypoint_index]

        self.get_logger().info(
            f'Moving to waypoint {self.waypoint_index + 1}/'
            f'{len(self.waypoints)}: ({x:.2f}, {y:.2f})')

        self.future = self.robot.go_to(float(x), float(y))
        self.future.add_done_callback(self.movement_done)

    def movement_done(self, future):

        if self.stopping:
            return

        # Stop the sequence if the movement failed
        try:
            result = future.result()

        except Exception as error:
            self.get_logger().error(str(error))
            self.publish_status('failed')
            return

        if not result.success:
            self.get_logger().error(result.message)
            self.publish_status('failed')
            return

        # Continue only after a successful movement
        self.get_logger().info('Waypoint reached')

        self.waypoint_index += 1
        self.move_next()

    def publish_roadmap(self, nodes, graph):

        # Marker for sampled points
        points = Marker()

        points.header.frame_id = 'map'
        points.header.stamp = self.get_clock().now().to_msg()

        points.ns = 'roadmap'
        points.id = 0
        points.type = Marker.POINTS
        points.action = Marker.ADD

        points.pose.orientation.w = 1.0

        points.scale.x = 0.05
        points.scale.y = 0.05

        points.color.b = 1.0
        points.color.a = 1.0

        for x, y in nodes:

            p = Point()

            p.x = float(x)
            p.y = float(y)
            p.z = 0.05

            points.points.append(p)

        # Marker for accepted edges
        lines = Marker()

        lines.header = points.header

        lines.ns = 'roadmap'
        lines.id = 1
        lines.type = Marker.LINE_LIST
        lines.action = Marker.ADD

        lines.pose.orientation.w = 1.0

        lines.scale.x = 0.01

        lines.color.b = 1.0
        lines.color.a = 0.3

        # Draw each undirected edge only once
        for i, neighbors in enumerate(graph):

            for j in neighbors:

                if j > i:

                    for index in [i, j]:

                        p = Point()

                        p.x = float(nodes[index][0])
                        p.y = float(nodes[index][1])
                        p.z = 0.04

                        lines.points.append(p)

        markers = MarkerArray()
        markers.markers = [points, lines]

        self.roadmap_pub.publish(markers)

    def publish_path(self, nodes, path):

        # Publish the ordered start-to-goal path
        msg = Path()

        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()

        for index in path:

            pose = PoseStamped()

            pose.header = msg.header

            pose.pose.position.x = float(nodes[index][0])
            pose.pose.position.y = float(nodes[index][1])

            pose.pose.orientation.w = 1.0

            msg.poses.append(pose)

        self.path_pub.publish(msg)


def main():

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    node = PlannerNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.get_logger().info('Stopping planner')

    finally:

        # Cancel active movement before shutting down
        node.stopping = True
        node.robot.cancel()

        deadline = time.monotonic() + 2.0

        while (rclpy.ok() and node.future is not None
               and not node.future.done()
               and time.monotonic() < deadline):

            rclpy.spin_once(node, timeout_sec=0.1)

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
