from pathlib import Path as FilePath
import time
import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped
from hw02_sim.robot_client import RobotClient
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from . import planning

# Keeps the last message for subscribers that join late
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Planner(Node):
    def __init__(self):
        super().__init__('hw02_planner')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.seed = self.declare_parameter('seed', 0).value
        self.batch_size = self.declare_parameter('batch_size', 500).value
        self.k_neighbors = self.declare_parameter('k_neighbors', 15).value
        self.max_retries = self.declare_parameter('max_retries', 3).value
        self.layout = self.declare_parameter('layout', 'unknown').value
        self.figure_dir = self.declare_parameter(
            'figure_dir', 'assignments/hw02/my_solution/figures').value

        self.map = None
        self.start = None
        self.goal = None
        self.planned = False
        self.waypoints = []
        self.future = None 
        self.robot = RobotClient(self)

        self.status_pub = self.create_publisher(String, '/hw02/planner_status', LATCHED)
        self.cspace_pub = self.create_publisher(OccupancyGrid, '/hw02/cspace', LATCHED)
        self.roadmap_pub = self.create_publisher(MarkerArray, '/hw02/roadmap', LATCHED)
        self.path_pub = self.create_publisher(Path, '/hw02/planned_path', LATCHED)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.create_subscription(PoseStamped, '/hw02/start', self.on_start, LATCHED)
        self.create_subscription(PoseStamped, '/hw02/goal', self.on_goal, LATCHED)
        self.create_timer(0.1, self.tick)

    def on_map(self, message):
        self.map = message

    def on_start(self, message):
        self.start = (message.pose.position.x, message.pose.position.y)

    def on_goal(self, message):
        self.goal = (message.pose.position.x, message.pose.position.y)

    def set_status(self, text):
        self.status_pub.publish(String(data=text))
        self.get_logger().info(f'status: {text}')

    def tick(self): # Plan and execute movement
        if not self.planned:
            if self.map is None or self.start is None or self.goal is None:
                return
            if not self.robot.ready():
                return
            self.planned = True
            self.set_status('planning')
            try:
                path = self.plan()
            except Exception as error:
                self.get_logger().error(f'Planning failed: {error!r}')
                self.set_status('failed')
                return
            if path is None:
                self.set_status('no_path_found')
                return
            self.set_status('path_found')
            self.waypoints = path[1:]
            self.set_status('executing')
            self.send_next()
        elif self.future is not None and self.future.done():
            result = self.future.result()
            self.future = None
            if not result.success:
                self.waypoints = []  # stop
                self.get_logger().error(f'Movement failed: {result.message}')
                self.set_status('failed')
            elif self.waypoints:
                self.send_next()
            else:
                self.set_status('completed')

    def send_next(self):
        x, y = self.waypoints.pop(0)
        self.get_logger().info(f'go_to ({x:.2f}, {y:.2f})')
        self.future = self.robot.go_to(x, y)

    def plan(self):
        info = self.map.info
        origin = (info.origin.position.x, info.origin.position.y)
        resolution = info.resolution
        grid = np.asarray(self.map.data, dtype=np.int8).reshape(info.height, info.width)
        began = time.perf_counter()
        cspace = planning.inflate(grid, resolution, 0.30)   # 0.25 m robot + 0.05 m margin
        nodes, graph, path, retries = self.search(cspace, origin, resolution)
        elapsed = time.perf_counter() - began

        edges = sum(len(neighbours) for neighbours in graph.values()) // 2
        length = 0.0 if path is None else planning.path_length(path)
        self.get_logger().info(
            f'RESULT seed={self.seed} batch={self.batch_size} k={self.k_neighbors} '
            f'retries={retries} time={elapsed:.2f}s nodes={len(nodes)} edges={edges} '
            f'length={length:.2f}m found={path is not None}')
        self.publish_cspace(cspace)
        self.publish_roadmap(nodes, graph)
        if path is not None:
            self.publish_path(path)
        self.save_figure(grid, cspace, origin, resolution, nodes, graph, path)
        return path

    def save_figure(self, grid, cspace, origin, resolution, nodes, graph, path):
        try:
            folder = FilePath(self.figure_dir).resolve()
            folder.mkdir(parents=True, exist_ok=True)
            filename = folder / f'{self.layout}_seed{self.seed}.png'
            planning.save_figure(filename, grid, cspace, origin, resolution,
                                 nodes, graph, self.start, self.goal, path)
            self.get_logger().info(f'Saved figure: {filename}')
        except Exception as error:
            self.get_logger().error(f'Could not save figure: {error!r}')

    def search(self, cspace, origin, resolution):
        for point in (self.start, self.goal):
            if not planning.point_free(cspace, point, origin, resolution):
                raise ValueError(f'start or goal is blocked: {point}')
        rng = np.random.default_rng(self.seed)
        samples = []
        for retries in range(self.max_retries + 1):
            samples += planning.sample_free(cspace, origin, resolution,
                                            self.batch_size, rng)
            nodes = [self.start, self.goal] + samples
            graph = planning.build_prm(cspace, origin, resolution, nodes,
                                       self.k_neighbors)
            indices = planning.astar(nodes, graph, 0, 1)
            if indices is not None:
                return nodes, graph, [nodes[i] for i in indices], retries
            self.get_logger().info(f'No path with {len(samples)} samples')
        return nodes, graph, None, retries

    def publish_cspace(self, cspace):
        message = OccupancyGrid()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        message.info = self.map.info
        message.data = [100 if blocked else 0 for blocked in cspace.ravel()]
        self.cspace_pub.publish(message)

    def publish_roadmap(self, nodes, graph):
        dots = Marker()
        dots.header.frame_id = 'map'
        dots.ns = 'roadmap'
        dots.id = 0
        dots.type = Marker.POINTS
        dots.pose.orientation.w = 1.0
        dots.scale.x = dots.scale.y = 0.04
        dots.color.a = 1.0
        dots.points = [Point(x=float(x), y=float(y)) for x, y in nodes]

        lines = Marker()
        lines.header.frame_id = 'map'
        lines.ns = 'roadmap'
        lines.id = 1
        lines.type = Marker.LINE_LIST
        lines.pose.orientation.w = 1.0
        lines.scale.x = 0.005
        lines.color.r = lines.color.g = lines.color.b = 0.5
        lines.color.a = 1.0
        points = []
        for i in graph:
            for j, _ in graph[i]:
                if i < j:
                    points.append(dots.points[i])
                    points.append(dots.points[j])
        lines.points = points

        self.roadmap_pub.publish(MarkerArray(markers=[dots, lines]))

    def publish_path(self, path):
        message = Path()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        for x, y in path:
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.w = 1.0
            message.poses.append(pose)
        self.path_pub.publish(message)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = Planner()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.robot.cancel()
        deadline = time.monotonic() + 2.0
        while (node.future is not None and not node.future.done()
               and time.monotonic() < deadline):
            rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
