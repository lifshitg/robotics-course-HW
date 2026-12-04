import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from hw02_sim.map_server import MAP_QOS
from hw02_sim.robot_client import RobotClient

from . import astar
from .cspace import CSpace
from .prm import Roadmap


def _point(x, y, z=0.0):
    p = Point()
    p.x, p.y, p.z = float(x), float(y), float(z)
    return p


class Planner(Node):
    def __init__(self):
        super().__init__('hw02_planner')
        self.set_parameters([Parameter('use_sim_time', value=True)])
        self.declare_parameter('num_samples', 3000)
        self.declare_parameter('k_neighbors', 15)
        self.declare_parameter('seed', 0)
        self.declare_parameter('max_retries', 2)
        self.declare_parameter('execute', True)

        self.map = None
        self.start = None
        self.goal = None
        self.phase = 'waiting'
        self.waypoints = []
        self.index = 0
        self.future = None
        self.robot = RobotClient(self)

        self.cspace_pub = self.create_publisher(OccupancyGrid, '/hw02/cspace', MAP_QOS)
        self.roadmap_pub = self.create_publisher(MarkerArray, '/hw02/roadmap', MAP_QOS)
        self.path_pub = self.create_publisher(Path, '/hw02/planned_path', MAP_QOS)
        self.status_pub = self.create_publisher(String, '/hw02/planner_status', MAP_QOS)

        self.create_subscription(OccupancyGrid, '/map', self.on_map, MAP_QOS)
        self.create_subscription(PoseStamped, '/hw02/start', self.on_start, MAP_QOS)
        self.create_subscription(PoseStamped, '/hw02/goal', self.on_goal, MAP_QOS)
        self.create_timer(0.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_map(self, message):
        self.map = message

    def on_start(self, message):
        self.start = (message.pose.position.x, message.pose.position.y)

    def on_goal(self, message):
        self.goal = (message.pose.position.x, message.pose.position.y)

    def status(self, text):
        self.status_pub.publish(String(data=text))

    def stamp(self):
        return self.get_clock().now().to_msg()

    def tick(self):
        if self.phase == 'waiting':
            if self.map is not None and self.start is not None and self.goal is not None:
                self.plan()
        elif self.phase == 'executing':
            self.drive()

    def plan(self):
        self.phase = 'planning'
        self.status('planning')
        info = self.map.info
        grid = np.asarray(self.map.data, dtype=np.int8).reshape(info.height, info.width)
        cspace = CSpace(grid, info.resolution, (info.origin.position.x, info.origin.position.y))
        self.publish_cspace(cspace)

        seed = self.get_parameter('seed').value
        base = self.get_parameter('num_samples').value
        k = self.get_parameter('k_neighbors').value
        retries = self.get_parameter('max_retries').value

        roadmap = None
        order = None
        samples = base
        started = time.perf_counter()
        for attempt in range(retries + 1):
            rng = np.random.default_rng(seed + attempt)
            roadmap = Roadmap(cspace, samples, k, rng)
            start_index = roadmap.add_node(self.start)
            goal_index = roadmap.add_node(self.goal)
            order = astar.search(roadmap.nodes, roadmap.edges, start_index, goal_index)
            if order is not None:
                break
            samples *= 2
        elapsed = time.perf_counter() - started
        self.publish_roadmap(roadmap)

        if order is None:
            self.status('no_path_found')
            self.phase = 'stopped'
            self.get_logger().info(
                f'no_path_found: {roadmap.samples} samples, {roadmap.edge_count()} edges, {elapsed:.2f}s')
            return

        route = astar.shortcut([roadmap.nodes[i] for i in order], cspace)
        self.publish_path(route)
        self.status('path_found')
        self.get_logger().info(
            f'path_found: {roadmap.samples} samples, {roadmap.edge_count()} edges, '
            f'{len(route)} waypoints, {astar.length(route):.2f} m, {elapsed:.2f}s')
        self.waypoints = route[1:]
        self.index = 0
        if self.get_parameter('execute').value:
            self.phase = 'executing'
            self.status('executing')
        else:
            self.phase = 'stopped'
            self.status('completed')

    def drive(self):
        if self.future is None:
            if self.index >= len(self.waypoints):
                self.phase = 'stopped'
                self.status('completed')
                self.get_logger().info('completed')
                return
            if not self.robot.ready():
                return
            x, y = self.waypoints[self.index]
            self.future = self.robot.go_to(x, y)
            return
        if not self.future.done():
            return
        result = self.future.result()
        self.future = None
        if result is None or not result.success:
            self.phase = 'stopped'
            self.status('failed')
            self.get_logger().warning(f'failed: {result.message if result else "no result"}')
            return
        self.index += 1

    def publish_cspace(self, cspace):
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.header.stamp = self.stamp()
        grid.info = self.map.info
        grid.data = np.where(cspace.occupied, 100, 0).astype(np.int8).ravel().tolist()
        self.cspace_pub.publish(grid)

    def publish_roadmap(self, roadmap):
        edges = Marker()
        edges.header.frame_id = 'map'
        edges.header.stamp = self.stamp()
        edges.ns, edges.id, edges.type, edges.action = 'edges', 0, Marker.LINE_LIST, Marker.ADD
        edges.scale.x = 0.008
        edges.color = ColorRGBA(r=0.55, g=0.55, b=0.6, a=0.6)
        edges.pose.orientation.w = 1.0
        for i, j in roadmap.edge_list:
            edges.points.append(_point(*roadmap.nodes[i], z=0.02))
            edges.points.append(_point(*roadmap.nodes[j], z=0.02))
        nodes = Marker()
        nodes.header.frame_id = 'map'
        nodes.header.stamp = self.stamp()
        nodes.ns, nodes.id, nodes.type, nodes.action = 'samples', 1, Marker.SPHERE_LIST, Marker.ADD
        nodes.scale.x = nodes.scale.y = nodes.scale.z = 0.04
        nodes.color = ColorRGBA(r=0.1, g=0.45, b=0.9, a=0.9)
        nodes.pose.orientation.w = 1.0
        for x, y in roadmap.nodes:
            nodes.points.append(_point(x, y, z=0.02))
        self.roadmap_pub.publish(MarkerArray(markers=[edges, nodes]))

    def publish_path(self, route):
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.stamp()
        for x, y in route:
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_pub.publish(path)


def main(args=None):
    rclpy.init(args=args)
    node = Planner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.robot.cancel()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
