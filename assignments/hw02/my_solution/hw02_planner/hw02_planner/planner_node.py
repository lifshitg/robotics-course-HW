import math
import time
import copy
import numpy as np
import rclpy

from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import String

from hw02_sim.robot_client import RobotClient
from hw02_sim.map_server import MAP_QOS

from .cspace import build_cspace
from .prm import build_prm
from .astar import astar


class Planner(Node):

    def __init__(self):
        super().__init__('hw02_planner')

        self.set_parameters([
            rclpy.parameter.Parameter('use_sim_time', value=True)
        ])

        self.declare_parameter('seed', 0)

        self.map_msg = None
        self.start = None
        self.goal = None

        self.robot = RobotClient(self)

        self.create_subscription(
            OccupancyGrid, '/map', self.on_map, MAP_QOS
        )

        self.create_subscription(
            PoseStamped, '/hw02/start', self.on_start, MAP_QOS
        )

        self.create_subscription(
            PoseStamped, '/hw02/goal', self.on_goal, MAP_QOS
        )

        self.cs_pub = self.create_publisher(
            OccupancyGrid, '/hw02/cspace', MAP_QOS
        )

        self.roadmap_pub = self.create_publisher(
            MarkerArray, '/hw02/roadmap', MAP_QOS
        )

        self.path_pub = self.create_publisher(
            Path, '/hw02/planned_path', MAP_QOS
        )

        self.status_pub = self.create_publisher(
            String, '/hw02/planner_status', MAP_QOS
        )

    def on_map(self, msg):
        self.map_msg = msg

    def on_start(self, msg):
        self.start = (msg.pose.position.x, msg.pose.position.y)

    def on_goal(self, msg):
        self.goal = (msg.pose.position.x, msg.pose.position.y)

    def status(self, value):
        self.status_pub.publish(String(data=value))
        self.get_logger().info(value)

    def ready(self):
        return (
            self.map_msg is not None
            and self.start is not None
            and self.goal is not None
            and self.robot.ready()
        )

    def publish_cspace(self, cs):
        msg = copy.deepcopy(self.map_msg)
        msg.data = (cs.astype(np.int8) * 100).ravel().tolist()
        self.cs_pub.publish(msg)

    def publish_roadmap(self, nodes, graph):

        points = Marker()
        points.header.frame_id = 'map'
        points.ns = 'samples'
        points.id = 0
        points.type = Marker.POINTS
        points.action = Marker.ADD
        points.pose.orientation.w = 1.0
        points.scale.x = 0.035
        points.scale.y = 0.035
        points.color.b = 1.0
        points.color.a = 1.0

        for x, y in nodes:
            points.points.append(
                Point(x=float(x), y=float(y), z=0.05)
            )

        edges = Marker()
        edges.header.frame_id = 'map'
        edges.ns = 'edges'
        edges.id = 1
        edges.type = Marker.LINE_LIST
        edges.action = Marker.ADD
        edges.pose.orientation.w = 1.0
        edges.scale.x = 0.008
        edges.color.r = 0.5
        edges.color.g = 0.5
        edges.color.b = 0.5
        edges.color.a = 0.4

        for i, neighbors in graph.items():
            for j, _ in neighbors:
                if j <= i:
                    continue

                for index in (i, j):
                    x, y = nodes[index]
                    edges.points.append(
                        Point(x=float(x), y=float(y), z=0.03)
                    )

        msg = MarkerArray()
        msg.markers = [points, edges]
        self.roadmap_pub.publish(msg)

    def publish_path(self, nodes, path):
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()

        for i in path:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = float(nodes[i][0])
            pose.pose.position.y = float(nodes[i][1])
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)

        self.path_pub.publish(msg)

    def wait(self, condition, timeout):
        deadline = time.monotonic() + timeout

        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

            if condition():
                return True

        return False

    def run(self):

        if not self.wait(self.ready, 30):
            self.status('failed')
            return False

        self.status('planning')

        info = self.map_msg.info
        res = info.resolution

        origin = (
            info.origin.position.x,
            info.origin.position.y
        )

        grid = np.asarray(self.map_msg.data).reshape(
            info.height, info.width
        )

        cs = build_cspace(grid, res)
        self.publish_cspace(cs)

        seed = self.get_parameter('seed').value
        path = None
        t0 = time.perf_counter()

        for attempt in range(3):

            nodes, graph = build_prm(
                cs, res, origin,
                self.start, self.goal,
                n_samples=500 * (attempt + 1),
                k=15,
                max_distance=1.5,
                seed=seed + attempt
            )

            path = astar(nodes, graph)

            if path is not None:
                break

        self.publish_roadmap(nodes, graph)

        self.get_logger().info(
            f'Planning time: {time.perf_counter()-t0:.3f}s; '
            f'Nodes: {len(nodes)}; '
            f'Edges: {sum(map(len,graph.values()))//2}; '
            f'Attempts: {attempt+1}'
        )

        if path is None:
            self.publish_path(nodes, [])
            self.status('no_path_found')
            start_time = self.get_clock().now()
            self.wait(
                lambda: (
                    self.get_clock().now() - start_time
                ).nanoseconds >= 4_000_000_000,
                30
            )
            return True

        length = sum(
            math.dist(nodes[a], nodes[b])
            for a, b in zip(path, path[1:])
        )

        self.get_logger().info(
            f'Path length: {length:.3f}m'
        )

        self.publish_path(nodes, path)
        self.status('path_found')
        self.status('executing')

        for index in path[1:]:

            x, y = nodes[index]

            self.get_logger().info(
                f'Waypoint: ({x:.3f}, {y:.3f})'
            )

            future = self.robot.go_to(float(x), float(y))

            if not self.wait(future.done, 135):
                self.robot.cancel()
                self.status('failed')
                return False

            result = future.result()

            if not result.success:
                self.get_logger().error(result.message)
                self.status('failed')
                return False

        self.status('completed')

        start_time = self.get_clock().now()
        self.wait(
            lambda: (
                self.get_clock().now() - start_time
            ).nanoseconds >= 4_000_000_000,
            30
        )

        return True


def main():
    rclpy.init()
    node = Planner()

    try:
        return 0 if node.run() else 1
    except KeyboardInterrupt:
        return 1
    except Exception as exc:
        node.get_logger().error(str(exc))
        node.status('failed')
        return 1
    finally:
        node.robot.cancel()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
