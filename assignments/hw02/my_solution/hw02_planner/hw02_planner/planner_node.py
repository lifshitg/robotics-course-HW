
import rclpy
from rclpy.node import Node

import numpy as np
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from scipy.ndimage import binary_dilation #for occupancy inflation of 0.3 meter radius

from .prm import build_prm
from .A_star import a_star

import math
import time

from hw02_sim.robot_client import RobotClient
from rclpy.signals import SignalHandlerOptions

#for publishing as required
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import OccupancyGrid, Path
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import String, Bool
from .collisions import is_edge_free


def inflate(occupied, resolution, radius=0.30):

    # Maximum number of neighboring cells to examine
    cells = int(np.ceil(radius / resolution)) + 1

    # Generate offsets around an occupied cell
    y, x = np.mgrid[-cells:cells+1, -cells:cells+1] 

    # Minimum distances between grid-cell areas
    dx = np.maximum(np.abs(x) - 1, 0) * resolution
    dy = np.maximum(np.abs(y) - 1, 0) * resolution
    footprint = np.hypot(dx, dy) <= radius + 1e-9

    # Inflate the occupied cells
    return binary_dilation(occupied, structure=footprint)


class PlannerNode(Node):
    def __init__(self):
        super().__init__('hw02_planner')
        self.set_parameters([rclpy.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])

        self.map = None
        self.configSpace = None
        self.start = None
        self.goal = None
        self.robot_pose = None
        self.ready = False
        self.map_received = False
        self.no_path_since = None

        # PRM
        self.N = 200
        self.R = 1.0
        self.seed = self.declare_parameter('seed', 0).value
        self.points = None
        self.graph = None
        self.path = None


        # Robot execution
        self.robot = RobotClient(self)
        self.future = None
        self.waypoint = 0
        self.status = None

        # Robot feedback
        self.collision = False
        self.pose_time = 0.0
        self.contact_time = 0.0
        self.deadline = time.monotonic() + 30.0


        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )


        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)

        self.create_subscription(PoseStamped, '/hw02/start', self.on_start, qos)

        self.create_subscription(PoseStamped, '/hw02/goal', self.on_goal, qos)

        self.create_subscription(PoseStamped, '/hw02/robot_pose', self.on_robot_pose, 10)

        self.create_subscription(Bool, '/hw02/collision', self.on_collision, 10)


        self.cspace_publisher = self.create_publisher(OccupancyGrid, '/hw02/cspace', qos)

        self.roadmap_publisher = self.create_publisher(MarkerArray, '/hw02/roadmap', qos)

        self.path_publisher = self.create_publisher(Path, '/hw02/planned_path', qos)

        self.status_publisher = self.create_publisher(String, '/hw02/planner_status', qos)


        self.get_logger().info('Planner initialized')

    def publish_status(self, status):
        self.status = status
        msg = String()
        msg.data = status
        self.status_publisher.publish(msg)
        self.get_logger().info(f'Status published: {status}')

    def publish_path(self):
        if self.path is None:
            self.get_logger().warn('No path to publish')
            return

        path_msg = Path()
        path_msg.header.frame_id = self.map.header.frame_id
        path_msg.header.stamp = self.get_clock().now().to_msg()

        for x, y in self.path:
            pose = PoseStamped()
            pose.header = path_msg.header
        
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0  # No rotation
            path_msg.poses.append(pose)

        self.path_publisher.publish(path_msg)
        self.get_logger().info('Path published')

    def on_collision(self, msg):
        #The |= operator performs a Boolean OR
        self.collision |= msg.data
        self.contact_time = time.monotonic()

    def movement_ready(self):
        now = time.monotonic()

        return (self.robot.ready()
            and self.robot_pose is not None
            and now - self.pose_time < 1.0
            and now - self.contact_time < 1.0)

    def publish_roadmap(self):

        nodes = Marker()
        edges = Marker()

        # Common marker configuration
        for i, marker in enumerate((nodes, edges)):

            marker.header.frame_id = 'map'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'prm'
            marker.id = i
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.color.a = 1.0

        # Roadmap nodes
        nodes.type = Marker.POINTS
        nodes.scale.x = 0.05
        nodes.scale.y = 0.05
        nodes.color.b = 1.0

        nodes.points = [Point(x=float(x), y=float(y), z=0.03) for x, y in self.points]

        # Roadmap edges
        edges.type = Marker.LINE_LIST
        edges.scale.x = 0.01
        edges.color.g = 0.7

        for i, neighbors in self.graph.items():
            for j in neighbors:

                # Publish each undirected edge once
                if j > i:
                    edges.points.extend([nodes.points[i], nodes.points[j]])

        self.roadmap_publisher.publish(MarkerArray(markers=[nodes, edges]))
  
    def on_map(self, msg):
        if self.map_received: #map is static
            return
        width = msg.info.width
        height = msg.info.height
        resolution = msg.info.resolution

        if width <= 0 or height <= 0 or not np.isfinite(resolution) or resolution <= 0:
            self.get_logger().error("Invalid map data received, map rejected.")
            return

        if len(msg.data) != width * height:
            self.get_logger().error("Map data size mismatch")
            return

        raw_map = np.array(msg.data).reshape((height, width))
        occupied = raw_map != 0

        self.get_logger().info("Map received!")
        self.get_logger().info(f"Shape: {raw_map.shape}")
        self.get_logger().info(f"Resolution: {resolution}")
        self.get_logger().info(f"Occupied cells: {np.sum(raw_map == 100)}")

        self.map = msg
        self.configSpace = np.where(inflate(occupied, resolution), 100, 0).astype(np.int8) #convert booleans into the actual 0-100 metric

        #publuish the configuration space
        cspace_msg = OccupancyGrid()
        cspace_msg.header = msg.header
        cspace_msg.info = msg.info
        cspace_msg.data = self.configSpace.flatten().tolist()
        self.cspace_publisher.publish(cspace_msg)
        self.map_received = True

        self.check_readiness()

    def on_start(self, msg):
        if self.start is None:
            self.get_logger().info('PASS: start received')
        self.start = msg
        self.check_readiness()

    def on_goal(self, msg):
        if self.goal is None:
            self.get_logger().info('PASS: goal received')
        self.goal = msg
        self.check_readiness()

    def on_robot_pose(self, msg):
        if self.robot_pose is None:
            self.get_logger().info('PASS: robot pose received')
        self.robot_pose = msg
        self.pose_time = time.monotonic()
        self.check_readiness()

    def check_readiness(self):
        if self.status is not None or self.collision:
            return

        if (not self.ready 
        ) and all(msg is not None for msg in (self.map, self.start, self.goal, self.robot_pose, self.configSpace)
        ) and self.movement_ready():
            self.ready = True
            self.get_logger().info('PASS: planner ready')
            self.planning()

    def planning(self):
        self.publish_status('planning')
        t0 = time.monotonic()
        attempts = 0

        while self.path is None and attempts < 5:
            self.generate_prm()
            attempts += 1
            if self.path is None and attempts < 5:
                self.N *= 2

        self.get_logger().info(f'Planning time: {time.monotonic() - t0:.3f} s')
        self.get_logger().info(f'Planning attempts: {attempts}')

        if self.status == 'failed':
            return

        if self.points is not None and self.graph is not None:
            self.publish_roadmap()

        if self.path is None:
            self.publish_status('no_path_found')
            self.get_logger().error('Failed to generate a valid path after 5 attempts')

        else:
            self.publish_path()
            self.deadline = time.monotonic() + 30.0
            self.publish_status('path_found')

    def generate_prm(self):
        start = (self.start.pose.position.x, self.start.pose.position.y)
        goal = (self.goal.pose.position.x, self.goal.pose.position.y)

        self.get_logger().info('Generating PRM...')
        try:
            self.points, self.graph = build_prm(
                start, goal, self.configSpace, self.map.info, self.N, self.R, self.seed)

        except ValueError as error:
            self.get_logger().error(str(error))
            self.publish_status('failed')
            return

        self.get_logger().info('PASS: PRM generated')

        self.get_logger().info(f'N: {self.N}, R: {self.R}, Seed: {self.seed}')
        self.get_logger().info(f'Nodes: {len(self.points)}')
        self.get_logger().info(f'Edges: {sum(len(v) for v in self.graph.values()) // 2}')

        path = a_star(self.points, self.graph, 0, 1)
    
        if path is None:
            self.get_logger().error('No path found from start to goal at current attempt')
            return
        
        self.path = [self.points[i] for i in path]
        self.get_logger().info(f'Path reconstructed successfully: {self.path}')

        path_length = sum(self.graph[i][j] for i, j in zip(path, path[1:]))
        self.get_logger().info(f'Path length: {path_length:.3f} m')

    def fail(self, message):
        self.robot.cancel()
        self.get_logger().error(message)
        self.publish_status('failed')

    def execute_path(self):
        # Check if the current movement has finished
        if self.future is not None:
            if not self.future.done():
                if time.monotonic() >= self.deadline:
                    self.fail('Waypoint motion timed out')
                return
            try:
                result = self.future.result()
            except Exception as error:
                self.fail(str(error))
                return
            if not result.success:
                self.fail(result.message)
                return

            # Current waypoint reached successfully
            self.future = None
            self.waypoint += 1
            self.deadline = time.monotonic() + 30.0

        # Check robot readiness
        if not self.movement_ready():
            if time.monotonic() >= self.deadline:
                self.fail('Lost robot feedback or movement helper')
            return

        # Check if we finished all waypoints
        if self.waypoint == len(self.path):
            pos = self.robot_pose.pose.position
            distance = math.dist((pos.x, pos.y), self.path[-1])
            if distance <= 0.10:
                self.publish_status('completed')
            else:
                self.fail('Robot did not reach the goal')
            return

        # Move to the next waypoint
        x, y = self.path[self.waypoint]
        self.get_logger().info(f'Executing waypoint {self.waypoint + 1}/{len(self.path)}')
        self.future = self.robot.go_to(x, y)

    def update(self):
        if self.status in ('completed', 'failed'):
            raise KeyboardInterrupt

        if self.status == 'no_path_found':
            now = self.get_clock().now().nanoseconds
            if self.no_path_since is None:
                self.no_path_since = now
                return
            elapsed = now - self.no_path_since
            if elapsed >= 3_000_000_000:
                raise KeyboardInterrupt
            return
        
        if self.collision:
            self.fail('Collision detected')
            return

        if self.status == 'executing':
            now = time.monotonic()
            if (now - self.pose_time >= 1.0
                or now - self.contact_time >= 1.0):
                self.fail('Lost robot pose or collision feedback')
                return

        if self.status is None:
            self.check_readiness()
            if time.monotonic() >= self.deadline:
                self.fail('Planner input not received')
            return

        # Prepare for execution
        if self.status == 'path_found':
            if not self.movement_ready():
                if time.monotonic() >= self.deadline:
                    self.fail('Movement helper not ready')
                return


            pos = self.robot_pose.pose.position
            actual = (pos.x, pos.y)
            start = self.path[0]

            if math.dist(actual, start) > 0.10 or not is_edge_free(
                *actual, *start, self.configSpace, self.map.info
            ):
                self.fail('Robot is not safely at the supplied start')
                return
            
            self.publish_status('executing')

        if self.status == 'executing':
            self.execute_path()


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = PlannerNode()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            node.update()
    except KeyboardInterrupt:
        pass
    finally:
        node.robot.cancel()
        deadline = time.monotonic() + 2.0
        while (
            rclpy.ok()
            and node.future is not None
            and not node.future.done()
            and time.monotonic() < deadline
        ):
            rclpy.spin_once(node, timeout_sec=0.05)

        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()