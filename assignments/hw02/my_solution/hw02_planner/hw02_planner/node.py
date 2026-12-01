"""ROS orchestration; action futures are awaited outside subscription callbacks."""
import argparse
from copy import deepcopy
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped
from hw02_sim.robot_client import RobotClient
from nav_msgs.msg import OccupancyGrid, Path as RosPath
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

from .planning import Grid, plan
from .visualization import save_figure


STATIC_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)


class PlannerNode(Node):
    def __init__(self):
        super().__init__('hw02_planner', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        self.inputs = {}
        self.pose = None
        self.pose_received = 0.0
        self.contact_received = 0.0
        self.collision = False
        self.status = ''
        self.robot = RobotClient(self)
        self.movement = None
        for key, topic, kind in (
                ('map', '/map', OccupancyGrid),
                ('start', '/hw02/start', PoseStamped),
                ('goal', '/hw02/goal', PoseStamped)):
            self.create_subscription(kind, topic,
                                     lambda message, name=key: self.inputs.setdefault(name, message),
                                     STATIC_QOS)
        self.create_subscription(PoseStamped, '/hw02/robot_pose', self.on_pose, 10)
        self.create_subscription(Bool, '/hw02/collision', self.on_collision, 10)
        self.cspace_pub = self.create_publisher(OccupancyGrid, '/hw02/cspace', STATIC_QOS)
        self.roadmap_pub = self.create_publisher(MarkerArray, '/hw02/roadmap', STATIC_QOS)
        self.path_pub = self.create_publisher(RosPath, '/hw02/planned_path', STATIC_QOS)
        self.status_pub = self.create_publisher(String, '/hw02/planner_status', STATIC_QOS)

    def on_pose(self, message):
        self.pose = message
        self.pose_received = time.monotonic()

    def on_collision(self, message):
        self.collision |= message.data
        self.contact_received = time.monotonic()

    def set_status(self, status):
        self.status = status
        self.status_pub.publish(String(data=status))
        self.get_logger().info(status)

    def wait(self, condition, timeout):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.collision:
                raise RuntimeError('Wall/pillar contact detected; restart the simulation')
            if condition():
                return
        raise RuntimeError('Timed out waiting for simulation inputs or movement')

    def movement_ready(self):
        now = time.monotonic()
        return (self.robot.ready() and self.pose is not None and
                now - self.pose_received < 1.0 and now - self.contact_received < 1.0 and
                self.get_clock().now().nanoseconds > 0)

    def hold(self):
        start = self.get_clock().now().nanoseconds
        self.wait(lambda: self.get_clock().now().nanoseconds - start >= 3_000_000_000, 15)

    def publish_plan(self, raw_message, cspace, roadmap):
        stamp = self.get_clock().now().to_msg()
        inflated = deepcopy(raw_message)
        inflated.header.stamp = stamp
        inflated.data = np.where(cspace.occupied, 100, 0).astype(np.int8).ravel().tolist()
        self.cspace_pub.publish(inflated)
        markers = MarkerArray()
        for marker_id, kind, color, size in (
                (0, Marker.POINTS, (0.1, 0.4, 1.0, 1.0), 0.04),
                (1, Marker.LINE_LIST, (0.3, 0.6, 1.0, 0.35), 0.008)):
            marker = Marker()
            marker.header.frame_id, marker.header.stamp = 'map', stamp
            marker.ns, marker.id, marker.type, marker.action = 'prm', marker_id, kind, Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = size
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
            points = (roadmap.points if kind == Marker.POINTS else
                      [roadmap.points[index] for edge in roadmap.edges for index in edge])
            marker.points = [Point(x=float(x), y=float(y), z=0.04) for x, y in points]
            markers.markers.append(marker)
        self.roadmap_pub.publish(markers)
        path = RosPath()
        path.header.frame_id, path.header.stamp = 'map', stamp
        for x, y in roadmap.waypoints:
            pose = PoseStamped()
            pose.header = deepcopy(path.header)
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_pub.publish(path)


def received_geometry(inputs):
    message = inputs['map']
    if any(item.header.frame_id != 'map' for item in inputs.values()):
        raise ValueError('Map, start and goal must all use the map frame')
    info = message.info
    q = info.origin.orientation
    if (abs(q.x) > 1e-8 or abs(q.y) > 1e-8 or
            not math.isclose(q.z * q.z + q.w * q.w, 1.0, abs_tol=1e-6) or
            abs(info.origin.position.z) > 1e-8):
        raise ValueError('Map origin must be a normalized planar pose')
    if len(message.data) != info.height * info.width:
        raise ValueError('Map dimensions do not match its data')
    raw = Grid(np.asarray(message.data).reshape(info.height, info.width), info.resolution,
               (info.origin.position.x, info.origin.position.y), 2 * math.atan2(q.z, q.w))
    targets = []
    for key in ('start', 'goal'):
        position = inputs[key].pose.position
        if not all(math.isfinite(v) for v in (position.x, position.y, position.z)):
            raise ValueError(f'{key} coordinates must be finite')
        if abs(position.z) > 1e-6:
            raise ValueError(f'{key} must have z=0')
        targets.append((position.x, position.y))
    return raw, targets[0], targets[1]


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--samples', type=int, default=600, help='Samples per attempt multiplier')
    parser.add_argument('--neighbors', type=int, default=20)
    parser.add_argument('--max-distance', type=float, default=1.5)
    parser.add_argument('--attempts', type=int, default=3)
    parser.add_argument('--output-dir', type=Path, default=Path('build/hw02/planner'))
    parser.add_argument('--plan-only', action='store_true', help='Publish and save, without movement')
    options, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = PlannerNode()
    metrics = dict(seed=options.seed, samples_per_attempt=options.samples,
                   neighbors=options.neighbors, max_distance=options.max_distance,
                   max_attempts=options.attempts, planning_radius=0.30,
                   plan_only=options.plan_only)
    exit_code = 1
    try:
        options.output_dir.mkdir(parents=True, exist_ok=True)
        node.wait(lambda: len(node.inputs) == 3 and node.movement_ready(), 30)
        raw, start, goal = received_geometry(node.inputs)
        p = node.pose.pose.position
        if node.pose.header.frame_id != 'map' or math.hypot(p.x - start[0], p.y - start[1]) > 0.10:
            raise RuntimeError('Robot is not at the supplied start; restart the simulation')
        node.set_status('planning')
        begin = time.perf_counter()
        cspace = raw.inflate(0.30)
        roadmap = plan(cspace, start, goal, seed=options.seed, samples=options.samples,
                       neighbors=options.neighbors, max_distance=options.max_distance,
                       attempts=options.attempts)
        metrics.update(planning_seconds=time.perf_counter() - begin,
                       attempts=roadmap.attempts, retries=roadmap.attempts - 1,
                       samples=roadmap.sampled, nodes=len(roadmap.points), edges=len(roadmap.edges),
                       path_length=roadmap.path_length if roadmap.path else None,
                       waypoints=roadmap.waypoints.tolist(), start=start, goal=goal)
        node.publish_plan(node.inputs['map'], cspace, roadmap)
        save_figure(options.output_dir / 'plan.png', raw, cspace, roadmap)
        if not roadmap.path:
            node.set_status('no_path_found')
            node.get_logger().warning('Finite roadmap budget exhausted; this is not a general impossibility proof')
        else:
            node.set_status('path_found')
            if not options.plan_only:
                node.wait(node.movement_ready, 10)
                node.set_status('executing')
                for index, (x, y) in enumerate(roadmap.waypoints[1:], start=1):
                    node.get_logger().info(f'Waypoint {index}/{len(roadmap.path) - 1}: ({x:.3f}, {y:.3f})')
                    node.movement = node.robot.go_to(float(x), float(y))
                    node.wait(node.movement.done, 135)
                    result = node.movement.result()
                    if not result.success:
                        raise RuntimeError(f'Waypoint {index} failed: {result.message}')
                node.set_status('completed')
        node.hold()
        exit_code = 0
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        if rclpy.ok():
            node.set_status('failed')
            node.get_logger().error('Interrupted; cancelling pending movement')
        metrics['error'] = 'Interrupted; pending movement cancelled'
        exit_code = 130
    except (ValueError, RuntimeError, OSError) as error:
        if rclpy.ok():
            node.set_status('failed')
            node.get_logger().error(str(error))
        metrics['error'] = str(error)
    finally:
        node.robot.cancel()
        if node.movement is not None and not node.movement.done() and rclpy.ok():
            deadline = time.monotonic() + 3
            try:
                while not node.movement.done() and rclpy.ok() and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.05)
            except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
                node.get_logger().error('Interrupted while awaiting movement cancellation')
        metrics['status'] = node.status or 'failed'
        try:
            (options.output_dir / 'metrics.json').write_text(
                json.dumps(metrics, indent=2, allow_nan=False) + '\n')
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    return exit_code
