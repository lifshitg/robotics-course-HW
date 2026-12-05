"""HW2 planner node: C-space -> PRM -> A* -> sequential go_to execution.

State machine (driven by a 10 Hz timer, never blocking a callback):
  WAIT_INPUTS -> PLAN -> (no path)  NO_PATH   [robot never commanded]
                      -> (path)     WAIT_HELPER -> EXECUTING -> COMPLETED
                                                            -> FAILED (first failure stops)
"""
import json
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from hw02_sim.robot_client import RobotClient

from .planner_core import (GridInfo, PRMParams, PRMPlanner, build_cspace,
                           grid_connected, raw_occupied)

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
PLANNING_RADIUS = 0.25 + 0.05          # robot footprint + safety margin (m)
START_TOLERANCE = 0.15                 # robot must actually be at the supplied start (m)


class PlannerNode(Node):
    def __init__(self):
        super().__init__('hw02_planner',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        d = PRMParams()
        self.declare_parameter('seed', d.seed)
        self.declare_parameter('n_initial', d.n_initial)
        self.declare_parameter('n_per_retry', d.n_per_retry)
        self.declare_parameter('max_retries', d.max_retries)
        self.declare_parameter('k_neighbors', d.k_neighbors)
        self.declare_parameter('max_edge_len', d.max_edge_len)
        self.declare_parameter('bridge_fraction', d.bridge_fraction)
        self.declare_parameter('shortcut', d.shortcut)
        self.declare_parameter('figure_dir', 'build/hw02/figures')
        self.declare_parameter('run_label', '')         # e.g. layout name, only for file names
        self.declare_parameter('helper_wait_s', 30.0)   # wall seconds to wait for go_to server

        self.map_msg = self.start = self.goal = self.pose = None
        self.state = 'WAIT_INPUTS'
        self.result = None
        self.waypoints, self.wp_index, self.future = [], 0, None
        self.helper_deadline = None
        self.exec_t0 = None
        self.summary = {}

        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.create_subscription(PoseStamped, '/hw02/start', self.on_start, LATCHED)
        self.create_subscription(PoseStamped, '/hw02/goal', self.on_goal, LATCHED)
        self.create_subscription(PoseStamped, '/hw02/robot_pose', self.on_pose, 10)
        self.pub_cspace = self.create_publisher(OccupancyGrid, '/hw02/cspace', LATCHED)
        self.pub_roadmap = self.create_publisher(MarkerArray, '/hw02/roadmap', LATCHED)
        self.pub_path = self.create_publisher(Path, '/hw02/planned_path', LATCHED)
        self.pub_status = self.create_publisher(String, '/hw02/planner_status', LATCHED)

        self.robot = RobotClient(self)
        self.create_timer(0.1, self.step)
        self.get_logger().info('waiting for /map, /hw02/start, /hw02/goal ...')

    # ------------------------------------------------------------------ inputs
    def on_map(self, msg):
        if self.map_msg is None:            # map_server republishes every second; plan once
            self.map_msg = msg

    def on_start(self, msg):
        if self.start is None:
            self.start = (msg.pose.position.x, msg.pose.position.y)

    def on_goal(self, msg):
        if self.goal is None:
            self.goal = (msg.pose.position.x, msg.pose.position.y)

    def on_pose(self, msg):
        self.pose = (msg.pose.position.x, msg.pose.position.y)

    # ------------------------------------------------------------------ helpers
    def status(self, text, detail=''):
        self.pub_status.publish(String(data=text))
        self.get_logger().info(f'status: {text}' + (f' ({detail})' if detail else ''))

    def params(self):
        g = lambda n: self.get_parameter(n).value
        return PRMParams(seed=int(g('seed')), n_initial=int(g('n_initial')),
                         n_per_retry=int(g('n_per_retry')), max_retries=int(g('max_retries')),
                         k_neighbors=int(g('k_neighbors')), max_edge_len=float(g('max_edge_len')),
                         bridge_fraction=float(g('bridge_fraction')), shortcut=bool(g('shortcut')))

    # ------------------------------------------------------------------ main loop
    def step(self):
        try:
            if self.state == 'WAIT_INPUTS':
                if None not in (self.map_msg, self.start, self.goal):
                    self.state = 'PLAN'
            elif self.state == 'PLAN':
                self.plan()
            elif self.state == 'WAIT_HELPER':
                self.wait_helper()
            elif self.state == 'EXECUTING':
                self.execute()
        except Exception as error:          # never leave the robot moving on a bug
            self.get_logger().error(f'unexpected error: {error!r}')
            self.robot.cancel()
            self.state = 'FAILED'
            self.status('failed', repr(error))

    def plan(self):
        self.status('planning')
        m = self.map_msg
        info = GridInfo(m.info.resolution, m.info.width, m.info.height,
                        m.info.origin.position.x, m.info.origin.position.y)
        q = m.info.origin.orientation
        if abs(q.x) + abs(q.y) + abs(q.z) > 1e-6:
            raise ValueError('rotated map origins are not supported')
        raw = raw_occupied(m.data, info)
        t0 = time.perf_counter()
        cspace = build_cspace(raw, info, PLANNING_RADIUS)
        t_cspace = time.perf_counter() - t0
        self.publish_cspace(cspace)

        p = self.params()
        res = PRMPlanner(cspace, info, p).plan(self.start, self.goal)
        self.result = res
        connected = grid_connected(cspace, info, self.start, self.goal)
        self.publish_roadmap(res)
        self.publish_path(res.path if res.success else [])

        self.summary = dict(label=self.get_parameter('run_label').value, seed=p.seed,
                            n_initial=p.n_initial, n_per_retry=p.n_per_retry,
                            max_retries=p.max_retries, k=p.k_neighbors,
                            max_edge_len=p.max_edge_len, bridge_fraction=p.bridge_fraction,
                            rounds=res.rounds, nodes=res.samples, edges=len(res.edges),
                            cspace_ms=round(t_cspace * 1000, 1),
                            plan_ms=round(res.plan_time * 1000, 1),
                            astar_length=round(res.raw_path_length, 3),
                            path_length=round(res.path_length, 3),
                            waypoints=[[round(x, 3), round(y, 3)] for x, y in res.path],
                            grid_connected=connected, reason=res.reason)
        self.save_figure(raw, cspace, info, res)
        self.get_logger().info(
            f'PRM: {res.samples} nodes, {len(res.edges)} edges, {res.rounds} round(s), '
            f'{res.plan_time*1000:.0f} ms; {res.reason}')

        if not res.success:
            # Diagnostic only: tell 'C-space really disconnected' from 'budget too small'.
            why = ('C-space grid is disconnected between start and goal' if not connected else
                   'C-space grid IS connected: sampling budget may be too small')
            self.summary['outcome'] = 'no_path_found'
            self.dump_summary()
            self.state = 'NO_PATH'
            self.status('no_path_found', f'{res.reason}; {why}; robot stays stopped')
            return

        self.status('path_found', f'{len(res.path)} waypoints, {res.path_length:.2f} m')
        self.waypoints = res.path[1:]             # first point is the start itself
        self.wp_index = 0
        self.helper_deadline = time.monotonic() + float(self.get_parameter('helper_wait_s').value)
        self.state = 'WAIT_HELPER'

    def wait_helper(self):
        if self.pose is not None and self.robot.ready():
            err = math.dist(self.pose, self.start)
            if err > START_TOLERANCE:
                self.fail(f'robot is {err:.2f} m from the supplied start; restart the world')
                return
            self.state = 'EXECUTING'
            self.exec_t0 = self.get_clock().now()
            self.status('executing', f'{len(self.waypoints)} go_to requests')
        elif time.monotonic() > self.helper_deadline:
            self.fail('go_to helper or robot pose not available')

    def execute(self):
        if self.future is None:
            if self.wp_index >= len(self.waypoints):
                dur = (self.get_clock().now() - self.exec_t0).nanoseconds / 1e9
                self.summary.update(outcome='completed', exec_sim_s=round(dur, 1))
                self.dump_summary()
                self.state = 'COMPLETED'
                self.status('completed', f'{dur:.1f} simulated s')
                return
            x, y = self.waypoints[self.wp_index]
            self.get_logger().info(f'go_to #{self.wp_index + 1}/{len(self.waypoints)}: '
                                   f'({x:.3f}, {y:.3f})')
            self.future = self.robot.go_to(x, y)
            return
        if not self.future.done():
            return
        reply = self.future.result()
        self.future = None
        if reply is not None and reply.success:
            self.wp_index += 1
        else:
            msg = reply.message if reply is not None else 'no result'
            self.fail(f'go_to #{self.wp_index + 1} failed: {msg}')

    def fail(self, why):
        self.robot.cancel()
        self.summary.update(outcome='failed', failure=why)
        self.dump_summary()
        self.state = 'FAILED'
        self.status('failed', why)

    # ------------------------------------------------------------------ outputs
    def publish_cspace(self, cspace):
        m = self.map_msg
        out = OccupancyGrid()
        out.header.frame_id = 'map'
        out.header.stamp = self.get_clock().now().to_msg()
        out.info = m.info                     # same metadata as the raw map
        out.data = np.where(cspace, 100, 0).astype(np.int8).ravel().tolist()
        self.pub_cspace.publish(out)

    def publish_roadmap(self, res):
        stamp = self.get_clock().now().to_msg()
        clear = Marker(action=Marker.DELETEALL)
        clear.header.frame_id = 'map'
        nodes = Marker(type=Marker.POINTS, ns='prm_nodes', id=0, action=Marker.ADD)
        edges = Marker(type=Marker.LINE_LIST, ns='prm_edges', id=1, action=Marker.ADD)
        for mk in (nodes, edges):
            mk.header.frame_id = 'map'; mk.header.stamp = stamp
            mk.pose.orientation.w = 1.0
        nodes.scale.x = nodes.scale.y = 0.04
        nodes.color = ColorRGBA(r=0.1, g=0.2, b=0.4, a=0.9)
        edges.scale.x = 0.006
        edges.color = ColorRGBA(r=0.3, g=0.5, b=0.8, a=0.35)
        if res.nodes is not None:
            nodes.points = [Point(x=float(x), y=float(y), z=0.02) for x, y in res.nodes]
            for i, j in res.edges:
                for k in (i, j):
                    x, y = res.nodes[k]
                    edges.points.append(Point(x=float(x), y=float(y), z=0.01))
        self.pub_roadmap.publish(MarkerArray(markers=[clear, nodes, edges]))

    def publish_path(self, pts):
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y in pts:
            ps = PoseStamped(header=path.header)
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.pub_path.publish(path)

    def out_base(self):
        d = self.get_parameter('figure_dir').value
        if not d:
            return None
        os.makedirs(d, exist_ok=True)
        label = self.get_parameter('run_label').value or 'run'
        return os.path.join(d, f'{label}_seed{self.get_parameter("seed").value}')

    def save_figure(self, raw, cspace, info, res):
        base = self.out_base()
        if base is None:
            return
        try:
            from .figures import save_plan_figure
            title = (f'{self.summary["label"] or "run"}, seed {self.summary["seed"]}: ' +
                     (f'path {res.path_length:.2f} m, {len(res.path)} waypoints'
                      if res.success else 'NO ROADMAP PATH') +
                     f'\nN={res.samples} nodes, {len(res.edges)} edges, '
                     f'{res.rounds} round(s), {res.plan_time*1000:.0f} ms')
            save_plan_figure(base + '.png', raw, cspace, info, res, self.start, self.goal, title)
            self.get_logger().info(f'figure saved: {base}.png')
        except Exception as error:            # a figure must never block execution
            self.get_logger().warn(f'figure not saved: {error!r}')

    def dump_summary(self):
        self.get_logger().info('RESULT ' + json.dumps(self.summary))
        base = self.out_base()
        if base is not None:
            with open(base + '.json', 'w') as f:
                json.dump(self.summary, f, indent=1)


def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    try:
        rclpy.spin(node)                      # stays alive after the final status
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Cancel pending movement on interruption, give the request a moment to go out.
        node.robot.cancel()
        if rclpy.ok():
            end = time.monotonic() + 0.5
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
