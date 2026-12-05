"""HW2 planner node: plans once map, start and goal arrive, publishes, drives the route."""

from __future__ import annotations

import signal
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from hw02_sim.robot_client import RobotClient
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray

from hw02_planner import prm, ros_messages, topics
from hw02_planner.config_space import ConfigurationSpace


class PlannerNode(Node):
    def __init__(self) -> None:
        super().__init__('hw02_planner')

        # Values come from config/planner_params.yaml.
        self.declare_parameter('robot_radius', 0.25)
        self.declare_parameter('safety_margin', 0.05)
        self.declare_parameter('seed', 0)
        self.declare_parameter('num_samples', 2000)
        self.declare_parameter('num_neighbors', 30)
        self.declare_parameter('edge_check_step', 0.0125)
        self.declare_parameter('max_retries', 1)
        self.declare_parameter('retry_sample_growth', 2.0)
        value = self._value
        self._planning_radius = value('robot_radius') + value('safety_margin')
        self._edge_check_step = value('edge_check_step')
        self._plan_args = dict(
            num_samples=value('num_samples'), num_neighbors=value('num_neighbors'),
            seed=value('seed'), max_retries=value('max_retries'),
            sample_growth=value('retry_sample_growth'))

        latched = topics.latched_qos()
        self._map = self._start = self._goal = None
        self._planned = False           # set before planning: one plan per run
        self.create_subscription(OccupancyGrid, topics.MAP_TOPIC, self._on_map, latched)
        self.create_subscription(PoseStamped, topics.START_TOPIC, self._on_start, latched)
        self.create_subscription(PoseStamped, topics.GOAL_TOPIC, self._on_goal, latched)

        self._cspace_pub = self.create_publisher(OccupancyGrid, topics.CSPACE_TOPIC, latched)
        self._roadmap_pub = self.create_publisher(MarkerArray, topics.ROADMAP_TOPIC, latched)
        self._path_pub = self.create_publisher(Path, topics.PLANNED_PATH_TOPIC, latched)
        self._status_pub = self.create_publisher(String, topics.PLANNER_STATUS_TOPIC, latched)

        self._robot = RobotClient(self)     # the course's one-target go-to helper
        self._path = None                   # the planned waypoints, once found
        self._remaining = []                # waypoints not reached yet; [0] is being driven to
        self._driving = None                # future of the active go_to

        self.get_logger().info(f'waiting for /map, /hw02/start and /hw02/goal; '
                               f'R = {self._planning_radius:.2f} m, {self._plan_args}')

    def _value(self, name):
        return self.get_parameter(name).value

    # --- callbacks: store, then try ---
    def _on_map(self, msg: OccupancyGrid) -> None:
        self._map = msg
        self._try_plan()

    def _on_start(self, msg: PoseStamped) -> None:
        self._start = msg
        self._try_plan()

    def _on_goal(self, msg: PoseStamped) -> None:
        self._goal = msg
        self._try_plan()

    # --- planning ---
    def _publish_status(self, status: str) -> None:
        self._status_pub.publish(String(data=status))
        self.get_logger().info(f'status: {status}')

    def _try_plan(self) -> None:
        """Plan once, as soon as map, start and goal have all arrived."""
        if self._planned or any(m is None for m in (self._map, self._start, self._goal)):
            return
        self._planned = True            # first: a /map arriving later cannot plan again
        try:
            self._plan()
        except Exception as error:      # noqa: BLE001 -- report any failure, never crash silently
            self.get_logger().error(f'planning failed: {error!r}')
            self._publish_status(topics.STATUS_FAILED)

    def _plan(self) -> None:
        self._publish_status(topics.STATUS_PLANNING)
        stamp = self.get_clock().now().to_msg()
        began = time.perf_counter()

        start = ros_messages.pose_to_xy(self._start)
        goal = ros_messages.pose_to_xy(self._goal)
        grid, resolution, origin = ros_messages.occupancy_grid_to_array(self._map)
        cspace = ConfigurationSpace(grid, resolution, origin,
                                    planning_radius=self._planning_radius,
                                    edge_check_step=self._edge_check_step)
        self._cspace_pub.publish(ros_messages.cspace_to_occupancy_grid(cspace, stamp))

        result = prm.plan(cspace, start, goal, **self._plan_args)
        self._roadmap_pub.publish(ros_messages.roadmap_to_marker_array(result.roadmap, stamp))
        self._path_pub.publish(ros_messages.path_to_message(result.path, stamp))
        self._log_result(result, start, goal, time.perf_counter() - began)

        if result.found:
            self._publish_status(topics.STATUS_PATH_FOUND)
            self._follow(result.path)
        else:
            self._publish_status(topics.STATUS_NO_PATH_FOUND)

    def _log_result(self, result, start, goal, planning_s) -> None:
        attempts = '; '.join(
            f"attempt {a['attempt']}: seed {a['seed']}, {a['samples']} samples, "
            f"{a['nodes']} nodes, {a['edges']} edges, {'found' if a['found'] else 'no route'}"
            for a in result.attempts) or 'no roadmap built'
        outcome = (f'path {result.length:.2f} m, {len(result.path)} waypoints'
                   if result.found else f'NO PATH ({result.reason})')
        self.get_logger().info(
            f'plan {start} -> {goal}: {outcome}; retries {result.retries}; '
            f'planning {planning_s:.2f} s; {attempts}')

    # --- execution: one go_to at a time, chained by done-callbacks ---
    def _follow(self, path) -> None:
        """Drive the planned waypoints; path[0] is the start, where the robot stands."""
        self._path = path
        self._remaining = list(path[1:])
        self._publish_status(topics.STATUS_EXECUTING)
        self._send_next()

    def _send_next(self) -> None:
        if not self._remaining:
            self.get_logger().info(f'all {len(self._path) - 1} waypoints reached')
            self._publish_status(topics.STATUS_COMPLETED)
            return
        x, y = self._remaining[0]
        self._driving = self._robot.go_to(x, y)
        self._driving.add_done_callback(self._on_waypoint_done)

    def _on_waypoint_done(self, future) -> None:
        if not self._remaining:         # stopped meanwhile (shutdown): send nothing more
            return
        try:
            reply = future.result()
            if not reply.success:
                raise RuntimeError(f'go_to {self._remaining[0]} failed: {reply.message}')
            self._remaining.pop(0)
            done = len(self._path) - 1 - len(self._remaining)
            self.get_logger().info(f'waypoint {done}/{len(self._path) - 1} reached')
            self._send_next()
        except Exception as error:      # noqa: BLE001 -- a done-callback must not raise
            self._remaining = []
            self.get_logger().error(f'execution stopped: {error}')
            self._publish_status(topics.STATUS_FAILED)

    def stop_robot(self) -> None:
        """Send no more waypoints and cancel the active one (the helper then stops)."""
        self._remaining = []
        self._robot.cancel()


def main(args=None) -> None:
    # No rclpy signal handler: Ctrl+C raises KeyboardInterrupt while the context
    # is still valid, so the cancel below can still be sent.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl+C under launch can arrive twice; let the cleanup finish.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if rclpy.ok() and node._driving is not None and not node._driving.done():
            node.stop_robot()
            deadline = time.monotonic() + 2.0       # let the cancel go out
            while not node._driving.done() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
