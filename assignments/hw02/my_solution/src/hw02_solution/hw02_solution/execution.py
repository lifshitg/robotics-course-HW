"""Nonblocking, one-destination-at-a-time execution through the supplied helper."""

from collections.abc import Callable
import math
import time

from geometry_msgs.msg import PoseStamped
from hw02_interfaces.action import GoTo
from hw02_sim.robot_client import RobotClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.task import Future

from .cspace import edge_is_free, Point
from .grid import GridMap
from .search import Route


class WaypointExecutor:
    """Run one validated mission; failures require a node/simulation restart."""

    def __init__(self, node: Node, report: Callable[[str, str], None]) -> None:
        self.node, self.report = node, report
        self.robot = RobotClient(node)
        self.state = 'idle'
        self.route: Route | None = None
        self.cspace: GridMap | None = None
        self.index = 0
        self.future: Future[GoTo.Result] | None = None
        self.pose: Point | None = None
        self.pose_time = self.deadline = 0.0
        node.create_subscription(PoseStamped, '/hw02/robot_pose', self.on_pose, 10)
        self.timer = node.create_timer(
            0.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    @property
    def active(self) -> bool:
        """Include readiness waiting as part of the one-shot mission."""
        return self.state in ('waiting', 'executing')

    @property
    def pending(self) -> bool:
        """Keep spinning during cancellation until the helper returns."""
        return self.future is not None and not self.future.done()

    def start(self, route: Route, cspace: GridMap) -> None:
        """Arm execution without sending a goal from the planning callback."""
        if self.state != 'idle' or not route.points:
            raise ValueError('Execution requires a complete route and a fresh node')
        self.route, self.cspace = route, cspace
        self.state = 'waiting'
        self.deadline = time.monotonic() + 30.0
        self.node.get_logger().info('Waiting for fresh pose and movement helper.')

    def on_pose(self, message: PoseStamped) -> None:
        """Never retain an invalid localization sample as current feedback."""
        point = message.pose.position
        if (message.header.frame_id != 'map'
                or not all(math.isfinite(v) for v in (point.x, point.y, point.z))):
            self.pose, self.pose_time = None, 0.0
            if self.active:
                self.cancel('Invalid robot localization')
            self.node.get_logger().error('Rejected robot localization: invalid frame/position')
            return
        self.pose, self.pose_time = (point.x, point.y), time.monotonic()

    def cancel(self, reason: str) -> None:
        """Latch failure and cancel even when acceptance has not arrived yet."""
        if self.state in ('idle', 'failed'):
            return
        self.state = 'failed'
        self.robot.cancel()
        self.report('failed', reason)

    def tick(self) -> None:
        """Advance only after a successful result and independently measured arrival."""
        if not self.active:
            return
        route, space = self.route, self.cspace
        if route is None or space is None:
            raise RuntimeError('Active execution has no validated route')
        now = time.monotonic()
        pose = self.pose
        available = pose is not None and now - self.pose_time < 1 and self.robot.ready()
        if not available:
            if self.state == 'executing':
                self.cancel('Movement helper or localization unavailable/stale')
            elif now >= self.deadline:
                self.cancel('Execution readiness timed out after 30 wall seconds')
            return
        if pose is None:
            raise RuntimeError('Available localization unexpectedly missing')
        if self.state == 'waiting':
            try:
                if math.dist(pose, route.points[0]) > 0.03:
                    raise ValueError('Robot is not at the supplied start; restart simulation')
                if not edge_is_free(space, pose, route.points[0]):
                    raise ValueError('Initial connection is obstructed')
            except ValueError as error:
                self.cancel(str(error))
                return
            self.state = 'executing'
            self.report('executing', f'Executing {len(route.points)} waypoints')
        if self.future is not None:
            if not self.future.done():
                return
            result = self.future.result()
            self.future = None
            if result is None or not result.success:
                detail = 'missing result' if result is None else result.message
                self.cancel(f'Waypoint {self.index + 1} failed: {detail}')
                return
            if math.dist(pose, route.points[self.index]) > 0.03:
                self.cancel('Helper reported success without measured waypoint arrival')
                return
            self.index += 1
        if self.index == len(route.points):
            self.state = 'completed'
            self.report('completed', 'All waypoints reached; helper stopped the robot')
            return
        target = route.points[self.index]
        self.node.get_logger().info(
            f'Waypoint {self.index + 1}/{len(route.points)}: {target}')
        self.future = self.robot.go_to(*target)

    def shutdown(self) -> None:
        """Stop the timer and request cancellation while ROS is still alive."""
        self.timer.cancel()
        if self.active:
            self.cancel('Execution interrupted; pending movement canceled')
