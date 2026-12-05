"""Execute a route through the course's single-waypoint helper."""

from math import dist, inf
from time import monotonic

from geometry_msgs.msg import PoseStamped
from hw02_sim.robot_client import RobotClient
from rclpy.clock import Clock, ClockType
from rclpy.task import Future
from std_msgs.msg import Bool

from .prm import Point

READY_TIMEOUT = 30.0
START_TOLERANCE = 0.03


class WaypointExecutor:
    """Send one waypoint at a time while the ROS executor handles callbacks."""

    def __init__(self, node, publish_status):
        self.node = node
        self.publish_status = publish_status
        self.robot = RobotClient(node)
        self.route: list[Point] | None = None
        self.pending: Future | None = None
        self.has_started = False
        self.index = 1
        self.ready_deadline = 0.0
        self.pose: Point | None = None
        self.last_pose = self.last_contact = -inf
        self.collision = False

        node.create_subscription(PoseStamped, '/hw02/robot_pose', self.on_pose, 10)
        node.create_subscription(Bool, '/hw02/collision', self.on_collision, 10)
        node.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_pose(self, msg: PoseStamped):
        if msg.header.frame_id == 'map':
            self.pose = (msg.pose.position.x, msg.pose.position.y)
            self.last_pose = monotonic()

    def on_collision(self, msg: Bool):
        self.collision |= msg.data
        self.last_contact = monotonic()

    def start(self, route: list[Point]):
        """Arm the timer for this run. Index zero is the start pose."""
        self.has_started = True
        self.route = route
        self.ready_deadline = monotonic() + READY_TIMEOUT

    def cancel(self) -> Future | None:
        self.route = None
        pending = self.pending
        self.pending = None
        if pending is not None and not pending.done():
            self.robot.cancel()
        return pending

    def abort(self, reason: str):
        self.cancel()
        self.node.get_logger().error(reason)
        self.publish_status('failed')

    def tick(self):
        if self.route is None:
            return
        if self.collision:
            self.abort('Obstacle contact detected. Restart the simulation before another run.')
            return

        if self.pending is not None:
            if not self.pending.done():
                return
            result = self.pending.result()
            self.pending = None
            if not result.success:
                self.abort(f'Waypoint {self.index} failed: {result.message}')
                return
            self.index += 1

        if self.index == 1:
            now = monotonic()
            if (
                self.pose is None
                or now - self.last_pose >= 1.0
                or now - self.last_contact >= 1.0
                or self.node.get_clock().now().nanoseconds <= 0
                or not self.robot.ready()
            ):
                if now >= self.ready_deadline:
                    self.abort(
                        'Timed out waiting for the motion helper, clock, and fresh feedback'
                    )
                return
            if dist(self.pose, self.route[0]) > START_TOLERANCE:
                self.abort('Robot is away from the planned start. Restart the simulation.')
                return
            self.publish_status('executing')

        if self.index == len(self.route):
            self.route = None
            self.publish_status('completed')
            self.node.get_logger().info('Route execution completed')
            return

        x, y = self.route[self.index]
        self.node.get_logger().info(
            f'Sending waypoint {self.index}/{len(self.route) - 1}: ({x:.3f}, {y:.3f})'
        )
        self.pending = self.robot.go_to(x, y)
