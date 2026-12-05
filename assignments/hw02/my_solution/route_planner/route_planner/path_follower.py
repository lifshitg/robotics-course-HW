from hw02_sim.robot_client import RobotClient


class PathFollower:
    def __init__(self, node):
        self.node = node
        self.waypoints = []
        self.current_idx = 0
        self.timer = None
        self.is_moving = False
        self.robot_client = RobotClient(node)

    def start(self, waypoints):
        self.waypoints = waypoints
        self.current_idx = 0
        self.is_moving = False

        if self.timer is not None:
            self.timer.cancel()

        self.timer = self.node.create_timer(0.1, self._timer_step)
        self.node.get_logger().info(f"Path execution started ({len(waypoints)} waypoints).")
        self.node.publish_status('executing')

    def _clear_timer(self, status='failed'):
        self.timer.cancel()
        self.timer = None
        self.node.publish_status(status)

    def _timer_step(self):
        if not self.robot_client.ready():
            self.node.get_logger().debug("Waiting for RobotClient to become ready...", throttle_duration_sec=2.0)
            return
        
        if self.is_moving:
            self.node.get_logger().debug("Waiting for RobotClient to stop move...", throttle_duration_sec=2.0)
            return

        if not self.waypoints or self.current_idx >= len(self.waypoints):
            self.node.get_logger().info("Path execution finished successfully!")
            if self.timer is not None:
                self._clear_timer('completed')
            return
        
        self.is_moving = True
        target_x, target_y = self.waypoints[self.current_idx]
        self.node.get_logger().info(f"Executing step {self.current_idx + 1}/{len(self.waypoints)} -> Target: ({target_x:.2f}, {target_y:.2f})")

        try:
            future = self.robot_client.go_to(target_x, target_y)
            if future is not None:
                future.add_done_callback(lambda f: self._on_waypoint_reached(f, self.current_idx, target_x, target_y))
            else:
                self.node.get_logger().warn("go_to did not return a valid Future; stopping timer")
                self._clear_timer()
                return
        except Exception as exc:
            self.node.get_logger().error(f"Failed to call go_to for ({target_x:.2f}, {target_y:.2f}): {exc} - stopping timer")
            self._clear_timer()
            return

    def _on_waypoint_reached(self, future, step_idx, x, y):
        try:
            res = future.result()
            if res.success:
                self.node.get_logger().info(f"Reached waypoint {step_idx + 1} ({x:.2f}, {y:.2f})")
                self.current_idx += 1
                self.is_moving = False
            else:
                msg = getattr(res, 'message', str(res))
                self.node.get_logger().error(f"Waypoint {step_idx + 1} ({x:.2f}, {y:.2f}) failed: {msg}")
                self._clear_timer()
        except Exception as exc:
            self.node.get_logger().error(f"Waypoint {step_idx + 1} ({x:.2f}, {y:.2f}) exception: {exc}")
            self._clear_timer()
