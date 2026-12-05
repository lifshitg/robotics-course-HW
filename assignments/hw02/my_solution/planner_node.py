import os
import time
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped, Point
from std_msgs.msg import String, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from hw02_sim.robot_client import RobotClient

from cspace import CSpace
from prm import Roadmap, make_prm
from astar import plan_path_astar


class PlannerNode(Node):
    def __init__(self):
        super().__init__(
            "hw02_planner_node",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )

        # CLI params
        self.declare_parameter("seed", 7)
        self.declare_parameter("num_samples", 300)
        self.declare_parameter("k_neighbors", 10)
        self.declare_parameter("max_retries", 3)
        self.declare_parameter("figure_path", "build/hw02/planner_figure.png")

        self.seed = int(self.get_parameter("seed").value)
        self.num_samples = int(self.get_parameter("num_samples").value)
        self.k_neighbors = int(self.get_parameter("k_neighbors").value)
        self.max_retries = int(self.get_parameter("max_retries").value)
        self.figure_path = str(self.get_parameter("figure_path").value)

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.map_msg: OccupancyGrid | None = None
        self.start_pose: PoseStamped | None = None
        self.goal_pose: PoseStamped | None = None

        self.create_subscription(OccupancyGrid, "/map", self._on_map, qos)
        self.create_subscription(PoseStamped, "/hw02/start", self._on_start, qos)
        self.create_subscription(PoseStamped, "/hw02/goal", self._on_goal, qos)

        self.cspace_pub = self.create_publisher(OccupancyGrid, "/hw02/cspace", qos)
        self.roadmap_pub = self.create_publisher(MarkerArray, "/hw02/roadmap", qos)
        self.path_pub = self.create_publisher(Path, "/hw02/planned_path", qos)
        self.status_pub = self.create_publisher(String, "/hw02/planner_status", qos)

        self.robot_client = RobotClient(self)

    # Callbacks

    def _on_map(self, msg: OccupancyGrid) -> None:
        self.map_msg = msg

    def _on_start(self, msg: PoseStamped) -> None:
        self.start_pose = msg

    def _on_goal(self, msg: PoseStamped) -> None:
        self.goal_pose = msg

    # Publishers

    def publish_status(self, status: str) -> None:
        msg = String()
        msg.data = status
        self.status_pub.publish(msg)
        self.get_logger().info(f"[STATUS] {status}")

    def publish_cspace(self, cspace: CSpace) -> None:
        msg = cspace.to_occupancy_grid(self.map_msg.header)
        msg.header.frame_id = "map"
        self.cspace_pub.publish(msg)

    def publish_roadmap(self, roadmap: Roadmap, edges: list[tuple[int, int]]) -> None:
        markers = MarkerArray()
        now = self.get_clock().now().to_msg()

        nodes_marker = Marker()
        nodes_marker.header.frame_id = "map"
        nodes_marker.header.stamp = now
        nodes_marker.ns = "prm_nodes"
        nodes_marker.id = 0
        nodes_marker.type = Marker.POINTS
        nodes_marker.action = Marker.ADD
        nodes_marker.scale.x = 0.05
        nodes_marker.scale.y = 0.05
        nodes_marker.color = ColorRGBA(r=0.1, g=0.4, b=1.0, a=0.9)
        for x, y in roadmap.points:
            nodes_marker.points.append(Point(x=float(x), y=float(y), z=0.02))
        markers.markers.append(nodes_marker)

        edges_marker = Marker()
        edges_marker.header.frame_id = "map"
        edges_marker.header.stamp = now
        edges_marker.ns = "prm_edges"
        edges_marker.id = 1
        edges_marker.type = Marker.LINE_LIST
        edges_marker.action = Marker.ADD
        edges_marker.scale.x = 0.015
        edges_marker.color = ColorRGBA(r=0.0, g=0.8, b=0.8, a=0.5)
        for i, j in edges:
            x1, y1 = roadmap.points[i]
            x2, y2 = roadmap.points[j]
            edges_marker.points.append(Point(x=float(x1), y=float(y1), z=0.01))
            edges_marker.points.append(Point(x=float(x2), y=float(y2), z=0.01))
        markers.markers.append(edges_marker)

        self.roadmap_pub.publish(markers)

    def publish_path(self, path: list[tuple[float, float]]) -> None:
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in path:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.position.z = 0.0
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def save_figure(
        self,
        cspace: CSpace,
        roadmap: Roadmap,
        edges: list[tuple[int, int]],
        start: tuple[float, float],
        goal: tuple[float, float],
        path: list[tuple[float, float]] | None,
        path_len: float,
    ) -> None:
        os.makedirs(os.path.dirname(self.figure_path) or ".", exist_ok=True)
        info = self.map_msg.info
        extent = [
            info.origin.position.x,
            info.origin.position.x + info.width * info.resolution,
            info.origin.position.y,
            info.origin.position.y + info.height * info.resolution,
        ]

        fig, ax = plt.subplots(figsize=(8, 6))
        ax.imshow(cspace.grid.T != 0, origin="lower", extent=extent, cmap="gray_r")

        for i, j in edges:
            x1, y1 = roadmap.points[i]
            x2, y2 = roadmap.points[j]
            ax.plot([x1, x2], [y1, y2], color="cyan", linewidth=0.5, alpha=0.5)

        if len(roadmap.points) > 0:
            ax.scatter(roadmap.points[:, 0], roadmap.points[:, 1], color="blue", s=6, zorder=3)

        if path is not None:
            px, py = zip(*path)
            ax.plot(px, py, color="red", linewidth=2.5, label=f"A* path ({path_len:.2f} m)", zorder=4)
            ax.scatter(px, py, color="orange", s=18, zorder=5)
            title = f"C-Space + PRM + A* (seed={self.seed}, nodes={len(roadmap.points)}, edges={len(edges)})"
        else:
            title = f"C-Space + PRM — NO PATH FOUND (seed={self.seed}, nodes={len(roadmap.points)}, edges={len(edges)})"

        ax.scatter([start[0]], [start[1]], color="blue", s=80, label="Start", zorder=6)
        ax.scatter([goal[0]], [goal[1]], color="green", marker="*", s=140, label="Goal", zorder=6)
        ax.legend(loc="upper right")
        ax.set_title(title)
        ax.set_xlabel("X (m)")
        ax.set_ylabel("Y (m)")

        plt.tight_layout()
        plt.savefig(self.figure_path, dpi=150)
        plt.close(fig)
        self.get_logger().info(f"Saved figure to {self.figure_path}")

    def wait_sim_seconds(self, duration_sec: float) -> None:
        start_time = self.get_clock().now()
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            elapsed = (self.get_clock().now() - start_time).nanoseconds * 1e-9
            if elapsed >= duration_sec:
                break

    def run(self) -> int:
        self.get_logger().info("Waiting for /map, /hw02/start, /hw02/goal...")
        while rclpy.ok() and (
            self.map_msg is None or self.start_pose is None or self.goal_pose is None
        ):
            rclpy.spin_once(self, timeout_sec=0.1)

        if not rclpy.ok():
            return 1

        self.publish_status("planning")
        cspace = CSpace(self.map_msg)
        self.publish_cspace(cspace)

        start = (self.start_pose.pose.position.x, self.start_pose.pose.position.y)
        goal = (self.goal_pose.pose.position.x, self.goal_pose.pose.position.y)

        t0 = time.perf_counter()
        roadmap = None
        edges: list[tuple[int, int]] = []
        path = None
        path_len = 0.0
        retries_used = 0

        for attempt in range(self.max_retries):
            retries_used = attempt
            samples_this_try = self.num_samples + attempt * 150
            seed_this_try = self.seed + attempt * 1000

            roadmap = make_prm(
                cspace,
                samples=samples_this_try,
                neighbors=self.k_neighbors,
                seed=seed_this_try,
            )
            edges = roadmap.get_edges()
            path, path_len = plan_path_astar(cspace, roadmap, start, goal)
            if path is not None:
                break

            self.get_logger().warn(
                f"Attempt {attempt + 1}/{self.max_retries} found no path "
                f"(samples={samples_this_try}, edges={len(edges)})"
            )

        plan_time = time.perf_counter() - t0
        self.publish_roadmap(roadmap, edges)
        self.save_figure(cspace, roadmap, edges, start, goal, path, path_len)

        if path is None: # No path after all the attempts
            self.get_logger().info(
                f"No path found after {self.max_retries} attempts ({plan_time:.3f} s). Robot stays still."
            )
            self.publish_status("no_path_found")
            self.wait_sim_seconds(3.5)
            return 0

        self.get_logger().info(
            f"Path found! seed={self.seed} retries={retries_used} time={plan_time:.3f}s "
            f"nodes={len(roadmap.points)} edges={len(edges)} waypoints={len(path)} length={path_len:.3f}m"
        )
        self.publish_path(path)
        self.publish_status("path_found")
        self.publish_status("executing")

        for idx, (wx, wy) in enumerate(path[1:], start=1):
            self.get_logger().info(f"Executing waypoint {idx}/{len(path) - 1}: ({wx:.3f}, {wy:.3f})")
            future = self.robot_client.go_to(wx, wy)
            while rclpy.ok() and not future.done():
                rclpy.spin_once(self, timeout_sec=0.1)

            if not rclpy.ok():
                self.publish_status("failed")
                return 1

            result = future.result()
            if not getattr(result, "success", False):
                msg = getattr(result, "message", "unknown error")
                self.get_logger().error(f"Waypoint {idx} failed: {msg}")
                self.publish_status("failed")
                return 1

        self.publish_status("completed")
        self.wait_sim_seconds(2.5)
        return 0


def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    exit_code = 0
    try:
        exit_code = node.run()
    except KeyboardInterrupt:
        node.get_logger().warn("Interrupted — cancelling movement.")
        if hasattr(node.robot_client, "cancel"):
            node.robot_client.cancel()
        elif hasattr(node.robot_client, "cancel_all"):
            node.robot_client.cancel_all()
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=0.05)
        exit_code = 130
    finally:
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
