import rclpy
from rclpy.parameter import Parameter
from rclpy.node      import Node
from rclpy.qos       import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg      import Point, PoseStamped
from nav_msgs.msg           import OccupancyGrid, Path
from std_msgs.msg           import String


import os
import cv2
import time
import numpy as np
import scipy.ndimage

from route_planner.roadmap import Roadmap
from route_planner.path_follower import PathFollower


ROBOT_RADIUS = 0.25
ROBOT_SAFETY_MARGIN = 0.05
BASE_SAMPLES = 200
MAX_SOLVE_RETRY = 5

class RoutePlannerNode(Node):
    def __init__(self):
        super().__init__('route_planner')
        self.get_logger().info(f'Starting {self.__class__.__name__}')

        self._force_sim_time()
        self._prepare_seed()
        self._prepare_figures_folder()
        

        self.qos_profile = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.raw_map     = None
        self.cspace_grid = None
        self.start_pose  = None
        self.goal_pose   = None
        self.seed        = 0

        self._create_subscriber(OccupancyGrid, '/map',self._on_map_update, self.qos_profile) 
        self._create_subscriber(PoseStamped, '/hw02/start', self._on_start_update, self.qos_profile)
        self._create_subscriber(PoseStamped, '/hw02/goal', self._on_goal_update, self.qos_profile) 

        self.cspace_publisher  = self._create_publisher(OccupancyGrid, '/hw02/cspace', self.qos_profile)
        self.roadmap_publisher = self._create_publisher(MarkerArray, '/hw02/roadmap', self.qos_profile)
        self.status_publisher  = self._create_publisher(String, '/hw02/planner_status', self.qos_profile)
        self.path_publisher    = self._create_publisher(Path, '/hw02/planned_path', self.qos_profile)

        self.follower = PathFollower(self)

        self.get_logger().info(f'{self.__class__.__name__} started!')

        
    def _prepare_seed(self):
        self.declare_parameter('seed', 0)
        self.seed = int(self.get_parameter('seed').value)
        self.get_logger().info(f'Using PRM random seed: {self.seed}')
        np.random.seed(self.seed)

    def _prepare_figures_folder(self):
        self.declare_parameter('layout', '')
        layout_name = self.get_parameter('layout').value
        if not layout_name:
            self.output_dir = None
            self.get_logger().debug(f'No layout provided! will not store figures')
            return
        self.output_dir = os.path.join('figures', layout_name, f"seed_{self.seed}")
        os.makedirs(self.output_dir, exist_ok=True)


    def _create_publisher(self, publish_type, topic, qos_profile):
        pub = self.create_publisher(publish_type, topic, qos_profile)
        self.get_logger().info(f'Created Pubhlisher to {topic}')
        return pub
    
    def _create_subscriber(self, update_type, topic, on_update_func, qos_profile):
        self.create_subscription(update_type, topic, on_update_func, qos_profile)
        self.get_logger().info(f'Subscribed to {topic}')

    def _on_start_update(self, msg: PoseStamped):
        if self.start_pose is not None:
            return
        self.start_pose = msg
        self.get_logger().debug(f'Got Start pose: {msg}')
        self._run_logic(msg)

    def _on_goal_update(self, msg: PoseStamped):
        if self.goal_pose is not None:
            return
        self.goal_pose = msg
        self.get_logger().debug(f'Got goal pose: {msg}')
        self._run_logic(msg)

    def _on_map_update(self, msg: OccupancyGrid):
        if self.cspace_grid is not None:
            return

        self.raw_map = msg
        self.cspace_grid = self._create_cspace(msg)
        self.get_logger().info(f"CSpace built successfully.")
        self._run_logic(msg)


    def _run_logic(self, msg):
        if self.cspace_grid is None or self.start_pose is None or self.goal_pose is None:
            self.get_logger().warn("Not all preps are ready, can't plan")
            return

        start_pt = (self.start_pose.pose.position.x, self.start_pose.pose.position.y)
        goal_pt = (self.goal_pose.pose.position.x, self.goal_pose.pose.position.y)

        if not self._is_point_free(*start_pt):
            self.get_logger().error(f"Start pose {start_pt} is in occupied C-space!")
            self.publish_status("failed")
            return
        
        if not self._is_point_free(*goal_pt):
            self.get_logger().error(f"Goal pose {goal_pt} is in occupied C-space!")
            self.publish_status("failed")
            return

        begin = time.perf_counter()
        self._sample_and_plan(msg, start_pt, goal_pt)
        end = time.perf_counter()
        self.get_logger().info(f"Plannin stage took: {end - begin:.4f} seconds")

    def _sample_and_plan(self, msg, start_pt, goal_pt):
        self.get_logger().info("Start planning...")
        self.publish_status("planning")
        samples = BASE_SAMPLES
        for _ in range(MAX_SOLVE_RETRY):
            path = self._sample_and_try_plan_once(samples, msg, start_pt, goal_pt)
            if path is not None:
                self.get_logger().info(f"Path found!")
                self.publish_status("path_found")
                self.publish_path(path, self.raw_map.header)
                self._save_path_image(path)
                self.follower.start(path)
                return
            
            self.get_logger().warn("No path found on roadmap!")
            samples += 100

        self.publish_status("no_path_found")


    def _sample_and_try_plan_once(self, num_samples, msg, start_pt, goal_pt):
        self.get_logger().info(f"Truing to plan with {num_samples} samples")
        samples = self._sample_free_configurations(num_samples=num_samples)
        if samples is None:
            self.get_logger().error("Sampling failed!")
            return False

        self.roadmap = Roadmap(samples, self._is_edge_free)
        self.get_logger().info(f"Built PRM with {len(self.roadmap.points)} points.")
        self.publish_roadmap(self.roadmap, msg)
        self._save_roadmap(self.roadmap, self.cspace_grid)
        return self._try_plan(start_pt, goal_pt)
    
    def _try_plan(self, start_pt, goal_pt):                
        self.roadmap.add_start(start_pt)
        self.roadmap.add_goal(goal_pt)

        # Publish RoadMap with start & goal indicate
        self.publish_roadmap(self.roadmap, self.raw_map)
        self._save_roadmap(self.roadmap, self.cspace_grid)
        path = self.roadmap.solve()
        if path is not None:
            self.get_logger().info(f"Found path with {len(path)} waypoints of legnth {self.roadmap.get_path_length(path):.4f}m")
            self.get_logger().info(f"Roadmap edges number is: {self.roadmap.total_edges()}")
        return path
        

    def _create_cspace(self, msg):
            width = msg.info.width
            height = msg.info.height
            res = msg.info.resolution
            raw_grid = np.array(msg.data, dtype=np.int8).reshape((height, width))
            self.get_logger().info(f"Received map grid of shape {raw_grid.shape} at resolution {res:.4f}m/cell")
            
            radius_cells = int(np.ceil((ROBOT_RADIUS + ROBOT_SAFETY_MARGIN) / res))
            self.get_logger().info(f'Planning radius is {radius_cells} cells')
            free_mask = raw_grid == 0

            # mark only locations where the center or the robot can be.
            Occupied_binary = scipy.ndimage.distance_transform_edt(free_mask) < radius_cells

            # Account for room bounderies - we can't collide the walls
            Occupied_binary[:radius_cells, :]  = True
            Occupied_binary[-radius_cells:, :] = True
            Occupied_binary[:, :radius_cells]  = True
            Occupied_binary[:, -radius_cells:] = True

            cspace = np.where(Occupied_binary, 100, 0).astype(np.int8)
            self.publish_cspace(cspace, msg)
            self._save_cspace(cspace)
            return cspace

    def publish_path(self, path_pts, msg_header):
        path_msg = Path()
        path_msg.header = msg_header

        for x, y in path_pts:
            pose = PoseStamped()
            pose.header = msg_header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)

        self.path_publisher.publish(path_msg)
        self.get_logger().info(f"Published planned path with {len(path_pts)} waypoints.")

    def publish_status(self, status_str):
        msg = String()
        msg.data = status_str
        self.status_publisher.publish(msg)
        self.get_logger().info(f"Planner status updated to: '{status_str}'")

    def publish_cspace(self, cspace, msg):
            cspace_msg = OccupancyGrid()
            cspace_msg.header = msg.header
            cspace_msg.info = msg.info
            cspace_msg.data = cspace.flatten().tolist()
            self.cspace_publisher.publish(cspace_msg)
            self.get_logger().debug(f'published cspace from timestamp: {cspace_msg.header.stamp}')

    def publish_roadmap(self, roadmap, msg):
        marker_array = MarkerArray()
        header = msg.header

        nodes_marker = Marker()
        nodes_marker.header = header
        nodes_marker.ns = 'roadmap_nodes'
        nodes_marker.id = 0
        nodes_marker.type = Marker.POINTS
        nodes_marker.action = Marker.ADD
        nodes_marker.scale.x = 0.08
        nodes_marker.scale.y = 0.08
        nodes_marker.color.r = 0.0
        nodes_marker.color.g = 0.5
        nodes_marker.color.b = 1.0
        nodes_marker.color.a = 1.0

        for x, y in roadmap.points:
            p = Point()
            p.x = float(x)
            p.y = float(y)
            p.z = 0.05
            nodes_marker.points.append(p)

        edges_marker = Marker()
        edges_marker.header = header
        edges_marker.ns = 'roadmap_edges'
        edges_marker.id = 1
        edges_marker.type = Marker.LINE_LIST
        edges_marker.action = Marker.ADD
        edges_marker.scale.x = 0.02
        edges_marker.color.r = 0.2
        edges_marker.color.g = 0.8
        edges_marker.color.b = 0.2
        edges_marker.color.a = 0.6

        for u, neighbors in roadmap.adjacency.items():
            p1_coords = roadmap.points[u]
            for v, _ in neighbors:
                if u < v:
                    p2_coords = roadmap.points[v]
                    pt1 = Point(x=float(p1_coords[0]), y=float(p1_coords[1]), z=0.02)
                    pt2 = Point(x=float(p2_coords[0]), y=float(p2_coords[1]), z=0.02)
                    edges_marker.points.append(pt1)
                    edges_marker.points.append(pt2)

        marker_array.markers = [nodes_marker, edges_marker]
        self.roadmap_publisher.publish(marker_array)
        self.get_logger().debug(f'published roadmap markers from timestamp: {header.stamp}')

    def _save_cspace(self, cspace_grid):
        if self.output_dir is None:
            self.get_logger().debug("Skip saving cspace")
            return

        cspace_img = np.where(cspace_grid != 0, 0, 255).astype(np.uint8)
        cspace_img_flipped = cv2.flip(cspace_img, 0)
        file_path = os.path.join(self.output_dir, 'cspace_map.png')
        cv2.imwrite(file_path, cspace_img_flipped)
        self.get_logger().debug(f"Saved C-Space image to: {file_path}")

    def _save_roadmap(self, roadmap, cspace_grid):
        if self.output_dir is None:
            self.get_logger().debug("Skip saving roadmap image")
            return

        base_img = np.where(cspace_grid != 0, 0, 255).astype(np.uint8)
        img_bgr = cv2.cvtColor(base_img, cv2.COLOR_GRAY2BGR)

        for u, neighbors in roadmap.adjacency.items():
            x1, y1 = roadmap.points[u]
            r1, c1 = self._world_to_grid(x1, y1)
            for v, _ in neighbors:
                if u < v:
                    x2, y2 = roadmap.points[v]
                    r2, c2 = self._world_to_grid(x2, y2)
                    cv2.line(img_bgr, (c1, r1), (c2, r2), (0, 180, 0), 1)

        for idx, (x, y) in enumerate(roadmap.points):
            r, c = self._world_to_grid(x, y)
            # color start & goal in red to validate
            if idx in (roadmap.start_idx, roadmap.goal_idx):
                cv2.circle(img_bgr, (c, r), 1, (0, 0, 255), -1)
            else:
                cv2.circle(img_bgr, (c, r), 1, (255, 0, 0), -1)

        img_flipped = cv2.flip(img_bgr, 0)

        file_path = os.path.join(self.output_dir, f'roadmap_{len(roadmap.points)}_points.png')
        cv2.imwrite(file_path, img_flipped)
        self.get_logger().debug(f"Saved Roadmap image to: {file_path}")

    def _save_path_image(self, path_pts):
        if self.output_dir is None or path_pts is None:
            return

        base_img = np.where(self.cspace_grid != 0, 0, 255).astype(np.uint8)
        img_bgr = cv2.cvtColor(base_img, cv2.COLOR_GRAY2BGR)

        for i in range(len(path_pts) - 1):
            r1, c1 = self._world_to_grid(*path_pts[i])
            r2, c2 = self._world_to_grid(*path_pts[i + 1])
            cv2.line(img_bgr, (c1, r1), (c2, r2), (0, 0, 255), 2)

        for x, y in path_pts:
            r, c = self._world_to_grid(x, y)
            cv2.circle(img_bgr, (c, r), 3, (0, 0, 255), -1)

        img_flipped = cv2.flip(img_bgr, 0)
        file_path = os.path.join(self.output_dir, 'planned_path.png')
        cv2.imwrite(file_path, img_flipped)
        self.get_logger().debug(f"Saved Path image to: {file_path}")

    def _force_sim_time(self):
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        else:
            self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

    def _world_to_grid(self, x, y):
        origin_x = self.raw_map.info.origin.position.x
        origin_y = self.raw_map.info.origin.position.y
        col = int((x - origin_x) / self.raw_map.info.resolution)
        row = int((y - origin_y) / self.raw_map.info.resolution)
        return row, col

    def _is_point_free(self, x, y):
        height, width = self.cspace_grid.shape
        row, col = self._world_to_grid(x, y)
        
        if 0 <= row < height and 0 <= col < width:
            return self.cspace_grid[row, col] == 0
        return False

    def _sample_free_configurations(self, num_samples, max_attempts=10000):
        info = self.raw_map.info
        width_m = info.width * info.resolution
        height_m = info.height * info.resolution
        samples = []
        attempts = 0

        while len(samples) < num_samples and attempts < max_attempts:
            attempts += 1
            rx = np.random.uniform(0.0, width_m)
            ry = np.random.uniform(0.0, height_m)
            if self._is_point_free(rx, ry):
               samples.append((rx, ry))

        if len(samples) < num_samples:
            self.get_logger().error(f"Failed to sample required {num_samples} points within {attempts} attempts! Got only {len(samples)}.")
            return None

        return samples

    def _is_edge_free(self, p1, p2):
        dist = np.hypot(p2[0] - p1[0], p2[1] - p1[1])
        if dist == 0:
            return self._is_point_free(p1[0], p1[1])

        step_size = self.raw_map.info.resolution / 4.0
        num_steps = int(np.ceil(dist / step_size))
        xs = np.linspace(p1[0], p2[0], num_steps)
        ys = np.linspace(p1[1], p2[1], num_steps)

        return all(self._is_point_free(x, y) for x, y in zip(xs, ys))



def main(args=None):
    rclpy.init(args=args)
    node = RoutePlannerNode()
    try:
        rclpy.spin(node)
    except:
        node.destroy_node()

if __name__ == '__main__':
    main()
