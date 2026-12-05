import math
import heapq
import time
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped, Point
from hw02_sim.robot_client import RobotClient
from std_msgs.msg import String
from nav_msgs.msg import OccupancyGrid, MapMetaData, Path
from visualization_msgs.msg import Marker, MarkerArray
from hw02_sim.map_server import MAP_QOS
import random
import copy
import numpy as np
from scipy.spatial.distance import cdist
PLANNING_RADIUS = 0.3 # meters
NEIGHBOR_RADIUS = 3 # meters
PRM_SAMPLE_ATTEMPTS = 500

def main():
    rclpy.init()
    node = rclpy.create_node('solution')
    # choose with: ros2 run hw02_planner solution --ros-args -p seed:=1
    seed = node.declare_parameter('seed', 0).value

    status_publisher = node.create_publisher(String, '/hw02/planner_status', MAP_QOS)
    def publish_status(status: str):
        status_publisher.publish(String(data=status))
        print(f'status: {status}')
    publish_status('planning')

    raw_map: OccupancyGrid = None
    start: PoseStamped = None
    goal: PoseStamped = None

    def handleMap(message:OccupancyGrid):
        nonlocal raw_map
        raw_map = message
    def handleStart(message:PoseStamped):
        nonlocal start
        start = message
    def handleGoal(message:PoseStamped):
        nonlocal goal
        goal = message

    node.create_subscription(OccupancyGrid, '/map', handleMap, MAP_QOS)
    node.create_subscription(PoseStamped, '/hw02/start', handleStart, MAP_QOS)
    node.create_subscription(PoseStamped, '/hw02/goal', handleGoal, MAP_QOS)
    # spin_once returns after any one callback (or the timeout), so keep spinning until the map arrives
    deadline = time.monotonic() + 20
    while (raw_map is None or start is None or goal is None) and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if raw_map is None or start is None or goal is None:
        print('FAIL: no map, start or goal received on /map, /hw02/start, /hw02/goal')
        publish_status('failed')
        return 1
    cspace = build_cspace(raw_map)
    cspace_grid = copy.deepcopy(raw_map)
    cspace_grid.data = cspace

    width, height = raw_map.info.width, raw_map.info.height
    start_cell, goal_cell = to_cell(start, raw_map.info), to_cell(goal, raw_map.info)
    for x, y in (start_cell, goal_cell):
        if not (0 <= x < width and 0 <= y < height) or cspace[y*width + x] != 0:
            print('FAIL: start or goal obstructed')
            publish_status('failed')
            return 1

    cspace_publisher = node.create_publisher(OccupancyGrid, '/hw02/cspace', MAP_QOS)
    cspace_publisher.publish(cspace_grid)

    planning_start = time.monotonic()
    samples, edges = prm_preprocess(cspace,PRM_SAMPLE_ATTEMPTS,width, NEIGHBOR_RADIUS/ raw_map.info.resolution, start_cell, goal_cell, random.Random(seed))
    path = a_star(samples,edges,0,1)
    planning_time = time.monotonic() - planning_start
    print(f'seed {seed}: {len(samples)} nodes from {PRM_SAMPLE_ATTEMPTS} sample attempts, {np.count_nonzero(edges)//2} edges '
          f'(neighbor radius {NEIGHBOR_RADIUS} m), planned in {planning_time:.2f} s')

    roadmap_publisher = node.create_publisher(MarkerArray, '/hw02/roadmap', MAP_QOS)
    roadmap_publisher.publish(roadmap_markers(samples, edges, raw_map.info, node.get_clock().now().to_msg()))

    robot = RobotClient(node)
    try:
        if path is None:
            print('No roadmap path from start to goal: the robot stays stopped')
            publish_status('no_path_found')
        else:
            length = sum(edges[a][b] for a, b in zip(path, path[1:])) * raw_map.info.resolution
            print(f'Path of {len(path)} nodes, {length:.2f} m')
            publish_status('path_found')
            path_publisher = node.create_publisher(Path, '/hw02/planned_path', MAP_QOS)
            planned_path = Path()
            planned_path.header.frame_id = 'map'
            planned_path.poses = [to_pose(samples[n], raw_map.info) for n in path]
            path_publisher.publish(planned_path)
            publish_status('executing')
            # node 0 is the start, where the robot already is
            if execute_path(node, robot, planned_path.poses[1:]):
                publish_status('completed')
            else:
                publish_status('failed')
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        robot.cancel()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
    return 0


def build_cspace(grid: OccupancyGrid) -> list[int]:
    width, height = grid.info.width, grid.info.height
    radius = round(PLANNING_RADIUS / grid.info.resolution)
    reach = radius + 1
    footprint = [(dx, dy) for dy in range(-reach, reach+1) for dx in range(-reach, reach+1)
                 if max(abs(dx) - 1, 0)**2 + max(abs(dy) - 1, 0)**2 <= radius*radius] # -1 since it includes everywhere on the cell the robot is on, and everywhere on the checked cell, not the center itself, each adds 0.5 of wiggle rom
    cspace = [0] * (width * height)
    for y in range(height):
        for x in range(width):
            # block if the robot is over the edges of the map
            if x < reach or y < reach or x >= width - reach or y >= height - reach:
                cspace[y*width + x] = 100
            # inflate existing blocks
            if grid.data[y*width + x] != 0: 
                for dx, dy in footprint:
                    if 0 <= x+dx < width and 0 <= y+dy < height:
                        cspace[(y+dy)*width + x+dx] = 100
    return cspace

def to_cell(pose: PoseStamped, info: MapMetaData) -> list[int]:
    # the cell containing the point; resolution is a float32 in the message (0.02500000037), so round it to its precision
    res = round(info.resolution, 6)
    return [math.floor((pose.pose.position.x - info.origin.position.x) / res),
            math.floor((pose.pose.position.y - info.origin.position.y) / res)]

def to_pose(cell: list[int], info: MapMetaData) -> PoseStamped:
    # the center of the cell, the point collision_free checks edges from and to
    res = round(info.resolution, 6) # same as to_cell
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x = info.origin.position.x + (cell[0] + 0.5) * res
    pose.pose.position.y = info.origin.position.y + (cell[1] + 0.5) * res
    return pose

def roadmap_markers(samples, edges, info: MapMetaData, stamp) -> MarkerArray:
    def to_point(cell):
        position = to_pose(cell, info).pose.position
        return Point(x=position.x, y=position.y, z=0.02)
    nodes = Marker(type=Marker.POINTS, ns='samples', id=0)
    nodes.scale.x = nodes.scale.y = 0.06
    nodes.color.r, nodes.color.g, nodes.color.b, nodes.color.a = 0.1, 0.3, 0.9, 1.0
    nodes.points = [to_point(cell) for cell in samples]
    lines = Marker(type=Marker.LINE_LIST, ns='edges', id=1)
    lines.scale.x = 0.01
    lines.color.r, lines.color.g, lines.color.b, lines.color.a = 0.1, 0.3, 0.9, 0.35
    for i, j in zip(*np.nonzero(np.triu(edges))):
        lines.points += [to_point(samples[i]), to_point(samples[j])]
    for marker in (nodes, lines):
        marker.header.frame_id = 'map'
        marker.header.stamp = stamp
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
    return MarkerArray(markers=[nodes, lines])

def prm_preprocess(cspace: list[int], num_samples_attempts: int, width: int, neighbor_radius_in_cells: float, start_cell: list[int], goal_cell: list[int], rng: random.Random):
    # random samples, after the start (node 0) and goal (node 1)
    samples = [start_cell, goal_cell]
    for _ in range(num_samples_attempts):
        i = rng.randint(0, len(cspace)-1)
        if cspace[i] == 0:
            samples.append([ i%width, i // width ])
    
    distances = cdist(samples,samples)
    edges = np.zeros(shape=(len(samples),len(samples)))
    for i in range(len(samples)-1):
        for j in range(i+1,len(samples)):
            if distances[i][j] < neighbor_radius_in_cells and collision_free(samples[i],samples[j],cspace,width,len(cspace)//width):
                edges[i][j] = distances[i][j]
                edges[j][i] = distances[i][j]

    return samples, edges

def a_star(samples, edges, start: int, goal: int) -> list[int] | None:
    def heuristic(n):
        # euclidian distance to goal
        return math.dist(samples[n], samples[goal])

    open_set = [(heuristic(start), start)] # (f, node), f = g + h
    came_from = {}
    g = {start: 0.0}
    while open_set:
        _, current = heapq.heappop(open_set)
        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            return path[::-1]
        for neighbor in np.nonzero(edges[current])[0].tolist():
            tentative_g = g[current] + edges[current][neighbor]
            if tentative_g < g.get(neighbor, math.inf):
                came_from[neighbor] = current
                g[neighbor] = tentative_g
                heapq.heappush(open_set, (tentative_g + heuristic(neighbor), neighbor))
    return None

def collision_free(a, b, cspace: list[int], width: int, height: int) -> bool:
    x, y = a
    goal_x, goal_y = b
    nx, ny = abs(goal_x - x), abs(goal_y - y) # boundaries the segment crosses in x and in y
    step_x = 1 if goal_x > x else -1
    step_y = 1 if goal_y > y else -1

    def free(cx, cy):
        return 0 <= cx < width and 0 <= cy < height and cspace[cy*width + cx] == 0

    if not free(x, y):
        return False
    ix = iy = 0 # boundaries crossed so far in x and in y
    while ix < nx or iy < ny:
        # Along the segment (t from 0 to 1), the next x boundary is at t = (2*ix+1) / (2*nx) and the next
        # y boundary at t = (2*iy+1) / (2*ny). Cross-multiplying compares them exactly, with no floats.
        order = (2*ix + 1) * ny - (2*iy + 1) * nx
        if order < 0: # x boundary first
            x += step_x
            ix += 1
        elif order > 0: # y boundary first
            y += step_y
            iy += 1
        else: # exactly through a grid corner: the corner belongs to the current cell, so step diagonally
            x += step_x
            y += step_y
            ix += 1
            iy += 1
        if not free(x, y):
            return False
    return True

def execute_path(node, robot: RobotClient, waypoints: list[PoseStamped]) -> bool:
    deadline = time.monotonic() + 30
    while not robot.ready() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)

    if not robot.ready():
        print('FAIL: go_to helper not available')
        return False

    for i, waypoint in enumerate(waypoints, 1):
        x, y = waypoint.pose.position.x, waypoint.pose.position.y
        future = robot.go_to(x, y)
        rclpy.spin_until_future_complete(node, future) 
        result = future.result()
        if not result.success:
            print(f'FAIL: waypoint {i}/{len(waypoints)} ({x:.3f}, {y:.3f}): {result.message}')
            return False
        print(f'Reached waypoint {i}/{len(waypoints)} ({x:.3f}, {y:.3f})')

    return True
    
    



if __name__ == '__main__': raise SystemExit(main())