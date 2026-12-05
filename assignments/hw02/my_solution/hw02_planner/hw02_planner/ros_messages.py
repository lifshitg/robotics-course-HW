"""Conversions between ROS messages and the planner's plain data."""

from __future__ import annotations

import array

import numpy as np
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import MapMetaData, OccupancyGrid, Path
from std_msgs.msg import ColorRGBA, Header
from visualization_msgs.msg import Marker, MarkerArray

MAP_FRAME = 'map'


# --- in: messages -> plain data ---
def occupancy_grid_to_array(message):
    """/map -> (grid, resolution, origin) for ConfigurationSpace.

    `grid` is a (height, width) array, row-major as the handout defines it
    (column -> X, row -> Y), with the values as they are.
    """
    info = message.info
    grid = np.asarray(message.data, dtype=np.int8).reshape(info.height, info.width)
    return grid, info.resolution, (info.origin.position.x, info.origin.position.y)


def pose_to_xy(message) -> tuple[float, float]:
    """/hw02/start or /hw02/goal -> (x, y)."""
    return message.pose.position.x, message.pose.position.y


# --- out: plain data -> messages ---
def _header(stamp) -> Header:
    return Header(stamp=stamp, frame_id=MAP_FRAME)


def cspace_to_occupancy_grid(cspace, stamp) -> OccupancyGrid:
    """/hw02/cspace: 100 where the robot centre may not be, 0 elsewhere; same metadata as /map."""
    info = MapMetaData(map_load_time=stamp, resolution=cspace.resolution,
                       width=cspace.width, height=cspace.height)
    info.origin.position.x, info.origin.position.y = cspace.origin_x, cspace.origin_y
    info.origin.orientation.w = 1.0
    cells = np.where(cspace.inflated, 100, 0).astype(np.int8)
    return OccupancyGrid(header=_header(stamp), info=info,
                         data=array.array('b', cells.tobytes()))


def _marker(namespace, marker_id, kind, rgba, size, stamp) -> Marker:
    marker = Marker(header=_header(stamp), ns=namespace, id=marker_id, type=kind,
                    action=Marker.ADD, color=ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2],
                                                       a=rgba[3]))
    marker.pose.orientation.w = 1.0
    marker.scale.x = marker.scale.y = marker.scale.z = size
    return marker


def roadmap_to_marker_array(roadmap, stamp) -> MarkerArray:
    """/hw02/roadmap: the samples (one POINTS marker) and the edges (one LINE_LIST).

    One marker for all edges: tens of thousands of separate markers would make
    RViz crawl. With no roadmap (start or goal not free) the array is empty.
    """
    if roadmap is None:
        return MarkerArray()
    samples = _marker('samples', 0, Marker.POINTS, (0.15, 0.30, 0.75, 1.0), 0.03, stamp)
    samples.points = [Point(x=x, y=y) for x, y in roadmap.points.tolist()]
    edges = _marker('edges', 1, Marker.LINE_LIST, (0.30, 0.50, 0.90, 0.35), 0.006, stamp)
    edges.points = [Point(x=p[0], y=p[1])
                    for i, j, _ in roadmap.edges()
                    for p in (roadmap.point(i), roadmap.point(j))]
    return MarkerArray(markers=[samples, edges])


def path_to_message(points, stamp) -> Path:
    """/hw02/planned_path: the waypoints in order; an EMPTY path when there is none,
    so RViz does not keep showing a route from an earlier run."""
    path = Path(header=_header(stamp))
    for x, y in (points or []):
        pose = PoseStamped(header=_header(stamp))
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.w = 1.0
        path.poses.append(pose)
    return path
