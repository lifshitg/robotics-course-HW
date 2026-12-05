"""Convert planner output to messages displayed by RViz."""

from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import ColorRGBA, Header
from visualization_msgs.msg import Marker, MarkerArray

from .prm import Point as MapPoint, Roadmap


def roadmap_message(roadmap: Roadmap | None, header: Header) -> MarkerArray:
    """Show samples and accepted edges with one marker of each type."""
    nodes = Marker(header=header, ns='roadmap', id=0, type=Marker.POINTS)
    edges = Marker(header=header, ns='roadmap', id=1, type=Marker.LINE_LIST)

    if roadmap is None:
        nodes.action = edges.action = Marker.DELETE
    else:
        nodes.pose.orientation.w = edges.pose.orientation.w = 1.0
        nodes.scale.x = nodes.scale.y = 0.035
        edges.scale.x = 0.01
        nodes.color = ColorRGBA(r=0.12, g=0.40, b=0.75, a=0.85)
        edges.color = ColorRGBA(r=0.16, g=0.30, b=0.47, a=0.30)
        points = [Point(x=x, y=y, z=0.02) for x, y in roadmap.points]
        nodes.points = points
        for source, neighbors in enumerate(roadmap.adjacency):
            for target in neighbors:
                if source < target:
                    edges.points.extend((points[source], points[target]))

    return MarkerArray(markers=[nodes, edges])


def path_message(waypoints: list[MapPoint], header: Header) -> Path:
    """Build an ordered path with the same map frame on every pose."""
    poses = []
    for x, y in waypoints:
        pose = PoseStamped(header=header)
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.w = 1.0
        poses.append(pose)
    return Path(header=header, poses=poses)
