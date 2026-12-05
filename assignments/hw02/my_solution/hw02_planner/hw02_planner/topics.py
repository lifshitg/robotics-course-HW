"""Topic names, planner statuses and the QoS profile fixed by the HW2 handout."""

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

# --- inputs ---
MAP_TOPIC = '/map'                       # nav_msgs/OccupancyGrid, raw (uninflated)
START_TOPIC = '/hw02/start'              # geometry_msgs/PoseStamped
GOAL_TOPIC = '/hw02/goal'                # geometry_msgs/PoseStamped

# --- outputs (frame "map") ---
CSPACE_TOPIC = '/hw02/cspace'            # nav_msgs/OccupancyGrid, inflated map
ROADMAP_TOPIC = '/hw02/roadmap'          # visualization_msgs/MarkerArray
PLANNED_PATH_TOPIC = '/hw02/planned_path'  # nav_msgs/Path
PLANNER_STATUS_TOPIC = '/hw02/planner_status'  # std_msgs/String

# Statuses the observer expects.
STATUS_PLANNING = 'planning'
STATUS_PATH_FOUND = 'path_found'
STATUS_EXECUTING = 'executing'
STATUS_COMPLETED = 'completed'
STATUS_NO_PATH_FOUND = 'no_path_found'
STATUS_FAILED = 'failed'


def latched_qos() -> QoSProfile:
    """Reliable + transient-local: the map and start/goal are published once, before we
    subscribe, and our outputs stay available to late subscribers (RViz, the observer)."""
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
