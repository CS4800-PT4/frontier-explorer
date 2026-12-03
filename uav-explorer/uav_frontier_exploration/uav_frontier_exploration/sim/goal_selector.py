# Goal Selector turns the top ranked frontier into a ROS goal message

from typing import Optional, List
from geometry_msgs.msg import PoseStamped
from .frontier import ScoredFrontier


class GoalSelector:
    def __init__(self, frame_id: str = 'odom'):
        self.frame_id = frame_id

    def select(self, scored_frontiers: List[ScoredFrontier], z: float = 1.2) -> Optional[PoseStamped]:
        if not scored_frontiers:
            return None
        best = scored_frontiers[0].frontier
        goal = PoseStamped()
        goal.header.frame_id = self.frame_id
        goal.pose.position.x = float(best.position[0])
        goal.pose.position.y = float(best.position[1])
        goal.pose.position.z = float(z)   # flight height set by manager (param flight_z)
        goal.pose.orientation.w = 1.0
        return goal
