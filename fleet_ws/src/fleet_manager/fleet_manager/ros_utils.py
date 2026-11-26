"""Conversions between fleet geometry types and ROS messages."""

from __future__ import annotations

from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Pose, PoseStamped

from fleet_manager.geometry import Pose2D, quaternion_to_yaw, yaw_to_quaternion

MAP_FRAME = 'map'


def pose2d_to_msg(pose: Pose2D, stamp: TimeMsg | None = None,
                  frame: str = MAP_FRAME) -> PoseStamped:
    """Build a PoseStamped from a :class:`Pose2D`."""
    msg = PoseStamped()
    msg.header.frame_id = frame
    if stamp is not None:
        msg.header.stamp = stamp
    msg.pose.position.x = float(pose.x)
    msg.pose.position.y = float(pose.y)
    qx, qy, qz, qw = yaw_to_quaternion(pose.yaw)
    msg.pose.orientation.x, msg.pose.orientation.y = qx, qy
    msg.pose.orientation.z, msg.pose.orientation.w = qz, qw
    return msg


def pose_msg_to_2d(pose: Pose) -> Pose2D:
    """Convert a geometry_msgs/Pose into a :class:`Pose2D`."""
    q = pose.orientation
    return Pose2D(pose.position.x, pose.position.y, quaternion_to_yaw(q.x, q.y, q.z, q.w))


def stamp_to_sec(stamp: TimeMsg) -> float:
    """Convert a builtin_interfaces/Time into seconds."""
    return stamp.sec + stamp.nanosec * 1e-9
