"""Explicit user-supplied AMCL seed; never reads simulator truth."""
import math
from geometry_msgs.msg import PoseWithCovarianceStamped


def initial_pose(x, y, yaw, xy_stddev, yaw_stddev):
    if not all(math.isfinite(v) for v in (x, y, yaw, xy_stddev, yaw_stddev)):
        raise ValueError('Initial pose and uncertainties must be finite')
    if xy_stddev <= 0 or yaw_stddev <= 0:
        raise ValueError('Initial-pose standard deviations must be positive')
    xy_variance, yaw_variance = xy_stddev*xy_stddev, yaw_stddev*yaw_stddev
    if not all(math.isfinite(v) and v > 0 for v in (xy_variance, yaw_variance)):
        raise ValueError('Initial-pose variances must be finite and positive')
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.pose.pose.position.x = x; msg.pose.pose.position.y = y
    msg.pose.pose.orientation.z = math.sin(yaw/2)
    msg.pose.pose.orientation.w = math.cos(yaw/2)
    for index in (0, 7):
        msg.pose.covariance[index] = xy_variance
    msg.pose.covariance[35] = yaw_variance
    for index in (14, 21, 28):
        msg.pose.covariance[index] = 1e6  # Unused planar Z/roll/pitch, not certainty.
    return msg
