"""Shared helpers: turn camera points into robot base points with TF."""
from rclpy.time import Time
from scipy.spatial.transform import Rotation

BASE = "base_link"


def newest_with_tf(tf_buffer, messages):
    """Return the newest camera message that TF already knows the arm's position for, or None.

    A picture often arrives a moment before TF does, so the very newest may not be usable yet.
    """
    for msg in reversed(messages):
        if tf_buffer.can_transform(BASE, msg.header.frame_id, Time.from_msg(msg.header.stamp)):
            return msg
    return None


def to_base(tf_buffer, header, points):
    """Move points (N x 3) from the camera frame to the base frame.

    Uses where the camera was when the picture was taken (header.stamp).
    """
    t = tf_buffer.lookup_transform(BASE, header.frame_id, Time.from_msg(header.stamp)).transform
    turn = Rotation.from_quat([t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w])
    return turn.apply(points) + [t.translation.x, t.translation.y, t.translation.z]
