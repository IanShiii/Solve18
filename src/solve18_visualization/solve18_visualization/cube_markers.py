"""Build Foxglove markers for a scanned Solve18 cube."""

from math import cos, pi, sin

from solve18_core.moves import SIZE, Turn
from visualization_msgs.msg import Marker, MarkerArray

from .cube_geometry import facelets

# The scan carries center identities only. Use conventional display colors.
COLORS = {
    'U': (1.0, 1.0, 1.0),
    'R': (0.9, 0.02, 0.02),
    'F': (0.0, 0.7, 0.2),
    'D': (1.0, 0.9, 0.0),
    'L': (1.0, 0.4, 0.0),
    'B': (0.0, 0.25, 1.0),
}


def _box(namespace, index, stamp, center, dimensions, rgb):
    marker = Marker(ns=namespace, id=index, type=Marker.CUBE, action=Marker.ADD)
    marker.header.frame_id = 'cube'
    marker.header.stamp = stamp
    marker.pose.orientation.w = 1.0
    position = marker.pose.position
    position.x, position.y, position.z = center
    marker.scale.x, marker.scale.y, marker.scale.z = dimensions
    marker.color.r, marker.color.g, marker.color.b = rgb
    marker.color.a = 1.0
    return marker


def _rotate(marker, axis, angle):
    """Rotate both the center and the local axes about the cube origin."""
    position = marker.pose.position
    center = [position.x, position.y, position.z]
    a, b = (axis + 1) % 3, (axis + 2) % 3
    x, y = center[a], center[b]
    center[a] = x * cos(angle) - y * sin(angle)
    center[b] = x * sin(angle) + y * cos(angle)
    position.x, position.y, position.z = center
    orientation = marker.pose.orientation
    setattr(orientation, 'xyz'[axis], sin(angle / 2))
    orientation.w = cos(angle / 2)


def _body(stamp, turn, angle):
    """Split the dark backing at the moving layer boundary during a turn."""
    boxes = []
    for index in range(2):
        center = [0.0] * 3
        dimensions = [float(SIZE)] * 3
        if turn:
            width = turn.layers if index else SIZE - turn.layers
            side = turn.side if index else -turn.side
            center[turn.axis] = side * (SIZE - width) / 2
            dimensions[turn.axis] = float(width)
        box = _box('body', index, stamp, center, dimensions, (0.03,) * 3)
        if index and turn:
            _rotate(box, turn.axis, angle)
        elif index:
            box.action = Marker.DELETE
        boxes.append(box)
    return boxes


def cube_marker_array(state: str, stamp, *, preview=False, turn: Turn | None = None,
                      progress=0.0, label='') -> MarkerArray:
    """Render a scan or a fractional turn from the last completed preview state."""
    angle = turn.quarter_turns * pi / 2 * progress if turn else 0.0
    body, moving = _body(stamp, turn, angle)
    result = MarkerArray(markers=[body])
    for index, (color, center, axis) in enumerate(facelets(state, preview=preview)):
        dimensions = [0.92] * 3
        dimensions[axis] = 0.04
        sticker = _box('stickers', index, stamp, center, dimensions, COLORS[color])
        if turn and turn.includes(center):
            _rotate(sticker, turn.axis, angle)
        result.markers.append(sticker)
    result.markers.append(moving)
    caption = _box('move', 0, stamp, (0.0, 0.0, 3.6), (0.4,) * 3, (1.0,) * 3)
    caption.type = Marker.TEXT_VIEW_FACING
    caption.text = label
    if not label:
        caption.action = Marker.DELETE
    result.markers.append(caption)
    return result
