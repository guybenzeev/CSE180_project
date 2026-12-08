"""Convert camera images and original-image model boxes to ROS messages."""

import math

import numpy as np
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose


def image_to_bgr(image):
    """Return a packed BGR image, accounting for row padding and source encoding."""
    if image.encoding not in ('rgb8', 'bgr8'):
        raise ValueError(f'Unsupported encoding {image.encoding!r}; expected rgb8 or bgr8')
    if (image.width < 1 or image.height < 1 or image.step < 3 * image.width
            or len(image.data) < image.step * image.height):
        raise ValueError('Invalid image dimensions, stride or data length')
    view = np.ndarray(
        (image.height, image.width, 3), dtype=np.uint8, buffer=image.data,
        strides=(image.step, 3, 1),
    )
    return np.ascontiguousarray(view[..., ::-1] if image.encoding == 'rgb8' else view)


def make_detections(image, predictions, person_id, confidence_threshold):
    """Build a stamped array from rows of (x1, y1, x2, y2, confidence, class)."""
    output = Detection2DArray(header=image.header)
    for x1, y1, x2, y2, score, label in predictions:
        if label != person_id or not all(map(math.isfinite, (x1, y1, x2, y2, score))):
            continue
        if not confidence_threshold <= score <= 1.0:
            continue
        left, right = (min(max(float(x), 0.0), image.width) for x in (x1, x2))
        top, bottom = (min(max(float(y), 0.0), image.height) for y in (y1, y2))
        if right <= left or bottom <= top:
            continue

        detection = Detection2D(header=image.header)
        detection.bbox.center.position.x = (left + right) / 2
        detection.bbox.center.position.y = (top + bottom) / 2
        detection.bbox.size_x = float(right - left)
        detection.bbox.size_y = float(bottom - top)
        result = ObjectHypothesisWithPose()
        result.hypothesis.class_id = 'person'
        result.hypothesis.score = float(score)
        detection.results.append(result)
        output.detections.append(detection)
    return output
