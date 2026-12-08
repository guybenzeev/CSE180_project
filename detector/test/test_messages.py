"""Exercise Jazzy detection schemas and byte/box conversion."""

from array import array

from detector.messages import image_to_bgr, make_detections
import pytest
from sensor_msgs.msg import Image


def test_rgb_conversion_honors_step():
    """RGB and BGR input use the intended channels even with row padding."""
    image = Image(height=2, width=1, encoding='rgb8', step=5,
                  data=array('B', [10, 20, 30, 255, 255, 40, 50, 60, 255, 255]))
    assert image_to_bgr(image).tolist() == [[[30, 20, 10]], [[60, 50, 40]]]
    image.encoding = 'bgr8'
    assert image_to_bgr(image).tolist() == [[[10, 20, 30]], [[40, 50, 60]]]
    image.encoding = '32FC1'
    with pytest.raises(ValueError, match='Unsupported encoding'):
        image_to_bgr(image)


def test_detection_message():
    """Keep the stamped person box in source pixels and reject other proposals."""
    image = Image(height=240, width=320)
    image.header.frame_id = 'camera_optical'
    image.header.stamp.sec = 15
    image.header.stamp.nanosec = 210303
    rows = [(280, -2, 330, 80, .75, 0), (10, 10, 30, 30, .8, 2),
            (10, 10, 30, 30, .4, 0), (350, 0, 380, 40, .75, 0)]
    output = make_detections(image, rows, person_id=0, confidence_threshold=.5)
    assert output.header == image.header
    assert len(output.detections) == 1
    detection = output.detections[0]
    assert detection.header == image.header
    assert detection.bbox.center.position.x == 300.0
    assert detection.bbox.center.position.y == 40.0
    assert detection.bbox.size_x == 40.0
    assert detection.bbox.size_y == 80.0
    assert detection.results[0].hypothesis.class_id == 'person'
    assert detection.results[0].hypothesis.score == .75
    empty = make_detections(image, rows, person_id=0, confidence_threshold=.9)
    assert empty.header == image.header
    assert empty.detections == []
