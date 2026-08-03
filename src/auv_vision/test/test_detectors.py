import cv2
import numpy as np
from auv_vision.detectors import detect_black_arrow, detect_black_square, detect_line, detect_yellow


def canvas():
    return np.full((480, 640, 3), 220, np.uint8)


def test_yellow_triangle_and_rules_circle():
    image = canvas()
    cv2.fillPoly(image, [np.array([[320, 80], [220, 280], [420, 280]])], (0, 255, 255))
    assert detect_yellow(image, 'triangle')[0].class_id == 'yellow_triangle'
    image = canvas()
    cv2.circle(image, (320, 220), 90, (0, 255, 255), -1)
    assert detect_yellow(image, 'circle')[0].class_id == 'yellow_circle'


def test_black_square():
    image = canvas()
    cv2.rectangle(image, (230, 130), (410, 310), (0, 0, 0), -1)
    assert detect_black_square(image)[0].confidence > 0.8


def test_black_arrow_points_right():
    image = canvas()
    arrow = np.array([[150, 180], [340, 180], [340, 120], [500, 240],
                      [340, 360], [340, 300], [150, 300]])
    cv2.fillPoly(image, [arrow], (0, 0, 0))
    detection = detect_black_arrow(image)[0]
    assert detection is not None and 60 < detection.angle < 120


def test_line_heading_and_offset():
    image = np.full((480, 640, 3), 30, np.uint8)
    cv2.line(image, (390, 470), (330, 180), (255, 255, 255), 35)
    detection = detect_line(image)[0]
    assert detection is not None and detection.center_x > 0 and abs(detection.angle) < 25
    assert len(detection.layer_centers) == 5


def test_line_error_is_normalized_layer_average():
    image = np.full((480, 640, 3), 30, np.uint8)
    cv2.line(image, (400, 479), (400, 168), (255, 255, 255), 30)
    detection = detect_line(image)[0]
    assert detection is not None
    assert abs(detection.center_x - 0.25) < 0.01
    assert abs(detection.angle) < 1.0


def test_black_line_is_not_detected_as_white():
    image = canvas()
    cv2.line(image, (390, 470), (330, 180), (0, 0, 0), 35)
    assert detect_line(image)[0] is None
