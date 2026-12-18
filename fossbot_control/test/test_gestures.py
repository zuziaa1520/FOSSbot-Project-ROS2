"""Unit tests for the gesture rules, using hand-made landmarks."""
from types import SimpleNamespace

from fossbot_control.gesture_node import classify_gesture
from fossbot_control.gesture_node import GESTURE_NONE
from fossbot_control.gesture_node import GESTURE_PEACE
from fossbot_control.gesture_node import GESTURE_SHAKA

# Upright hand in image coordinates (y grows downwards), wrist at the bottom.
# For each finger: knuckle (MCP), middle joints and tip, straight or folded.
FINGER_X = {'index': 0.42, 'middle': 0.50, 'ring': 0.58, 'pinky': 0.66}
FINGER_IDS = {'index': 5, 'middle': 9, 'ring': 13, 'pinky': 17}


def make_hand(index, middle, ring, pinky, thumb):
    points = [None] * 21
    points[0] = (0.50, 0.90)    # wrist
    for name, first in FINGER_IDS.items():
        x = FINGER_X[name]
        straight = {'index': index, 'middle': middle,
                    'ring': ring, 'pinky': pinky}[name]
        points[first] = (x, 0.65)               # MCP
        points[first + 1] = (x, 0.55)           # PIP
        if straight:
            points[first + 2] = (x, 0.45)
            points[first + 3] = (x, 0.35)       # tip far from the wrist
        else:
            points[first + 2] = (x, 0.62)
            points[first + 3] = (x, 0.70)       # tip folded into the palm
    if thumb:
        points[1], points[2] = (0.40, 0.82), (0.32, 0.76)
        points[3], points[4] = (0.25, 0.70), (0.18, 0.64)
    else:
        points[1], points[2] = (0.42, 0.82), (0.44, 0.76)
        points[3], points[4] = (0.48, 0.72), (0.52, 0.68)
    return [SimpleNamespace(x=x, y=y) for x, y in points]


def test_peace_sign():
    hand = make_hand(index=True, middle=True, ring=False, pinky=False,
                     thumb=False)
    assert classify_gesture(hand) == GESTURE_PEACE


def test_shaka():
    hand = make_hand(index=False, middle=False, ring=False, pinky=True,
                     thumb=True)
    assert classify_gesture(hand) == GESTURE_SHAKA


def test_open_hand_is_no_gesture():
    hand = make_hand(index=True, middle=True, ring=True, pinky=True,
                     thumb=True)
    assert classify_gesture(hand) == GESTURE_NONE


def test_fist_is_no_gesture():
    hand = make_hand(index=False, middle=False, ring=False, pinky=False,
                     thumb=False)
    assert classify_gesture(hand) == GESTURE_NONE
