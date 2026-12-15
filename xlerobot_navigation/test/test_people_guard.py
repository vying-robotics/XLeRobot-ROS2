"""Unit tests for people_guard.py's geometry (no ZED, no running nodes): python3 -m pytest test/test_people_guard.py."""
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

SPEC = importlib.util.spec_from_file_location("people_guard", Path(__file__).parents[1] / "scripts" / "people_guard.py")
pg = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(pg)


def test_wanted_by_class_and_confidence():
    labels = ["Person", "Animal"]
    assert pg.wanted("Person", 80.0, labels, 50.0)
    assert pg.wanted("PERSON", 50.0, labels, 50.0)          # case ignored, threshold inclusive
    assert pg.wanted("animal ", 60.0, labels, 50.0)
    assert not pg.wanted("Person", 49.9, labels, 50.0)
    assert not pg.wanted("Bag", 99.0, labels, 50.0)


def test_outline_distance():
    assert pg.outline_distance(-0.1, 0.0) == 0.0                  # inside robot
    assert pg.outline_distance(1.07, 0.0) == pytest.approx(1.0)   # 1 m ahead of front bar (x 0.07)
    assert pg.outline_distance(-0.81, 0.1) == pytest.approx(0.5)  # 0.5 m behind back bar (x -0.31)
    assert pg.outline_distance(0.0, -0.79) == pytest.approx(0.5)  # 0.5 m right  side (y -0.29)
    assert pg.outline_distance(0.37, 0.59) == pytest.approx(math.hypot(0.3, 0.3))   # off front-left corner


def test_side_and_zone():
    assert pg.side(1.0, 0.2) == "front"
    assert pg.side(-1.0, 0.0) == "rear"
    assert pg.side(0.0, 1.0) == "left"
    assert pg.side(-0.1, -0.8) == "right"
    assert pg.zone(0.5, 0.8, 1.5) == "stop"
    assert pg.zone(0.8, 0.8, 1.5) == "stop"
    assert pg.zone(1.2, 0.8, 1.5) == "slow"
    assert pg.zone(2.0, 0.8, 1.5) == "clear"


def test_arm_stop_ignores_rear_unless_asked():
    found = [(0.15, "person", "rear"), (0.8, "person", "left"), (1.5, "animal", "front")]
    assert pg.arm_nearest(found) == (0.8, "person", "left")
    assert pg.arm_nearest(found, rear=True) == (0.15, "person", "rear") # person to the rear doesn't count
    assert pg.arm_nearest([(0.2, "person", "rear")]) is None
    assert pg.arm_nearest([]) is None
    assert pg.arm_nearest([(0.4, "person", "right"), (0.3, "person", "front")]) == (0.3, "person", "front")


def test_disc_has_enough_points_for_min_points():
    pts = pg.disc(1.0, 2.0)
    assert len(pts) == 9                                     # collision monitor zones need 4
    assert all(math.hypot(x - 1.0, y - 2.0) <= 0.15 + 1e-9 for x, y, _ in pts)


def quaternion_yaw(yaw):
    return SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))


def test_transform_xy():
    identity = SimpleNamespace(rotation=quaternion_yaw(0.0), translation=SimpleNamespace(x=0.0, y=0.0, z=0.0))
    assert pg.transform_xy(identity, [1.0, 2.0, 0.5]) == pytest.approx((1.0, 2.0))
    # rear ZED: turned 180 deg, mounted 0.3 m behind the turning centre: 2 m in front of it = 2.3 m behind the robot
    rear = SimpleNamespace(rotation=quaternion_yaw(math.pi), translation=SimpleNamespace(x=-0.3, y=0.0, z=0.4))
    assert pg.transform_xy(rear, [2.0, 0.0, 0.0]) == pytest.approx((-2.3, 0.0))
    # turned 90 deg left: a point 1 m ahead of the camera is 1 m to the robot's left
    left = SimpleNamespace(rotation=quaternion_yaw(math.pi / 2), translation=SimpleNamespace(x=0.0, y=0.0, z=0.0))
    assert pg.transform_xy(left, [1.0, 0.0, 0.0]) == pytest.approx((0.0, 1.0))


def test_cloud_message():
    msg = pg.cloud_msg(pg.disc(1.0, 0.0) + pg.disc(-1.0, 0.0), "base_footprint", None)
    assert (msg.width, msg.height, msg.point_step) == (18, 1, 12)
    assert len(msg.data) == 18 * 12
    assert [f.name for f in msg.fields] == ["x", "y", "z"]
