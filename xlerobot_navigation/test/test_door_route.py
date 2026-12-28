"""Unit tests for nav_skills.py's door routes (no running nodes): python3 -m pytest test/test_door_route.py."""
import importlib.util
from pathlib import Path

import pytest

SPEC = importlib.util.spec_from_file_location("nav_skills", Path(__file__).parents[1] / "scripts" / "nav_skills.py")
ns = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(ns)

# bedroom door as in the butler's places.yaml: hallway point, bedroom point, bedroom box
BEDROOM = {"bedroom": ((2.63, -2.34), (2.63, -1.20), [2.20, -1.55, 4.80, 2.40])}
DOCK, BED, HALL = (0.0, 0.0), (3.38, 1.11), (1.50, -2.30)


def test_no_door_between_places_on_same_side():
    assert ns.door_route(BEDROOM, DOCK, HALL) == []
    assert ns.door_route(BEDROOM, BED, (4.0, 0.5)) == []
    assert ns.door_route({}, DOCK, BED) == []


def test_into_room_passes_outside_then_inside_point_facing_in():
    route = ns.door_route(BEDROOM, DOCK, BED)
    assert [(x, y) for x, y, _ in route] == [(2.63, -2.34), (2.63, -1.20)]
    assert all(yaw == pytest.approx(90.0) for _, _, yaw in route)


def test_out_of_room_passes_inside_then_outside_point_facing_out():
    route = ns.door_route(BEDROOM, BED, DOCK)
    assert [(x, y) for x, y, _ in route] == [(2.63, -1.20), (2.63, -2.34)]
    assert all(yaw == pytest.approx(270.0) for _, _, yaw in route)


def test_exits_before_entries_with_two_doors():
    doors = dict(BEDROOM, study=((-1.0, -2.0), (-2.0, -2.0), [-4.0, -3.0, -1.5, -1.0]))
    route = ns.door_route(doors, BED, (-3.0, -2.0))
    assert [(x, y) for x, y, _ in route] == [(2.63, -1.20), (2.63, -2.34), (-1.0, -2.0), (-2.0, -2.0)]


def test_unknown_start_gives_no_vias():
    # go_to with map pose briefly unavailable passed None here and TypeError killed nav_skills
    assert ns.door_route(BEDROOM, None, BED) == []


def test_map_pose_heading():
    p = ns.map_pose(1.0, 2.0, 90.0)
    assert (p.header.frame_id, p.pose.position.x, p.pose.position.y) == ("map", 1.0, 2.0)
    assert p.pose.orientation.z == pytest.approx(0.7071, abs=1e-4)
    assert p.pose.orientation.w == pytest.approx(0.7071, abs=1e-4)
