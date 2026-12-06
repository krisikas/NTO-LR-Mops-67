"""Unit tests for autonomous waypoint and power line inspection planning."""

from math import dist

from nto_powerline_mission.planner import (
    FIELD_MAX,
    FIELD_MIN,
    build_next_tower_search_waypoints,
    build_outer_square_waypoints,
    build_perimeter_approach_waypoints,
    build_tower_inspection_points,
    build_tower_side_pass,
    order_towers_along_line,
    pick_boundary_lead_tower,
    ray_distance_to_boundary,
)


def test_outer_square_and_line_waypoints_stay_within_aruco_bounds():
    square = build_outer_square_waypoints()
    assert [(wp.x, wp.y) for wp in square] == [
        (0.65, 0.65), (0.65, 12.75), (12.75, 12.75), (12.75, 0.65), (0.65, 0.65),
    ]
    for wp in square:
        assert 0.5 <= wp.x <= 13.0
        assert 0.5 <= wp.y <= 13.0
    inspected = [{"tower_id": "tower_01", "x": 5.0, "y": 6.0}]
    for wp in build_next_tower_search_waypoints((5.0, 6.0), (0.8, 0.6), inspected):
        assert FIELD_MIN <= wp.x <= FIELD_MAX
        assert FIELD_MIN <= wp.y <= FIELD_MAX


def test_pick_boundary_lead_tower_by_blue_plate_ray():
    towers = [
        {"tower_id": "tower_01", "x": 3.75, "y": 6.71, "front_normal": [1.0, 0.0]},
        {"tower_id": "tower_02", "x": 6.35, "y": 6.92, "front_normal": [1.0, 0.0]},
        {"tower_id": "tower_03", "x": 10.86, "y": 8.05, "front_normal": [1.0, 0.0]},
    ]
    lead, d = pick_boundary_lead_tower(towers)
    assert lead["tower_id"] == "tower_03"
    assert abs(d - (13.6 - 10.86)) < 1e-4
    assert ray_distance_to_boundary(3.75, 6.71, 1.0, 0.0) > d


def test_front_and_rear_inspection_points_surround_tower():
    tower = {"tower_id": "tower_01", "x": 6.5, "y": 6.5, "front_normal": [0.0, -1.0]}
    front_wp, rear_wp = build_tower_inspection_points(tower, standoff_m=2.0, z_inspect=1.15)
    assert abs(dist((front_wp.x, front_wp.y), (6.5, 6.5)) - 2.0) < 1e-6
    assert abs(dist((rear_wp.x, rear_wp.y), (6.5, 6.5)) - 2.0) < 1e-6
    assert front_wp.y < 6.5 and rear_wp.y > 6.5


def test_order_towers_along_line_visits_nearest_first():
    towers = [
        {"tower_id": "tower_03", "x": 10.0, "y": 10.0},
        {"tower_id": "tower_01", "x": 3.0, "y": 3.0},
        {"tower_id": "tower_02", "x": 6.5, "y": 6.5},
    ]
    ordered = order_towers_along_line(towers, (0.0, 0.0))
    assert [t["tower_id"] for t in ordered] == ["tower_01", "tower_02", "tower_03"]


def test_perimeter_approach_avoids_crossing_tower_zone():
    wps = build_perimeter_approach_waypoints((0.65, 0.65), (10.75, 10.25), z_safe=2.50)
    assert len(wps) >= 2
    assert all(wp.z == 2.50 for wp in wps)
    assert (wps[-1].x, wps[-1].y) == (12.75, 10.25)
    assert all(wp.x in (0.65, 12.75) or wp.y in (0.65, 12.75) for wp in wps)
    assert not build_perimeter_approach_waypoints((0.65, 0.65), (2.1, 2.1), z_safe=2.50)


def test_side_pass_stays_on_one_side_and_chooses_space_inside_field():
    tower = {"x": 1.2, "y": 6.0, "front_normal": [0.0, -1.0]}
    turn_points = build_tower_side_pass((1.2, 4.0), (1.2, 8.0), tower)
    assert turn_points == ((2.7, 4.0), (2.7, 8.0))


def test_side_pass_does_not_cut_back_across_the_previous_tower():
    tower = {"x": 5.0, "y": 6.0, "front_normal": [0.0, -1.0]}
    turn_points = build_tower_side_pass((4.7, 4.2), (6.1, 6.5), tower)
    assert turn_points == ((6.5, 4.2), (6.5, 6.5))


def test_inspection_standoff_bypasses_previous_tower_on_close_spans():
    tower = {"x": 5.0, "y": 8.0, "front_normal": [0.0, -1.0]}
    previous_xy = (5.0, 6.0)
    front, _ = build_tower_inspection_points(tower, standoff_m=1.15, avoid_xy=previous_xy)
    assert abs(dist((front.x, front.y), (tower["x"], tower["y"])) - 1.15) < 1e-6
    assert dist((front.x, front.y), previous_xy) > 1.0
    assert front.y < tower["y"]
