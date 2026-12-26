#!/usr/bin/env python3
"""Offline unit tests for standalone cad_road_planner.py and fail-safe nav hook."""
from __future__ import annotations

import json
import math
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "web_console"))

import cad_road_planner as crp


def test_1_stdlib_only_no_web_console_imports():
    import ast
    tree = ast.parse((ROOT / "cad_road_planner.py").read_text(encoding="utf-8"))
    allowed = {"__future__", "heapq", "json", "math", "pathlib", "typing"}
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                assert alias.name.split(".")[0] in allowed, f"non-stdlib import: {alias.name}"
        elif isinstance(node, ast.ImportFrom):
            assert (node.module or "").split(".")[0] in allowed, f"non-stdlib from-import: {node.module}"
    print("PASS test_1_stdlib_only_no_web_console_imports")


def test_2_rigid_l_shape_plan_smooth_and_resample():
    with tempfile.TemporaryDirectory() as td:
        gfile = Path(td) / "cad_road_graph.json"
        graph = {
            "cad_id": "default",
            "nodes": {"n1": [0.0, 0.0], "n2": [3.0, 0.0], "n3": [3.0, 3.0]},
            "edges": [
                {"from": "n1", "to": "n2", "bidirectional": True},
                {"from": "n2", "to": "n3", "bidirectional": True},
            ],
        }
        gfile.write_text(json.dumps(graph), encoding="utf-8")
        al = {"dx": -2.42, "dy": -1.53, "yaw_deg": 20.2, "scale": 1.0}

        start_map = crp.cad_to_map_xy(0.2, 0.0, al)
        goal_map = crp.cad_to_map_xy(3.0, 2.8, al)
        pts = crp.plan_route_map_to_map(
            start_map, goal_map, al,
            graph_path=str(gfile),
            sample_step_m=0.15,
            corner_smooth_radius_m=0.35,
        )
        assert isinstance(pts, list) and len(pts) >= 25, f"too few pts: {len(pts) if pts else None}"
        assert math.hypot(pts[0][0] - start_map[0], pts[0][1] - start_map[1]) < 0.06
        assert math.hypot(pts[-1][0] - goal_map[0], pts[-1][1] - goal_map[1]) < 0.06
        # Verify uniform step <= 0.16m
        steps = [math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]) for i in range(1, len(pts))]
        assert max(steps) <= 0.165, f"max step too large: {max(steps)}"
        # Verify corner at CAD (3.0, 0.0) was rounded (no waypoint sits sharply at the exact vertex)
        corner_map = crp.cad_to_map_xy(3.0, 0.0, al)
        min_corner_d = min(math.hypot(p[0] - corner_map[0], p[1] - corner_map[1]) for p in pts)
        assert min_corner_d > 0.05, f"corner not smoothed: min_d={min_corner_d}"
    print("PASS test_2_rigid_l_shape_plan_smooth_and_resample")


def test_3_oneway_edge_respected_and_same_edge_shortcut():
    with tempfile.TemporaryDirectory() as td:
        gfile = Path(td) / "cad_road_graph.json"
        # n1 -> n2 is one-way; going n2 -> n1 must route via n3
        graph = {
            "cad_id": "default",
            "nodes": {"n1": [0.0, 0.0], "n2": [2.0, 0.0], "n3": [1.0, 2.0]},
            "edges": [
                {"from": "n1", "to": "n2", "bidirectional": False},
                {"from": "n2", "to": "n3", "bidirectional": True},
                {"from": "n3", "to": "n1", "bidirectional": True},
            ],
        }
        gfile.write_text(json.dumps(graph), encoding="utf-8")
        al = {"dx": 0.0, "dy": 0.0, "yaw_deg": 0.0, "scale": 1.0}
        pts = crp.plan_route_map_to_map((1.9, 0.0), (0.1, 0.0), al, graph_path=str(gfile))
        assert pts is not None
        # Must go up near y=2.0 (n3) instead of going backward along y=0
        max_y = max(p[1] for p in pts)
        assert max_y > 1.5, f"one-way edge violated, max_y={max_y}"

        # Forward along same one-way edge (0.2 -> 1.8) takes direct shortcut along y=0
        pts_fwd = crp.plan_route_map_to_map((0.2, 0.0), (1.8, 0.0), al, graph_path=str(gfile))
        assert pts_fwd is not None and max(abs(p[1]) for p in pts_fwd) < 0.05
    print("PASS test_3_oneway_edge_respected_and_same_edge_shortcut")


def test_4_fail_safe_missing_corrupt_disconnected_graph():
    al = {"dx": 0.0, "dy": 0.0, "yaw_deg": 0.0, "scale": 1.0}
    with tempfile.TemporaryDirectory() as td:
        # Missing file
        assert crp.plan_route_map_to_map((0, 0), (1, 0), al, graph_path=str(Path(td) / "nope.json")) is None
        # Corrupt JSON
        bad = Path(td) / "bad.json"
        bad.write_text("{not valid json", encoding="utf-8")
        assert crp.plan_route_map_to_map((0, 0), (1, 0), al, graph_path=str(bad)) is None
        # Disconnected components
        disc = Path(td) / "disc.json"
        disc.write_text(json.dumps({
            "nodes": {"a": [0, 0], "b": [1, 0], "c": [10, 0], "d": [11, 0]},
            "edges": [{"from": "a", "to": "b"}, {"from": "c", "to": "d"}],
        }), encoding="utf-8")
        assert crp.plan_route_map_to_map((0.2, 0), (10.5, 0), al, graph_path=str(disc)) is None
        # Invalid alignment
        assert crp.plan_route_map_to_map((0, 0), (1, 0), {}, graph_path=str(disc)) is None
    print("PASS test_4_fail_safe_missing_corrupt_disconnected_graph")


def test_5_nav_hook_circuit_breaker_falls_back_on_error():
    from nav_route_mixin import NavRouteMixin

    class _Dummy(NavRouteMixin):
        def _current_tl_map_id(self):
            return "nonexistent_map_for_fallback_test"

    d = _Dummy()
    # Missing alignment / missing default graph -> gracefully returns (None, "")
    pts, msg = d._try_plan_cad_road_route(0.0, 0.0, 1.0, 1.0)
    assert pts is None and msg == ""

    # Even if cad_road_planner raises an exception, circuit breaker catches and returns (None, "")
    orig_fn = crp.plan_route_map_to_map
    try:
        def _boom(*a, **kw):
            raise RuntimeError("simulated crash")
        crp.plan_route_map_to_map = _boom
        pts2, msg2 = d._try_plan_cad_road_route(0.0, 0.0, 1.0, 1.0)
        assert pts2 is None and msg2 == ""
    finally:
        crp.plan_route_map_to_map = orig_fn
    print("PASS test_5_nav_hook_circuit_breaker_falls_back_on_error")




def _first_segment_angle_deg_and_dot(pts, start_yaw):
    # Find first point at least 0.10m from start to measure true departure tangent
    p0 = pts[0]
    p1 = pts[1]
    for cand in pts[1:]:
        if math.hypot(cand[0] - p0[0], cand[1] - p0[1]) >= 0.10:
            p1 = cand
            break
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    l = math.hypot(dx, dy)
    ux, uy = dx / l, dy / l
    hx, hy = math.cos(start_yaw), math.sin(start_yaw)
    dot = max(-1.0, min(1.0, ux * hx + uy * hy))
    return math.degrees(math.acos(dot)), dot


def test_6_forward_goal_heading_aligned():
    with tempfile.TemporaryDirectory() as td:
        gfile = Path(td) / "cad_road_graph.json"
        graph = {
            "cad_id": "default",
            "nodes": {"n0": [0.0, 0.0], "n1": [4.0, 0.0], "n2": [4.0, 3.0], "n3": [0.0, 3.0]},
            "edges": [
                {"from": "n0", "to": "n1", "bidirectional": True},
                {"from": "n1", "to": "n2", "bidirectional": True},
                {"from": "n2", "to": "n3", "bidirectional": True},
                {"from": "n3", "to": "n0", "bidirectional": True},
            ],
        }
        gfile.write_text(json.dumps(graph), encoding="utf-8")
        al = {"dx": -2.42, "dy": -1.53, "yaw_deg": 20.2, "scale": 1.0}
        # Robot at CAD (0.5, 0.0) facing +X_cad (0 rad -> map yaw = +20.2 deg), goal ahead at CAD (3.5, 0.0)
        start_map = crp.cad_to_map_xy(0.5, 0.0, al)
        goal_map = crp.cad_to_map_xy(3.5, 0.0, al)
        start_yaw_map = math.radians(20.2)
        pts = crp.plan_route_map_to_map(start_map, goal_map, al, graph_path=str(gfile), start_yaw=start_yaw_map)
        assert pts is not None and len(pts) >= 10
        ang_deg, dot = _first_segment_angle_deg_and_dot(pts, start_yaw_map)
        assert ang_deg < 45.0 and dot > 0.7, f"forward departure misaligned: ang={ang_deg:.1f}deg, dot={dot:.3f}"
        print(f"PASS test_6_forward_goal_heading_aligned (first_seg_ang={ang_deg:.2f}deg, dot={dot:.4f}, pts={len(pts)})")


def test_7_rear_goal_on_loop_drives_forward_not_reverse():
    with tempfile.TemporaryDirectory() as td:
        gfile = Path(td) / "cad_road_graph.json"
        # Closed 14m loop: bottom edge 4m, right 3m, top 4m, left 3m
        graph = {
            "cad_id": "default",
            "nodes": {"n0": [0.0, 0.0], "n1": [4.0, 0.0], "n2": [4.0, 3.0], "n3": [0.0, 3.0]},
            "edges": [
                {"from": "n0", "to": "n1", "bidirectional": True},
                {"from": "n1", "to": "n2", "bidirectional": True},
                {"from": "n2", "to": "n3", "bidirectional": True},
                {"from": "n3", "to": "n0", "bidirectional": True},
            ],
        }
        gfile.write_text(json.dumps(graph), encoding="utf-8")
        al = {"dx": -2.42, "dy": -1.53, "yaw_deg": 20.2, "scale": 1.0}
        # Robot at CAD (2.5, 0.0) facing +X_cad; goal is 2.0m directly BEHIND at CAD (0.5, 0.0)!
        start_map = crp.cad_to_map_xy(2.5, 0.0, al)
        goal_map = crp.cad_to_map_xy(0.5, 0.0, al)
        start_yaw_map = math.radians(20.2)
        pts = crp.plan_route_map_to_map(start_map, goal_map, al, graph_path=str(gfile), start_yaw=start_yaw_map)
        assert pts is not None and len(pts) >= 20
        ang_deg, dot = _first_segment_angle_deg_and_dot(pts, start_yaw_map)
        total_len = sum(math.hypot(pts[i][0]-pts[i-1][0], pts[i][1]-pts[i-1][1]) for i in range(1, len(pts)))
        assert dot > 0.0 and ang_deg < 45.0, f"reversed instead of forward loop! ang={ang_deg:.1f}deg, dot={dot:.3f}"
        assert total_len > 8.0, f"expected forward loop around (~11-12m), got shortcut {total_len:.2f}m"
        print(f"PASS test_7_rear_goal_on_loop_drives_forward_not_reverse (first_seg_ang={ang_deg:.2f}deg, dot={dot:.4f}, len={total_len:.2f}m, pts={len(pts)})")


if __name__ == "__main__":
    test_1_stdlib_only_no_web_console_imports()
    test_2_rigid_l_shape_plan_smooth_and_resample()
    test_3_oneway_edge_respected_and_same_edge_shortcut()
    test_4_fail_safe_missing_corrupt_disconnected_graph()
    test_5_nav_hook_circuit_breaker_falls_back_on_error()
    test_6_forward_goal_heading_aligned()
    test_7_rear_goal_on_loop_drives_forward_not_reverse()
    print("ALL 7 CAD ROAD PLANNER TESTS PASSED")
