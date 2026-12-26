#!/usr/bin/env python3
"""Offline unit tests for CAD-bound route templates and cross-map rigid projection."""
from __future__ import annotations

import json
import math
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "web_console"))

import cad_aligner


def _arc_len(pts):
    return sum(math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]) for i in range(1, len(pts)))


def test_1_rigid_bind_and_project_accuracy_and_arc_length():
    with tempfile.TemporaryDirectory() as td:
        store = Path(td) / "cad_bound_routes.json"
        rdir = Path(td) / "routes"
        # Known CAD points (closed rectangle 4m x 2m)
        true_cad_pts = [[-2.0, -1.0], [2.0, -1.0], [2.0, 1.0], [-2.0, 1.0], [-2.0, -1.0]]
        t_old = {"cad_id": "default", "dx": -2.42, "dy": -1.53, "yaw_deg": 20.2, "scale": 1.0}
        t_new = {"cad_id": "default", "dx": 3.15, "dy": -4.70, "yaw_deg": -127.5, "scale": 1.0}

        old_map_pts = cad_aligner.cad_points_to_map(true_cad_pts, t_old)
        expected_new_pts = cad_aligner.cad_points_to_map(true_cad_pts, t_new)

        old_zone_start = cad_aligner.cad_points_to_map([[1.0, 0.5]], t_old)[0]
        old_zone_end = cad_aligner.cad_points_to_map([[1.5, 1.0]], t_old)[0]
        exp_zone_start = cad_aligner.cad_points_to_map([[1.0, 0.5]], t_new)[0]
        exp_zone_end = cad_aligner.cad_points_to_map([[1.5, 1.0]], t_new)[0]

        res_bind = cad_aligner.bind_route_to_cad(
            cad_id="default",
            route_entry={
                "id": "rt_2",
                "name": "超车绕行",
                "closed_loop": True,
                "points": old_map_pts,
                "special_zones": [
                    {
                        "id": "sz_1",
                        "type": "force_left_full",
                        "start": {"x": old_zone_start[0], "y": old_zone_start[1], "radius_m": 0.35},
                        "end": {"x": old_zone_end[0], "y": old_zone_end[1], "radius_m": 0.40},
                    }
                ],
            },
            alignment=t_old,
            source_map_id="map_old",
            slot_index=1,
            store_file=store,
        )
        assert res_bind["ok"] is True and res_bind["point_count"] == 5

        res_proj = cad_aligner.project_cad_routes_to_map(
            map_id="map_new",
            alignment=t_new,
            routes_dir=rdir,
            store_file=store,
        )
        assert res_proj["ok"] is True and res_proj["applied_count"] == 1
        assert res_proj["route_names"] == ["超车绕行"]

        saved = json.loads((rdir / "map_new.json").read_text(encoding="utf-8"))
        rt = saved["routes"][0]
        assert rt["closed_loop"] is True
        got_pts = rt["points"]
        assert len(got_pts) == len(expected_new_pts)
        max_err = max(math.hypot(g[0] - e[0], g[1] - e[1]) for g, e in zip(got_pts, expected_new_pts))
        assert max_err < 1e-4, f"max projection error {max_err} >= 1e-4"
        assert abs(_arc_len(got_pts) - _arc_len(old_map_pts)) < 1e-3
        # Check special_zone rigid projection too
        sz = rt["special_zones"][0]
        assert math.hypot(sz["start"]["x"] - exp_zone_start[0], sz["start"]["y"] - exp_zone_start[1]) < 1e-4
        assert math.hypot(sz["end"]["x"] - exp_zone_end[0], sz["end"]["y"] - exp_zone_end[1]) < 1e-4
    print("PASS test_1_rigid_bind_and_project_accuracy_and_arc_length")


def test_2_overwrite_same_name_and_slot_no_duplicates():
    with tempfile.TemporaryDirectory() as td:
        store = Path(td) / "cad_bound_routes.json"
        rdir = Path(td) / "routes"
        t_old = {"cad_id": "default", "dx": 0.0, "dy": 0.0, "yaw_deg": 0.0, "scale": 1.0}
        t_new = {"cad_id": "default", "dx": 1.0, "dy": 2.0, "yaw_deg": 90.0, "scale": 1.0}

        # Bind 2 routes (slot 0 and slot 1)
        cad_aligner.bind_route_to_cad(
            "default",
            {"id": "rt_1", "name": "路线1", "closed_loop": True, "points": [[0.0, 0.0], [2.0, 0.0], [2.0, 2.0]]},
            t_old, "map_a", slot_index=0, store_file=store,
        )
        cad_aligner.bind_route_to_cad(
            "default",
            {"id": "rt_2", "name": "超车绕行", "closed_loop": True, "points": [[0.0, 0.0], [3.0, 0.0], [3.0, 1.0]]},
            t_old, "map_a", slot_index=1, store_file=store,
        )
        # Re-bind slot 1 with updated points -> must overwrite, not duplicate
        cad_aligner.bind_route_to_cad(
            "default",
            {"id": "rt_2_v2", "name": "超车绕行", "closed_loop": True, "points": [[0.0, 0.0], [4.0, 0.0], [4.0, 1.0]]},
            t_old, "map_a", slot_index=1, store_file=store,
        )
        listed = cad_aligner.get_cad_bound_routes("default", store_file=store)
        assert listed["count"] == 2

        # Pre-populate target map with old stale routes at same names
        rdir.mkdir(parents=True, exist_ok=True)
        (rdir / "map_b.json").write_text(json.dumps({
            "map_id": "map_b",
            "active_route_id": "old_1",
            "routes": [
                {"id": "old_1", "name": "路线1", "closed_loop": False, "points": [[9.0, 9.0], [10.0, 10.0]]},
                {"id": "old_2", "name": "超车绕行", "closed_loop": False, "points": [[8.0, 8.0], [9.0, 9.0]]},
            ],
        }), encoding="utf-8")

        res = cad_aligner.project_cad_routes_to_map("map_b", t_new, rdir, store_file=store)
        assert res["ok"] is True and res["applied_count"] == 2
        saved = json.loads((rdir / "map_b.json").read_text(encoding="utf-8"))
        assert len(saved["routes"]) == 2, f"expected 2 overwritten routes, got {len(saved['routes'])}"
        assert [r["name"] for r in saved["routes"]] == ["路线1", "超车绕行"]
        # Verify points were actually overwritten to transformed coordinates ([0,0] -> [1.0, 2.0])
        assert saved["routes"][0]["points"][0] == [1.0, 2.0]
        assert saved["routes"][1]["points"][1] == [1.0, 6.0]  # rot90([4,0])=[0,4] + [1,2] = [1,6]
    print("PASS test_2_overwrite_same_name_and_slot_no_duplicates")


def test_3_unbind_and_empty_template_safe():
    with tempfile.TemporaryDirectory() as td:
        store = Path(td) / "cad_bound_routes.json"
        rdir = Path(td) / "routes"
        t = {"cad_id": "default", "dx": 0.0, "dy": 0.0, "yaw_deg": 0.0, "scale": 1.0}
        # Empty store -> safe no-op
        r0 = cad_aligner.project_cad_routes_to_map("map_empty", t, rdir, store_file=store)
        assert r0["ok"] is True and r0["applied_count"] == 0
        assert not (rdir / "map_empty.json").exists()

        # Bind then unbind
        cad_aligner.bind_route_to_cad(
            "default",
            {"id": "rt_tmp", "name": "临时路线", "closed_loop": False, "points": [[0.0, 0.0], [1.0, 0.0]]},
            t, "map_a", slot_index=0, store_file=store,
        )
        ub = cad_aligner.unbind_cad_route("rt_tmp", cad_id="default", store_file=store)
        assert ub["ok"] is True and ub["removed_id"] == "rt_tmp"
        assert cad_aligner.get_cad_bound_routes("default", store_file=store)["count"] == 0
        # Unbinding again returns ok=False cleanly
        ub2 = cad_aligner.unbind_cad_route("rt_tmp", cad_id="default", store_file=store)
        assert ub2["ok"] is False
    print("PASS test_3_unbind_and_empty_template_safe")


def test_4_auto_apply_toggle_persistence():
    with tempfile.TemporaryDirectory() as td:
        store = Path(td) / "cad_bound_routes.json"
        assert cad_aligner.get_cad_bound_routes("default", store_file=store)["auto_apply"] is True
        cad_aligner.set_cad_routes_auto_apply(False, store_file=store)
        assert cad_aligner.get_cad_bound_routes("default", store_file=store)["auto_apply"] is False
        cad_aligner.set_cad_routes_auto_apply(True, store_file=store)
        assert cad_aligner.get_cad_bound_routes("default", store_file=store)["auto_apply"] is True
    print("PASS test_4_auto_apply_toggle_persistence")


if __name__ == "__main__":
    test_1_rigid_bind_and_project_accuracy_and_arc_length()
    test_2_overwrite_same_name_and_slot_no_duplicates()
    test_3_unbind_and_empty_template_safe()
    test_4_auto_apply_toggle_persistence()
    print("ALL 4 CAD ROUTE BINDING TESTS PASSED")
