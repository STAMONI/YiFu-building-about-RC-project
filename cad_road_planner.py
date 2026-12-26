#!/usr/bin/env python3
"""Standalone CAD road-network shortest-path planner for VoxGuard.

Design constraints:
- Strictly Python standard library only (zero external or ROS imports).
- Reads road graph from ~/VoxGuard/config/cad_road_graph.json (CAD metric frame).
- Transforms start/goal/heading between SLAM map frame and CAD frame using alignment_params
  {"dx", "dy", "yaw_deg", "scale"} matching config/map_alignments/<map_id>.json.
- Enforces forward Ackermann departure along start_yaw: penalizes reverse departure (dot < 0)
  and >120 deg hairpin turns so rear goals route forward around a loop (or take a smooth
  tangent U-turn arc with radius >= 0.35 m when no forward loop exists).
- Fail-safe: returns None on missing graph, invalid alignment, disconnected graph,
  or any unexpected error (never raises to caller).
"""

from __future__ import annotations

import heapq
import json
import math
from pathlib import Path
from typing import Any

DEFAULT_GRAPH_PATH = Path(__file__).resolve().parent / "config" / "cad_road_graph.json"
MAX_SNAP_DIST_M = 3.0
REVERSE_START_PENALTY_M = 60.0
SHARP_TURN_PENALTY_M = 35.0
UTURN_NODE_PENALTY_M = 80.0


def map_to_cad_xy(mx: float, my: float, alignment_params: dict[str, Any]) -> tuple[float, float]:
    """Inverse transform: SLAM map (x_map, y_map) -> CAD metric (x_cad, y_cad)."""
    dx = float(alignment_params["dx"])
    dy = float(alignment_params["dy"])
    yaw_rad = math.radians(float(alignment_params["yaw_deg"]))
    scale = float(alignment_params.get("scale", 1.0) or 1.0)
    if abs(scale) < 1e-9:
        raise ValueError("invalid alignment scale")
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    ux = (float(mx) - dx) / scale
    uy = (float(my) - dy) / scale
    return (c * ux + s * uy, -s * ux + c * uy)


def cad_to_map_xy(cx: float, cy: float, alignment_params: dict[str, Any]) -> tuple[float, float]:
    """Forward transform: CAD metric (x_cad, y_cad) -> SLAM map (x_map, y_map)."""
    dx = float(alignment_params["dx"])
    dy = float(alignment_params["dy"])
    yaw_rad = math.radians(float(alignment_params["yaw_deg"]))
    scale = float(alignment_params.get("scale", 1.0) or 1.0)
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    return (
        dx + scale * (c * float(cx) - s * float(cy)),
        dy + scale * (s * float(cx) + c * float(cy)),
    )


def map_yaw_to_cad_yaw(map_yaw: float, alignment_params: dict[str, Any]) -> float:
    """Convert heading angle (rad) from SLAM map frame to CAD frame."""
    yaw_offset = math.radians(float(alignment_params["yaw_deg"]))
    a = float(map_yaw) - yaw_offset
    return math.atan2(math.sin(a), math.cos(a))


def _load_graph(graph_path: str | Path | None) -> tuple[dict[str, tuple[float, float]], list[dict[str, Any]]] | None:
    path = Path(graph_path) if graph_path else DEFAULT_GRAPH_PATH
    if not path.is_file():
        return None
    raw = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        return None
    raw_nodes = raw.get("nodes")
    raw_edges = raw.get("edges")
    if not isinstance(raw_nodes, dict) or not isinstance(raw_edges, list):
        return None
    nodes: dict[str, tuple[float, float]] = {}
    for nid, coord in raw_nodes.items():
        if isinstance(coord, (list, tuple)) and len(coord) >= 2:
            x, y = float(coord[0]), float(coord[1])
            if math.isfinite(x) and math.isfinite(y):
                nodes[str(nid)] = (x, y)
    if len(nodes) < 2:
        return None
    edges: list[dict[str, Any]] = []
    for e in raw_edges:
        if not isinstance(e, dict):
            continue
        u = str(e.get("from", "")).strip()
        v = str(e.get("to", "")).strip()
        if u in nodes and v in nodes and u != v:
            bidir = bool(e.get("bidirectional", True))
            w_raw = e.get("weight")
            dist = math.hypot(nodes[v][0] - nodes[u][0], nodes[v][1] - nodes[u][1])
            weight = float(w_raw) if (w_raw is not None and float(w_raw) > 0.0) else max(dist, 1e-6)
            edges.append({"from": u, "to": v, "bidirectional": bidir, "weight": weight, "dist": max(dist, 1e-6)})
    if not edges:
        return None
    return nodes, edges


def _project_point_to_segment(
    px: float, py: float, ax: float, ay: float, bx: float, by: float
) -> tuple[float, float, float, float]:
    dx, dy = bx - ax, by - ay
    seg2 = dx * dx + dy * dy
    t = 0.0 if seg2 <= 1e-12 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / seg2))
    qx, qy = ax + t * dx, ay + t * dy
    return qx, qy, t, math.hypot(px - qx, py - qy)


def _snap_to_edges(
    pt: tuple[float, float],
    nodes: dict[str, tuple[float, float]],
    edges: list[dict[str, Any]],
    max_snap_dist_m: float = MAX_SNAP_DIST_M,
) -> tuple[int, tuple[float, float], float, float] | None:
    best: tuple[int, tuple[float, float], float, float] | None = None
    for idx, e in enumerate(edges):
        ax, ay = nodes[e["from"]]
        bx, by = nodes[e["to"]]
        qx, qy, t, dist = _project_point_to_segment(pt[0], pt[1], ax, ay, bx, by)
        if best is None or dist < best[3]:
            best = (idx, (qx, qy), t, dist)
    if best is None or best[3] > max_snap_dist_m:
        return None
    return best


def _unit_vec(a: tuple[float, float], b: tuple[float, float]) -> tuple[float, float] | None:
    dx, dy = b[0] - a[0], b[1] - a[1]
    l = math.hypot(dx, dy)
    if l <= 1e-6:
        return None
    return (dx / l, dy / l)


def _heading_aware_dijkstra(
    adj: dict[str, list[tuple[str, float]]],
    nodes: dict[str, tuple[float, float]],
    start_id: str,
    goal_id: str,
    start_heading_vec: tuple[float, float] | None = None,
) -> list[str] | None:
    """State-space Dijkstra over (curr_node, prev_node) enforcing forward departure & anti-hairpin turns."""
    # State: (curr_node, prev_node)
    init_state = (start_id, "")
    pq: list[tuple[float, str, str]] = [(0.0, start_id, "")]
    dist_map: dict[tuple[str, str], float] = {init_state: 0.0}
    prev_state: dict[tuple[str, str], tuple[str, str]] = {}

    while pq:
        d, u, prev_u = heapq.heappop(pq)
        st = (u, prev_u)
        if d > dist_map.get(st, 1e18):
            continue
        if u == goal_id:
            path_ids: list[str] = [goal_id]
            cur_st = st
            while cur_st in prev_state:
                cur_st = prev_state[cur_st]
                path_ids.append(cur_st[0])
            path_ids.reverse()
            return path_ids

        pu = nodes[u]
        in_dir: tuple[float, float] | None = None
        if prev_u:
            in_dir = _unit_vec(nodes[prev_u], pu)
        elif start_heading_vec is not None:
            in_dir = start_heading_vec

        for v, w in adj.get(u, ()):
            penalty = 0.0
            if prev_u and v == prev_u:
                # Direct 180 deg backtrack on same edge
                penalty += UTURN_NODE_PENALTY_M
            else:
                out_dir = _unit_vec(pu, nodes[v])
                if in_dir is not None and out_dir is not None:
                    dot = max(-1.0, min(1.0, in_dir[0] * out_dir[0] + in_dir[1] * out_dir[1]))
                    if not prev_u and start_heading_vec is not None:
                        # Departure from start_id: strongly prefer forward (dot >= 0)
                        if dot < 0.0:
                            penalty += REVERSE_START_PENALTY_M * (1.0 - dot)
                        elif dot < 0.5:
                            penalty += 0.4 * (0.5 - dot)
                    else:
                        # Interior corner: penalize >120 deg hairpin (dot < -0.5)
                        if dot < -0.5:
                            penalty += SHARP_TURN_PENALTY_M * (-0.5 - dot + 0.5)
                        elif dot < 0.0:
                            penalty += 1.5 * (-dot)

            nd = d + w + penalty
            nxt_st = (v, u)
            if nd < dist_map.get(nxt_st, 1e18):
                dist_map[nxt_st] = nd
                prev_state[nxt_st] = st
                heapq.heappush(pq, (nd, v, u))
    return None


def _dedup_polyline(pts: list[tuple[float, float]], eps: float = 1e-4) -> list[tuple[float, float]]:
    out: list[tuple[float, float]] = []
    for x, y in pts:
        if not out or math.hypot(x - out[-1][0], y - out[-1][1]) > eps:
            out.append((x, y))
    return out


def _apply_forward_start_arc(
    pts: list[tuple[float, float]],
    heading_vec: tuple[float, float],
    min_radius_m: float = 0.35,
) -> list[tuple[float, float]]:
    """Ensure the first 0.35~0.50m departs smoothly along heading_vec (even if forced into a U-turn)."""
    clean = _dedup_polyline(pts)
    if len(clean) < 2:
        return clean
    p0 = clean[0]
    u0 = _unit_vec(p0, clean[1])
    if u0 is None:
        return clean
    dot = max(-1.0, min(1.0, heading_vec[0] * u0[0] + heading_vec[1] * u0[1]))
    # Already well aligned forward (< 35 deg) -> keep road geometry intact
    if dot >= 0.82:
        return clean

    # Find a target point ~0.7~1.0m along the polyline to blend into smoothly
    acc = 0.0
    blend_idx = 1
    for i in range(1, len(clean)):
        acc += math.hypot(clean[i][0] - clean[i - 1][0], clean[i][1] - clean[i - 1][1])
        blend_idx = i
        if acc >= max(0.75, 2.2 * min_radius_m):
            break
    p_end = clean[blend_idx]
    t_end = _unit_vec(clean[max(0, blend_idx - 1)], p_end) or u0
    chord = math.hypot(p_end[0] - p0[0], p_end[1] - p0[1])
    hx, hy = heading_vec

    if dot < 0.0:
        # Forced U-turn fallback (dead-end): build smooth semicircular arc with radius >= min_radius_m
        r = max(min_radius_m, 0.40)
        # Choose turn side toward p_end (default left if collinear)
        cross = hx * (p_end[1] - p0[1]) - hy * (p_end[0] - p0[0])
        side = 1.0 if cross >= 0.0 else -1.0
        nx, ny = -hy * side, hx * side  # normal toward turn center
        # Lead-in straight 0.35m + semicircle of radius r
        lead = 0.35
        c_start = (p0[0] + hx * lead, p0[1] + hy * lead)
        center = (c_start[0] + nx * r, c_start[1] + ny * r)
        a0 = math.atan2(c_start[1] - center[1], c_start[0] - center[0])
        arc_pts: list[tuple[float, float]] = [p0, c_start]
        steps = 10
        for k in range(1, steps + 1):
            ang = a0 + side * math.pi * (k / float(steps))
            arc_pts.append((center[0] + r * math.cos(ang), center[1] + r * math.sin(ang)))
        return _dedup_polyline(arc_pts + clean[blend_idx:])

    # Moderate forward angle (35..90 deg): cubic Hermite curve starting strictly tangent to heading_vec
    lead_len = max(0.35, min(0.55, 0.5 * chord))
    end_len = max(0.25, min(0.50, 0.45 * chord))
    c1 = (p0[0] + hx * lead_len, p0[1] + hy * lead_len)
    c2 = (p_end[0] - t_end[0] * end_len, p_end[1] - t_end[1] * end_len)
    curve: list[tuple[float, float]] = []
    steps = 10
    for k in range(steps + 1):
        t = k / float(steps)
        mt = 1.0 - t
        qx = (mt ** 3) * p0[0] + 3 * (mt ** 2) * t * c1[0] + 3 * mt * (t ** 2) * c2[0] + (t ** 3) * p_end[0]
        qy = (mt ** 3) * p0[1] + 3 * (mt ** 2) * t * c1[1] + 3 * mt * (t ** 2) * c2[1] + (t ** 3) * p_end[1]
        curve.append((qx, qy))
    return _dedup_polyline(curve + clean[blend_idx + 1:])


def _smooth_corners(
    pts: list[tuple[float, float]],
    radius_m: float = 0.35,
    arc_segments: int = 6,
) -> list[tuple[float, float]]:
    clean = _dedup_polyline(pts)
    if len(clean) < 3 or radius_m <= 1e-4:
        return clean
    out: list[tuple[float, float]] = [clean[0]]
    for i in range(1, len(clean) - 1):
        p0, p1, p2 = clean[i - 1], clean[i], clean[i + 1]
        v1x, v1y = p0[0] - p1[0], p0[1] - p1[1]
        v2x, v2y = p2[0] - p1[0], p2[1] - p1[1]
        l1 = math.hypot(v1x, v1y)
        l2 = math.hypot(v2x, v2y)
        if l1 < 1e-4 or l2 < 1e-4:
            continue
        u1x, u1y = v1x / l1, v1y / l1
        u2x, u2y = v2x / l2, v2y / l2
        dot = max(-1.0, min(1.0, u1x * u2x + u1y * u2y))
        if dot < -0.996:
            out.append(p1)
            continue
        cut = min(radius_m, 0.42 * l1, 0.42 * l2)
        if cut < 1e-3:
            out.append(p1)
            continue
        ax, ay = p1[0] + u1x * cut, p1[1] + u1y * cut
        bx, by = p1[0] + u2x * cut, p1[1] + u2y * cut
        for k in range(arc_segments + 1):
            t = k / float(arc_segments)
            mt = 1.0 - t
            qx = mt * mt * ax + 2.0 * mt * t * p1[0] + t * t * bx
            qy = mt * mt * ay + 2.0 * mt * t * p1[1] + t * t * by
            out.append((qx, qy))
    out.append(clean[-1])
    return _dedup_polyline(out)


def _resample_polyline(pts: list[tuple[float, float]], step_m: float = 0.15) -> list[tuple[float, float]]:
    clean = _dedup_polyline(pts)
    if len(clean) < 2 or step_m <= 1e-4:
        return clean
    out: list[tuple[float, float]] = [clean[0]]
    carry = 0.0
    for i in range(1, len(clean)):
        ax, ay = clean[i - 1]
        bx, by = clean[i]
        seg = math.hypot(bx - ax, by - ay)
        if seg <= 1e-6:
            continue
        d = step_m - carry
        while d <= seg + 1e-9:
            ratio = min(1.0, d / seg)
            out.append((ax + ratio * (bx - ax), ay + ratio * (by - ay)))
            d += step_m
        carry = seg - (d - step_m)
    if math.hypot(out[-1][0] - clean[-1][0], out[-1][1] - clean[-1][1]) > 1e-3:
        out.append(clean[-1])
    return out


def plan_route_map_to_map(
    start_xy: tuple[float, float],
    goal_xy: tuple[float, float],
    alignment_params: dict[str, Any],
    graph_path: str | None = None,
    sample_step_m: float = 0.15,
    corner_smooth_radius_m: float = 0.35,
    start_yaw: float | None = None,
) -> list[list[float]] | None:
    """Plan a heading-aware smooth CAD road-network route between start_xy and goal_xy (SLAM map frame)."""
    try:
        if not alignment_params or not isinstance(alignment_params, dict):
            return None
        for req_k in ("dx", "dy", "yaw_deg"):
            if req_k not in alignment_params:
                return None

        loaded = _load_graph(graph_path)
        if loaded is None:
            return None
        base_nodes, edges = loaded

        start_cad = map_to_cad_xy(start_xy[0], start_xy[1], alignment_params)
        goal_cad = map_to_cad_xy(goal_xy[0], goal_xy[1], alignment_params)
        heading_vec: tuple[float, float] | None = None
        if start_yaw is not None and math.isfinite(float(start_yaw)):
            cad_yaw = map_yaw_to_cad_yaw(float(start_yaw), alignment_params)
            heading_vec = (math.cos(cad_yaw), math.sin(cad_yaw))

        snap_s = _snap_to_edges(start_cad, base_nodes, edges)
        snap_g = _snap_to_edges(goal_cad, base_nodes, edges)
        if snap_s is None or snap_g is None:
            return None

        se_idx, s_proj, s_t, _ = snap_s
        ge_idx, g_proj, g_t, _ = snap_g

        nodes = dict(base_nodes)
        adj: dict[str, list[tuple[str, float]]] = {nid: [] for nid in nodes}
        for e in edges:
            u, v, w = e["from"], e["to"], e["weight"]
            adj[u].append((v, w))
            if e["bidirectional"]:
                adj[v].append((u, w))

        start_id = "__cad_start__"
        goal_id = "__cad_goal__"
        nodes[start_id] = s_proj
        nodes[goal_id] = g_proj
        adj[start_id] = []
        adj[goal_id] = []

        se = edges[se_idx]
        s_scale = se["weight"] / se["dist"]
        adj[start_id].append((se["to"], max(1e-6, (1.0 - s_t) * se["dist"] * s_scale)))
        if se["bidirectional"]:
            adj[start_id].append((se["from"], max(1e-6, s_t * se["dist"] * s_scale)))

        ge = edges[ge_idx]
        g_scale = ge["weight"] / ge["dist"]
        adj[ge["from"]].append((goal_id, max(1e-6, g_t * ge["dist"] * g_scale)))
        if ge["bidirectional"]:
            adj[ge["to"]].append((goal_id, max(1e-6, (1.0 - g_t) * ge["dist"] * g_scale)))

        if se_idx == ge_idx:
            if g_t >= s_t or se["bidirectional"]:
                direct_w = max(1e-6, abs(g_t - s_t) * se["dist"] * s_scale)
                adj[start_id].append((goal_id, direct_w))

        node_ids = _heading_aware_dijkstra(adj, nodes, start_id, goal_id, start_heading_vec=heading_vec)
        if not node_ids:
            return None

        cad_poly = [nodes[nid] for nid in node_ids]
        if math.hypot(start_cad[0] - cad_poly[0][0], start_cad[1] - cad_poly[0][1]) > 0.05:
            cad_poly.insert(0, start_cad)
        if math.hypot(goal_cad[0] - cad_poly[-1][0], goal_cad[1] - cad_poly[-1][1]) > 0.05:
            cad_poly.append(goal_cad)

        smoothed = _smooth_corners(cad_poly, radius_m=max(0.0, float(corner_smooth_radius_m)))
        if heading_vec is not None:
            smoothed = _apply_forward_start_arc(smoothed, heading_vec, min_radius_m=max(0.35, float(corner_smooth_radius_m)))
        resampled = _resample_polyline(smoothed, step_m=max(0.02, float(sample_step_m)))
        if len(resampled) < 2:
            return None

        map_pts: list[list[float]] = []
        for cx, cy in resampled:
            mx, my = cad_to_map_xy(cx, cy, alignment_params)
            map_pts.append([round(mx, 4), round(my, 4)])
        return map_pts
    except Exception:
        return None
