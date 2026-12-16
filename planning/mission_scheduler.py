#!/usr/bin/env python3
"""
VoxGuard Semantic Mission Scheduler (Pure Python, no rclpy dependency).

Reads ~/VoxGuard/config/exhibition_map_semantics.yaml (aligned to ROS 2 `map` frame
via lane_map/maps/lane_keepout_mask.yaml) and produces real-time mission directives:
  - Next navigation target pose (station or parking bay trigger_pose)
  - Arrival detection within 0.20 m radius, dwell countdown, and AI voice text
  - Ackermann parking planner handoff flag when entering a parking bay trigger zone
  - Dense virtual obstacle boundary points exported from `construction` polygons
"""

from __future__ import annotations

import math
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import yaml

SCENARIO_ALIASES: Dict[str, str] = {
    "shuttle": "robotaxi",
    "delivery": "lalamove",
    "reverse": "parking_reverse",
    "parallel": "parking_parallel",
    "cruise": "loop",
    "slam": "loop",
    "detour": "loop",
    "overtake": "loop",
    "meeting": "loop",
    "signals": "loop",
}

DEFAULT_SEMANTICS_YAML = Path.home() / "VoxGuard" / "config" / "exhibition_map_semantics.yaml"


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Station:
    id: str
    name: str
    type: str
    x: float
    y: float
    yaw: float
    dwell_sec: float
    voice_text: str

    @property
    def pose(self) -> Pose2D:
        return Pose2D(self.x, self.y, self.yaw)


@dataclass(frozen=True)
class ParkingBay:
    id: str
    name: str
    type: str  # "reverse" | "parallel"
    trigger_pose: Pose2D
    bay_center: Pose2D
    width_m: float
    length_m: float


@dataclass(frozen=True)
class SemanticZone:
    id: str
    name: str
    type: str  # "construction" | "narrow_yield" | "stop_line"
    points: Tuple[Tuple[float, float], ...]


@dataclass
class MissionDirective:
    mode: str
    state: str  # "NAVIGATING" | "DWELLING" | "PARKING_HANDOFF" | "IDLE"
    target_kind: str  # "station" | "parking_trigger" | "parking_bay" | "none"
    target_id: Optional[str]
    target_name: Optional[str]
    target_pose: Optional[Dict[str, float]]
    distance_to_target_m: Optional[float]
    arrived: bool
    dwell_remaining_sec: float
    voice_triggered: bool
    voice_text: Optional[str]
    switch_to_ackermann_parking: bool
    active_parking_bay: Optional[Dict[str, Any]]
    active_zones: List[Dict[str, str]] = field(default_factory=list)
    construction_obstacle_points: List[Tuple[float, float]] = field(default_factory=list)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


def _hypot2d(x1: float, y1: float, x2: float, y2: float) -> float:
    return math.hypot(x2 - x1, y2 - y1)


def _point_in_polygon(x: float, y: float, polygon: Sequence[Tuple[float, float]]) -> bool:
    """Standard ray-casting point-in-polygon check in 2D map coordinates."""
    n = len(polygon)
    if n < 3:
        return False
    inside = False
    px1, py1 = polygon[-1]
    for px2, py2 in polygon:
        if ((py1 > y) != (py2 > y)) and (
            x < (px2 - px1) * (y - py1) / ((py2 - py1) + 1e-12) + px1
        ):
            inside = not inside
        px1, py1 = px2, py2
    return inside


def sample_polygon_boundary(
    points: Sequence[Tuple[float, float]],
    step_m: float = 0.08,
) -> List[Tuple[float, float]]:
    """Discretize a closed polygon perimeter into obstacle boundary points for local planners."""
    n = len(points)
    if n < 2:
        return [(round(p[0], 4), round(p[1], 4)) for p in points]
    step = max(0.01, float(step_m))
    sampled: List[Tuple[float, float]] = []
    for i in range(n):
        x1, y1 = points[i]
        x2, y2 = points[(i + 1) % n]
        seg_len = math.hypot(x2 - x1, y2 - y1)
        steps = max(1, int(math.ceil(seg_len / step)))
        for k in range(steps):
            t = k / float(steps)
            sampled.append((round(x1 + t * (x2 - x1), 4), round(y1 + t * (y2 - y1), 4)))
    return sampled


class MissionScheduler:
    """Pure-Python semantic mission & trigger state machine operating in ROS `map` frame."""

    def __init__(
        self,
        semantics_yaml: Path | str = DEFAULT_SEMANTICS_YAML,
        mode: str = "robotaxi",
        arrival_radius_m: Optional[float] = None,
        parking_trigger_radius_m: Optional[float] = None,
        construction_step_m: Optional[float] = None,
    ) -> None:
        self.semantics_path = Path(semantics_yaml)
        self.raw_config: Dict[str, Any] = {}
        self.stations: List[Station] = []
        self.parking_bays: List[ParkingBay] = []
        self.zones: List[SemanticZone] = []

        self._arrival_radius_override = arrival_radius_m
        self._parking_radius_override = parking_trigger_radius_m
        self._construction_step_override = construction_step_m

        self.arrival_radius_m: float = 0.20
        self.parking_trigger_radius_m: float = 0.30
        self.construction_step_m: float = 0.08

        self.mode: str = mode
        self._queue: List[Station] = []
        self._queue_idx: int = 0
        self._target_bay: Optional[ParkingBay] = None
        self._dwell_start_ts: Optional[float] = None
        self._voice_announced_for_idx: Optional[int] = None
        self._construction_points_cache: List[Tuple[float, float]] = []

        self.reload()
        self.set_mode(mode)

    def reload(self) -> None:
        """Load or hot-reload exhibition_map_semantics.yaml."""
        with self.semantics_path.open("r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        self.raw_config = data

        defaults = data.get("scheduler_defaults", {})
        self.arrival_radius_m = float(
            self._arrival_radius_override
            if self._arrival_radius_override is not None
            else defaults.get("arrival_radius_m", 0.20)
        )
        self.parking_trigger_radius_m = float(
            self._parking_radius_override
            if self._parking_radius_override is not None
            else defaults.get("parking_trigger_radius_m", 0.30)
        )
        self.construction_step_m = float(
            self._construction_step_override
            if self._construction_step_override is not None
            else defaults.get("construction_boundary_step_m", 0.08)
        )

        self.stations = [
            Station(
                id=str(s["id"]),
                name=str(s["name"]),
                type=str(s["type"]),
                x=float(s["x"]),
                y=float(s["y"]),
                yaw=float(s.get("yaw", 0.0)),
                dwell_sec=float(s.get("dwell_sec", 3.0)),
                voice_text=str(s.get("voice_text", "")),
            )
            for s in data.get("stations", [])
        ]

        self.parking_bays = [
            ParkingBay(
                id=str(b["id"]),
                name=str(b["name"]),
                type=str(b["type"]),
                trigger_pose=Pose2D(
                    x=float(b["trigger_pose"]["x"]),
                    y=float(b["trigger_pose"]["y"]),
                    yaw=float(b["trigger_pose"].get("yaw", 0.0)),
                ),
                bay_center=Pose2D(
                    x=float(b["bay_center"]["x"]),
                    y=float(b["bay_center"]["y"]),
                    yaw=float(b["bay_center"].get("yaw", 0.0)),
                ),
                width_m=float(b["width_m"]),
                length_m=float(b["length_m"]),
            )
            for b in data.get("parking_bays", [])
        ]

        self.zones = [
            SemanticZone(
                id=str(z["id"]),
                name=str(z["name"]),
                type=str(z["type"]),
                points=tuple((float(p[0]), float(p[1])) for p in z.get("points", [])),
            )
            for z in data.get("zones", [])
        ]
        self._construction_points_cache = self.export_construction_obstacle_points(
            self.construction_step_m
        )

    def export_construction_obstacle_points(
        self,
        step_m: Optional[float] = None,
    ) -> List[Tuple[float, float]]:
        """Export virtual obstacle boundary points from all `construction` zones."""
        step = self.construction_step_m if step_m is None else float(step_m)
        pts: List[Tuple[float, float]] = []
        for z in self.zones:
            if z.type == "construction":
                pts.extend(sample_polygon_boundary(z.points, step_m=step))
        return pts

    def set_mode(self, mode: str, target_bay_id: Optional[str] = None) -> None:
        """Select exhibition scenario mode and reset active mission queue."""
        raw_mode = mode.strip().lower()
        self.mode = SCENARIO_ALIASES.get(raw_mode, raw_mode)
        self._queue = []
        self._queue_idx = 0
        self._target_bay = None
        self._dwell_start_ts = None
        self._voice_announced_for_idx = None

        if self.mode == "robotaxi":
            pickups = [s for s in self.stations if s.type == "robotaxi_pickup"]
            dropoffs = [s for s in self.stations if s.type == "robotaxi_dropoff"]
            self._queue = pickups + dropoffs
        elif self.mode == "lalamove":
            loads = [s for s in self.stations if s.type == "lalamove_load"]
            unloads = [s for s in self.stations if s.type == "lalamove_unload"]
            self._queue = loads + unloads
        elif self.mode in ("loop", "patrol", "exhibition_loop"):
            waypoints = [s for s in self.stations if s.type == "loop_waypoint"]
            others = [s for s in self.stations if s.type != "loop_waypoint"]
            self._queue = waypoints + others
        elif self.mode in ("parking_reverse", "parking_parallel", "auto_parking"):
            desired_type = None
            if self.mode == "parking_reverse":
                desired_type = "reverse"
            elif self.mode == "parking_parallel":
                desired_type = "parallel"
            if target_bay_id:
                matches = [b for b in self.parking_bays if b.id == target_bay_id]
                self._target_bay = matches[0] if matches else None
            elif desired_type:
                matches = [b for b in self.parking_bays if b.type == desired_type]
                self._target_bay = matches[0] if matches else None
            elif self.parking_bays:
                self._target_bay = self.parking_bays[0]
        else:
            raise ValueError(
                f"Unsupported mode '{mode}'. Expected one of: "
                "robotaxi, lalamove, loop, parking_reverse, parking_parallel, auto_parking"
            )

    def _detect_active_zones(self, x: float, y: float) -> List[Dict[str, str]]:
        return [
            {"id": z.id, "name": z.name, "type": z.type}
            for z in self.zones
            if _point_in_polygon(x, y, z.points)
        ]

    def _bay_to_dict(self, bay: ParkingBay) -> Dict[str, Any]:
        return {
            "id": bay.id,
            "name": bay.name,
            "type": bay.type,
            "trigger_pose": asdict(bay.trigger_pose),
            "bay_center": asdict(bay.bay_center),
            "width_m": bay.width_m,
            "length_m": bay.length_m,
        }

    def _check_any_parking_trigger(
        self, x: float, y: float
    ) -> Optional[Tuple[ParkingBay, float]]:
        candidates = [self._target_bay] if self._target_bay is not None else self.parking_bays
        best: Optional[Tuple[ParkingBay, float]] = None
        for bay in candidates:
            if bay is None:
                continue
            d = _hypot2d(x, y, bay.trigger_pose.x, bay.trigger_pose.y)
            if d <= self.parking_trigger_radius_m:
                if best is None or d < best[1]:
                    best = (bay, d)
        return best

    def step(
        self,
        x: float,
        y: float,
        yaw: float,
        now: Optional[float] = None,
    ) -> MissionDirective:
        """Advance scheduler by one pose update in ROS `map` coordinates."""
        ts = time.monotonic() if now is None else float(now)
        active_zones = self._detect_active_zones(x, y)
        obs_pts = list(self._construction_points_cache)

        # 1) Parking modes: navigate to bay trigger_pose, then hand off to Ackermann planner
        if self._target_bay is not None:
            bay = self._target_bay
            dist = _hypot2d(x, y, bay.trigger_pose.x, bay.trigger_pose.y)
            in_trigger = dist <= self.parking_trigger_radius_m
            if in_trigger:
                return MissionDirective(
                    mode=self.mode,
                    state="PARKING_HANDOFF",
                    target_kind="parking_bay",
                    target_id=bay.id,
                    target_name=bay.name,
                    target_pose=asdict(bay.bay_center),
                    distance_to_target_m=round(dist, 4),
                    arrived=True,
                    dwell_remaining_sec=0.0,
                    voice_triggered=True,
                    voice_text=f"已进入{bay.name}触发区，正在切换至阿克曼自动泊车规划器。",
                    switch_to_ackermann_parking=True,
                    active_parking_bay=self._bay_to_dict(bay),
                    active_zones=active_zones,
                    construction_obstacle_points=obs_pts,
                )
            return MissionDirective(
                mode=self.mode,
                state="NAVIGATING",
                target_kind="parking_trigger",
                target_id=bay.id,
                target_name=bay.name,
                target_pose=asdict(bay.trigger_pose),
                distance_to_target_m=round(dist, 4),
                arrived=False,
                dwell_remaining_sec=0.0,
                voice_triggered=False,
                voice_text=None,
                switch_to_ackermann_parking=False,
                active_parking_bay=None,
                active_zones=active_zones,
                construction_obstacle_points=obs_pts,
            )

        # 2) Station sequence modes (robotaxi / lalamove / loop)
        if not self._queue:
            return MissionDirective(
                mode=self.mode,
                state="IDLE",
                target_kind="none",
                target_id=None,
                target_name=None,
                target_pose=None,
                distance_to_target_m=None,
                arrived=False,
                dwell_remaining_sec=0.0,
                voice_triggered=False,
                voice_text=None,
                switch_to_ackermann_parking=False,
                active_parking_bay=None,
                active_zones=active_zones,
                construction_obstacle_points=obs_pts,
            )

        # Also flag if vehicle opportunistically enters any parking trigger zone
        parking_hit = self._check_any_parking_trigger(x, y)
        parking_flag = parking_hit is not None
        parking_bay_dict = self._bay_to_dict(parking_hit[0]) if parking_hit else None

        station = self._queue[self._queue_idx]
        dist = _hypot2d(x, y, station.x, station.y)

        if dist <= self.arrival_radius_m:
            if self._dwell_start_ts is None:
                self._dwell_start_ts = ts
            elapsed = max(0.0, ts - self._dwell_start_ts)
            remaining = max(0.0, station.dwell_sec - elapsed)

            voice_triggered = self._voice_announced_for_idx != self._queue_idx
            if voice_triggered:
                self._voice_announced_for_idx = self._queue_idx

            if remaining <= 0.0:
                # Dwell complete -> advance to next station in cyclic route
                self._queue_idx = (self._queue_idx + 1) % len(self._queue)
                self._dwell_start_ts = None
                self._voice_announced_for_idx = None
                next_st = self._queue[self._queue_idx]
                next_dist = _hypot2d(x, y, next_st.x, next_st.y)
                return MissionDirective(
                    mode=self.mode,
                    state="NAVIGATING",
                    target_kind="station",
                    target_id=next_st.id,
                    target_name=next_st.name,
                    target_pose=asdict(next_st.pose),
                    distance_to_target_m=round(next_dist, 4),
                    arrived=False,
                    dwell_remaining_sec=0.0,
                    voice_triggered=False,
                    voice_text=None,
                    switch_to_ackermann_parking=parking_flag,
                    active_parking_bay=parking_bay_dict,
                    active_zones=active_zones,
                    construction_obstacle_points=obs_pts,
                )

            return MissionDirective(
                mode=self.mode,
                state="DWELLING",
                target_kind="station",
                target_id=station.id,
                target_name=station.name,
                target_pose=asdict(station.pose),
                distance_to_target_m=round(dist, 4),
                arrived=True,
                dwell_remaining_sec=round(remaining, 2),
                voice_triggered=voice_triggered,
                voice_text=station.voice_text,
                switch_to_ackermann_parking=parking_flag,
                active_parking_bay=parking_bay_dict,
                active_zones=active_zones,
                construction_obstacle_points=obs_pts,
            )

        # Outside arrival radius -> reset dwell timer
        self._dwell_start_ts = None
        return MissionDirective(
            mode=self.mode,
            state="NAVIGATING",
            target_kind="station",
            target_id=station.id,
            target_name=station.name,
            target_pose=asdict(station.pose),
            distance_to_target_m=round(dist, 4),
            arrived=False,
            dwell_remaining_sec=0.0,
            voice_triggered=False,
            voice_text=None,
            switch_to_ackermann_parking=parking_flag,
            active_parking_bay=parking_bay_dict,
            active_zones=active_zones,
            construction_obstacle_points=obs_pts,
        )


def _run_offline_self_test() -> None:
    sched = MissionScheduler(DEFAULT_SEMANTICS_YAML, mode="robotaxi")

    # 1) Approach pickup station
    d0 = sched.step(-3.2, 1.29, 0.0, now=100.0)
    assert d0.state == "NAVIGATING" and d0.target_id == "st_robotaxi_pickup"
    assert not d0.arrived and not d0.voice_triggered
    assert len(d0.construction_obstacle_points) >= 16

    # 2) Enter <= 0.20 m arrival radius -> start dwell + trigger voice
    d1 = sched.step(-2.55, 1.29, 0.0, now=110.0)
    assert d1.state == "DWELLING" and d1.arrived and d1.voice_triggered
    assert d1.dwell_remaining_sec == 5.0 and "上客点" in (d1.voice_text or "")

    # 3) Mid-dwell countdown
    d2 = sched.step(-2.55, 1.29, 0.0, now=112.5)
    assert d2.state == "DWELLING" and not d2.voice_triggered and d2.dwell_remaining_sec == 2.5

    # 4) Dwell complete -> advance to dropoff
    d3 = sched.step(-2.55, 1.29, 0.0, now=115.2)
    assert d3.state == "NAVIGATING" and d3.target_id == "st_robotaxi_dropoff"

    # 5) Parking reverse trigger handoff
    sched.set_mode("parking_reverse")
    p0 = sched.step(-1.5, 1.32, 0.0, now=120.0)
    assert p0.state == "NAVIGATING" and not p0.switch_to_ackermann_parking
    p1 = sched.step(-0.68, 1.33, 0.0, now=125.0)
    assert p1.state == "PARKING_HANDOFF" and p1.switch_to_ackermann_parking
    assert p1.active_parking_bay is not None and p1.active_parking_bay["type"] == "reverse"

    print(
        f"[PASS] mission_scheduler offline self-test OK | "
        f"stations={len(sched.stations)} bays={len(sched.parking_bays)} "
        f"zones={len(sched.zones)} construction_pts={len(d0.construction_obstacle_points)}"
    )


if __name__ == "__main__":
    _run_offline_self_test()
