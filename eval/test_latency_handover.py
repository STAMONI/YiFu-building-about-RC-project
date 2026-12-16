#!/usr/bin/env python3
"""Run the delayed semantic handover ablation without ROS or robot hardware."""

from collections import deque
from dataclasses import dataclass, field
import math
from pathlib import Path
import random
from statistics import mean
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "brains" / "fast_brain" / "nodes"))
from dynamic_tracker_node import match_semantic_track


TRIALS = 50
SEED = 42
DELAY_SEC = 1.4
CAPTURE_STAMP = 100.0
TRACK_HZ = 30


@dataclass
class SimTrack:
    id: str
    x: tuple[float, float]
    state: str = "ACTIVE"
    history: deque[tuple[float, float, float]] = field(default_factory=lambda: deque(maxlen=90))


def check_matcher() -> None:
    moving = SimTrack("moving", (2.0, 0.0))
    moving.history.extend([(99.9, 0.7, 0.0), (100.02, 0.0, 0.0)])
    nearby = SimTrack("nearby", (0.1, 0.0))
    nearby.history.append((100.0, 0.1, 0.0))
    lost = SimTrack("lost", (0.0, 0.0), state="LOST")

    assert match_semantic_track([lost, nearby, moving], 0.0, 0.0, CAPTURE_STAMP) is moving
    assert match_semantic_track([nearby, moving], 0.0, 0.0, None) is nearby
    assert match_semantic_track([lost, moving], 0.0, 0.0, 100.18) is None
    assert match_semantic_track([moving], 5.0, 0.0, CAPTURE_STAMP) is None
    fresh = SimTrack("fresh", (1.2, 0.0))
    assert match_semantic_track([fresh], 0.0, 0.0, CAPTURE_STAMP) is fresh


def to_map(point, ego_position, yaw):
    forward, left = point
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    return (
        ego_position[0] + cos_yaw * forward - sin_yaw * left,
        ego_position[1] + sin_yaw * forward + cos_yaw * left,
    )


def simulate_trial(rng: random.Random):
    ego_yaw = rng.uniform(-math.pi, math.pi)
    ego_speed = rng.uniform(0.4, 0.6)
    pedestrian_speed = rng.uniform(0.8, 1.2)
    crossing_side = rng.choice([-1, 1])
    pedestrian_yaw = ego_yaw + crossing_side * math.pi / 2 + rng.uniform(-0.3, 0.3)

    pedestrian_cam = (rng.uniform(2.0, 4.0), -crossing_side * rng.uniform(0.6, 1.4))
    pedestrian_start = to_map(pedestrian_cam, (0.0, 0.0), ego_yaw)
    clutter_distance = rng.uniform(0.35, 1.75)
    clutter_yaw = rng.uniform(-math.pi, math.pi)
    static_position = to_map((clutter_distance, 0.0), pedestrian_start, clutter_yaw)

    def pedestrian_at(seconds):
        return (
            pedestrian_start[0] + seconds * pedestrian_speed * math.cos(pedestrian_yaw),
            pedestrian_start[1] + seconds * pedestrian_speed * math.sin(pedestrian_yaw),
        )

    tracks = [SimTrack("pedestrian", pedestrian_start), SimTrack("static", static_position)]
    finish_tick = round(DELAY_SEC * TRACK_HZ)
    for tick in range(-60, finish_tick + 1):
        seconds = tick / TRACK_HZ
        for track, (x, y) in zip(tracks, (pedestrian_at(seconds), static_position)):
            track.x = (x + rng.gauss(0.0, 0.03), y + rng.gauss(0.0, 0.03))
            track.history.append((CAPTURE_STAMP + seconds, *track.x))

    # Both methods use the same delayed camera observation with the same noise.
    observed_cam = tuple(coord + rng.gauss(0.0, 0.04) for coord in pedestrian_cam)
    ego_t1 = to_map((ego_speed * DELAY_SEC, 0.0), (0.0, 0.0), ego_yaw)
    baseline_anchor = to_map(observed_cam, ego_t1, ego_yaw)
    historical_anchor = to_map(observed_cam, (0.0, 0.0), ego_yaw)
    baseline = match_semantic_track(tracks, *baseline_anchor, None)
    ours = match_semantic_track(tracks, *historical_anchor, CAPTURE_STAMP)
    return baseline, ours, pedestrian_at(DELAY_SEC)


def main() -> None:
    check_matcher()
    rng = random.Random(SEED)
    results = [simulate_trial(rng) for _ in range(TRIALS)]
    print(f"Latency handover ablation: {TRIALS} trials, seed={SEED}, delay={DELAY_SEC:.1f}s")
    print("Alignment error: distance from selected track's current position to true pedestrian at t1.")
    for index, name in enumerate(("Baseline", "Ours")):
        matches = [(trial[index], trial[2]) for trial in results if trial[index] is not None]
        correct = sum(track.id == "pedestrian" for track, _ in matches)
        errors = [math.dist(track.x, truth) for track, truth in matches]
        misses = TRIALS - len(matches)
        error_text = f"{mean(errors):.3f} m" if errors else "n/a"
        print(
            f"{name:8s}  correct={correct:2d}/{TRIALS} ({correct / TRIALS:6.1%})  "
            f"wrong={len(matches) - correct:2d}  missed={misses:2d}  mean_error={error_text} (n={len(errors)})"
        )
    assert all(ours is not None and ours.id == "pedestrian" for _, ours, _ in results)


if __name__ == "__main__":
    main()
