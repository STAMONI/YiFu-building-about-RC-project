#!/usr/bin/env python3
"""
VoxGuard - Unit & Cross-Machine Integration Test for semantic_grounding_node.py
Verifies:
  1. 2D -> 3D pinhole back-projection math p_c = z * K^{-1} * [u, v, 1]^T
  2. Rigid historical TF transform T_c^w(t0) -> world coordinates p_w(t0)
  3. (Optional --vlm-url) Live cross-machine VLM call with assets/test_scene.jpg
"""

import argparse
import math
import os
import sys
import unittest

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "ros2_nodes"))
from semantic_grounding_node import (
    apply_rigid_transform,
    backproject_bbox_to_camera_3d,
    call_vlm_api,
    encode_rgb_for_vlm,
    map_vlm_bbox_to_image,
)


class TestBackprojectionMath(unittest.TestCase):
    def test_center_pixel_backprojection(self):
        # 640x480 camera with fx=525, fy=525, cx=320, cy=240
        k = [525.0, 0.0, 320.0, 0.0, 525.0, 240.0, 0.0, 0.0, 1.0]
        depth = np.full((480, 640), 2.0, dtype=np.float32)
        res = backproject_bbox_to_camera_3d((300, 220, 340, 260), depth, k)
        self.assertIsNotNone(res)
        self.assertAlmostEqual(res["depth_m"], 2.0, places=3)
        self.assertAlmostEqual(res["p_c"][0], 0.0, places=3)
        self.assertAlmostEqual(res["p_c"][1], 0.0, places=3)
        self.assertAlmostEqual(res["p_c"][2], 2.0, places=3)

    def test_off_center_backprojection_and_90deg_yaw_tf(self):
        k = [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0]
        depth = np.full((480, 640), 2.5, dtype=np.float32)
        # Center at u=420 (dx=+100px -> x_c = 100*2.5/500 = +0.5m), v=240 (y_c = 0.0m)
        res = backproject_bbox_to_camera_3d((400, 220, 440, 260), depth, k)
        self.assertIsNotNone(res)
        self.assertAlmostEqual(res["p_c"][0], 0.5, places=3)
        self.assertAlmostEqual(res["p_c"][1], 0.0, places=3)
        self.assertAlmostEqual(res["p_c"][2], 2.5, places=3)

        # Transform by 90 deg around Z + translation (1.0, 2.0, 0.1)
        s = math.sin(math.pi / 4.0)
        c = math.cos(math.pi / 4.0)
        p_w = apply_rigid_transform(res["p_c"], (1.0, 2.0, 0.1), (0.0, 0.0, s, c))
        # RotZ(+90) of (0.5, 0.0, 2.5) is (0.0, 0.5, 2.5) + (1.0, 2.0, 0.1) = (1.0, 2.5, 2.6)
        self.assertAlmostEqual(p_w[0], 1.0, places=3)
        self.assertAlmostEqual(p_w[1], 2.5, places=3)
        self.assertAlmostEqual(p_w[2], 2.6, places=3)

    def test_noise_rejection_median(self):
        k = [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0]
        depth = np.full((480, 640), 1.8, dtype=np.float32)
        depth[238:241, 318:321] = 0.0  # invalid zeros should be ignored
        res = backproject_bbox_to_camera_3d((300, 220, 340, 260), depth, k)
        self.assertIsNotNone(res)
        self.assertAlmostEqual(res["depth_m"], 1.8, places=3)


def run_live_vlm_test(vlm_url: str, image_path: str, command: str) -> None:
    img = Image.open(image_path).convert("RGB")
    rgb = np.array(img)
    b64 = encode_rgb_for_vlm(rgb, 480, 360)
    parsed, dt, meta = call_vlm_api(vlm_url, "qwen2.5vl:3b", b64, command)
    bbox_px = map_vlm_bbox_to_image(parsed["target"]["bbox"], rgb.shape[1], rgb.shape[0], 480, 360)
    # Synthetic 2.2m depth plane + sample K to verify full 2D -> 3D chain
    k = [525.0, 0.0, rgb.shape[1] / 2.0, 0.0, 525.0, rgb.shape[0] / 2.0, 0.0, 0.0, 1.0]
    depth = np.full((rgb.shape[0], rgb.shape[1]), 2.2, dtype=np.float32)
    proj = backproject_bbox_to_camera_3d(bbox_px, depth, k)
    print(f"[LIVE-VLM-TEST] URL={vlm_url} | latency={dt:.2f}s | meta={meta}")
    print(f"[LIVE-VLM-TEST] VLM JSON: {parsed}")
    print(f"[LIVE-VLM-TEST] Mapped BBox px={bbox_px} -> 3D p_c={proj['p_c']} (z={proj['depth_m']}m)")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--vlm-url", default="", help="Optional Ollama /api/chat URL for live end-to-end test")
    parser.add_argument("--image", default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "assets", "test_scene.jpg"))
    parser.add_argument("--command", default="绕开前面穿黑衣服的行人，保持1.5米距离")
    args, remaining = parser.parse_known_args()

    suite = unittest.defaultTestLoader.loadTestsFromTestCase(TestBackprojectionMath)
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    if not result.wasSuccessful():
        sys.exit(1)

    if args.vlm_url:
        run_live_vlm_test(args.vlm_url, args.image, args.command)
