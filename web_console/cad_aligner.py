#!/usr/bin/env python3
"""CAD-to-SLAM 2D rigid-body auto-fitting and alignment persistence module.

Pure offline/in-memory computation:
- Zero ROS 2 / serial / hardware side effects.
- Default CAD truth source: ~/VoxGuard/lane_map/maps/ (strictly read-only).
- Uploaded custom CADs: ~/VoxGuard/config/cad_uploads/<cad_id>/.
- Confirmed per-map alignments: ~/VoxGuard/config/map_alignments/<map_id>.json.
"""

from __future__ import annotations

import base64
import json
import math
import re
import time
from pathlib import Path
from typing import Any

import numpy as np
import yaml

try:
    import cv2  # type: ignore
except Exception:
    cv2 = None

VOX_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CAD_DIR = VOX_ROOT / "lane_map" / "maps"
CAD_UPLOADS_DIR = VOX_ROOT / "config" / "cad_uploads"
ALIGNMENTS_DIR = VOX_ROOT / "config" / "map_alignments"

SAFE_ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,127}$")


def validate_safe_id(raw: str, label: str = "id") -> tuple[bool, str, str]:
    val = (raw or "").strip()
    if not val:
        return False, "", f"{label} 不能为空"
    if "/" in val or "\\" in val or ".." in val or not SAFE_ID_RE.match(val):
        return False, "", f"非法的 {label}（禁止包含路径穿越或特殊字符）"
    return True, val, ""


def _read_pgm_fallback(path: Path) -> np.ndarray:
    """Pure-NumPy binary/ASCII PGM reader fallback when cv2 is unavailable."""
    data = path.read_bytes()
    idx = 0
    tokens: list[bytes] = []
    n = len(data)
    while len(tokens) < 4 and idx < n:
        while idx < n and data[idx] in b" \t\r\n":
            idx += 1
        if idx < n and data[idx] == ord("#"):
            while idx < n and data[idx] != ord("\n"):
                idx += 1
            continue
        start = idx
        while idx < n and data[idx] not in b" \t\r\n#":
            idx += 1
        if idx > start:
            tokens.append(data[start:idx])
    magic = tokens[0]
    w, h, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    if magic == b"P5":
        idx += 1  # single whitespace after header
        arr = np.frombuffer(data[idx : idx + w * h], dtype=np.uint8).reshape((h, w))
        return arr.copy()
    raise ValueError(f"Unsupported PGM format: {magic!r}")


def _imread_gray(path: Path) -> np.ndarray:
    if cv2 is not None:
        im = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if im is not None:
            return im
    if path.suffix.lower() == ".pgm":
        return _read_pgm_fallback(path)
    from PIL import Image  # type: ignore

    return np.asarray(Image.open(path).convert("L"), dtype=np.uint8)


def _encode_png(rgba_or_gray: np.ndarray) -> bytes:
    if cv2 is not None:
        if rgba_or_gray.ndim == 3 and rgba_or_gray.shape[2] == 4:
            # OpenCV expects BGRA
            bgra = rgba_or_gray[:, :, [2, 1, 0, 3]]
            ok, buf = cv2.imencode(".png", bgra)
        else:
            ok, buf = cv2.imencode(".png", rgba_or_gray)
        if ok:
            return buf.tobytes()
    from PIL import Image  # type: ignore
    import io

    bio = io.BytesIO()
    Image.fromarray(rgba_or_gray).save(bio, format="PNG")
    return bio.getvalue()


def _distance_transform_m(binary_obstacles: np.ndarray, res_m: float) -> np.ndarray:
    """Distance in meters from every pixel to the nearest occupied pixel (binary_obstacles == True)."""
    h, w = binary_obstacles.shape
    if not np.any(binary_obstacles):
        return np.full((h, w), 10.0, dtype=np.float32)
    if cv2 is not None:
        inv = np.where(binary_obstacles, 0, 255).astype(np.uint8)
        dt_px = cv2.distanceTransform(inv, cv2.DIST_L2, 5)
        return (dt_px * float(res_m)).astype(np.float32)
    # Pure-NumPy chamfer 2-pass L1/L2 approximation fallback
    inf = 1e6
    dist = np.where(binary_obstacles, 0.0, inf).astype(np.float32)
    for y in range(h):
        for x in range(w):
            v = dist[y, x]
            if y > 0:
                v = min(v, dist[y - 1, x] + 1.0)
                if x > 0:
                    v = min(v, dist[y - 1, x - 1] + 1.414)
                if x + 1 < w:
                    v = min(v, dist[y - 1, x + 1] + 1.414)
            if x > 0:
                v = min(v, dist[y, x - 1] + 1.0)
            dist[y, x] = v
    for y in range(h - 1, -1, -1):
        for x in range(w - 1, -1, -1):
            v = dist[y, x]
            if y + 1 < h:
                v = min(v, dist[y + 1, x] + 1.0)
                if x > 0:
                    v = min(v, dist[y + 1, x - 1] + 1.414)
                if x + 1 < w:
                    v = min(v, dist[y + 1, x + 1] + 1.414)
            if x + 1 < w:
                v = min(v, dist[y, x + 1] + 1.0)
            dist[y, x] = v
    return (dist * float(res_m)).astype(np.float32)


def is_default_cad_available(cad_dir: Path = DEFAULT_CAD_DIR) -> bool:
    return (
        (cad_dir / "lane_keepout_mask.yaml").is_file()
        and (cad_dir / "lane_keepout_mask.pgm").is_file()
    )


def list_available_cads(cad_dir: Path = DEFAULT_CAD_DIR, uploads_dir: Path = CAD_UPLOADS_DIR) -> list[dict[str, Any]]:
    items: list[dict[str, Any]] = []
    if is_default_cad_available(cad_dir):
        meta = load_cad_meta("default", cad_dir=cad_dir, uploads_dir=uploads_dir)
        if meta.get("ok"):
            items.append({
                "cad_id": "default",
                "label": "默认沙盘 CAD (lane_map/maps)",
                "width": meta["width"],
                "height": meta["height"],
                "resolution": meta["resolution"],
                "width_m": meta["width_m"],
                "height_m": meta["height_m"],
                "has_markings": meta["has_markings"],
            })
    if uploads_dir.is_dir():
        for sub in sorted(uploads_dir.iterdir()):
            if not sub.is_dir():
                continue
            ok_id, cid, _ = validate_safe_id(sub.name, "cad_id")
            if not ok_id or cid == "default":
                continue
            meta = load_cad_meta(cid, cad_dir=cad_dir, uploads_dir=uploads_dir)
            if meta.get("ok"):
                items.append({
                    "cad_id": cid,
                    "label": f"自定义 CAD ({cid})",
                    "width": meta["width"],
                    "height": meta["height"],
                    "resolution": meta["resolution"],
                    "width_m": meta["width_m"],
                    "height_m": meta["height_m"],
                    "has_markings": meta["has_markings"],
                })
    return items


def _resolve_cad_paths(
    cad_id: str = "default",
    cad_dir: Path = DEFAULT_CAD_DIR,
    uploads_dir: Path = CAD_UPLOADS_DIR,
) -> tuple[bool, dict[str, Any], str]:
    ok_id, cid, err = validate_safe_id(cad_id or "default", "cad_id")
    if not ok_id:
        return False, {}, err
    if cid == "default":
        kp_yaml = cad_dir / "lane_keepout_mask.yaml"
        kp_img = cad_dir / "lane_keepout_mask.pgm"
        mk_yaml = cad_dir / "lane_markings_vis.yaml"
        mk_img = cad_dir / "lane_markings_vis.pgm"
        if not kp_yaml.is_file() or not kp_img.is_file():
            return False, {}, "默认 CAD 地图文件不可用（缺少 lane_map/maps/lane_keepout_mask.{yaml,pgm}）"
        return True, {
            "cad_id": "default",
            "keepout_yaml": kp_yaml,
            "keepout_img": kp_img,
            "markings_yaml": mk_yaml if mk_yaml.is_file() else None,
            "markings_img": mk_img if mk_img.is_file() else None,
            "source": "lane_map/maps",
        }, ""
    sub = (uploads_dir / cid).resolve()
    try:
        sub.relative_to(uploads_dir.resolve())
    except ValueError:
        return False, {}, "非法的 cad_id 路径"
    kp_yaml = sub / "cad.yaml"
    if not kp_yaml.is_file():
        return False, {}, f"未找到自定义 CAD: {cid}"
    y = yaml.safe_load(kp_yaml.read_text(encoding="utf-8")) or {}
    img_name = str(y.get("image", "cad.pgm"))
    kp_img = (sub / Path(img_name).name).resolve()
    if not kp_img.is_file():
        return False, {}, f"自定义 CAD 图像缺失: {cid}"
    return True, {
        "cad_id": cid,
        "keepout_yaml": kp_yaml,
        "keepout_img": kp_img,
        "markings_yaml": None,
        "markings_img": None,
        "source": f"config/cad_uploads/{cid}",
    }, ""


def load_cad_meta(
    cad_id: str = "default",
    cad_dir: Path = DEFAULT_CAD_DIR,
    uploads_dir: Path = CAD_UPLOADS_DIR,
) -> dict[str, Any]:
    ok, paths, err = _resolve_cad_paths(cad_id, cad_dir=cad_dir, uploads_dir=uploads_dir)
    if not ok:
        return {"ok": False, "default_cad_available": is_default_cad_available(cad_dir), "error": err}
    y = yaml.safe_load(paths["keepout_yaml"].read_text(encoding="utf-8")) or {}
    im = _imread_gray(paths["keepout_img"])
    h, w = int(im.shape[0]), int(im.shape[1])
    res = float(y.get("resolution", 0.02))
    origin = y.get("origin", [0.0, 0.0, 0.0])
    return {
        "ok": True,
        "default_cad_available": is_default_cad_available(cad_dir),
        "cad_id": paths["cad_id"],
        "source": paths["source"],
        "width": w,
        "height": h,
        "resolution": res,
        "width_m": round(w * res, 3),
        "height_m": round(h * res, 3),
        "origin": [float(origin[0]), float(origin[1]), float(origin[2]) if len(origin) > 2 else 0.0],
        "has_markings": bool(paths["markings_img"]),
        "keepout_png_url": f"/api/map/cad/image?cad_id={paths['cad_id']}&layer=keepout",
        "markings_png_url": (
            f"/api/map/cad/image?cad_id={paths['cad_id']}&layer=markings" if paths["markings_img"] else ""
        ),
        "available_cads": [],
    }


def render_cad_overlay_png(
    cad_id: str = "default",
    layer: str = "keepout",
    cad_dir: Path = DEFAULT_CAD_DIR,
    uploads_dir: Path = CAD_UPLOADS_DIR,
) -> tuple[bool, bytes, str]:
    ok, paths, err = _resolve_cad_paths(cad_id, cad_dir=cad_dir, uploads_dir=uploads_dir)
    if not ok:
        return False, b"", err
    if layer == "markings" and paths["markings_img"]:
        im = _imread_gray(paths["markings_img"])
        h, w = im.shape
        rgba = np.zeros((h, w, 4), dtype=np.uint8)
        # Markings are dark lines (< 120) -> bright amber-orange
        mask = im < 120
        rgba[mask] = [245, 158, 11, 220]
        return True, _encode_png(rgba), ""
    im = _imread_gray(paths["keepout_img"])
    h, w = im.shape
    rgba = np.zeros((h, w, 4), dtype=np.uint8)
    occ = im < 100
    free = im > 220
    # Soft cyan fill on keepout zones + crisp cyan boundary edge
    rgba[occ] = [14, 165, 233, 68]
    # Highlight keepout-to-road boundary strongly
    pad = np.pad(free, 1, mode="constant", constant_values=False)
    adj_free = pad[:-2, 1:-1] | pad[2:, 1:-1] | pad[1:-1, :-2] | pad[1:-1, 2:]
    edge = occ & adj_free
    rgba[edge] = [2, 132, 199, 235]
    return True, _encode_png(rgba), ""


def save_uploaded_cad(
    name: str,
    image_b64: str,
    resolution: float = 0.02,
    uploads_dir: Path = CAD_UPLOADS_DIR,
) -> dict[str, Any]:
    raw_name = Path((name or "").strip()).stem or time.strftime("cad_%Y%m%d_%H%M%S")
    clean = re.sub(r"[^A-Za-z0-9_.-]+", "_", raw_name).strip("._")
    if not clean or clean == "default":
        clean = time.strftime("cad_%Y%m%d_%H%M%S")
    ok_id, cid, err = validate_safe_id(clean, "cad_id")
    if not ok_id:
        return {"ok": False, "error": err}
    if not (0.002 <= float(resolution) <= 0.5):
        return {"ok": False, "error": "resolution 必须在 0.002 ~ 0.5 m/px 之间"}
    try:
        payload = image_b64.split(",", 1)[1] if "," in image_b64 else image_b64
        raw = base64.b64decode(payload)
    except Exception as exc:
        return {"ok": False, "error": f"CAD 图像 Base64 解码失败: {exc}"}
    if len(raw) < 64 or len(raw) > 15 * 1024 * 1024:
        return {"ok": False, "error": "CAD 图像大小异常（需在 64B ~ 15MB 之间）"}
    sub = uploads_dir / cid
    sub.mkdir(parents=True, exist_ok=True)
    ext = ".pgm" if raw[:2] in (b"P5", b"P2") else ".png"
    img_path = sub / f"cad{ext}"
    img_path.write_bytes(raw)
    try:
        im = _imread_gray(img_path)
        if im is None or im.size == 0:
            raise ValueError("图像无法解析")
    except Exception as exc:
        img_path.unlink(missing_ok=True)
        return {"ok": False, "error": f"无法解析上传的 CAD 图像: {exc}"}
    yaml_txt = (
        f"image: {img_path.name}\n"
        f"mode: trinary\n"
        f"resolution: {float(resolution):.6f}\n"
        f"origin: [0.0, 0.0, 0.0]\n"
        f"negate: 0\n"
        f"occupied_thresh: 0.65\n"
        f"free_thresh: 0.196\n"
    )
    (sub / "cad.yaml").write_text(yaml_txt, encoding="utf-8")
    meta = load_cad_meta(cid, uploads_dir=uploads_dir)
    return meta


def resolve_slam_map(map_id: str, maps_dir: Path) -> tuple[bool, dict[str, Any], str]:
    ok_id, mid, err = validate_safe_id(map_id, "map_id")
    if not ok_id:
        return False, {}, err
    yp = (maps_dir / f"{mid}.yaml").resolve()
    try:
        yp.relative_to(maps_dir.resolve())
    except ValueError:
        return False, {}, "非法的 map_id 路径"
    if not yp.is_file():
        return False, {}, f"未找到地图: {mid}"
    y = yaml.safe_load(yp.read_text(encoding="utf-8")) or {}
    img_name = Path(str(y.get("image", f"{mid}.pgm"))).name
    pp = (maps_dir / img_name).resolve()
    try:
        pp.relative_to(maps_dir.resolve())
    except ValueError:
        return False, {}, "非法的地图图像路径"
    if not pp.is_file():
        return False, {}, f"地图图像文件缺失: {img_name}"
    im = _imread_gray(pp)
    h, w = int(im.shape[0]), int(im.shape[1])
    res = float(y.get("resolution", 0.03))
    origin = y.get("origin", [0.0, 0.0, 0.0])
    return True, {
        "map_id": mid,
        "yaml": str(yp),
        "pgm": str(pp),
        "image": im,
        "width": w,
        "height": h,
        "resolution": res,
        "width_m": round(w * res, 3),
        "height_m": round(h * res, 3),
        "origin": [float(origin[0]), float(origin[1]), float(origin[2]) if len(origin) > 2 else 0.0],
        "occupied_cells": int(np.count_nonzero(im < 100)),
        "free_cells": int(np.count_nonzero(im > 220)),
    }, ""


def render_slam_map_png(map_id: str, maps_dir: Path) -> tuple[bool, bytes, str]:
    ok, info, err = resolve_slam_map(map_id, maps_dir)
    if not ok:
        return False, b"", err
    im = info["image"]
    # Render crisp RGB-like visualization: free=white, unknown=soft slate, wall=deep charcoal
    h, w = im.shape
    rgba = np.empty((h, w, 4), dtype=np.uint8)
    rgba[:, :] = [215, 222, 232, 255]  # unknown
    rgba[im > 220] = [250, 252, 255, 255]  # free
    rgba[im < 100] = [15, 23, 42, 255]  # occupied wall
    return True, _encode_png(rgba), ""


def compute_ros_origin_from_center_transform(
    dx: float,
    dy: float,
    yaw_deg: float,
    cad_w: int,
    cad_h: int,
    cad_res: float,
    scale: float = 1.0,
) -> list[float]:
    """Convert CAD-center rigid transform (dx, dy, yaw_deg) to ROS map origin [ox, oy, oyaw_rad]."""
    yaw_rad = math.radians(yaw_deg)
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    half_w = 0.5 * cad_w * cad_res * scale
    half_h = 0.5 * cad_h * cad_res * scale
    # Bottom-left corner in CAD-centered frame is (-half_w, -half_h)
    ox = dx + c * (-half_w) - s * (-half_h)
    oy = dy + s * (-half_w) + c * (-half_h)
    return [round(ox, 6), round(oy, 6), round(yaw_rad, 6)]


def _extract_cad_samples(cad_im: np.ndarray, cad_res: float) -> tuple[np.ndarray, np.ndarray]:
    """Extract CAD boundary points and road-interior points in CAD-centered metric coordinates (x right, y up)."""
    h, w = cad_im.shape
    occ = cad_im < 100
    free = cad_im > 220
    pad_free = np.pad(free, 1, mode="constant", constant_values=False)
    adj_free = pad_free[:-2, 1:-1] | pad_free[2:, 1:-1] | pad_free[1:-1, :-2] | pad_free[1:-1, 2:]
    boundary = occ & adj_free
    if np.count_nonzero(boundary) < 40:
        # Fallback to any occupied pixels
        boundary = occ

    by, bx = np.nonzero(boundary)
    # Image row 0 is top (y_max); convert to metric centered (x right, y up)
    bx_m = (bx.astype(np.float32) + 0.5 - 0.5 * w) * cad_res
    by_m = (0.5 * h - (by.astype(np.float32) + 0.5)) * cad_res
    b_pts = np.stack([bx_m, by_m], axis=1)
    if len(b_pts) > 480:
        idx = np.linspace(0, len(b_pts) - 1, 480, dtype=np.int32)
        b_pts = b_pts[idx]

    fy, fx = np.nonzero(free)
    if len(fy) > 0:
        fx_m = (fx.astype(np.float32) + 0.5 - 0.5 * w) * cad_res
        fy_m = (0.5 * h - (fy.astype(np.float32) + 0.5)) * cad_res
        f_pts = np.stack([fx_m, fy_m], axis=1)
        if len(f_pts) > 360:
            idx = np.linspace(0, len(f_pts) - 1, 360, dtype=np.int32)
            f_pts = f_pts[idx]
    else:
        f_pts = np.zeros((0, 2), dtype=np.float32)
    return b_pts, f_pts


def _pca_angle_and_center(mask: np.ndarray, res: float, origin_x: float, origin_y: float) -> tuple[float, float, float]:
    h, w = mask.shape
    ys, xs = np.nonzero(mask)
    if len(xs) < 10:
        return origin_x + 0.5 * w * res, origin_y + 0.5 * h * res, 0.0
    wx = origin_x + (xs.astype(np.float32) + 0.5) * res
    wy = origin_y + (h - 1 - ys.astype(np.float32) + 0.5) * res
    cx, cy = float(np.mean(wx)), float(np.mean(wy))
    pts = np.stack([wx - cx, wy - cy], axis=1)
    cov = np.cov(pts.T)
    eigvals, eigvecs = np.linalg.eigh(cov)
    major = eigvecs[:, int(np.argmax(eigvals))]
    yaw_deg = math.degrees(math.atan2(float(major[1]), float(major[0])))
    return cx, cy, yaw_deg


def _score_transform(
    b_pts: np.ndarray,
    f_pts: np.ndarray,
    dt_wall_m: np.ndarray,
    slam_free: np.ndarray,
    slam_occ: np.ndarray,
    slam_res: float,
    ox: float,
    oy: float,
    dx: float,
    dy: float,
    yaw_deg: float,
    scale: float = 1.0,
) -> dict[str, float]:
    h, w = dt_wall_m.shape
    rad = math.radians(yaw_deg)
    c, s = math.cos(rad), math.sin(rad)

    # Transform CAD boundary points -> SLAM pixels
    bx = (c * b_pts[:, 0] - s * b_pts[:, 1]) * scale + dx
    by = (s * b_pts[:, 0] + c * b_pts[:, 1]) * scale + dy
    bc = np.floor((bx - ox) / slam_res).astype(np.int32)
    br = (h - 1) - np.floor((by - oy) / slam_res).astype(np.int32)
    in_b = (bc >= 0) & (bc < w) & (br >= 0) & (br < h)
    if not np.any(in_b):
        return {"score": 0.0, "wall_score": 0.0, "overlap_ratio": 0.0, "hit_rate_10cm": 0.0, "median_residual_cm": 999.0}

    dists = np.full(len(b_pts), 1.5, dtype=np.float32)
    dists[in_b] = dt_wall_m[br[in_b], bc[in_b]]
    # Robust Gaussian kernel (sigma = 0.16 m)
    wall_score = float(np.mean(np.exp(-((dists / 0.16) ** 2))))
    hit_rate_10cm = float(np.mean(dists <= 0.10))
    median_residual_cm = float(np.median(dists) * 100.0)

    # Free road interior overlap vs SLAM free/occupied
    overlap_ratio = 0.0
    occ_collision = 0.0
    if len(f_pts) > 0:
        fx = (c * f_pts[:, 0] - s * f_pts[:, 1]) * scale + dx
        fy = (s * f_pts[:, 0] + c * f_pts[:, 1]) * scale + dy
        fc = np.floor((fx - ox) / slam_res).astype(np.int32)
        fr = (h - 1) - np.floor((fy - oy) / slam_res).astype(np.int32)
        in_f = (fc >= 0) & (fc < w) & (fr >= 0) & (fr < h)
        if np.any(in_f):
            overlap_ratio = float(np.sum(slam_free[fr[in_f], fc[in_f]])) / float(len(f_pts))
            occ_collision = float(np.sum(slam_occ[fr[in_f], fc[in_f]])) / float(len(f_pts))

    # Combined rigid alignment score (0 ~ 1)
    score = max(0.0, 0.58 * wall_score + 0.42 * overlap_ratio - 0.65 * occ_collision)
    return {
        "score": round(score, 5),
        "wall_score": round(wall_score, 4),
        "overlap_ratio": round(overlap_ratio, 4),
        "hit_rate_10cm": round(hit_rate_10cm, 4),
        "median_residual_cm": round(median_residual_cm, 2),
    }


def _refine_hypothesis(
    b_pts: np.ndarray,
    f_pts: np.ndarray,
    dt_wall_m: np.ndarray,
    slam_free: np.ndarray,
    slam_occ: np.ndarray,
    slam_res: float,
    ox: float,
    oy: float,
    init_dx: float,
    init_dy: float,
    init_yaw: float,
    scale: float = 1.0,
) -> dict[str, Any]:
    best_dx, best_dy, best_yaw = init_dx, init_dy, init_yaw
    best_m = _score_transform(
        b_pts, f_pts, dt_wall_m, slam_free, slam_occ, slam_res, ox, oy, best_dx, best_dy, best_yaw, scale
    )
    # 3-stage coarse -> medium -> fine grid search (pure rigid, scale locked)
    stages = [
        # (xy_span, xy_step, yaw_span, yaw_step)
        (1.00, 0.20, 20.0, 5.0),
        (0.24, 0.06, 6.0, 1.5),
        (0.06, 0.015, 1.5, 0.3),
    ]
    for xy_span, xy_step, yaw_span, yaw_step in stages:
        dxs = np.arange(best_dx - xy_span, best_dx + xy_span + 1e-6, xy_step)
        dys = np.arange(best_dy - xy_span, best_dy + xy_span + 1e-6, xy_step)
        yaws = np.arange(best_yaw - yaw_span, best_yaw + yaw_span + 1e-6, yaw_step)
        cur_dx, cur_dy, cur_yaw, cur_m = best_dx, best_dy, best_yaw, best_m
        # Search yaw + xy coupled in coarse, decoupled in fine for speed
        if yaw_span >= 10.0:
            for yw in yaws:
                for x in dxs:
                    for y in dys:
                        m = _score_transform(
                            b_pts, f_pts, dt_wall_m, slam_free, slam_occ, slam_res, ox, oy, float(x), float(y), float(yw), scale
                        )
                        if m["score"] > cur_m["score"]:
                            cur_dx, cur_dy, cur_yaw, cur_m = float(x), float(y), float(yw), m
        else:
            for yw in yaws:
                m = _score_transform(
                    b_pts, f_pts, dt_wall_m, slam_free, slam_occ, slam_res, ox, oy, cur_dx, cur_dy, float(yw), scale
                )
                if m["score"] > cur_m["score"]:
                    cur_yaw, cur_m = float(yw), m
            for x in dxs:
                for y in dys:
                    m = _score_transform(
                        b_pts, f_pts, dt_wall_m, slam_free, slam_occ, slam_res, ox, oy, float(x), float(y), cur_yaw, scale
                    )
                    if m["score"] > cur_m["score"]:
                        cur_dx, cur_dy, cur_m = float(x), float(y), m
        best_dx, best_dy, best_yaw, best_m = cur_dx, cur_dy, cur_yaw, cur_m

    # Normalize yaw to [-180, 180)
    norm_yaw = ((best_yaw + 180.0) % 360.0) - 180.0
    return {
        "dx": round(best_dx, 4),
        "dy": round(best_dy, 4),
        "yaw_deg": round(norm_yaw, 2),
        "scale": round(float(scale), 4),
        **best_m,
    }


def autofit_cad_to_slam(
    map_id: str,
    maps_dir: Path,
    cad_id: str = "default",
    initial_guess: dict[str, Any] | None = None,
    allow_scale: bool = False,
    scale_override: float = 1.0,
    cad_dir: Path = DEFAULT_CAD_DIR,
    uploads_dir: Path = CAD_UPLOADS_DIR,
) -> dict[str, Any]:
    t0 = time.monotonic()
    ok_s, slam, err_s = resolve_slam_map(map_id, maps_dir)
    if not ok_s:
        return {"ok": False, "error": err_s}
    ok_c, cad_paths, err_c = _resolve_cad_paths(cad_id, cad_dir=cad_dir, uploads_dir=uploads_dir)
    if not ok_c:
        return {
            "ok": False,
            "default_cad_available": is_default_cad_available(cad_dir),
            "error": err_c,
        }

    cad_y = yaml.safe_load(cad_paths["keepout_yaml"].read_text(encoding="utf-8")) or {}
    cad_im = _imread_gray(cad_paths["keepout_img"])
    cad_h, cad_w = int(cad_im.shape[0]), int(cad_im.shape[1])
    cad_res = float(cad_y.get("resolution", 0.02))

    # Strict rigid scale lock = 1.0 unless explicitly unlocked
    scale = float(scale_override) if (allow_scale and 0.5 <= float(scale_override) <= 2.0) else 1.0

    slam_im = slam["image"]
    slam_res = float(slam["resolution"])
    ox, oy = float(slam["origin"][0]), float(slam["origin"][1])
    slam_occ = slam_im < 100
    slam_free = slam_im > 220
    if int(np.count_nonzero(slam_occ)) < 15:
        return {"ok": False, "error": "SLAM 地图有效墙面过少，无法执行自动拟合"}

    dt_wall_m = _distance_transform_m(slam_occ, slam_res)
    b_pts, f_pts = _extract_cad_samples(cad_im, cad_res)

    # PCA principal axis initial estimate
    cx, cy, slam_pca_yaw = _pca_angle_and_center(slam_free if np.count_nonzero(slam_free) > 50 else slam_occ, slam_res, ox, oy)
    _, _, cad_pca_yaw = _pca_angle_and_center(cad_im > 220, cad_res, -0.5 * cad_w * cad_res, -0.5 * cad_h * cad_res)
    base_yaw = slam_pca_yaw - cad_pca_yaw

    if isinstance(initial_guess, dict) and initial_guess.get("dx") is not None and initial_guess.get("dy") is not None:
        cx = float(initial_guess["dx"])
        cy = float(initial_guess["dy"])
        if initial_guess.get("yaw_deg") is not None:
            base_yaw = float(initial_guess["yaw_deg"])

    # Evaluate 4 orthogonal orientation hypotheses (0°, 180°, 90°, 270°) to handle rectangular symmetry
    raw_cands: list[dict[str, Any]] = []
    for idx_h, offset_deg in enumerate((0.0, 180.0, 90.0, 270.0)):
        cand = _refine_hypothesis(
            b_pts, f_pts, dt_wall_m, slam_free, slam_occ, slam_res, ox, oy, cx, cy, base_yaw + offset_deg, scale=scale
        )
        cand["hypothesis_offset_deg"] = offset_deg
        cand["ros_origin"] = compute_ros_origin_from_center_transform(
            cand["dx"], cand["dy"], cand["yaw_deg"], cad_w, cad_h, cad_res, scale=scale
        )
        raw_cands.append(cand)

    raw_cands.sort(key=lambda c: c["score"], reverse=True)
    best = raw_cands[0]

    # Always guarantee a 180°-flipped candidate relative to best is present in candidates
    flip_yaw = ((best["yaw_deg"] + 180.0 + 180.0) % 360.0) - 180.0
    # Find closest candidate to flip_yaw (or refine directly around flip_yaw)
    flip_cand = _refine_hypothesis(
        b_pts, f_pts, dt_wall_m, slam_free, slam_occ, slam_res, ox, oy, best["dx"], best["dy"], flip_yaw, scale=scale
    )
    flip_cand["label"] = "翻转 180° 候选"
    flip_cand["hypothesis_offset_deg"] = 180.0
    flip_cand["ros_origin"] = compute_ros_origin_from_center_transform(
        flip_cand["dx"], flip_cand["dy"], flip_cand["yaw_deg"], cad_w, cad_h, cad_res, scale=scale
    )

    best_labeled = dict(best, label="最优候选 (主解)")
    candidates = [best_labeled, flip_cand]
    # Add up to 1 distinct secondary orthogonal candidate if significantly different in yaw
    for c in raw_cands[1:]:
        diff_best = abs(((c["yaw_deg"] - best["yaw_deg"] + 180.0) % 360.0) - 180.0)
        diff_flip = abs(((c["yaw_deg"] - flip_cand["yaw_deg"] + 180.0) % 360.0) - 180.0)
        if diff_best > 25.0 and diff_flip > 25.0:
            candidates.append(dict(c, label="正交 90° 候选"))
            break

    score_gap = round(best["score"] - flip_cand["score"], 4)
    if score_gap < 0.08:
        hint = (
            f"两候选分差较小（主解 {best['score']:.3f} vs 180°翻转 {flip_cand['score']:.3f}，差值 {score_gap:.3f}），"
            "场地呈近似矩形对称，请核对车位/拱桥方向，必要时点击「一键翻转 180°」。"
        )
    else:
        hint = (
            f"已找到较明确主解（得分 {best['score']:.3f}，领先 180° 翻转解 {score_gap:.3f}，"
            f"中位残差 {best['median_residual_cm']:.1f} cm），请肉眼复核后确认保存。"
        )

    elapsed_ms = round((time.monotonic() - t0) * 1000.0, 1)
    return {
        "ok": True,
        "map_id": slam["map_id"],
        "cad_id": cad_paths["cad_id"],
        "scale_locked": not allow_scale,
        "elapsed_ms": elapsed_ms,
        "best_transform": best_labeled,
        "candidates": candidates,
        "score_gap_180": score_gap,
        "hint": hint,
        "slam_meta": {
            "width": slam["width"],
            "height": slam["height"],
            "resolution": slam["resolution"],
            "width_m": slam["width_m"],
            "height_m": slam["height_m"],
            "origin": slam["origin"],
        },
        "cad_meta": {
            "width": cad_w,
            "height": cad_h,
            "resolution": cad_res,
            "width_m": round(cad_w * cad_res, 3),
            "height_m": round(cad_h * cad_res, 3),
        },
    }


def get_alignment(map_id: str, alignments_dir: Path = ALIGNMENTS_DIR) -> dict[str, Any]:
    ok_id, mid, err = validate_safe_id(map_id, "map_id")
    if not ok_id:
        return {"ok": False, "error": err}
    p = (alignments_dir / f"{mid}.json").resolve()
    try:
        p.relative_to(alignments_dir.resolve())
    except ValueError:
        return {"ok": False, "error": "非法的 map_id 路径"}
    if not p.is_file():
        return {"ok": True, "exists": False, "map_id": mid, "alignment": None}
    data = json.loads(p.read_text(encoding="utf-8"))
    return {"ok": True, "exists": True, "map_id": mid, "alignment": data}


def save_alignment(
    body: dict[str, Any],
    maps_dir: Path,
    alignments_dir: Path = ALIGNMENTS_DIR,
    cad_dir: Path = DEFAULT_CAD_DIR,
    uploads_dir: Path = CAD_UPLOADS_DIR,
) -> dict[str, Any]:
    ok_id, mid, err = validate_safe_id(str(body.get("map_id", "")), "map_id")
    if not ok_id:
        return {"ok": False, "error": err}
    ok_s, _, err_s = resolve_slam_map(mid, maps_dir)
    if not ok_s:
        return {"ok": False, "error": err_s}
    ok_c, cid, err_c = validate_safe_id(str(body.get("cad_id", "default") or "default"), "cad_id")
    if not ok_c:
        return {"ok": False, "error": err_c}
    cad_meta = load_cad_meta(cid, cad_dir=cad_dir, uploads_dir=uploads_dir)
    if not cad_meta.get("ok"):
        return {"ok": False, "error": cad_meta.get("error", "CAD 不可用")}
    try:
        dx = float(body["dx"])
        dy = float(body["dy"])
        yaw_deg = float(body["yaw_deg"])
        scale = float(body.get("scale", 1.0))
    except Exception:
        return {"ok": False, "error": "dx / dy / yaw_deg / scale 参数无效"}
    if not (0.5 <= scale <= 2.0):
        return {"ok": False, "error": "scale 超出安全范围 (0.5 ~ 2.0)"}

    ros_origin = compute_ros_origin_from_center_transform(
        dx, dy, yaw_deg, cad_meta["width"], cad_meta["height"], cad_meta["resolution"], scale=scale
    )
    record = {
        "map_id": mid,
        "cad_id": cid,
        "dx": round(dx, 4),
        "dy": round(dy, 4),
        "yaw_deg": round(((yaw_deg + 180.0) % 360.0) - 180.0, 2),
        "scale": round(scale, 4),
        "ros_origin": ros_origin,
        "score": body.get("score"),
        "overlap_ratio": body.get("overlap_ratio"),
        "median_residual_cm": body.get("median_residual_cm"),
        "updated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "confirmed_by_user": bool(body.get("confirmed_by_user", True)),
    }
    alignments_dir.mkdir(parents=True, exist_ok=True)
    p = (alignments_dir / f"{mid}.json").resolve()
    try:
        p.relative_to(alignments_dir.resolve())
    except ValueError:
        return {"ok": False, "error": "非法的保存路径"}
    p.write_text(json.dumps(record, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return {"ok": True, "path": str(p), "alignment": record}
