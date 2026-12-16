#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
把 CAD 车道平面图 (DXF) 转换为 ROS 2 / Nav2 可直接读取的静态地图 (PGM + YAML)。

坐标约定
--------
* DXF 图纸单位: cm（本图纸 $INSUNITS=5，图签注明"尺寸单位 cm"）。
* ROS 地图单位: m。变换: x_ros = x_cad / 100, y_ros = y_cad / 100。
* 地图 YAML 的 origin 取场地包围盒左下角再外扩 margin，因此
      ROS 坐标 (x, y) ≈ CAD 坐标 (x_cm, y_cm) / 100
  图纸上量到的坐标除以 100 就是 map 坐标系下的坐标，便于直接设导航目标点。
* 图像第 0 行对应 map 的最大 y（ROS 约定，已做上下翻转）。

占用含义
--------
* 0    (黑) : 障碍 / 墙 / 岛（ROAD_EDGE 围合区域）/ 车道线（默认画出）
* 254  (白) : 可通行
* 205  (灰) : 未知（场地外，可用 --outside 改成 occupied / free）

车道线（LANE_LINE）和停车位线（PARKING_LINE）默认按实际线宽画进地图（虚线/细线），
只做“车道 / 车位”表达、不改变墙体位置；若希望得到纯障碍地图，
用 --no-lanes / --no-parking 关闭。

用法示例
--------
python3 dxf_to_ros2_map.py 车道平面图.dxf -o ../maps --res 0.02
python3 dxf_to_ros2_map.py 车道平面图.dxf -o ../maps --res 0.02 --no-lanes
python3 dxf_to_ros2_map.py 车道平面图.dxf -o ../maps --res 0.05 --outside occupied
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

try:
    import ezdxf
    from ezdxf import path as ezpath
except ImportError:  # pragma: no cover
    sys.exit("缺少依赖 ezdxf，请先: pip install ezdxf pillow numpy")

FREE = 254   # 白: 可通行
OCC = 0      # 黑: 占用
UNK = 205    # 灰: 未知

MARKING_LAYERS = ("LANE_LINE", "STOP_LINE", "CROSSWALK", "PARKING_LINE", "DIRECTION")


# --------------------------------------------------------------------------- #
# DXF 几何提取
# --------------------------------------------------------------------------- #
def flatten_entity(entity, tol_cm: float = 0.1) -> np.ndarray:
    """把实体离散成 Nx2 点列 (图纸坐标, cm)，圆弧 bulge 也会被展开。"""
    etype = entity.dxftype()
    if etype == "LWPOLYLINE":
        try:
            path = ezpath.make_path(entity)
            pts = [(v.x, v.y) for v in path.flattening(tol_cm)]
        except Exception:
            pts = [(p[0], p[1]) for p in entity.get_points("xy")]
        if entity.closed and pts[0] != pts[-1]:
            pts.append(pts[0])
        return np.asarray(pts, dtype=float)
    if etype == "LINE":
        s, e = entity.dxf.start, entity.dxf.end
        return np.asarray([(s.x, s.y), (e.x, e.y)], dtype=float)
    if etype == "SOLID":
        v = [entity.dxf.vtx0, entity.dxf.vtx1, entity.dxf.vtx2, entity.dxf.vtx3]
        # DXF SOLID 顶点顺序是 Z 字形，正确多边形顺序为 0-1-3-2
        order = [0, 1, 3, 2]
        return np.asarray([(v[i].x, v[i].y) for i in order], dtype=float)
    if etype in ("POLYLINE", "LWPOLYLINE"):
        pts = [(p[0], p[1]) for p in entity.points()]
        return np.asarray(pts, dtype=float)
    raise ValueError(f"不支持的实体类型: {etype}")


def collect_entities(doc):
    """按图层收集需要处理的几何：道路边界、车道线、停车位线、其余标线。"""
    msp = doc.modelspace()
    road, lanes, parking, markings = [], [], [], []
    for e in msp:
        layer = e.dxf.layer
        if layer == "ROAD_EDGE" and e.dxftype() in ("LWPOLYLINE", "LINE"):
            road.append(e)
        elif layer == "LANE_LINE" and e.dxftype() in ("LWPOLYLINE", "LINE", "SOLID"):
            lanes.append(e)
        elif layer == "PARKING_LINE" and e.dxftype() in ("LWPOLYLINE", "LINE", "SOLID"):
            parking.append(e)
        elif layer in MARKING_LAYERS and e.dxftype() in ("LWPOLYLINE", "LINE", "SOLID"):
            markings.append(e)
    return road, lanes, parking, markings


def ring_area(ring: np.ndarray) -> float:
    x, y = ring[:, 0], ring[:, 1]
    return 0.5 * abs(np.dot(x[:-1], y[1:]) - np.dot(x[1:], y[:-1]))


def split_road_rings(road_entities):
    """区分外边界(最大闭合环)与内部岛。"""
    rings = []
    for e in road_entities:
        r = flatten_entity(e)
        if len(r) >= 4 and np.allclose(r[0], r[-1]) and ring_area(r) > 0:
            rings.append(r)
    if not rings:
        sys.exit("ROAD_EDGE 图层里没有找到闭合多段线，无法确定场地边界")
    rings.sort(key=lambda r: ring_area(r), reverse=True)
    return rings[0], rings[1:]


# --------------------------------------------------------------------------- #
# 栅格化
# --------------------------------------------------------------------------- #
class Grid:
    def __init__(self, bbox_cm, res: float, margin: float, ss: int):
        self.res = float(res)
        self.ss = int(ss)
        self.margin = float(margin)
        (x0, y0), (x1, y1) = bbox_cm
        self.x_min = x0 / 100.0 - margin
        self.y_min = y0 / 100.0 - margin
        self.x_max = x1 / 100.0 + margin
        self.y_max = y1 / 100.0 + margin
        self.cell = self.res / self.ss
        self.w = int(np.ceil((self.x_max - self.x_min) / self.res))
        self.h = int(np.ceil((self.y_max - self.y_min) / self.res))
        self.x_max = self.x_min + self.w * self.res
        self.y_max = self.y_min + self.h * self.res
        self.img = Image.new("L", (self.w * self.ss, self.h * self.ss), UNK)
        self.draw = ImageDraw.Draw(self.img)

    def to_px(self, pts_cm: np.ndarray):
        """cm -> 超采样图像像素坐标 (图像 y 向下)。"""
        p = np.asarray(pts_cm, dtype=float)
        xm = p[:, 0] / 100.0
        ym = p[:, 1] / 100.0
        px = (xm - self.x_min) / self.cell
        py = (self.y_max - ym) / self.cell
        return [(float(a), float(b)) for a, b in zip(px, py)]

    def width_px(self, width_m: float) -> int:
        return max(1, int(round(width_m / self.cell)))

    def fill(self, ring_cm, value: int):
        self.draw.polygon(self.to_px(ring_cm), fill=value)

    def line(self, pts_cm, value: int, width_m: float, closed: bool = False):
        pts = self.to_px(pts_cm)
        if closed and pts[0] != pts[-1]:
            pts.append(pts[0])
        self.draw.line(pts, fill=value, width=self.width_px(width_m), joint="curve")

    def outside_mask(self, outer_ring_cm):
        m = Image.new("L", self.img.size, 0)
        ImageDraw.Draw(m).polygon(self.to_px(outer_ring_cm), fill=255)
        return np.asarray(m) == 0

    def downsample(self, outside_mode: str) -> np.ndarray:
        arr = np.asarray(self.img, dtype=np.uint8)
        b = arr.reshape(self.h, self.ss, self.w, self.ss)
        occ = (b == OCC).any(axis=(1, 3))
        free = (b == FREE).any(axis=(1, 3))
        out = np.full((self.h, self.w), UNK, np.uint8)
        out[free] = FREE
        out[occ] = OCC
        return out

    def paint(self, entities, width_m: float, inner_ring_cm):
        """把一组实体画成 OCC（先画临时掩膜，再裁剪到场地内）。"""
        tmp = Image.new("L", self.img.size, 0)
        tdraw = ImageDraw.Draw(tmp)
        for e in entities:
            ring = flatten_entity(e)
            if e.dxftype() == "SOLID":
                tdraw.polygon(self.to_px(ring), fill=255)
            else:
                pts = self.to_px(ring)
                closed = e.dxftype() == "LWPOLYLINE" and e.closed
                if closed and pts[0] != pts[-1]:
                    pts.append(pts[0])
                tdraw.line(pts, fill=255, width=self.width_px(width_m), joint="curve")
        marker = np.asarray(tmp) > 0
        marker &= ~self.outside_mask(inner_ring_cm)  # 不污染场地外
        arr = np.asarray(self.img, dtype=np.uint8).copy()
        arr[marker] = OCC
        self.img = Image.fromarray(arr, "L")
        self.draw = ImageDraw.Draw(self.img)


def build_map(dxf_path: Path, out_pgm: Path, out_yaml: Path, *,
              res: float, margin: float, edge_width: float,
              island_mode: str, outside_mode: str, with_markings: bool,
              marking_width: float, with_lanes: bool = True,
              lane_width: float = 0.02, with_parking: bool = True,
              parking_width: float = 0.02, supersample: int = 4):
    doc = ezdxf.readfile(str(dxf_path))
    road, lanes, parking, markings = collect_entities(doc)
    outer, islands = split_road_rings(road)

    all_pts = outer
    for r in islands:
        all_pts = np.vstack([all_pts, r])
    for e in lanes + parking + markings:
        all_pts = np.vstack([all_pts, flatten_entity(e)])
    bbox = ((all_pts[:, 0].min(), all_pts[:, 1].min()),
            (all_pts[:, 0].max(), all_pts[:, 1].max()))

    g = Grid(bbox, res=res, margin=margin, ss=supersample)

    # 1) 可通行区域 = 外边界围合区域
    g.fill(outer, FREE)

    # 2) 内部岛
    for r in islands:
        if island_mode == "filled":
            g.fill(r, OCC)
        elif island_mode == "outline":
            g.line(r, OCC, edge_width, closed=True)
        elif island_mode == "free":
            pass
        else:
            sys.exit(f"未知 island_mode: {island_mode}")

    # 3) 边界墙(外边界 + 岛轮廓)
    g.line(outer, OCC, edge_width, closed=True)
    for r in islands:
        g.line(r, OCC, edge_width, closed=True)

    # 4) 场地外
    if outside_mode != "unknown":
        value = OCC if outside_mode == "occupied" else FREE
        arr = np.asarray(g.img, dtype=np.uint8).copy()
        mask = g.outside_mask(outer)
        arr[mask] = value
        g.img = Image.fromarray(arr, "L")
        g.draw = ImageDraw.Draw(g.img)

    # 5) 车道线(默认画)：CAD 里车道线已拆成虚线段，按线宽栅格化
    if with_lanes:
        g.paint(lanes, lane_width, outer)

    # 6) 停车位线(默认画)：车位框线/车位分隔线
    if with_parking:
        g.paint(parking, parking_width, outer)

    # 7) 其余道路标线(可选，--markings)：斑马线/停止线/箭头(+车道线/车位线)
    if with_markings:
        g.paint(lanes + parking + markings, marking_width, outer)

    grid = g.downsample(outside_mode)

    out_pgm.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(grid, "L").save(out_pgm)

    yaml_text = (
        f"image: {out_pgm.name}\n"
        f"mode: trinary\n"
        f"resolution: {res:.4f}\n"
        f"origin: [{g.x_min:.3f}, {g.y_min:.3f}, 0.0]\n"
        f"negate: 0\n"
        f"occupied_thresh: 0.65\n"
        f"free_thresh: 0.196\n"
    )
    out_yaml.write_text(yaml_text, encoding="utf-8")

    free_px = int((grid == FREE).sum())
    occ_px = int((grid == OCC).sum())
    unk_px = int((grid == UNK).sum())
    total = grid.size
    print(f"[map] {out_pgm}  {g.w}x{g.h} px, res={res} m/px, "
          f"origin=({g.x_min:.3f},{g.y_min:.3f})")
    print(f"      覆盖 x[{g.x_min:.2f},{g.x_max:.2f}] y[{g.y_min:.2f},{g.y_max:.2f}] m")
    print(f"      free={free_px/total:.1%} occupied={occ_px/total:.1%} unknown={unk_px/total:.1%}")
    return grid, g


def main():
    ap = argparse.ArgumentParser(description="DXF 车道图 -> ROS2 静态地图 (PGM+YAML)")
    ap.add_argument("dxf", type=Path, help="输入 DXF 文件")
    ap.add_argument("-o", "--out-dir", type=Path, default=Path("maps"), help="输出目录")
    ap.add_argument("--name", default="lane_map", help="地图文件名前缀 (默认 lane_map)")
    ap.add_argument("--res", type=float, default=0.02, help="分辨率 m/px (默认 0.02)")
    ap.add_argument("--margin", type=float, default=0.10, help="场地外留白 m (默认 0.10)")
    ap.add_argument("--edge-width", type=float, default=0.04, help="边界墙栅格厚度 m (默认 0.04)")
    ap.add_argument("--marking-width", type=float, default=0.04, help="标线栅格宽度 m (默认 0.04)")
    ap.add_argument("--islands", choices=("filled", "outline", "free"), default="filled",
                    help="岛的处理: filled=整块占用(默认) / outline=只画轮廓 / free=可通行")
    ap.add_argument("--outside", choices=("unknown", "occupied", "free"), default="unknown",
                    help="场地外: unknown=灰(默认) / occupied=黑 / free=白")
    ap.add_argument("--lanes", action=argparse.BooleanOptionalAction, default=True,
                    help="把车道线画进主图（默认开；--no-lanes 关闭，得到纯障碍图）")
    ap.add_argument("--lane-width", type=float, default=0.02,
                    help="车道线栅格宽度 m (默认 0.02，即 1 px；想更醒目可用 0.04)")
    ap.add_argument("--parking", action=argparse.BooleanOptionalAction, default=True,
                    help="把停车位线画进主图（默认开；--no-parking 关闭）")
    ap.add_argument("--parking-width", type=float, default=0.02,
                    help="停车位线栅格宽度 m (默认 0.02，即 1 px)")
    ap.add_argument("--markings", action="store_true",
                    help="额外输出叠加全部道路标线的版本")
    ap.add_argument("--supersample", type=int, default=4, help="超采样倍数 (默认 4)")
    args = ap.parse_args()

    if not args.dxf.is_file():
        sys.exit(f"找不到文件: {args.dxf}")

    args.out_dir.mkdir(parents=True, exist_ok=True)
    base = args.out_dir / args.name
    build_map(args.dxf, base.with_suffix(".pgm"), base.with_suffix(".yaml"),
              res=args.res, margin=args.margin, edge_width=args.edge_width,
              island_mode=args.islands, outside_mode=args.outside,
              with_markings=False, marking_width=args.marking_width,
              with_lanes=args.lanes, lane_width=args.lane_width,
              with_parking=args.parking, parking_width=args.parking_width,
              supersample=args.supersample)

    if args.markings:
        mbase = args.out_dir / f"{args.name}_markings"
        build_map(args.dxf, mbase.with_suffix(".pgm"), mbase.with_suffix(".yaml"),
                  res=args.res, margin=args.margin, edge_width=args.edge_width,
                  island_mode=args.islands, outside_mode=args.outside,
                  with_markings=True, marking_width=args.marking_width,
                  with_lanes=False, lane_width=args.lane_width,
                  with_parking=False, parking_width=args.parking_width,
                  supersample=args.supersample)


if __name__ == "__main__":
    main()