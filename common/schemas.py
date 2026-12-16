"""Shared JSON message schemas between perception, fast/slow brains, and web_console.

All fields maintain backward compatibility with existing ROS 2 String(JSON) payloads.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, Optional


@dataclass
class LaneStateMsg:
    """车道识别状态消息 (/lane_detect/state)"""

    detected: bool = False                  # 是否检测到有效车道线
    mode: str = "ipm_curve"                 # 检测模式
    lock_state: str = "NONE"                # 锁定状态: DUAL / LEFT_ONLY / RIGHT_ONLY / NONE
    left_estimated: bool = False            # 左侧边线是否为单边推算
    right_estimated: bool = False           # 右侧边线是否为单边推算
    warm_start: bool = False                # 是否命中上一帧多项式热启动
    offset_px: float = 0.0                  # 横向偏差 (像素, 正值表示目标中心偏右)
    angle_deg: float = 0.0                  # 前瞻航向角偏差 (度)
    lateral_error: float = 0.0              # 归一化横向偏差 [-1.0, 1.0]
    angular_error: float = 0.0              # 前瞻航向角偏差 (弧度)
    curvature: float = 0.0                  # 鸟瞰二次曲线曲率 (1/px)
    confidence: float = 0.0                 # 置信度 [0.0, 1.0]
    infer_ms: float = 0.0                   # 单帧推理耗时 (ms)
    fps: float = 0.0                        # 实时帧率 (Hz)
    control_enabled: bool = False           # 是否允许输出控制量 (默认强制 False)
    ts: float = 0.0                         # Unix 时间戳 (s)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass
class SemanticAnchorMsg:
    """慢脑 3D 语义锚定消息 (/voxguard/semantic_anchors)"""

    command: str = ""                       # 原始自然语言指令
    label: str = ""                         # 目标语义标签
    safety_radius_m: float = 1.0            # 语义安全膨胀半径 (m)
    bbox_320x240: Optional[List[int]] = None  # 320x240 坐标系下 [x1, y1, x2, y2]
    anchor_map: Optional[List[float]] = None  # map 坐标系下 [x, y, z] (m)
    t0_stamp: float = 0.0                   # 图像采集时刻 t0 (s, 用于历史 TF 与轨迹回溯)
    source_topic: str = ""                  # 本次推理使用的图像话题
    prompt_ms: float = 0.0                  # VLM 编码耗时 (ms)
    decode_ms: float = 0.0                  # VLM 解码耗时 (ms)
    total_ms: float = 0.0                   # 慢脑端到端耗时 (ms)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass
class TrackedTargetMsg:
    """快脑 30Hz 动态追踪目标 (/voxguard/tracker_markers 内的单个目标)"""

    track_id: int = 0                       # 追踪器唯一 ID
    x: float = 0.0                          # map 坐标系 X (m)
    y: float = 0.0                          # map 坐标系 Y (m)
    vx: float = 0.0                         # X 方向速度 (m/s)
    vy: float = 0.0                         # Y 方向速度 (m/s)
    state: str = "ACTIVE"                   # ACTIVE / COASTING / LOST
    has_semantic: bool = False              # 是否已绑定慢脑语义锚点
    label: str = ""                         # 语义标签
    safety_radius_m: float = 0.0            # 安全圈半径 (m)
    occluded_for_s: float = 0.0             # 遮挡持续时长 (s)
    extra: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)
