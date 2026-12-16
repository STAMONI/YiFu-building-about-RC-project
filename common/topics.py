"""Centralized ROS 2 topic names for VoxGuard (single source of truth)."""

# Cameras & Perception
TOPIC_CSI_IMAGE_RAW = "/csi_camera/image_raw"
TOPIC_ORBBEC_COLOR_RAW = "/camera/color/image_raw"
TOPIC_ORBBEC_DEPTH_RAW = "/camera/depth/image_raw"
TOPIC_ORBBEC_CAMERA_INFO = "/camera/color/camera_info"

# Lane Vision
TOPIC_LANE_DEBUG_IMAGE = "/lane_detect/image_debug"
TOPIC_LANE_STATE = "/lane_detect/state"

# LiDAR & SLAM
TOPIC_SCAN_RAW = "/scan_raw"
TOPIC_SCAN = "/scan"
TOPIC_MAP = "/map"

# VoxGuard Fast-Slow Brain
TOPIC_VOX_COMMAND = "/voxguard/command"
TOPIC_VOX_SEMANTIC_ANCHORS = "/voxguard/semantic_anchors"
TOPIC_VOX_SLOW_BRAIN_STATUS = "/voxguard/slow_brain_status"
TOPIC_VOX_TRACKER_MARKERS = "/voxguard/tracker_markers"
TOPIC_VOX_TRACKED_OBSTACLES = "/voxguard/tracked_obstacles"
TOPIC_VOX_SAFETY_ZONES_CLOUD = "/voxguard/safety_zones_cloud"
TOPIC_VOX_REGROUND_TRIGGER = "/voxguard/reground_trigger"
TOPIC_VOX_DETECTED_CLUSTERS = "/voxguard/detected_clusters"

# Chassis Control (safety-gated)
TOPIC_CMD_VEL = "/cmd_vel"
