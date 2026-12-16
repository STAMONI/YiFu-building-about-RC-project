#!/usr/bin/env bash
set -euo pipefail
if [[ $# != 1 || ! $1 =~ ^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$ ]]; then
    printf '用法: %s 实验名（字母、数字、下划线、连字符）\n' "$0" >&2
    exit 2
fi
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
minimum=${VOXGUARD_BAG_MIN_FREE_GIB:-5}
[[ $minimum =~ ^[1-9][0-9]{0,5}$ ]] || { echo 'VOXGUARD_BAG_MIN_FREE_GIB 必须是正整数' >&2; exit 2; }
mkdir -p "$root/bags"
free_kib=$(df -Pk -- "$root/bags" | awk 'NR==2 {print $4}')
if ((free_kib < minimum * 1024 * 1024)); then
    printf '空间不足，录包要求至少 %s GiB 可用\n' "$minimum" >&2
    exit 1
fi
if [[ -z ${ROS_DISTRO:-} ]]; then
    set +u
    source /opt/ros/humble/setup.bash
    set -u
fi
command -v ros2 >/dev/null || { echo '找不到 ros2' >&2; exit 1; }
bag="$root/bags/$(date +%Y%m%d_%H%M%S_%N)_$1"
topics=(/tf /tf_static /odometry/filtered /odom /cmd_vel /scan /plan /local_costmap/costmap
        /voxguard/semantic_anchors /voxguard/slow_brain_status /voxguard/tracked_obstacles /voxguard/tracker_markers
        /voxguard/safety_zones_cloud)
qos=$(mktemp)
trap 'rm -f -- "$qos"' EXIT
cat > "$qos" <<'YAML'
/tf_static:
  reliability: reliable
  durability: transient_local
  history: keep_last
  depth: 100
/scan:
  reliability: best_effort
  durability: volatile
  history: keep_last
  depth: 10
YAML
printf '录包目录 %s\n使用 Ctrl+C 结束并写入元数据\n' "$bag"
trap ':' INT
rc=0
ros2 bag record -o "$bag" --qos-profile-overrides-path "$qos" "${topics[@]}" || rc=$?
if [[ -f $bag/metadata.yaml ]]; then
    du -sh -- "$bag"
    ros2 bag info "$bag" | awk '/Duration:/ {print}'
    ((rc == 130)) && rc=0
else
    printf '录包未生成完整元数据（退出码 %s）\n' "$rc" >&2
    ((rc != 0)) || rc=1
fi
exit "$rc"
