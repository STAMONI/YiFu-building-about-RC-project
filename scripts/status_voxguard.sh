#!/usr/bin/env bash
set -u
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
row() {
    local color=32
    case "$1" in WARN) color=33;; DOWN) color=31;; esac
    if [[ -t 1 && -z ${NO_COLOR:-} ]]; then printf '\033[%sm%-5s\033[0m %-23s %s\n' "$color" "$1" "$2" "$3"
    else printf '%-5s %-23s %s\n' "$1" "$2" "$3"; fi
}
printf '%-5s %-23s %s\n' 状态 项目 读数
mode=$(timeout 0.25 nvpmodel -q 2>/dev/null | head -1)
case "$mode" in *MAXN_SUPER*|*25W*) row OK 功耗 "$mode";; *) row WARN 功耗 "${mode:---}（未确认是 MAXN_SUPER 档）";; esac
mem=$(awk '/^MemAvailable:/ {a=$2} /^SwapTotal:/ {s=$2} /^SwapFree:/ {f=$2} END {printf "%.2f %.0f",a/1048576,(s-f)/1024}' /proc/meminfo)
read -r avail swap <<< "$mem"
state=OK
awk -v m="$avail" 'BEGIN{exit !(m<1.2)}' && state=WARN
row "$state" 内存 "可用 $avail GiB | Swap 已用 $swap MiB"
for sensor in cpu gpu; do
    value=
    for zone in /sys/class/thermal/thermal_zone*; do
        read -r kind < "$zone/type" || continue
        if [[ ${kind,,} == "$sensor"* ]] && read -r value < "$zone/temp"; then break; fi
    done
    if [[ $value =~ ^-?[0-9]+$ ]]; then
        state=OK; ((value > 75000)) && state=WARN
        row "$state" "$sensor 温度" "$(awk -v n="$value" 'BEGIN{printf "%.1f °C",n/1000}')"
    else row WARN "$sensor 温度" --; fi
done
listeners=$(ss -ltnpH '( sport = :11435 or sport = :8080 or sport = :8082 )' 2>/dev/null)
listener() { awk -v p=":$1" '$4 ~ p "$"' <<< "$listeners"; }
pid_of() { sed -n 's/.*pid=\([0-9]*\).*/\1/p' <<< "$1" | head -1; }
llama=$(pid_of "$(listener 11435)")
backend=未知
if [[ -n $llama && -r /proc/$llama/cmdline ]]; then
    args=$(tr '\0' '\n' < "/proc/$llama/cmdline")
    if grep -Fxq -- --no-mmproj-offload <<< "$args"; then backend='--no-mmproj-offload 保底'
    elif grep -Eq '^(llama-server|.*/llama-server)$' <<< "$args"; then
        backend='允许 mmproj GPU offload'
    fi
fi
health=$(curl --noproxy '*' -fsS --max-time 0.22 http://127.0.0.1:11435/health 2>/dev/null)
if [[ $health == *'"ok"'* ]]; then row OK 'llama-server :11435' "PID ${llama:---} | $backend"
elif [[ -n $(listener 11435) ]]; then row WARN 'llama-server :11435' "PID ${llama:---} | health 未就绪 | $backend"
else row DOWN 'llama-server :11435' '未监听'; fi
for service in csi_camera slow_brain dynamic_tracker fast_detector; do
    pattern=$service
    [[ $service == slow_brain ]] && pattern=semantic_grounding
    pids=$(pgrep -f "^[^ ]*(python[^ ]*|/)[^ ]* .*[/ ]${pattern}_node\.py([[:space:]]|$)" | paste -sd, -)
    if [[ -n $pids ]]; then row OK "$service" "PID $pids"; else row DOWN "$service" '未发现进程'; fi
done
for port in 8080; do
    info=$(listener "$port")
    if [[ -n $info ]]; then row OK "Web :$port" "监听中 | PID $(pid_of "$info")"
    else row DOWN "Web :$port" '未监听'; fi
done
latest=$(tail -n 400 "$root/logs/slow_brain.log" 2>/dev/null |
    sed -nE 's/.*label=([^,]+),.*margin=([0-9.]+)m.*prompt=([0-9.]+)ms decode=([0-9.]+)ms total=([0-9.]+)ms.*/label=\1 | margin=\2 m | prompt=\3 ms | decode=\4 ms | total=\5 ms/p' | tail -1)
if [[ -n $latest ]]; then row OK '最近慢脑推理' "$latest"; else row WARN '最近慢脑推理' '未找到完整记录'; fi
rgb=${VOXGUARD_RGB_TOPIC:-/csi_camera/image_raw}
sample=$(timeout -k 0.1 2.1 bash -c '
    if [[ -z ${ROS_DISTRO:-} ]]; then source /opt/ros/humble/setup.bash; fi
    exec python3 -B - "$@"
' bash "$rgb" /scan /local_costmap/costmap 2>/dev/null <<'PY'
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import Image, LaserScan

rclpy.init(args=[])
node = Node("voxguard_status_probe")
topics = sys.argv[1:]
samples = {topic: [] for topic in topics}
for topic, cls in zip(topics, (Image, LaserScan, OccupancyGrid)):
    node.create_subscription(cls, topic, lambda _, key=topic: samples[key].append(time.monotonic()),
                             qos_profile_sensor_data)
deadline = time.monotonic() + 0.78
while time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.04)
for topic, times in samples.items():
    publishers = node.count_publishers(topic)
    if len(times) > 1 and times[-1] > times[0]:
        print(f"OK\t{topic}\t~{(len(times)-1)/(times[-1]-times[0]):.1f} Hz ({len(times)} 帧)")
    elif times or publishers:
        print(f"WARN\t{topic}\t{publishers} 发布者 / {len(times)} 帧，频率待确认")
    else:
        print(f"DOWN\t{topic}\t采样窗内未发现发布者或帧")
node.destroy_node()
rclpy.shutdown()
PY
)
if [[ -z $sample ]]; then
    for topic in "$rgb" /scan /local_costmap/costmap; do row WARN "$topic" 'ROS 采样超时或不可用'; done
else
    while IFS=$'\t' read -r state topic value; do row "$state" "$topic" "$value"; done <<< "$sample"
fi
