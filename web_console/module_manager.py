"""Apollo Dreamview-style Module Controller with dual-camera independent sub-controls."""
import glob
import os
from pathlib import Path
import subprocess
import time


LD06_PORT = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"


def find_usb_camera_dev() -> str:
    for pat in ("/dev/v4l/by-id/*Astra*-video-index0", "/dev/v4l/by-id/*-video-index0"):
        for m in sorted(glob.glob(pat)):
            real = os.path.realpath(m)
            base = os.path.basename(real)
            nf = f"/sys/class/video4linux/{base}/name"
            if os.path.isfile(nf) and "vi-output" in open(nf, errors="ignore").read().lower():
                continue
            return real
    for v in sorted(glob.glob("/dev/video*")):
        base = os.path.basename(v)
        nf = f"/sys/class/video4linux/{base}/name"
        if os.path.isfile(nf) and "vi-output" in open(nf, errors="ignore").read().lower():
            continue
        return v
    return ""


def has_csi_camera() -> bool:
    for nf in glob.glob("/sys/class/video4linux/video*/name"):
        try:
            if "vi-output" in open(nf, errors="ignore").read().lower():
                return True
        except Exception:
            pass
    return False


class ModuleManager:
    def __init__(self, root_dir: Path):
        self.root = root_dir
        self.logs = root_dir / "logs"
        self.logs.mkdir(parents=True, exist_ok=True)
        self.last_errors: dict[str, str] = {}
        self._status_cache = None
        self._status_cache_ts = 0.0
        self.slam_mode: str = (
            "rgbd_fusion" if self._find_pids(["fusion_rtabmap.launch.py", "start_fusion_mapping.sh"]) else "ekf_fusion"
        )
        self.specs = {
            "slam": {
                "label": "2D 雷达建图 (SLAM)",
                "desc": "LD06 + 支架滤波 + IMU EKF + slam_toolbox",
                "cmd": [str(Path(__file__).resolve().parent.parent / "scripts/start_stable_mapping.sh"), "--fg"],
                "check_patterns": [
                    "scripts/start_stable_mapping.sh",
                    "stable_mapping.launch.py",
                    "slam_mapping/scripts/start_mapping.sh",
                    "slam_mapping/scripts/start_fusion_mapping.sh",
                    "scripts/start_fusion_slam.sh",
                    "fusion_slam.launch.py",
                    "ekf_node",
                    "async_slam_toolbox_node", "imu_scan_localizer.py", "__node:=map_server", "__node:=amcl", "lifecycle_manager_localization",
                    "rtabmap_slam",
                    "astra_camera_node",
                    "fusion_rtabmap.launch.py",
                ],
                "kill_patterns": [
                    "scripts/start_stable_mapping.sh",
                    "stable_mapping.launch.py",
                    "slam_mapping/scripts/start_mapping.sh",
                    "slam_mapping/scripts/start_fusion_mapping.sh",
                    "scripts/start_fusion_slam.sh",
                    "fusion_slam.launch.py",
                    "sensors_and_tf.launch.py",
                    "ld06_slam.launch.py",
                    "ekf_node",
                    "c63a_imu_node.py",
                    "sensors/ld06/scripts/ros_scan_node.py",
                    "slam_mapping/scripts/scan_adapter.py",
                    "rf2o_laser_odometry_node",
                    "async_slam_toolbox_node",
                    "imu_scan_localizer.py",
                    "scan_to_map_snap.py",
                    "global_scan_match_init.py",
                    "__node:=map_server",
                    "__node:=amcl",
                    "lifecycle_manager_localization",
                    "static_tf_laser",
                    "static_tf_imu",
                    "static_tf_camera",
                    "foxglove_bridge",
                    "rtabmap_slam",
                    "astra_camera_node",
                    "fusion_rtabmap.launch.py",
                ],
                "log": self.logs / "slam.log",
            },
            "vision_csi": {
                "label": "CAM1 高速车道线",
                "desc": "CSI IMX219 · 双模车道识别",
                "cmd": [
                    "bash", "-lc",
                    f"source /opt/ros/humble/setup.bash && exec python3 {Path(__file__).resolve().parent.parent}/perception/lane_vision/nodes/csi_lane_node.py",
                ],
                "check_patterns": ["csi_lane_node.py", "csi_camera_node.py", "--role csi_lane"],
                "kill_patterns": ["csi_lane_node.py", "csi_camera_node.py", "--role csi_lane"],
                "log": self.logs / "csi_lane.log",
            },
            "vision_orbbec": {
                "label": "Orbbec YOLO+深度",
                "desc": "Astra Pro · TRT车道线 + YOLOv8n + 深度",
                "cmd": [
                    str(root_dir / "vision_lane/start_lane.sh"),
                    "--role", "both", "--source", "usb", "--backend", "auto",
                ],
                "check_patterns": ["--role both"],
                "kill_patterns": ["--role both"],
                "log": self.logs / "lane_orbbec.log",
            },
            "vision": {
                "label": "视觉感知 (Orbbec 深度)",
                "desc": "Orbbec · TRT车道线 + YOLO + 深度",
                "cmd": [],
                "check_patterns": ["vision_lane/lane_node.py"],
                "kill_patterns": ["vision_lane/lane_node.py"],
                "log": self.logs / "lane_orbbec.log",
            },
            "autonomy": {
                "label": "决策与底盘 (FSM+UART)",
                "desc": "PID巡线 + 25cm防撞 + UART",
                "cmd": [str(root_dir / "chassis_ctrl/start_autonomy.sh")],
                "check_patterns": ["chassis_ctrl/autonomy_node.py"],
                "kill_patterns": ["chassis_ctrl/autonomy_node.py"],
                "log": self.logs / "autonomy.log",
            },
            "voice": {
                "label": "AI 语音交互 (Voice)",
                "desc": "USB声卡 + CH340离线语音",
                "cmd": [str(root_dir / "voice_ai/start_voice.sh")],
                "check_patterns": ["voice_ai/voice_node.py"],
                "kill_patterns": ["voice_ai/voice_node.py"],
                "log": self.logs / "voice.log",
            },
            "bag_record": {
                "label": "赛道数据录制 (Bag)",
                "desc": "ros2 bag record 离线回放源",
                "cmd": [str(root_dir / "scripts/record_bag.sh")],
                "check_patterns": ["ros2 bag record"],
                "kill_patterns": ["ros2 bag record", "scripts/record_bag.sh"],
                "log": self.logs / "bag_record.log",
            },
        }
        self._topic_active_fn = None

    def set_topic_active_fn(self, fn) -> None:
        self._topic_active_fn = fn

    def detect_module_running(self, name: str, pids: list[int]) -> bool:
        if len(pids) > 0:
            return True
        if name == "vision_csi" and len(self._find_pids(["csi_lane_node.py", "csi_camera_node.py"])) > 0:
            return True
        if name == "vision_orbbec" and len(self._find_pids(["astra_camera_node", "astra_camera"])) > 0:
            return True
        if self._topic_active_fn is not None:
            try:
                if self._topic_active_fn(name):
                    return True
            except Exception:
                pass
        return False

    @staticmethod
    def _find_pids(patterns: list[str]) -> list[int]:
        pids = set()
        my_pid = os.getpid()
        try:
            for entry in os.listdir("/proc"):
                if not entry.isdigit():
                    continue
                pid = int(entry)
                if pid == my_pid:
                    continue
                try:
                    raw = open(f"/proc/{pid}/cmdline", "rb").read()
                    if not raw:
                        continue
                    cmd = raw.replace(b"\x00", b" ").decode("utf-8", errors="ignore")
                    for pat in patterns:
                        if pat in cmd:
                            pids.add(pid)
                            break
                except Exception:
                    continue
        except Exception:
            pass
        return sorted(pids)

    @staticmethod
    def _tail_log(log_path: Path, n: int = 12) -> list[str]:
        if not log_path.is_file():
            return []
        try:
            lines = [ln.rstrip() for ln in log_path.read_text(encoding="utf-8", errors="ignore").splitlines() if ln.strip()]
            return lines[-n:]
        except Exception:
            return []

    def _extract_log_error(self, log_path: Path) -> str:
        lines = self._tail_log(log_path, 15)
        for ln in reversed(lines):
            low = ln.lower()
            if any(k in low for k in ("error", "absent", "failed", "exception", "unreadable", "denied", "in use", "missing")):
                return ln[-140:]
        return lines[-1][-140:] if lines else ""

    def _is_fusion_running(self) -> bool:
        return bool(self._find_pids(["astra_camera_node", "fusion_rtabmap.launch.py", "start_fusion_mapping.sh", "fusion_slam.launch.py", "start_fusion_slam.sh", "stable_mapping.launch.py", "start_stable_mapping.sh"]))

    @staticmethod
    def _has_usb_vid_pid(vid: str, pid: str) -> bool:
        vid_l, pid_l = vid.lower(), pid.lower()
        base = "/sys/bus/usb/devices"
        try:
            for dev in os.listdir(base):
                vp = os.path.join(base, dev, "idVendor")
                pp = os.path.join(base, dev, "idProduct")
                if not (os.path.isfile(vp) and os.path.isfile(pp)):
                    continue
                try:
                    v = open(vp, "r", encoding="utf-8", errors="ignore").read().strip().lower()
                    q = open(pp, "r", encoding="utf-8", errors="ignore").read().strip().lower()
                    if v == vid_l and q == pid_l:
                        return True
                except OSError:
                    continue
        except OSError:
            return False
        return False

    def preflight_check(self, name: str) -> tuple[str, str]:
        if name == "slam":
            if not os.path.exists(LD06_PORT):
                return "error", "未检测到 LD06 激光雷达串口（雷达未插上或 USB 松动）"
            if not os.access(LD06_PORT, os.R_OK):
                return "error", f"LD06 串口无读取权限：{LD06_PORT}"
            if self.slam_mode == "rgbd_fusion":
                if not self._has_usb_vid_pid("2bc5", "0403"):
                    return "error", "融合建图需要 Astra Pro 深度相机 (2bc5:0403)，当前未检测到"
            return "ok", ""
        if name == "vision_csi":
            # CSI CAM1 temporarily disabled / removed by user — do not raise preflight error
            return "ok", ""
        if name == "vision_orbbec":
            if self._is_fusion_running():
                return "ok", ""
            if self._has_usb_vid_pid("2bc5", "0403") or self._has_usb_vid_pid("2bc5", "0501"):
                return "ok", ""
            usb_cam = find_usb_camera_dev()
            if not usb_cam:
                return "error", "未检测到 Orbbec USB 摄像头（请检查 USB 连接）"
            if not os.access(usb_cam, os.R_OK | os.W_OK):
                return "error", f"摄像头 {usb_cam} 无访问权限"
            return "ok", ""
        if name == "vision":
            if not has_csi_camera() and not find_usb_camera_dev() and not self._is_fusion_running() and not self._has_usb_vid_pid("2bc5", "0403"):
                return "error", "未检测到任何摄像头（CAM1 与 Orbbec USB 均未就绪）"
            return "ok", ""
        if name == "autonomy":
            missing = []
            if not os.path.exists(LD06_PORT):
                missing.append("雷达未接(防撞未激活)")
            if not has_csi_camera() and not find_usb_camera_dev() and not self._is_fusion_running():
                missing.append("相机未接")
            if missing:
                return "warn", "依赖提示：" + "，".join(missing)
            return "ok", ""
        if name == "voice":
            has_audio = self._has_usb_vid_pid("0c76", "161f")
            has_ch = self._has_usb_vid_pid("1a86", "7523")
            if not has_audio:
                r_ar = subprocess.run(["arecord", "-l"], capture_output=True, text=True)
                has_audio = ("USB Audio" in (r_ar.stdout or "")) or ("USB PnP Audio" in (r_ar.stdout or ""))
            non_lidar_usb = [p for p in Path("/dev").glob("ttyUSB*") if str(p) != LD06_PORT]
            has_serial = (has_ch) or bool(non_lidar_usb)
            if not has_audio and not has_serial:
                return "error", "未检测到 AI 语音模块（USB 声卡与 CH340 均未接入）"
            if not has_serial:
                return "warn", "仅检测到 USB 音频，未检测到 CH340 串口"
            return "ok", ""
        return "ok", ""

    def get_all_status(self, force: bool = False) -> dict:
        now = time.monotonic()
        if not force and self._status_cache is not None and (now - self._status_cache_ts) < 5.0:
            return self._status_cache
        out = {}
        csi_run = self.detect_module_running("vision_csi", self._find_pids(self.specs["vision_csi"]["check_patterns"]))
        orb_run = self.detect_module_running("vision_orbbec", self._find_pids(self.specs["vision_orbbec"]["check_patterns"]))

        for name in ("slam", "vision", "vision_csi", "vision_orbbec", "autonomy", "voice", "bag_record"):
            spec = self.specs[name]
            pids = self._find_pids(spec["check_patterns"])
            running = (csi_run or orb_run) if name == "vision" else self.detect_module_running(name, pids)
            pf_level, pf_msg = self.preflight_check(name)
            if name == "vision":
                recent_logs = (
                    ["=== CAM1 (CSI 高速车道线) ==="] + self._tail_log(self.specs["vision_csi"]["log"], 6)
                    + ["=== Orbbec (YOLO + 深度) ==="] + self._tail_log(self.specs["vision_orbbec"]["log"], 6)
                )
            else:
                recent_logs = self._tail_log(spec["log"], 12)
            last_err = self.last_errors.get(name, "")

            if running:
                health = "warn" if pf_level == "warn" else "running"
                err_msg = pf_msg if pf_level == "warn" else ""
                if pf_level == "ok":
                    self.last_errors.pop(name, None)
            else:
                if pf_level == "error":
                    health = "error"
                    err_msg = pf_msg
                elif pf_level == "ok" and last_err and ("未检测到" in last_err):
                    # Hardware hot-plugged back in: auto-clear stale missing-hardware error
                    self.last_errors.pop(name, None)
                    health = "stopped"
                    err_msg = ""
                elif last_err:
                    health = "error"
                    err_msg = last_err
                else:
                    health = "stopped"
                    err_msg = pf_msg if pf_level == "warn" else ""

            if name == "slam" and running:
                if self._find_pids(["mode:=localization", "/opt/ros/humble/lib/nav2_amcl/amcl"]):
                    self.slam_mode = "localization"
                elif self._find_pids(["stable_mapping.launch.py", "scripts/start_stable_mapping.sh", "fusion_slam.launch.py", "scripts/start_fusion_slam.sh", "ekf_node"]):
                    self.slam_mode = "ekf_fusion"
                elif self._find_pids(["fusion_rtabmap.launch.py", "start_fusion_mapping.sh"]):
                    self.slam_mode = "rgbd_fusion"
                elif self.slam_mode == "localization":
                    self.slam_mode = "normal"

            desc = (
                "AMCL 2D 激光定位" if (name == "slam" and self.slam_mode == "localization")
                else ("EKF融合(雷达+深度+IMU+Foxglove)" if (name == "slam" and self.slam_mode == "ekf_fusion")
                else ("Astra Pro 深度 + LD06 + RTAB-Map" if (name == "slam" and self.slam_mode == "rgbd_fusion") else spec["desc"]))
            )
            entry = {
                "name": name,
                "label": spec["label"],
                "desc": desc,
                "running": running,
                "health": health,
                "error_msg": err_msg,
                "pids": pids[:4],
                "recent_logs": recent_logs,
                "mode": (self.slam_mode if name == "slam" else None),
            }
            if name == "vision":
                entry["sub"] = {
                    "csi": csi_run,
                    "orbbec": orb_run,
                    "csi_available": has_csi_camera(),
                    "orbbec_available": bool(find_usb_camera_dev() or self._is_fusion_running()),
                }
            out[name] = entry
        self._status_cache = out
        self._status_cache_ts = time.monotonic()
        return out

    def set_slam_mode(self, mode: str) -> dict:
        if mode not in ("normal", "rgbd_fusion", "ekf_fusion"):
            return {"ok": False, "error": f"未知建图模式: {mode}"}
        was_running = len(self._find_pids(self.specs["slam"]["check_patterns"])) > 0
        orb_was_running = len(self._find_pids(self.specs["vision_orbbec"]["check_patterns"])) > 0
        self.slam_mode = mode
        if was_running:
            self.stop_module("slam")
            time.sleep(0.30)
            res = self.start_module("slam")
            if mode == "normal" and orb_was_running and find_usb_camera_dev():
                self.stop_module("vision_orbbec")
                time.sleep(0.3)
                self.start_module("vision_orbbec")
            return res
        return {"ok": True, "mode": self.slam_mode, "modules": self.get_all_status(force=True)}

    def start_module(self, name: str) -> dict:
        if name == "all":
            errors = []
            for k in ("slam", "vision_orbbec", "autonomy", "voice"):  # vision_csi temporarily disabled
                r = self.start_module(k)
                if not r.get("ok") and r.get("error"):
                    errors.append(f"[{k}] {r['error']}")
            return {"ok": len(errors) == 0, "error": "；".join(errors), "modules": self.get_all_status(force=True)}

        if name == "vision":
            errs = []
            ok_any = False
            for sub in ("vision_orbbec",):  # vision_csi temporarily disabled
                r = self.start_module(sub)
                if r.get("ok"):
                    ok_any = True
                elif r.get("error"):
                    errs.append(f"[{self.specs[sub]['label']}] {r['error']}")
            return {"ok": ok_any, "error": "；".join(errs), "modules": self.get_all_status(force=True)}

        spec = self.specs.get(name)
        if not spec:
            return {"ok": False, "error": f"未知模块: {name}"}

        pf_level, pf_msg = self.preflight_check(name)
        if pf_level == "error":
            self.last_errors[name] = pf_msg
            return {"ok": False, "error": pf_msg, "modules": self.get_all_status(force=True)}

        if self._find_pids(spec["check_patterns"]):
            self.last_errors.pop(name, None)
            return {"ok": True, "already_running": True, "modules": self.get_all_status(force=True)}

        self.last_errors.pop(name, None)
        run_cmd = list(spec["cmd"])
        if name == "slam" and self.slam_mode == "ekf_fusion":
            run_cmd = [str(Path(__file__).resolve().parent.parent / "scripts/start_stable_mapping.sh"), "--fg"]
        elif name == "slam" and self.slam_mode == "rgbd_fusion":
            run_cmd = [str(self.root / "slam_mapping/scripts/start_fusion_mapping.sh")]
            # Only switch Orbbec YOLO to ros_topic; CAM1 CSI keeps running uninterrupted!
            if self._find_pids(self.specs["vision_orbbec"]["check_patterns"]):
                self.stop_module("vision_orbbec")
                time.sleep(0.4)
                v_log = open(self.specs["vision_orbbec"]["log"], "wb")
                subprocess.Popen(
                    [
                        str(self.root / "vision_lane/start_lane.sh"),
                        "--role", "both", "--source", "ros_topic", "--backend", "auto",
                    ],
                    stdout=v_log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                    start_new_session=True, close_fds=True,
                )
        elif name == "vision_orbbec" and self._is_fusion_running():
            run_cmd = [
                str(self.root / "vision_lane/start_lane.sh"),
                "--role", "both", "--source", "ros_topic", "--backend", "auto",
            ]

        with open(spec["log"], "wb") as log_f:
            subprocess.Popen(
                run_cmd,
                stdout=log_f,
                stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL,
                start_new_session=True,
                close_fds=True,
            )
        time.sleep(0.35)
        if not self._find_pids(spec["check_patterns"]):
            err = self._extract_log_error(spec["log"]) or f"{spec['label']} 启动后异常退出，请查看日志"
            self.last_errors[name] = err
            return {"ok": False, "error": err, "modules": self.get_all_status(force=True)}

        return {"ok": True, "modules": self.get_all_status(force=True)}

    def stop_module(self, name: str) -> dict:
        if name == "all":
            for k in ("bag_record", "voice", "autonomy", "vision", "slam"):
                self.stop_module(k)
            return {"ok": True, "modules": self.get_all_status(force=True)}
        if name == "vision":
            for sub in ("vision_orbbec",):  # vision_csi temporarily disabled
                self.stop_module(sub)
            subprocess.run(["pkill", "-f", "vision_lane/lane_node.py"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return {"ok": True, "modules": self.get_all_status(force=True)}
        spec = self.specs.get(name)
        if not spec:
            return {"ok": False, "error": f"未知模块: {name}"}
        self.last_errors.pop(name, None)
        if spec["kill_patterns"]:
            import os as _os, signal as _signal
            protect = ("web_console/server.py", "web_console/expo_server.py", "scan_bracket_filter_node.py")
            my_pid = _os.getpid()
            def _find_kill_pids():
                hits = []
                for ent in _os.scandir("/proc"):
                    if not ent.name.isdigit():
                        continue
                    pid = int(ent.name)
                    if pid == my_pid:
                        continue
                    try:
                        cmd = open(f"/proc/{pid}/cmdline", "rb").read().replace(b"\x00", b" ").decode("utf-8", errors="ignore")
                    except Exception:
                        continue
                    if not cmd.strip() or any(p in cmd for p in protect):
                        continue
                    if any(pat in cmd for pat in spec["kill_patterns"]):
                        hits.append(pid)
                return hits
            pids = _find_kill_pids()
            for pid in pids:
                try:
                    _os.kill(pid, _signal.SIGTERM)
                except ProcessLookupError:
                    pass
            deadline = time.monotonic() + (2.5 if name == "slam" else 0.8)
            while time.monotonic() < deadline:
                if not _find_kill_pids():
                    break
                time.sleep(0.15)
            rem = _find_kill_pids()
            for pid in rem:
                try:
                    _os.kill(pid, _signal.SIGKILL)
                except ProcessLookupError:
                    pass
            if rem:
                time.sleep(0.25)
            if name == "slam":
                real_dev = _os.path.realpath(LD06_PORT) if _os.path.exists(LD06_PORT) else "/dev/ttyUSB0"
                for _ in range(12):
                    r_fu = subprocess.run(["fuser", "-s", real_dev], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    if r_fu.returncode != 0:
                        break
                    time.sleep(0.15)
        time.sleep(0.20)
        return {"ok": True, "modules": self.get_all_status(force=True)}
