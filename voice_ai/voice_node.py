#!/usr/bin/env python3
"""LOBOROBOT CI1302 AI Voice Module Node (Bidirectional AA 55 XX YY FB @ 115200 + USB Mic Monitor)."""
import argparse
import json
import subprocess
import threading
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

import urllib.request
from ch340_user import Ch340UserReader
from asr_engine import OfflineChineseASR


# 创乐博 CI1302 出厂固件 V00729 精确协议表 (115200 8N1, AA 55 B2 B3 FB)
RX_FRAMES = {
    (0x01, 0x00): ("上电播报", None),
    (0x02, 0x00): ("退出唤醒", None),
    (0x03, 0x00): ("唤醒: 小创小创", None),
    (0x04, 0x00): ("增大音量", None),
    (0x05, 0x00): ("减小音量", None),
    (0x00, 0x01): ("前进", {"mode": "MANUAL", "estop": False, "linear": 0.25, "angular": 0.0}),
    (0x00, 0x02): ("后退", {"mode": "MANUAL", "estop": False, "linear": -0.20, "angular": 0.0}),
    (0x00, 0x03): ("左转", {"mode": "MANUAL", "estop": False, "linear": 0.15, "angular": 0.75}),
    (0x00, 0x04): ("右转", {"mode": "MANUAL", "estop": False, "linear": 0.15, "angular": -0.75}),
    (0x00, 0x09): ("停止/停下", {"estop": True}),
    (0x00, 0x0A): ("立正(解除急停)", {"estop": False, "mode": "MANUAL"}),
    (0x00, 0x0D): ("加速", {"_speed_delta": 0.05}),
    (0x00, 0x0E): ("减速", {"_speed_delta": -0.05}),
    (0x00, 0x65): ("开启颜色识别", {"_enable_yolo": True}),
    (0x00, 0x66): ("开启巡线功能(自动)", {"mode": "AUTO", "estop": False}),
    (0x00, 0x68): ("开启避障功能(自动)", {"mode": "AUTO", "estop": False}),
}

# Jetson -> CI1302 主动播报协议帧
TX_SPEAK = {
    "obstacle":    (bytes([0xAA, 0x55, 0xFF, 0x05, 0xFB]), "前方有障碍物"),
    "parked":      (bytes([0xAA, 0x55, 0xFF, 0x06, 0xFB]), "完成泊车"),
    "restart":     (bytes([0xAA, 0x55, 0xFF, 0x07, 0xFB]), "重新出发"),
    "turn_left":   (bytes([0xAA, 0x55, 0xFF, 0x08, 0xFB]), "识别到左转"),
    "turn_right":  (bytes([0xAA, 0x55, 0xFF, 0x09, 0xFB]), "识别到右转"),
    "stop_sign":   (bytes([0xAA, 0x55, 0xFF, 0x0A, 0xFB]), "识别到停车"),
    "red_light":   (bytes([0xAA, 0x55, 0xFF, 0x0B, 0xFB]), "识别到红灯"),
    "green_light": (bytes([0xAA, 0x55, 0xFF, 0x0C, 0xFB]), "识别到绿灯"),
    "uturn":       (bytes([0xAA, 0x55, 0xFF, 0x0D, 0xFB]), "识别到掉头"),
    "turn":        (bytes([0xAA, 0x55, 0xFF, 0x0E, 0xFB]), "识别到转弯"),
    "welcome":     (bytes([0xAA, 0x55, 0xFF, 0x0F, 0xFB]), "欢迎你"),
    "vol_min":     (bytes([0xAA, 0x55, 0x08, 0x00, 0xFB]), "最小音量"),
    "vol_down":    (bytes([0xAA, 0x55, 0x05, 0x00, 0xFB]), "减小音量"),
    "vol_up":      (bytes([0xAA, 0x55, 0x04, 0x00, 0xFB]), "增大音量"),
    "vol_mid":     (bytes([0xAA, 0x55, 0x07, 0x00, 0xFB]), "中等音量"),
    "vol_max":     (bytes([0xAA, 0x55, 0x06, 0x00, 0xFB]), "最大音量"),
    "unmute":      (bytes([0xAA, 0x55, 0x09, 0x00, 0xFB]), "开启播报"),
    "mute":        (bytes([0xAA, 0x55, 0x0A, 0x00, 0xFB]), "关闭播报"),
}


RULES_FILE = Path(__file__).resolve().parent / "custom_rules.json"


class VoiceAINode(Node):
    def __init__(self, baud: int, audio_card: str):
        super().__init__("voice_ai_node")
        self.audio_card = audio_card
        self.baud = baud
        self.base_speed = 0.25

        self.pub_control = self.create_publisher(String, "/web/control", 10)
        self.pub_params = self.create_publisher(String, "/web/params", 10)
        self.pub_voice = self.create_publisher(String, "/voice/state", 10)
        self.create_subscription(String, "/voice/sim_cmd", self._on_sim_cmd, 10)
        self.create_subscription(String, "/autonomy/state", self._on_autonomy_state, 10)
        self.create_subscription(String, "/vision/detections", self._on_detections, 10)

        self.lock = threading.Lock()
        self.mic_level = 0.0
        self.mic_active = False
        self.ch340_ok = False
        self.ch340_err = ""
        self.last_cmd = "等待唤醒“小创小创”"
        self.last_hex = "--"
        self.last_reply = "--"
        self.last_fsm = ""
        self.speak_cooldown: dict[str, float] = {}
        self.stop_evt = threading.Event()
        self.rx_buf = bytearray()
        self.custom_rules = []
        self._load_rules()
        self.asr = OfflineChineseASR()
        self.asr_listening = False
        self.asr_start_at = 0.0
        self.asr_chunks = []
        self.asr_speech_seen = False
        self.asr_silence_ticks = 0
        self.asr_last_text = ''

        self.ch340 = Ch340UserReader(baud=baud)
        if self.ch340.open():
            self.ch340_ok = True
            self.get_logger().info(f"CI1302 CH340 opened via libusb @ {baud} bps")
            threading.Thread(target=self._ch340_loop, daemon=True).start()
            # 启动默认调至最小音量，避免声音过大
            self.speak("vol_min", cooldown=0.0)
        else:
            self.ch340_err = self.ch340.error
            self.get_logger().warn(f"CH340 unavailable: {self.ch340_err}")

        self.always_listen = True
        if self.always_listen and self.asr.ready:
            self.trigger_asr_listen(delay_s=1.2, continuous=True)
        threading.Thread(target=self._mic_loop, daemon=True).start()
        self.create_timer(0.25, self._publish_state)


    def _load_rules(self):
        try:
            if RULES_FILE.is_file():
                self.custom_rules = json.loads(RULES_FILE.read_text(encoding="utf-8"))
        except Exception:
            self.custom_rules = []

    @staticmethod
    def _norm_hex(s: str) -> str:
        parts = [x.strip().upper() for x in s.replace(",", " ").split() if x.strip()]
        return " ".join(p.zfill(2) for p in parts)

    def _send_raw_hex(self, hex_str: str, label: str = "") -> bool:
        try:
            raw = bytes(int(x, 16) for x in self._norm_hex(hex_str).split())
        except Exception:
            return False
        if not raw or not self.ch340_ok:
            return False
        ok = self.ch340.write(raw)
        if ok:
            with self.lock:
                self.last_reply = f"发送: {label or self._norm_hex(hex_str)}"
            self.get_logger().info(f"CI1302 raw TX -> {raw.hex(' ').upper()} ({label})")
        return ok

    def _exec_rule_action(self, act: str):
        mapping = {
            "AUTO": {"mode": "AUTO", "estop": False},
            "MANUAL": {"mode": "MANUAL", "estop": False},
            "E_STOP": {"estop": True},
            "FORWARD": {"mode": "MANUAL", "estop": False, "linear": 0.25, "angular": 0.0},
            "STOP_MOVE": {"mode": "MANUAL", "estop": False, "linear": 0.0, "angular": 0.0},
        }
        if act in mapping:
            self._apply_action(mapping[act])

    def speak(self, key: str, cooldown: float = 4.0) -> bool:
        entry = TX_SPEAK.get(key)
        if not entry or not self.ch340_ok:
            return False
        now = time.monotonic()
        if cooldown > 0 and (now - self.speak_cooldown.get(key, 0.0)) < cooldown:
            return False
        frame, text = entry
        ok = self.ch340.write(frame)
        if ok:
            self.speak_cooldown[key] = now
            with self.lock:
                self.last_reply = f"播报: {text}"
            self.get_logger().info(f"CI1302 speak -> {text} ({frame.hex(' ').upper()})")
        return ok

    def trigger_asr_listen(self, delay_s: float = 0.7, continuous: bool = True):
        if not self.asr.ready:
            with self.lock:
                self.last_reply = "ASR 未就绪: " + self.asr.error
            return
        with self.lock:
            self.asr_listening = True
            self.asr_continuous = continuous
            self.asr_start_at = time.monotonic() + delay_s
            self.asr_chunks = []
            self.asr_speech_seen = False
            self.asr_silence_ticks = 0
            self.asr_wait_ticks = 0
            self.last_cmd = "🎙 正在聆听（说完自动接话）..."

    def _run_asr_and_chat(self, audio_f32: np.ndarray, keep_continuous: bool):
        try:
            text = self.asr.transcribe(audio_f32, 16000)
            if not text or len(text.strip()) < 2:
                with self.lock:
                    self.last_cmd = "未听清，继续等待..." if keep_continuous else "等待唤醒“小创小创”"
                if keep_continuous or self.always_listen:
                    self.trigger_asr_listen(delay_s=0.2, continuous=True)
                return

            # 退出连续对话关键词
            if any(k in text for k in ("退下", "拜拜", "再见", "结束对话", "休息吧", "闭嘴")):
                with self.lock:
                    self.asr_listening = False
                    self.last_cmd = f"已结束对话（收到：{text}）"
                body = json.dumps({"text": "好的，我先去休息了，有需要随时喊我小创小创。", "speak": True, "speak_sync": True}).encode("utf-8")
                try:
                    req = urllib.request.Request("http://127.0.0.1:8080/api/tts/test", data=body, method="POST",
                                                 headers={"Content-Type": "application/json"})
                    urllib.request.urlopen(req, timeout=8).read()
                except Exception:
                    pass
                return

            with self.lock:
                self.asr_last_text = text
                self.last_cmd = f"🎙 你说: {text}"
            self.get_logger().info(f"ASR recognized: {text}")

            # 同步等待 AI 回复并播报完（零回声自激）
            body = json.dumps({"text": text, "speak": True, "speak_sync": True, "from_voice": True}).encode("utf-8")
            req = urllib.request.Request(
                "http://127.0.0.1:8080/api/ai/chat", data=body, method="POST",
                headers={"Content-Type": "application/json"}
            )
            with urllib.request.urlopen(req, timeout=30) as resp:
                res = json.loads(resp.read().decode("utf-8"))
                with self.lock:
                    self.last_reply = f"AI({res.get('mode','')}): {res.get('reply','')[:40]}"

            # AI 播报结束后，停 0.35s 消散余音，自动无缝续听下一句！
            if (keep_continuous or self.always_listen) and not self.stop_evt.is_set():
                self.trigger_asr_listen(delay_s=0.25, continuous=True)
        except Exception as e:
            self.get_logger().warn(f"ASR->AI chat error: {e}")

    def _mic_loop(self):
        cmd = ["arecord", "-q", "-D", self.audio_card, "-f", "S16_LE", "-r", "16000", "-c", "1", "-t", "raw"]
        noise_floor = 0.6
        try:
            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
            while not self.stop_evt.is_set() and proc.poll() is None:
                raw = proc.stdout.read(3200)  # 0.1s @ 16kHz
                if not raw:
                    break
                samples = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
                rms = float(np.sqrt(np.mean(samples * samples))) if samples.size else 0.0
                lvl = min(100.0, round(rms * 320.0, 1))
                to_decode = None
                keep_cont = False
                now = time.monotonic()

                with self.lock:
                    self.mic_level = lvl
                    self.mic_active = True
                    if not self.asr_listening:
                        # 空闲时缓慢跟踪环境底噪
                        noise_floor = 0.92 * noise_floor + 0.08 * min(lvl, 6.0)
                    elif now >= self.asr_start_at:
                        thresh = max(4.2, noise_floor * 3.4) if self.always_listen else max(2.8, noise_floor * 3.0)
                        if lvl >= thresh:
                            self.asr_speech_seen = True
                            self.asr_silence_ticks = 0
                            self.asr_chunks.append(samples)
                        else:
                            if self.asr_speech_seen:
                                self.asr_chunks.append(samples)
                                self.asr_silence_ticks += 1
                            else:
                                # 保留说话前 0.3s 缓冲防止吞字
                                self.asr_chunks.append(samples)
                                if len(self.asr_chunks) > 3:
                                    self.asr_chunks.pop(0)
                                self.asr_wait_ticks += 1

                        # 说话后停顿 0.65s (7 ticks) 立刻接话！或最长说到 12s
                        if self.asr_speech_seen and (self.asr_silence_ticks >= 4 or len(self.asr_chunks) >= 120):
                            to_decode = np.concatenate(self.asr_chunks)
                            keep_cont = getattr(self, "asr_continuous", True)
                            self.asr_listening = False
                            self.asr_chunks = []
                            self.last_cmd = "🤖 正在思考并回答..."
                        # 唤醒/续听后连续 8s 没人说话，自动礼貌退出等待下次唤醒
                        elif (not self.always_listen) and (not self.asr_speech_seen) and self.asr_wait_ticks >= 80:
                            self.asr_listening = False
                            self.asr_chunks = []
                            self.last_cmd = "无人说话，已待机（喊“小创小创”唤醒）"

                if to_decode is not None:
                    threading.Thread(target=self._run_asr_and_chat, args=(to_decode, keep_cont), daemon=True).start()
            proc.terminate()
        except Exception:
            with self.lock:
                self.mic_active = False

    def _ch340_loop(self):
        while not self.stop_evt.is_set():
            data = self.ch340.read(timeout_ms=120)
            if not data:
                continue
            self.rx_buf.extend(data)
            with self.lock:
                self.last_hex = " ".join(f"{b:02X}" for b in data)
            # Parse 5-byte frames: AA 55 B2 B3 FB
            while len(self.rx_buf) >= 5:
                idx = self.rx_buf.find(b"\xAA\x55")
                if idx < 0:
                    self.rx_buf.clear()
                    break
                if idx > 0:
                    del self.rx_buf[:idx]
                if len(self.rx_buf) < 5:
                    break
                frame = bytes(self.rx_buf[:5])
                if frame[4] == 0xFB:
                    del self.rx_buf[:5]
                    self._handle_ci_frame(frame)
                else:
                    del self.rx_buf[:2]

    def _handle_ci_frame(self, frame: bytes):
        key = (frame[2], frame[3])
        hex_str = " ".join(f"{b:02X}" for b in frame)
        for rule in list(self.custom_rules):
            if self._norm_hex(rule.get("trigger_hex", "")) == hex_str:
                with self.lock:
                    self.last_hex = hex_str
                    self.last_cmd = f"自定义: {rule.get('name', hex_str)}"
                self._exec_rule_action(rule.get("action", "NONE"))
                if rule.get("reply_hex"):
                    self._send_raw_hex(rule["reply_hex"], rule.get("reply_label", ""))
                return
        info = RX_FRAMES.get(key)
        if not info:
            with self.lock:
                self.last_hex = hex_str
                self.last_cmd = f"收到帧 {hex_str}"
            return
        name, action = info
        with self.lock:
            self.last_hex = hex_str
            self.last_cmd = name
        self.get_logger().info(f"CI1302 RX: {name} ({hex_str})")
        if key == (0x03, 0x00):
            self.trigger_asr_listen(delay_s=0.55)
        elif action:
            with self.lock:
                self.asr_listening = False
                self.asr_chunks = []
            self._apply_action(action)

    def _apply_action(self, action: dict):
        if "_speed_delta" in action:
            self.base_speed = round(max(0.10, min(0.60, self.base_speed + action["_speed_delta"])), 2)
            m = String(); m.data = json.dumps({"base_speed": self.base_speed}); self.pub_params.publish(m)
            return
        if "_enable_yolo" in action:
            m = String(); m.data = json.dumps({"enable_yolo": bool(action["_enable_yolo"])}); self.pub_params.publish(m)
            return
        m = String(); m.data = json.dumps(action); self.pub_control.publish(m)

    def _on_sim_cmd(self, msg: String):
        text = msg.data.strip()
        if text == "__RELOAD_RULES__":
            self._load_rules()
            return
        if text.startswith("{"):
            try:
                obj = json.loads(text)
                if obj.get("action"):
                    self._exec_rule_action(obj["action"])
                if obj.get("trigger_hex"):
                    self._send_raw_hex(obj["trigger_hex"], obj.get("name", ""))
                if obj.get("reply_hex"):
                    time.sleep(0.15)
                    self._send_raw_hex(obj["reply_hex"], obj.get("reply_label", ""))
                with self.lock:
                    self.last_cmd = f"执行: {obj.get('name', obj.get('trigger_hex', '自定义'))}"
                return
            except Exception:
                return
        if text == "__ALWAYS_ON__":
            self.always_listen = True
            self.trigger_asr_listen(delay_s=0.1, continuous=True)
            return
        if text == "__ALWAYS_OFF__":
            self.always_listen = False
            with self.lock:
                self.asr_listening = False
                self.asr_chunks = []
                self.last_cmd = "已切回唤醒模式（喊“小创小创”唤醒）"
            return
        if text == "__LISTEN_NOW__":
            self.trigger_asr_listen(delay_s=0.05)
            return
        if text == "__TEST_SPEAKER__":
            self.speak("welcome", cooldown=0.0)
            return
        if text in TX_SPEAK:
            self.speak(text, cooldown=0.0)
            return
        cmd_lookup = {
            "开启巡线功能": (0x00, 0x66),
            "开启避障功能": (0x00, 0x68),
            "开启颜色识别": (0x00, 0x65),
            "自动": (0x00, 0x66),
            "停止": (0x00, 0x09),
            "停车": (0x00, 0x09),
            "立正": (0x00, 0x0A),
            "前进": (0x00, 0x01),
            "后退": (0x00, 0x02),
            "左转": (0x00, 0x03),
            "右转": (0x00, 0x04),
            "加速": (0x00, 0x0D),
            "减速": (0x00, 0x0E),
        }
        if text in cmd_lookup:
            b2, b3 = cmd_lookup[text]
            frame = bytes([0xAA, 0x55, b2, b3, 0xFB])
            self._handle_ci_frame(frame)
            if self.ch340_ok:
                self.ch340.write(frame)

    def _on_autonomy_state(self, msg: String):
        try:
            d = json.loads(msg.data)
            st = d.get("fsm_state", "")
            if st != self.last_fsm:
                if st in ("EMERGENCY_BRAKE", "OBSTACLE_AVOID"):
                    self.speak("obstacle", cooldown=4.0)
                elif st == "CRUISE" and self.last_fsm in ("MANUAL", "WAIT_LIGHT", "E_STOP", "EMERGENCY_BRAKE"):
                    self.speak("restart", cooldown=4.0)
                self.last_fsm = st
        except Exception:
            pass

    def _on_detections(self, msg: String):
        try:
            d = json.loads(msg.data)
            if d.get("has_red_light"):
                self.speak("red_light", cooldown=5.0)
            elif d.get("has_stop_sign"):
                self.speak("stop_sign", cooldown=5.0)
            else:
                for it in d.get("items", []):
                    if it.get("label") == "green_light":
                        self.speak("green_light", cooldown=5.0)
                        break
        except Exception:
            pass

    def _publish_state(self):
        with self.lock:
            payload = {
                "audio_card": self.audio_card,
                "mic_active": self.mic_active,
                "mic_level": self.mic_level,
                "ch340_ok": self.ch340_ok,
                "ch340_err": self.ch340_err,
                "baud": self.baud,
                "last_cmd": self.last_cmd,
                "last_hex": self.last_hex,
                "last_reply": self.last_reply,
                "asr_ready": self.asr.ready,
                "asr_listening": self.asr_listening,
                "always_listen": self.always_listen,
            }
        m = String(); m.data = json.dumps(payload); self.pub_voice.publish(m)

    def shutdown(self):
        self.stop_evt.set()
        self.ch340.close()


def main():
    p = argparse.ArgumentParser(description="LOBOROBOT CI1302 AI Voice Node")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--audio-card", default="plughw:0,0")
    args = p.parse_args()
    rclpy.init()
    node = VoiceAINode(args.baud, args.audio_card)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
