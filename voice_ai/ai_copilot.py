"""Hybrid Cloud (Scheme B) / Local Ollama (Scheme A) AI Copilot with automatic failover & recovery."""
import json
from pathlib import Path
import re
import socket
import threading
import time
import urllib.error
import urllib.parse
import urllib.request


SYSTEM_PROMPT = """你是部署在 Jetson Orin Nano Super 微缩赛道自动驾驶小车上的 AI 语音副驾“小创”。
请用极简、自然的口语中文回答（不超过 35 字），并结合提供给你的【实时车辆状态】作答。
如果用户明确要求控制小车（如开启自动驾驶/巡线、停车/急停、手动模式、前进、后退、左转、右转），请在回复末尾单独附加一行 JSON 控制指令，格式严格为：
CTRL:{"mode":"AUTO","estop":false}
允许的控制动作示例：
- 开启自动驾驶/巡线：CTRL:{"mode":"AUTO","estop":false}
- 停车/急停：CTRL:{"estop":true}
- 解除急停/手动模式：CTRL:{"mode":"MANUAL","estop":false}
- 前进：CTRL:{"mode":"MANUAL","estop":false,"linear":0.25,"angular":0.0}
- 后退：CTRL:{"mode":"MANUAL","estop":false,"linear":-0.20,"angular":0.0}
- 左转：CTRL:{"mode":"MANUAL","estop":false,"linear":0.15,"angular":0.75}
- 右转：CTRL:{"mode":"MANUAL","estop":false,"linear":0.15,"angular":-0.75}
如果不需要控车，则不要输出 CTRL 行。"""


class HybridAICopilot:
    def __init__(self, config_path: Path):
        self.config_path = config_path
        self.lock = threading.RLock()
        self.cfg = {
            "cloud_base_url": "https://api.deepseek.com/v1",
            "cloud_api_key": "",
            "cloud_model": "deepseek-chat",
            "ollama_url": "http://127.0.0.1:11434",
            "ollama_model": "deepseek-r1:7b",
            "auto_failover": True,
            "timeout_s": 12,
        }
        self._load_config()
        self.history: list[dict] = []

        self.cloud_online = False
        self.ollama_online = False
        self.active_mode = "OFFLINE_RULE"  # CLOUD | LOCAL_OLLAMA | OFFLINE_RULE
        self.last_probe_ts = 0.0
        self.last_error = ""

        threading.Thread(target=self._probe_loop, daemon=True).start()

    def _load_config(self):
        if self.config_path.is_file():
            try:
                self.cfg.update(json.loads(self.config_path.read_text(encoding="utf-8")))
            except Exception:
                pass

    def get_public_config(self) -> dict:
        with self.lock:
            c = dict(self.cfg)
        k = c.get("cloud_api_key", "")
        c["has_api_key"] = bool(k.strip())
        c["cloud_api_key_masked"] = (k[:4] + "****" + k[-4:]) if len(k) > 8 else ("****" if k else "")
        c.pop("cloud_api_key", None)
        return c

    def update_config(self, updates: dict) -> dict:
        with self.lock:
            for key in ("cloud_base_url", "cloud_model", "ollama_url", "ollama_model", "auto_failover", "timeout_s"):
                if key in updates and updates[key] is not None:
                    self.cfg[key] = updates[key]
            if "cloud_api_key" in updates and str(updates["cloud_api_key"]).strip() and "****" not in str(updates["cloud_api_key"]):
                self.cfg["cloud_api_key"] = str(updates["cloud_api_key"]).strip()
            self.config_path.parent.mkdir(parents=True, exist_ok=True)
            self.config_path.write_text(json.dumps(self.cfg, ensure_ascii=False, indent=2), encoding="utf-8")
        self.probe_once()
        return self.get_status()

    def probe_once(self):
        with self.lock:
            base_url = self.cfg.get("cloud_base_url", "")
            api_key = self.cfg.get("cloud_api_key", "").strip()
            ollama_url = self.cfg.get("ollama_url", "http://127.0.0.1:11434")

        # 1. Check cloud TCP reachability (fast 2s)
        cloud_ok = False
        if api_key and base_url:
            try:
                parsed = urllib.parse.urlparse(base_url)
                host = parsed.hostname
                port = parsed.port or (443 if parsed.scheme == "https" else 80)
                if host:
                    with socket.create_connection((host, port), timeout=2.0):
                        cloud_ok = True
            except Exception:
                cloud_ok = False

        # 2. Check local Ollama HTTP API
        ollama_ok = False
        try:
            req = urllib.request.Request(f"{ollama_url.rstrip('/')}/api/tags", method="GET")
            with urllib.request.urlopen(req, timeout=1.5) as resp:
                ollama_ok = (resp.status == 200)
        except Exception:
            ollama_ok = False

        with self.lock:
            self.cloud_online = cloud_ok
            self.ollama_online = ollama_ok
            if cloud_ok:
                self.active_mode = "CLOUD"
            elif ollama_ok:
                self.active_mode = "LOCAL_OLLAMA"
            else:
                self.active_mode = "OFFLINE_RULE"
            self.last_probe_ts = time.time()

    def _probe_loop(self):
        while True:
            self.probe_once()
            time.sleep(10.0)

    def get_status(self) -> dict:
        with self.lock:
            return {
                "active_mode": self.active_mode,
                "cloud_online": self.cloud_online,
                "ollama_online": self.ollama_online,
                "last_error": self.last_error,
                "config": self.get_public_config(),
            }


    def _call_cloud_stream(self, messages: list[dict], on_sentence=None) -> str:
        with self.lock:
            base = self.cfg["cloud_base_url"].rstrip("/")
            key = self.cfg["cloud_api_key"].strip()
            model = self.cfg["cloud_model"]
            timeout = float(self.cfg.get("timeout_s", 12))
        url = f"{base}/chat/completions" if not base.endswith("/chat/completions") else base
        body = json.dumps({"model": model, "messages": messages, "temperature": 0.4, "max_tokens": 96, "stream": True}).encode("utf-8")
        req = urllib.request.Request(
            url, data=body, method="POST",
            headers={"Content-Type": "application/json", "Authorization": f"Bearer {key}"}
        )
        full = []
        buf = ""
        sent_first = False
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            for raw_line in resp:
                line = raw_line.decode("utf-8", errors="ignore").strip()
                if not line.startswith("data:"):
                    continue
                payload = line[5:].strip()
                if payload == "[DONE]":
                    break
                try:
                    delta = json.loads(payload)["choices"][0]["delta"].get("content", "")
                except Exception:
                    continue
                if not delta:
                    continue
                full.append(delta)
                buf += delta
                # 遇到中文句末标点立刻抢先播报该句（跳过 CTRL: 行）
                if on_sentence and "CTRL:" not in buf:
                    for sep in ("。", "！", "？", "，", "\n"):
                        if sep in buf:
                            part, buf = buf.split(sep, 1)
                            part = part.strip()
                            if len(part) >= (4 if sep == "，" else 2):
                                on_sentence(part + sep.strip())
                                sent_first = True
                            break
        rem = buf.split("CTRL:", 1)[0].strip()
        if on_sentence and rem and len(rem) >= 2:
            on_sentence(rem)
        return "".join(full).strip()

    def _call_cloud(self, messages: list[dict]) -> str:
        with self.lock:
            base = self.cfg["cloud_base_url"].rstrip("/")
            key = self.cfg["cloud_api_key"].strip()
            model = self.cfg["cloud_model"]
            timeout = float(self.cfg.get("timeout_s", 12))
        url = f"{base}/chat/completions" if not base.endswith("/chat/completions") else base
        body = json.dumps({"model": model, "messages": messages, "temperature": 0.4, "max_tokens": 96}).encode("utf-8")
        req = urllib.request.Request(
            url, data=body, method="POST",
            headers={"Content-Type": "application/json", "Authorization": f"Bearer {key}"}
        )
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            data = json.loads(resp.read().decode("utf-8"))
        return data["choices"][0]["message"]["content"].strip()

    def _call_ollama(self, messages: list[dict]) -> str:
        with self.lock:
            base = self.cfg["ollama_url"].rstrip("/")
            model = self.cfg["ollama_model"]
            timeout = max(25.0, float(self.cfg.get("timeout_s", 12)))
        body = json.dumps({"model": model, "messages": messages, "stream": False}).encode("utf-8")
        req = urllib.request.Request(
            f"{base}/api/chat", data=body, method="POST",
            headers={"Content-Type": "application/json"}
        )
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            data = json.loads(resp.read().decode("utf-8"))
        text = data.get("message", {}).get("content", "").strip()
        # Strip <think>...</think> from deepseek-r1 reasoning models
        text = re.sub(r"<think>.*?</think>", "", text, flags=re.S).strip()
        return text

    @staticmethod
    def _fallback_rule_reply(user_text: str, vehicle_ctx: dict) -> tuple[str, dict | None]:
        front = vehicle_ctx.get("front_min_cm")
        fsm = vehicle_ctx.get("fsm_state", "MANUAL")
        safe = (front is None) or (front >= 25.0)
        ctrl = None
        if any(k in user_text for k in ("急停", "停车", "停下", "别动")):
            ctrl = {"estop": True}
            return "收到，已立即触发紧急制动停车。", ctrl
        if any(k in user_text for k in ("自动", "巡线", "出发", "开始跑")):
            if not safe:
                return f"注意！雷达检测到前方 {front}cm 处有障碍物，暂不安全，已保持刹停。", {"estop": True}
            ctrl = {"mode": "AUTO", "estop": False}
            return f"前方安全（最近障碍 {front if front is not None else '无'}cm），已为您切换至自动驾驶巡线模式！", ctrl
        if any(k in user_text for k in ("手动", "接管", "解除")):
            ctrl = {"mode": "MANUAL", "estop": False}
            return "已为您解除急停并切换回手动控制模式。", ctrl
        if any(k in user_text for k in ("路况", "状态", "安全", "障碍", "前面")):
            dist_txt = f"前方最近障碍物 {front}cm（{'危险，触发防撞' if not safe else '安全'}）" if front is not None else "暂未收到雷达测距"
            return f"当前处于 {fsm} 状态，{dist_txt}，激光雷达 {vehicle_ctx.get('scan_hz', 0)}Hz，视觉检测运行正常。", None
        return f"当前处于离线本地模式（云端未配置或断网，Ollama 未启动）。小车状态：{fsm}，您可以直接让我“汇报路况”、“开启自动驾驶”或“停车”。", None

    @staticmethod
    def _extract_ctrl(reply_text: str) -> tuple[str, dict | None]:
        ctrl = None
        clean_lines = []
        for ln in reply_text.splitlines():
            if ln.strip().startswith("CTRL:"):
                try:
                    ctrl = json.loads(ln.strip()[5:].strip())
                except Exception:
                    pass
            else:
                clean_lines.append(ln)
        return "\n".join(clean_lines).strip(), ctrl

    def chat(self, user_text: str, vehicle_ctx: dict, on_sentence=None) -> dict:
        ctx_str = (
            f"【实时车辆状态】FSM={vehicle_ctx.get('fsm_state')}, 模式={vehicle_ctx.get('mode')}, "
            f"雷达频率={vehicle_ctx.get('scan_hz')}Hz, 前方最近障碍={vehicle_ctx.get('front_min_cm')}cm, "
            f"红灯={vehicle_ctx.get('has_red_light')}, 停车牌={vehicle_ctx.get('has_stop_sign')}, "
            f"当前速度={vehicle_ctx.get('linear_m_s')}m/s"
        )
        messages = [{"role": "system", "content": SYSTEM_PROMPT + "\n" + ctx_str}]
        messages.extend(self.history[-6:])
        messages.append({"role": "user", "content": user_text})

        used_mode = "OFFLINE_RULE"
        reply = ""
        ctrl = None
        fallback_note = ""

        # Step 1: Try Cloud (Scheme B) if online
        with self.lock:
            try_cloud = self.cloud_online and bool(self.cfg.get("cloud_api_key", "").strip())
            try_ollama = self.ollama_online

        if try_cloud:
            try:
                raw = self._call_cloud_stream(messages, on_sentence=on_sentence) if on_sentence else self._call_cloud(messages)
                reply, ctrl = self._extract_ctrl(raw)
                used_mode = "CLOUD"
                with self.lock:
                    self.active_mode = "CLOUD"
                    self.last_error = ""
            except Exception as e:
                fallback_note = f"云端超时/不可达，已自动降级本地 ({type(e).__name__})"
                with self.lock:
                    self.cloud_online = False
                    self.last_error = str(e)[:100]

        # Step 2: Failover to Local Ollama (Scheme A)
        if not reply and try_ollama:
            try:
                raw = self._call_ollama(messages)
                reply, ctrl = self._extract_ctrl(raw)
                used_mode = "LOCAL_OLLAMA"
                with self.lock:
                    self.active_mode = "LOCAL_OLLAMA"
            except Exception as e:
                fallback_note = (fallback_note + "；" if fallback_note else "") + f"Ollama 异常 ({type(e).__name__})"
                with self.lock:
                    self.ollama_online = False
                    self.last_error = str(e)[:100]

        # Step 3: Zero-latency offline rule fallback
        if not reply:
            reply, ctrl = self._fallback_rule_reply(user_text, vehicle_ctx)
            used_mode = "OFFLINE_RULE"
            with self.lock:
                self.active_mode = "OFFLINE_RULE"

        self.history.append({"role": "user", "content": user_text})
        self.history.append({"role": "assistant", "content": reply})
        self.history = self.history[-10:]

        return {
            "ok": True,
            "mode": used_mode,
            "reply": reply,
            "ctrl": ctrl,
            "note": fallback_note,
        }
