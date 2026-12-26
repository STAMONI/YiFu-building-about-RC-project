#!/usr/bin/env python3
"""Non-blocking offline Chinese voice announcer for VoxGuard on Jetson Orin.

Features:
- Single daemon worker thread + length-1 latest-overwrite slot (never queues stale speech).
- Per-event cooldowns (obs_pause: 5s, low_battery: 60s, edge events: 1.5s).
- Auto-detects USB speaker via PulseAudio (paplay) or ALSA (aplay -D plughw:0,0), with
  silent graceful degradation when no audio output device is present.
- Strictly O(1) non-blocking announce() (< 1 ms) so control loops & deadman watchdog are never stalled.
"""

from __future__ import annotations

import logging
import os
import shutil
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Callable

logger = logging.getLogger("voxguard.voice")

VOICE_PHRASES: dict[str, str] = {
    "nav_start": "开始自动巡航",
    "tl_red_wait": "前方红灯，停车等待",
    "tl_green_go": "绿灯通行",
    "tl_right_exempt": "右转通行，注意安全",
    "obs_pause": "前方有障碍物，请让行",
    "low_battery": "电量较低，请及时充电",
    "nav_arrived": "已到达目的地",
    "estop": "已紧急停车",
    "overtake_cut_out": "前方发现车辆，准备向左变道超车",
    "overtake_hold": "已进入相邻车道，保持直行",
    "overtake_return": "超车完成，正在返回原车道",
    "overtake_blocked": "左侧车道受阻，暂缓超车",
    "route2_arrived": "已到达目的地",
    "route2_resume": "开启自动巡航，继续出发",
    "route2_start": "开启自动巡航",
}

VOICE_COOLDOWNS: dict[str, float] = {
    "obs_pause": 5.0,
    "low_battery": 60.0,
    "nav_start": 1.5,
    "tl_red_wait": 1.5,
    "tl_green_go": 3.0,
    "tl_right_exempt": 1.5,
    "nav_arrived": 1.5,
    "estop": 1.5,
    "overtake_cut_out": 2.0,
    "overtake_hold": 2.0,
    "overtake_return": 2.0,
    "overtake_blocked": 5.0,
    "route2_arrived": 2.0,
    "route2_resume": 2.0,
    "route2_start": 2.0,
}


def detect_audio_player(preferred_alsa: str = "") -> tuple[list[str] | None, str]:
    """Detect best available local playback command and human-readable device name."""
    # 1. Prefer PulseAudio USB sink if paplay + pactl report an active USB sink
    if shutil.which("paplay") and shutil.which("pactl"):
        try:
            out = subprocess.check_output(
                ["pactl", "list", "short", "sinks"],
                stderr=subprocess.DEVNULL,
                timeout=1.5,
                text=True,
            )
            usb_sink = ""
            first_sink = ""
            for line in out.splitlines():
                parts = line.split("\t")
                if len(parts) >= 2:
                    sname = parts[1].strip()
                    if not first_sink:
                        first_sink = sname
                    if "usb" in sname.lower():
                        usb_sink = sname
                        break
            chosen = usb_sink or first_sink
            if chosen:
                return ["paplay", f"--device={chosen}"], f"pulse:{chosen}"
        except Exception:
            pass

    # 2. Fallback to ALSA aplay (preferred_alsa or USB card 0)
    if shutil.which("aplay"):
        dev = preferred_alsa.strip()
        if not dev:
            try:
                out = subprocess.check_output(
                    ["aplay", "-l"],
                    stderr=subprocess.DEVNULL,
                    timeout=1.5,
                    text=True,
                )
                for line in out.splitlines():
                    if "usb" in line.lower() and "card " in line.lower():
                        # e.g. "card 0: Device [USB PnP Audio Device], device 0:"
                        card_part = line.split("card ", 1)[1].split(":", 1)[0].strip()
                        dev = f"plughw:{card_part},0"
                        break
            except Exception:
                pass
        if dev:
            return ["aplay", "-q", "-D", dev], f"alsa:{dev}"
        return ["aplay", "-q"], "alsa:default"

    return None, "none"


class VoiceAnnouncer:
    """Async single-slot offline WAV announcer with per-event cooldowns."""

    @staticmethod
    def _is_usb_device(dev: str) -> bool:
        d = (dev or "").lower()
        return ("usb" in d) or ("plughw:0" in d)

    def __init__(
        self,
        audio_dir: Path | str,
        enabled: bool | None = None,
        preferred_alsa: str = "",
        log_fn: Callable[[str], None] | None = None,
        player_cmd: list[str] | None = None,
        device_label: str | None = None,
        detect_hardware: bool = True,
        probe_fn: Callable[[], tuple[list[str] | None, str]] | None = None,
        reprobe_interval_s: float = 10.0,
    ) -> None:
        self.audio_dir = Path(audio_dir)
        if enabled is None:
            env_v = os.environ.get("VOXGUARD_VOICE_ENABLED", "1").strip().lower()
            self.enabled = env_v not in ("0", "false", "no", "off")
        else:
            self.enabled = bool(enabled)
        self._log_fn = log_fn
        self._preferred_alsa = preferred_alsa
        self._probe_fn = probe_fn or (lambda: detect_audio_player(preferred_alsa=self._preferred_alsa))
        self._reprobe_interval_s = max(0.0, float(reprobe_interval_s))
        self._last_reprobe_mono = 0.0
        self._custom_player_cmd = (player_cmd is not None) or ((not detect_hardware) and (probe_fn is None))

        if player_cmd is not None:
            self._player_cmd: list[str] | None = list(player_cmd) if player_cmd else None
            self.voice_device = device_label or ("custom" if self._player_cmd else "none")
        elif detect_hardware or (probe_fn is not None):
            self._player_cmd, self.voice_device = self._probe_fn()
        else:
            self._player_cmd, self.voice_device = None, device_label or "none"
        self._was_usb = self._is_usb_device(self.voice_device)

        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._pending: tuple[str, str, Path] | None = None
        self._active_proc: subprocess.Popen | None = None
        self._stop_evt = threading.Event()
        self._last_trigger_mono: dict[str, float] = {}

        self.volume_pct = 100
        self._cooldowns = dict(VOICE_COOLDOWNS)
        self.last_voice_key = ""
        self.last_voice_text = ""
        self.last_voice_ts = 0.0
        self.play_count = 0
        self.error_count = 0
        self._on_announce = None
        self._on_device_change = None

        self._worker = threading.Thread(target=self._run_loop, name="voxguard_voice", daemon=True)
        self._worker.start()

    def _emit_log(self, msg: str) -> None:
        if self._log_fn is not None:
            try:
                self._log_fn(msg)
                return
            except Exception:
                pass
        logger.info(msg)

    def set_on_announce(self, cb) -> None:
        self._on_announce = cb

    def set_on_device_change(self, cb) -> None:
        self._on_device_change = cb

    def _maybe_reprobe(self, force: bool = False) -> bool:
        if self._custom_player_cmd:
            return False
        now_m = time.monotonic()
        if (not force) and (now_m - self._last_reprobe_mono) < self._reprobe_interval_s:
            return False
        self._last_reprobe_mono = now_m
        try:
            new_cmd, new_dev = self._probe_fn()
        except Exception:
            return False
        changed = False
        edge_msg = None
        edge_lv = "info"
        with self._lock:
            old_dev = self.voice_device
            was_usb = self._was_usb
            now_usb = self._is_usb_device(new_dev)
            if new_dev != old_dev or new_cmd != self._player_cmd:
                self._player_cmd = list(new_cmd) if new_cmd else None
                self.voice_device = new_dev
                changed = True
            if now_usb != was_usb:
                self._was_usb = now_usb
                if now_usb:
                    edge_lv = "ok"
                    edge_msg = f"已重新检测到 USB 音箱并切回输出 ({new_dev})"
                else:
                    edge_lv = "warn"
                    edge_msg = f"USB 音箱掉线，已回退音频输出 ({new_dev})"
        if edge_msg:
            self._emit_log(f"[VOICE] {edge_msg}")
            dcb = self._on_device_change
            if dcb is not None:
                try:
                    dcb(edge_lv, edge_msg)
                except Exception:
                    pass
        return changed

    def apply_config(self, cfg: dict[str, Any] | None) -> dict[str, Any]:
        """Hot-apply voice tuning parameters without restarting service."""
        if not isinstance(cfg, dict):
            return self.get_snapshot()
        env_force_off = os.environ.get("VOXGUARD_VOICE_ENABLED", "1").strip().lower() in ("0", "false", "no", "off")
        with self._lock:
            if "voice_enabled" in cfg and cfg["voice_enabled"] is not None:
                self.enabled = False if env_force_off else bool(cfg["voice_enabled"])
            if "voice_volume_pct" in cfg and cfg["voice_volume_pct"] is not None:
                try:
                    self.volume_pct = max(0, min(150, int(round(float(cfg["voice_volume_pct"])))))
                except Exception:
                    pass
            if "voice_obs_cooldown_s" in cfg and cfg["voice_obs_cooldown_s"] is not None:
                try:
                    self._cooldowns["obs_pause"] = max(1.0, min(30.0, float(cfg["voice_obs_cooldown_s"])))
                except Exception:
                    pass
            if "voice_battery_cooldown_s" in cfg and cfg["voice_battery_cooldown_s"] is not None:
                try:
                    self._cooldowns["low_battery"] = max(10.0, min(300.0, float(cfg["voice_battery_cooldown_s"])))
                except Exception:
                    pass
        return self.get_snapshot()

    def announce(self, key: str, force: bool = False) -> bool:
        """Queue an offline WAV announcement without blocking. Returns True if accepted."""
        k = str(key or "").strip()
        if not k or k not in VOICE_PHRASES:
            return False
        text = VOICE_PHRASES[k]
        now_mono = time.monotonic()
        with self._lock:
            cooldown = float(self._cooldowns.get(k, 1.5))

        with self._cond:
            if not self.enabled and not force:
                return False
            last_t = self._last_trigger_mono.get(k, -1e9)
            if (not force) and (now_mono - last_t) < cooldown:
                return False
            self._last_trigger_mono[k] = now_mono
            self.last_voice_key = k
            self.last_voice_text = text
            self.last_voice_ts = time.time()
            wav_path = self.audio_dir / f"{k}.wav"
            # Length-1 latest-overwrite slot: drops any unplayed older item immediately
            self._pending = (k, text, wav_path)
            proc_to_stop = self._active_proc
            self._cond.notify()

        if proc_to_stop is not None:
            try:
                proc_to_stop.terminate()
            except Exception:
                pass

        self._emit_log(f"[VOICE] 播报: {k} ({text})")
        cb = self._on_announce
        if cb is not None:
            try:
                cb(k, text)
            except Exception:
                pass
        return True

    def _run_loop(self) -> None:
        while not self._stop_evt.is_set():
            item = None
            with self._cond:
                while self._pending is None and not self._stop_evt.is_set():
                    self._cond.wait(timeout=0.5)
                if self._stop_evt.is_set():
                    break
                item = self._pending
                self._pending = None
            if item is None:
                continue
            _k, _text, wav_path = item
            self._play_wav_safe(wav_path)

    def _build_play_cmd(self, wav_path: Path) -> list[str] | None:
        if not self._player_cmd:
            return None
        with self._lock:
            vol_pct = self.volume_pct
        if vol_pct <= 0:
            return None
        cmd = list(self._player_cmd)
        if cmd and Path(cmd[0]).name == "paplay":
            pa_vol = max(0, min(98304, int(round(65536 * vol_pct / 100.0))))
            cmd.append(f"--volume={pa_vol}")
        cmd.append(str(wav_path))
        return cmd

    def _play_wav_safe(self, wav_path: Path) -> None:
        if not wav_path.is_file():
            return
        if (not self._custom_player_cmd) and ((not self._player_cmd) or (not self._is_usb_device(self.voice_device))):
            self._maybe_reprobe(force=False)
        cmd = self._build_play_cmd(wav_path)
        if not cmd:
            return
        def _run_interruptible(run_cmd: list[str]) -> tuple[int, bool]:
            proc = subprocess.Popen(
                run_cmd,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            with self._lock:
                self._active_proc = proc
            try:
                rc = proc.wait(timeout=8.0)
            except subprocess.TimeoutExpired:
                try:
                    proc.kill()
                    proc.wait(timeout=1.0)
                except Exception:
                    pass
                rc = -1
            finally:
                with self._lock:
                    if self._active_proc is proc:
                        self._active_proc = None
                    interrupted = (self._pending is not None) or self._stop_evt.is_set()
            return rc, interrupted

        try:
            rc, interrupted = _run_interruptible(cmd)
            if rc != 0:
                if interrupted:
                    return
                with self._lock:
                    self.error_count += 1
                if self._maybe_reprobe(force=False):
                    retry_cmd = self._build_play_cmd(wav_path)
                    if retry_cmd:
                        rc2, interrupted2 = _run_interruptible(retry_cmd)
                        if rc2 == 0:
                            with self._lock:
                                self.play_count += 1
                return
            with self._lock:
                self.play_count += 1
        except Exception:
            with self._lock:
                self.error_count += 1
            self._maybe_reprobe(force=False)

    def get_snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {
                "enabled": self.enabled,
                "volume_pct": self.volume_pct,
                "obs_cooldown_s": self._cooldowns.get("obs_pause", 5.0),
                "battery_cooldown_s": self._cooldowns.get("low_battery", 60.0),
                "voice_device": self.voice_device,
                "last_voice_key": self.last_voice_key,
                "last_voice_text": self.last_voice_text,
                "last_voice_ts": self.last_voice_ts,
                "play_count": self.play_count,
                "available_keys": list(VOICE_PHRASES.keys()),
            }

    def close(self) -> None:
        self._stop_evt.set()
        with self._cond:
            proc_to_stop = self._active_proc
            self._cond.notify_all()
        if proc_to_stop is not None:
            try:
                proc_to_stop.terminate()
            except Exception:
                pass
