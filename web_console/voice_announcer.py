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

    def __init__(
        self,
        audio_dir: Path | str,
        enabled: bool | None = None,
        preferred_alsa: str = "",
        log_fn: Callable[[str], None] | None = None,
        player_cmd: list[str] | None = None,
        device_label: str | None = None,
        detect_hardware: bool = True,
    ) -> None:
        self.audio_dir = Path(audio_dir)
        if enabled is None:
            env_v = os.environ.get("VOXGUARD_VOICE_ENABLED", "1").strip().lower()
            self.enabled = env_v not in ("0", "false", "no", "off")
        else:
            self.enabled = bool(enabled)
        self._log_fn = log_fn

        if player_cmd is not None:
            self._player_cmd: list[str] | None = list(player_cmd) if player_cmd else None
            self.voice_device = device_label or ("custom" if self._player_cmd else "none")
        elif detect_hardware:
            self._player_cmd, self.voice_device = detect_audio_player(preferred_alsa=preferred_alsa)
        else:
            self._player_cmd, self.voice_device = None, device_label or "none"

        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._pending: tuple[str, str, Path] | None = None
        self._stop_evt = threading.Event()
        self._last_trigger_mono: dict[str, float] = {}

        self.volume_pct = 100
        self._cooldowns = dict(VOICE_COOLDOWNS)
        self.last_voice_key = ""
        self.last_voice_text = ""
        self.last_voice_ts = 0.0
        self.play_count = 0
        self.error_count = 0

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
            self._cond.notify()

        self._emit_log(f"[VOICE] 播报: {k} ({text})")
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
        cmd = self._build_play_cmd(wav_path)
        if not cmd:
            return
        try:
            subprocess.run(
                cmd,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=8.0,
                check=False,
            )
            with self._lock:
                self.play_count += 1
        except Exception:
            with self._lock:
                self.error_count += 1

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
            self._cond.notify_all()
