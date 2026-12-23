#!/usr/bin/env python3
"""Offline unit tests for non-blocking VoiceAnnouncer."""

from __future__ import annotations

import sys
import tempfile
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "web_console"))

from voice_announcer import VOICE_PHRASES, VoiceAnnouncer


def test_1_non_blocking_latency_and_log():
    logs = []
    with tempfile.TemporaryDirectory() as td:
        ann = VoiceAnnouncer(
            Path(td),
            enabled=True,
            log_fn=logs.append,
            player_cmd=["sleep", "0.2"],
            device_label="mock:slow",
        )
        (Path(td) / "tl_green_go.wav").write_bytes(b"RIFF0000WAVE")
        t0 = time.perf_counter()
        ok = ann.announce("tl_green_go")
        dt_ms = (time.perf_counter() - t0) * 1000.0
        ann.close()
        assert ok is True
        assert dt_ms < 5.0, f"announce() blocked caller for {dt_ms:.2f}ms!"
        assert any("[VOICE] 播报: tl_green_go (绿灯通行)" in m for m in logs), logs
        snap = ann.get_snapshot()
        assert snap["last_voice_text"] == "绿灯通行"
        assert snap["voice_device"] == "mock:slow"
    print(f"PASS test_1_non_blocking_latency_and_log ({dt_ms:.3f}ms)")


def test_2_cooldown_prevents_spam():
    with tempfile.TemporaryDirectory() as td:
        ann = VoiceAnnouncer(Path(td), enabled=True, player_cmd=[], device_label="none")
        assert ann.announce("obs_pause") is True
        assert ann.announce("obs_pause") is False
        assert ann.announce("tl_red_wait") is True
        assert ann.announce("tl_red_wait") is False
        assert ann.announce("tl_red_wait", force=True) is True
        ann.close()
    print("PASS test_2_cooldown_prevents_spam")


def test_3_missing_device_and_bad_cmd_safe_degrade():
    with tempfile.TemporaryDirectory() as td:
        ann = VoiceAnnouncer(Path(td), enabled=True, player_cmd=["/nonexistent_audio_cmd"], device_label="broken")
        (Path(td) / "estop.wav").write_bytes(b"RIFF0000WAVE")
        assert ann.announce("estop") is True
        time.sleep(0.15)
        assert ann._worker.is_alive()
        assert ann.error_count >= 1
        ann.close()

        ann2 = VoiceAnnouncer(Path(td), enabled=False, player_cmd=[], device_label="none")
        assert ann2.announce("nav_start") is False
        assert ann2.announce("unknown_key") is False
        ann2.close()
    print("PASS test_3_missing_device_and_bad_cmd_safe_degrade")


def test_4_all_8_wav_assets_exist():
    audio_dir = REPO_ROOT / "assets" / "audio"
    for k in VOICE_PHRASES:
        f = audio_dir / f"{k}.wav"
        assert f.is_file() and f.stat().st_size > 1000, f"Missing or empty wav: {f}"
    print(f"PASS test_4_all_8_wav_assets_exist ({len(VOICE_PHRASES)} wav files verified)")



def test_5_apply_config_hot_update():
    with tempfile.TemporaryDirectory() as td:
        ann = VoiceAnnouncer(Path(td), enabled=True, player_cmd=["paplay", "--device=usb0"], device_label="pulse:usb0")
        ann.apply_config({
            "voice_enabled": True,
            "voice_volume_pct": 125,
            "voice_obs_cooldown_s": 12.0,
            "voice_battery_cooldown_s": 90.0,
        })
        snap = ann.get_snapshot()
        assert snap["volume_pct"] == 125
        assert snap["obs_cooldown_s"] == 12.0
        assert snap["battery_cooldown_s"] == 90.0
        cmd = ann._build_play_cmd(Path(td) / "tl_green_go.wav")
        assert cmd is not None and f"--volume={int(round(65536 * 1.25))}" in cmd, cmd

        # Volume 0% mutes playback safely
        ann.apply_config({"voice_volume_pct": 0})
        assert ann._build_play_cmd(Path(td) / "tl_green_go.wav") is None

        # Hot disable blocks announce()
        ann.apply_config({"voice_enabled": False})
        assert ann.announce("tl_green_go") is False
        ann.close()
    print("PASS test_5_apply_config_hot_update")


if __name__ == "__main__":
    test_1_non_blocking_latency_and_log()
    test_2_cooldown_prevents_spam()
    test_3_missing_device_and_bad_cmd_safe_degrade()
    test_4_all_8_wav_assets_exist()
    test_5_apply_config_hot_update()
    print("ALL 5 VOICE ANNOUNCER TESTS PASSED")
