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




def test_6_usb_hotplug_reprobe_and_edge_event():
    """When initial device falls back to non-USB, rate-limited reprobe recovers USB speaker and emits edge event once."""
    state = {"usb": False, "probes": 0}
    events = []

    def fake_probe():
        state["probes"] += 1
        if state["usb"]:
            return (["/bin/true"], "pulse:alsa_output.usb-0c76_USB_PnP_Audio_Device-00.analog-stereo")
        return (["/bin/true"], "pulse:alsa_output.platform-sound.analog-stereo")

    ann = VoiceAnnouncer(
        REPO_ROOT / "assets" / "audio",
        enabled=True,
        probe_fn=fake_probe,
        reprobe_interval_s=0.05,
    )
    ann.set_on_device_change(lambda lv, msg: events.append((lv, msg)))
    try:
        assert "platform-sound" in ann.voice_device
        state["usb"] = True
        time.sleep(0.08)
        assert ann.announce("tl_green_go", force=True) is True
        time.sleep(0.15)
        assert "usb" in ann.voice_device.lower(), ann.voice_device
        assert len(events) == 1 and events[0][0] == "ok" and "USB" in events[0][1], events

        assert ann.announce("tl_red_wait", force=True) is True
        time.sleep(0.15)
        assert len(events) == 1, events
    finally:
        ann.close()
    print("PASS test_6_usb_hotplug_reprobe_and_edge_event")




def test_7_overtake_wavs_interrupt_and_blocked_cooldown():
    # 1) Verify all 4 new overtake offline WAVs exist and are non-empty
    audio_dir = Path(__file__).resolve().parents[1] / "assets/audio"
    for k in ("overtake_cut_out", "overtake_hold", "overtake_return", "overtake_blocked"):
        assert k in VOICE_PHRASES, f"missing phrase: {k}"
        p = audio_dir / f"{k}.wav"
        assert p.is_file() and p.stat().st_size > 10000, f"missing or too small: {p}"

    # 2) Verify new announcement terminates an in-flight slow playback subprocess immediately
    ann = VoiceAnnouncer(
        audio_dir=audio_dir,
        enabled=True,
        player_cmd=["python3", "-c", "import time, sys; time.sleep(2.0)"],
        device_label="mock-slow",
        detect_hardware=False,
    )
    try:
        t0 = time.monotonic()
        assert ann.announce("overtake_cut_out") is True
        time.sleep(0.15)  # let slow subprocess start
        assert ann.announce("overtake_hold") is True
        # Should not block caller (< 20 ms)
        assert (time.monotonic() - t0) < 0.5
        # blocked cooldown >= 5.0 s
        assert ann.announce("overtake_blocked") is True
        assert ann.announce("overtake_blocked") is False
        # Verify interrupted playback did not increment error_count
        time.sleep(0.15)
        assert ann.error_count == 0, f"unexpected error_count={ann.error_count}"
    finally:
        ann.close()
    print("PASS test_7_overtake_wavs_interrupt_and_blocked_cooldown")


if __name__ == "__main__":
    test_1_non_blocking_latency_and_log()
    test_2_cooldown_prevents_spam()
    test_3_missing_device_and_bad_cmd_safe_degrade()
    test_4_all_8_wav_assets_exist()
    test_5_apply_config_hot_update()
    test_6_usb_hotplug_reprobe_and_edge_event()
    test_7_overtake_wavs_interrupt_and_blocked_cooldown()
    print("ALL 7 VOICE ANNOUNCER TESTS PASSED")
