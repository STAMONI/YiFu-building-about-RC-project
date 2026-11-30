"""Ultra-low-latency Local Neural TTS (espeak-ng + ONNXRuntime Piper VITS) + Cloud Streaming TTS (edge-tts)."""
import asyncio
import io
import wave
import json
import random
from pathlib import Path
import subprocess
import threading
import unicodedata

import numpy as np

try:
    import edge_tts
except Exception:
    edge_tts = None


VOICE_OPTIONS = [
    {"id": "local-fast", "name": "⚡ 本地极速女声 (0.1s 离线)"},
    {"id": "zh-CN-XiaoxiaoNeural", "name": "☁ 晓晓 (云端温暖女声)"},
    {"id": "zh-CN-YunxiNeural", "name": "☁ 云希 (云端阳光男声)"},
    {"id": "zh-CN-YunjianNeural", "name": "☁ 云健 (云端播音男声)"},
    {"id": "zh-CN-XiaoyiNeural", "name": "☁ 晓伊 (云端活泼女声)"},
    {"id": "zh-CN-liaoning-XiaobeiNeural", "name": "☁ 晓北 (云端东北方言)"},
    {"id": "zh-CN-shaanxi-XiaoniNeural", "name": "☁ 晓妮 (云端陕西方言)"},
]


class PiperOnnxTTS:
    """Direct ONNXRuntime inference for Piper zh_CN-huayan-medium.onnx using espeak-ng IPA."""
    def __init__(self, model_dir: Path):
        self.sess = None
        self.id_map = {}
        self.sample_rate = 22050
        self.noise_scale = 0.667
        self.length_scale = 1.0
        self.noise_w = 0.8
        self.ready = False

        onnx_path = model_dir / "zh_CN-huayan-medium.onnx"
        json_path = model_dir / "zh_CN-huayan-medium.onnx.json"
        if not onnx_path.is_file() or not json_path.is_file():
            return
        try:
            import onnxruntime as ort
            meta = json.loads(json_path.read_text(encoding="utf-8"))
            self.id_map = meta.get("phoneme_id_map", {})
            self.sample_rate = int(meta.get("audio", {}).get("sample_rate", 22050))
            inf = meta.get("inference", {})
            self.noise_scale = float(inf.get("noise_scale", 0.667))
            self.length_scale = float(inf.get("length_scale", 1.0))
            self.noise_w = float(inf.get("noise_w", 0.8))
            self.sess = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
            self.ready = True
            print(f"[tts] Piper ONNXRuntime loaded: {onnx_path.name} (sr={self.sample_rate})", flush=True)
        except Exception as e:
            print(f"[tts] Piper ONNX load failed: {e}", flush=True)

    def text_to_ids(self, text: str) -> list[int]:
        r = subprocess.run(
            ["espeak-ng", "-q", "--ipa=3", "-v", "cmn", text],
            capture_output=True, text=True, timeout=3
        )
        ipa = unicodedata.normalize("NFD", r.stdout.replace("\n", " ").strip())
        pad = self.id_map.get("_", [0])[0]
        bos = self.id_map.get("^", [1])[0]
        eos = self.id_map.get("$", [2])[0]
        ids = [bos, pad]
        for ch in ipa:
            if ch in self.id_map:
                ids.extend(self.id_map[ch])
                ids.append(pad)
            elif ch == " " and " " in self.id_map:
                ids.extend(self.id_map[" "])
                ids.append(pad)
        ids.append(eos)
        return ids

    def synthesize(self, text: str, speed: float = 1.0) -> tuple[np.ndarray, int]:
        if not self.ready or self.sess is None:
            return np.array([], dtype=np.int16), self.sample_rate
        ids = self.text_to_ids(text)
        if len(ids) <= 3:
            return np.array([], dtype=np.int16), self.sample_rate
        inp = np.array([ids], dtype=np.int64)
        inp_len = np.array([len(ids)], dtype=np.int64)
        scales = np.array([self.noise_scale, self.length_scale / max(0.6, min(1.6, speed)), self.noise_w], dtype=np.float32)
        out = self.sess.run(None, {"input": inp, "input_lengths": inp_len, "scales": scales})[0]
        audio = np.squeeze(out).astype(np.float32)
        pcm = (np.clip(audio, -1.0, 1.0) * 32767.0).astype(np.int16)
        return pcm, self.sample_rate


class HybridTTSSpeaker:
    def __init__(self, card: str = "plughw:0,0", config_path: Path | None = None):
        self.card = card
        self.config_path = config_path
        self.lock = threading.RLock()
        self.cfg = {
            "enabled": True,
            "voice": "zh-CN-XiaoxiaoNeural",
            "volume": 55,
            "rate": 5,
        }
        self._load()
        self._apply_alsa_volume(self.cfg["volume"])

        self.piper = PiperOnnxTTS(Path(__file__).resolve().parent / "models" / "vits-huayan")
        self._filler_proc = None
        self._filler_wavs = []
        self._last_filler_idx = -1
        threading.Thread(target=self._precache_filler, daemon=True).start()
        self._loop = asyncio.new_event_loop()
        threading.Thread(target=self._loop.run_forever, daemon=True).start()

    def _load(self):
        if self.config_path and self.config_path.is_file():
            try:
                self.cfg.update(json.loads(self.config_path.read_text(encoding="utf-8")))
            except Exception:
                pass

    def _save(self):
        if self.config_path:
            self.config_path.parent.mkdir(parents=True, exist_ok=True)
            self.config_path.write_text(json.dumps(self.cfg, ensure_ascii=False, indent=2), encoding="utf-8")

    @staticmethod
    def _apply_alsa_volume(vol: int):
        v = max(0, min(100, int(vol)))
        for ctrl in ("Speaker", "PCM", "Master"):
            r = subprocess.run(["amixer", "-c", "0", "sset", ctrl, f"{v}%"],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            if r.returncode == 0:
                break

    def get_config(self) -> dict:
        with self.lock:
            return {**self.cfg, "local_ready": self.piper.ready, "voices": VOICE_OPTIONS}

    def update_config(self, updates: dict) -> dict:
        with self.lock:
            if "enabled" in updates:
                self.cfg["enabled"] = bool(updates["enabled"])
            if "voice" in updates and str(updates["voice"]).strip():
                self.cfg["voice"] = str(updates["voice"]).strip()
            if "volume" in updates:
                self.cfg["volume"] = max(0, min(100, int(updates["volume"])))
                self._apply_alsa_volume(self.cfg["volume"])
            if "rate" in updates:
                self.cfg["rate"] = max(-30, min(40, int(updates["rate"])))
            self._save()
            return self.get_config()


    def _precache_filler(self):
        """Load multiple natural Xiaoxiao filler WAVs into RAM for varied instant responses."""
        f_dir = Path(__file__).resolve().parent / "models" / "fillers"
        wavs = []
        if f_dir.is_dir():
            for fp in sorted(f_dir.glob("*.wav")):
                try:
                    wavs.append(fp.read_bytes())
                except Exception:
                    pass
        if not wavs:
            single = Path(__file__).resolve().parent / "models" / "filler_think.wav"
            if single.is_file():
                wavs.append(single.read_bytes())
        self._filler_wavs = wavs
        print(f"[tts] Loaded {len(wavs)} natural filler WAVs into RAM.", flush=True)

    def play_filler(self):
        """Play a randomly chosen natural filler phrase (non-repeating, interruptible at any ms)."""
        if not self.cfg.get("enabled", True) or not self._filler_wavs:
            return
        self.stop_filler()
        n = len(self._filler_wavs)
        choices = [i for i in range(n) if i != self._last_filler_idx] or [0]
        idx = random.choice(choices)
        self._last_filler_idx = idx
        wav_data = self._filler_wavs[idx]
        try:
            proc = subprocess.Popen(
                ["aplay", "-q", "-D", "default", "-"],
                stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            )
            self._filler_proc = proc
            def _feed(p_obj, data):
                try:
                    p_obj.stdin.write(data)
                    p_obj.stdin.close()
                except Exception:
                    pass
            threading.Thread(target=_feed, args=(proc, wav_data), daemon=True).start()
        except Exception:
            self._filler_proc = None

    def stop_filler(self):
        """Immediately interrupt '让我思考一下' as soon as real AI reply arrives."""
        proc = self._filler_proc
        self._filler_proc = None
        if proc is not None and proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=0.15)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass

    def speak_async(self, text: str, force: bool = False):
        if (not force and not self.cfg.get("enabled", True)) or not text or not text.strip():
            return
        threading.Thread(target=self.speak_sync, args=(text.strip(),), daemon=True).start()

    def speak_sync(self, text: str) -> str:
        clean = text.replace("*", "").replace("#", "").replace("`", "").strip()
        if not clean:
            return "empty"
        with self.lock:
            voice = self.cfg["voice"]
            rate = int(self.cfg["rate"])
            # 1) 本地极速模式：先走 Piper ONNX，若失败自动回退云端晓晓！
            if voice == "local-fast":
                if self.piper.ready and self._try_local_piper(clean, rate):
                    return "local-piper-onnx"
                if edge_tts is not None and self._try_stream_edge_tts(clean, "zh-CN-XiaoxiaoNeural", f"{rate:+d}%"):
                    return "edge-tts-fallback"
                return "failed"
            # 2) 云端音色模式：先走 edge-tts，断网自动降级本地 Piper ONNX！
            if edge_tts is not None and self._try_stream_edge_tts(clean, voice, f"{rate:+d}%"):
                return "edge-tts-stream"
            if self.piper.ready and self._try_local_piper(clean, rate):
                return "local-piper-fallback"
            return "failed"

    def _try_local_piper(self, text: str, rate: int) -> bool:
        try:
            speed = max(0.7, min(1.5, 1.0 + rate / 100.0))
            pcm, sr = self.piper.synthesize(text, speed=speed)
            if pcm.size < 400:
                return False
            buf = io.BytesIO()
            with wave.open(buf, "wb") as wf:
                wf.setnchannels(1); wf.setsampwidth(2); wf.setframerate(sr)
                wf.writeframes(pcm.tobytes())
            self.stop_filler()
            wav_bytes = buf.getvalue()
            for dev in ("default", self.card, "pulse"):
                ap = subprocess.Popen(
                    ["aplay", "-q", "-D", dev, "-"],
                    stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
                )
                ap.communicate(wav_bytes, timeout=15)
                if ap.returncode == 0:
                    return True
            return False
        except Exception as e:
            print(f"[tts] piper play error: {e}", flush=True)
            return False

    def _try_stream_edge_tts(self, text: str, voice: str, rate_str: str) -> bool:
        ff = ap = None
        try:
            ff = subprocess.Popen(
                ["ffmpeg", "-loglevel", "quiet", "-f", "mp3", "-i", "pipe:0",
                 "-ar", "16000", "-ac", "1", "-f", "wav", "pipe:1"],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL
            )
            ap = subprocess.Popen(
                ["aplay", "-q", "-D", "default", "-"],
                stdin=ff.stdout, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
            )
            ff.stdout.close()

            async def _pump():
                comm = edge_tts.Communicate(text, voice=voice, rate=rate_str)
                got_audio = False
                async for chunk in comm.stream():
                    if chunk["type"] == "audio" and chunk["data"]:
                        if not got_audio:
                            self.stop_filler()
                        got_audio = True
                        ff.stdin.write(chunk["data"])
                        ff.stdin.flush()
                return got_audio

            fut = asyncio.run_coroutine_threadsafe(_pump(), self._loop)
            got = fut.result(timeout=8)
            try:
                ff.stdin.close()
            except Exception:
                pass
            ff.wait(timeout=8)
            ap.wait(timeout=12)
            return bool(got)
        except Exception:
            for p in (ff, ap):
                if p:
                    try:
                        p.kill()
                    except Exception:
                        pass
            return False
