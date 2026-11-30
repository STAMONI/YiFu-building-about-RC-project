"""Offline Chinese ASR engine powered by sherpa-onnx (Paraformer-zh-small)."""
from pathlib import Path
import numpy as np


class OfflineChineseASR:
    def __init__(self, model_dir: Path | None = None):
        base = Path(__file__).resolve().parent / "models" / "paraformer-zh-small"
        self.model_dir = Path(model_dir) if model_dir else base
        self.recognizer = None
        self.ready = False
        self.error = ""
        self._load()

    def _load(self):
        model_file = self.model_dir / "model.int8.onnx"
        if not model_file.is_file():
            model_file = self.model_dir / "model.onnx"
        tokens_file = self.model_dir / "tokens.txt"
        if not model_file.is_file() or not tokens_file.is_file():
            self.error = f"ASR 模型文件缺失: {self.model_dir}"
            return
        try:
            import sherpa_onnx
            self.recognizer = sherpa_onnx.OfflineRecognizer.from_paraformer(
                paraformer=str(model_file),
                tokens=str(tokens_file),
                num_threads=2,
                sample_rate=16000,
                feature_dim=80,
                decoding_method="greedy_search",
                provider="cpu",
            )
            self.ready = True
            self.error = ""
        except Exception as e:
            self.error = f"sherpa-onnx 加载失败: {e}"
            self.ready = False

    def transcribe(self, samples_f32: np.ndarray, sample_rate: int = 16000) -> str:
        if not self.ready or self.recognizer is None or samples_f32.size < 1600:
            return ""
        stream = self.recognizer.create_stream()
        stream.accept_waveform(sample_rate, samples_f32.astype(np.float32))
        self.recognizer.decode_stream(stream)
        return stream.result.text.strip()
