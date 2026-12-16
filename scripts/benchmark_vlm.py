#!/usr/bin/env python3
"""
VoxGuard - Edge VLM Offline Inference Benchmark Script
Tests local Ollama API (http://localhost:11434/api/chat) with qwen2.5vl:3b:
  1. Verifies strict JSON output parsing.
  2. Measures wall-clock inference latency (seconds) and token throughput.
  3. Samples /proc/meminfo during inference to record peak RAM & Swap usage.
"""

import argparse
import json
import threading
import time
import urllib.error
import urllib.request
from typing import Any, Dict, Tuple


def read_meminfo_mb() -> Tuple[float, float, float]:
    """Return (ram_used_mb, swap_used_mb, ram_total_mb) from /proc/meminfo."""
    info: Dict[str, int] = {}
    with open("/proc/meminfo", "r", encoding="utf-8") as f:
        for line in f:
            parts = line.split(":")
            if len(parts) == 2:
                key = parts[0].strip()
                val_kb = int(parts[1].strip().split()[0])
                info[key] = val_kb

    mem_total = info.get("MemTotal", 0)
    mem_avail = info.get("MemAvailable", 0)
    swap_total = info.get("SwapTotal", 0)
    swap_free = info.get("SwapFree", 0)

    ram_used_mb = (mem_total - mem_avail) / 1024.0
    swap_used_mb = (swap_total - swap_free) / 1024.0
    ram_total_mb = mem_total / 1024.0
    return ram_used_mb, swap_used_mb, ram_total_mb


class MemoryMonitor:
    """Background thread to sample peak RAM and Swap usage during inference."""

    def __init__(self, interval_s: float = 0.05) -> None:
        self.interval_s = interval_s
        self._stop_event = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self.baseline_ram_mb = 0.0
        self.peak_ram_mb = 0.0
        self.peak_swap_mb = 0.0
        self.ram_total_mb = 0.0

    def _run(self) -> None:
        while not self._stop_event.is_set():
            ram_mb, swap_mb, total_mb = read_meminfo_mb()
            if ram_mb > self.peak_ram_mb:
                self.peak_ram_mb = ram_mb
            if swap_mb > self.peak_swap_mb:
                self.peak_swap_mb = swap_mb
            self.ram_total_mb = total_mb
            time.sleep(self.interval_s)

    def start(self) -> None:
        ram_mb, swap_mb, total_mb = read_meminfo_mb()
        self.baseline_ram_mb = ram_mb
        self.peak_ram_mb = ram_mb
        self.peak_swap_mb = swap_mb
        self.ram_total_mb = total_mb
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        self._thread.join(timeout=1.0)


def query_ollama_ps(base_url: str) -> Dict[str, Any]:
    """Query /api/ps to inspect loaded model GPU/VRAM allocation."""
    url = f"{base_url.rstrip('/')}/api/ps"
    try:
        with urllib.request.urlopen(url, timeout=10) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except Exception as exc:
        return {"error": str(exc)}


def run_benchmark(base_url: str, model: str, timeout_s: int = 180) -> Dict[str, Any]:
    url = f"{base_url.rstrip('/')}/api/chat"
    payload = {
        "model": model,
        "stream": False,
        "format": "json",
        "options": {
            "temperature": 0.1,
            "num_predict": 256,
        },
        "messages": [
            {
                "role": "system",
                "content": (
                    "You are VoxGuard, an offline edge voice-navigation assistant for visually impaired users. "
                    "Always respond strictly with a valid JSON object containing these keys: "
                    '"intent" (string), "action" (string), "risk_level" ("low"|"medium"|"high"), '
                    '"speech_zh" (concise Chinese guidance string).'
                ),
            },
            {
                "role": "user",
                "content": "前方3米处有施工围挡占用人行道右侧，左侧有约1.2米通行空间，请给出导航指令。",
            },
        ],
    }

    data = json.dumps(payload).encode("utf-8")
    req = urllib.request.Request(
        url,
        data=data,
        headers={"Content-Type": "application/json"},
        method="POST",
    )

    monitor = MemoryMonitor(interval_s=0.05)
    monitor.start()
    t0 = time.perf_counter()
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            raw_body = resp.read().decode("utf-8")
    finally:
        elapsed_s = time.perf_counter() - t0
        monitor.stop()

    resp_json = json.loads(raw_body)
    content = resp_json.get("message", {}).get("content", "").strip()

    # Validate strict JSON output
    parsed_output = json.loads(content)

    load_s = resp_json.get("load_duration", 0) / 1e9
    prompt_eval_s = resp_json.get("prompt_eval_duration", 0) / 1e9
    eval_s = resp_json.get("eval_duration", 0) / 1e9
    eval_count = resp_json.get("eval_count", 0)
    prompt_eval_count = resp_json.get("prompt_eval_count", 0)
    tok_per_s = (eval_count / eval_s) if eval_s > 0 else 0.0

    ps_info = query_ollama_ps(base_url)

    return {
        "model": model,
        "json_valid": True,
        "parsed_output": parsed_output,
        "timing": {
            "wall_clock_s": round(elapsed_s, 3),
            "load_duration_s": round(load_s, 3),
            "prompt_eval_s": round(prompt_eval_s, 3),
            "eval_duration_s": round(eval_s, 3),
            "prompt_tokens": prompt_eval_count,
            "output_tokens": eval_count,
            "tokens_per_sec": round(tok_per_s, 2),
        },
        "memory": {
            "ram_total_mb": round(monitor.ram_total_mb, 1),
            "baseline_ram_mb": round(monitor.baseline_ram_mb, 1),
            "peak_ram_mb": round(monitor.peak_ram_mb, 1),
            "peak_ram_gb": round(monitor.peak_ram_mb / 1024.0, 2),
            "peak_swap_mb": round(monitor.peak_swap_mb, 1),
        },
        "ollama_ps": ps_info,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="VoxGuard Ollama VLM JSON Benchmark")
    parser.add_argument("--url", default="http://localhost:11434", help="Ollama base URL")
    parser.add_argument("--model", default="qwen2.5vl:3b", help="Ollama model name")
    parser.add_argument("--runs", type=int, default=2, help="Number of runs (1st=cold/load, 2nd=warm)")
    args = parser.parse_args()

    results = []
    for i in range(1, args.runs + 1):
        label = "Run 1 (Cold/Initial)" if i == 1 else f"Run {i} (Warm)"
        print(f"=== {label} | model={args.model} ===")
        res = run_benchmark(args.url, args.model)
        results.append(res)
        print(f"Strict JSON Valid : {res['json_valid']}")
        print("Model JSON Output :")
        print(json.dumps(res["parsed_output"], ensure_ascii=False, indent=2))
        t = res["timing"]
        m = res["memory"]
        print(
            f"Timing            : wall={t['wall_clock_s']}s | load={t['load_duration_s']}s | "
            f"eval={t['eval_duration_s']}s ({t['output_tokens']} tok @ {t['tokens_per_sec']} tok/s)"
        )
        print(
            f"Memory            : baseline={m['baseline_ram_mb']} MB | "
            f"peak_ram={m['peak_ram_mb']} MB ({m['peak_ram_gb']} GB / {round(m['ram_total_mb']/1024, 2)} GB) | "
            f"peak_swap={m['peak_swap_mb']} MB"
        )
        print()

    print("=== SUMMARY JSON ===")
    print(json.dumps(results, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
