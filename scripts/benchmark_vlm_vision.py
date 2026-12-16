#!/usr/bin/env python3
"""
VoxGuard - Multimodal Vision + 2D BBox + Slim JSON Schema Benchmark
Runs on Jetson Orin Nano Super via local Ollama API (http://localhost:11434/api/chat):
  - Tests 3 input resolutions: 320x240, 480x360, 640x480 (2 warm uncached runs each).
  - Enforces slim JSON Schema (minified single-line JSON, <= 40-45 tokens, temperature=0.0).
  - Measures true uncached vision encode + prefill (prompt_eval_duration), eval_duration,
    output token count, wall-clock latency, and peak RAM / Swap via /proc/meminfo.
  - Maps Qwen2.5-VL native 2D bbox back to original image and saves vis_<W>x<H>.jpg.
"""

import argparse
import base64
import io
import json
import math
import os
import threading
import time
import urllib.error
import urllib.request
from typing import Any, Dict, List, Tuple

from PIL import Image, ImageDraw, ImageFont

VALID_INTENTS = {"increase_clearance", "stop_near", "slow_down", "avoid", "cancel"}
VALID_SCOPES = {"temporary", "persistent"}

SLIM_JSON_SCHEMA: Dict[str, Any] = {
    "type": "object",
    "properties": {
        "intent": {
            "type": "string",
            "enum": ["increase_clearance", "stop_near", "slow_down", "avoid", "cancel"],
        },
        "target": {
            "type": "object",
            "properties": {
                "label": {"type": "string"},
                "bbox": {
                    "type": "array",
                    "items": {"type": "integer"},
                    "minItems": 4,
                    "maxItems": 4,
                },
            },
            "required": ["label", "bbox"],
        },
        "constraint": {
            "type": "object",
            "properties": {
                "clearance_m": {"type": ["number", "null"]},
                "speed_limit_mps": {"type": ["number", "null"]},
            },
            "required": ["clearance_m", "speed_limit_mps"],
        },
        "scope": {
            "type": "string",
            "enum": ["temporary", "persistent"],
        },
    },
    "required": ["intent", "target", "constraint", "scope"],
}


def compute_qwen25vl_proc_size(
    in_w: int,
    in_h: int,
    min_pixels: int = 802816,
    max_pixels: int = 802816,
    factor: int = 28,
) -> Tuple[int, int]:
    """Compute Qwen2.5-VL internal smart_resize (proc_w, proc_h) used by Ollama mtmd."""
    h_bar = round(in_h / factor) * factor
    w_bar = round(in_w / factor) * factor
    if h_bar * w_bar > max_pixels:
        beta = math.sqrt((in_h * in_w) / max_pixels)
        h_bar = max(factor, math.floor(in_h / beta / factor) * factor)
        w_bar = max(factor, math.floor(in_w / beta / factor) * factor)
    elif h_bar * w_bar < min_pixels:
        beta = math.sqrt(min_pixels / (in_h * in_w))
        h_bar = math.ceil(in_h * beta / factor) * factor
        w_bar = math.ceil(in_w * beta / factor) * factor
    return w_bar, h_bar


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

    return (
        (mem_total - mem_avail) / 1024.0,
        (swap_total - swap_free) / 1024.0,
        mem_total / 1024.0,
    )


class MemoryMonitor:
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


def validate_slim_schema(obj: Any) -> bool:
    if not isinstance(obj, dict):
        return False
    if obj.get("intent") not in VALID_INTENTS:
        return False
    if obj.get("scope") not in VALID_SCOPES:
        return False
    target = obj.get("target")
    if not isinstance(target, dict) or not isinstance(target.get("label"), str):
        return False
    bbox = target.get("bbox")
    if not (isinstance(bbox, list) and len(bbox) == 4 and all(isinstance(v, (int, float)) for v in bbox)):
        return False
    constraint = obj.get("constraint")
    if not isinstance(constraint, dict):
        return False
    if "clearance_m" not in constraint or "speed_limit_mps" not in constraint:
        return False
    return True


def encode_resized_jpeg_b64(
    img: Image.Image,
    width: int,
    height: int,
    quality: int = 85,
    nonce: int = 0,
) -> str:
    """Resize image and optionally perturb 1 corner pixel to prevent prompt-cache hits."""
    resample = getattr(Image, "Resampling", Image).BILINEAR
    resized = img.resize((width, height), resample)
    if nonce > 0:
        px = resized.load()
        r, g, b = px[0, 0]
        px[0, 0] = ((r + nonce * 17) % 256, (g + nonce * 31) % 256, b)
    buf = io.BytesIO()
    resized.save(buf, format="JPEG", quality=quality)
    return base64.b64encode(buf.getvalue()).decode("ascii")


def query_ollama_ps(base_url: str) -> Dict[str, Any]:
    try:
        with urllib.request.urlopen(f"{base_url.rstrip('/')}/api/ps", timeout=10) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except Exception as exc:
        return {"error": str(exc)}


def call_vlm(
    base_url: str,
    model: str,
    img_b64: str,
    instruction: str,
    timeout_s: int = 180,
) -> Dict[str, Any]:
    system_prompt = (
        "You are VoxGuard's perception-to-constraint parser. "
        "Return ONLY minified single-line JSON (NO newlines, NO indentation spaces) matching the schema. "
        "Keep target.label to 1 short English word (e.g. 'person'). "
        "Output target.bbox as [x1,y1,x2,y2] bounding box coordinates of the referenced object."
    )

    payload = {
        "model": model,
        "stream": False,
        "format": SLIM_JSON_SCHEMA,
        "options": {
            "temperature": 0.0,
            "num_predict": 96,
            "num_ctx": 2048,
        },
        "messages": [
            {"role": "system", "content": system_prompt},
            {"role": "user", "content": instruction, "images": [img_b64]},
        ],
    }

    req = urllib.request.Request(
        f"{base_url.rstrip('/')}/api/chat",
        data=json.dumps(payload).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )

    monitor = MemoryMonitor(interval_s=0.05)
    monitor.start()
    t0 = time.perf_counter()
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            raw_body = resp.read().decode("utf-8")
    except urllib.error.HTTPError as exc:
        err_body = exc.read().decode("utf-8", errors="replace")
        raise RuntimeError(f"HTTP {exc.code}: {err_body}") from exc
    finally:
        elapsed_s = time.perf_counter() - t0
        monitor.stop()

    resp_json = json.loads(raw_body)
    content = resp_json.get("message", {}).get("content", "").strip()

    json_valid = False
    schema_valid = False
    parsed: Any = None
    try:
        parsed = json.loads(content)
        json_valid = True
        schema_valid = validate_slim_schema(parsed)
    except Exception:
        pass

    load_s = resp_json.get("load_duration", 0) / 1e9
    prompt_eval_s = resp_json.get("prompt_eval_duration", 0) / 1e9
    eval_s = resp_json.get("eval_duration", 0) / 1e9
    prompt_tokens = resp_json.get("prompt_eval_count", 0)
    eval_tokens = resp_json.get("eval_count", 0)
    tok_per_s = (eval_tokens / eval_s) if eval_s > 0 else 0.0

    return {
        "raw_content": content,
        "json_valid": json_valid,
        "schema_valid": schema_valid,
        "parsed": parsed,
        "timing": {
            "wall_clock_s": round(elapsed_s, 3),
            "load_duration_s": round(load_s, 3),
            "prompt_eval_s": round(prompt_eval_s, 3),
            "eval_duration_s": round(eval_s, 3),
            "prompt_tokens": prompt_tokens,
            "eval_tokens": eval_tokens,
            "tokens_per_sec": round(tok_per_s, 2),
        },
        "memory": {
            "ram_total_mb": round(monitor.ram_total_mb, 1),
            "baseline_ram_mb": round(monitor.baseline_ram_mb, 1),
            "peak_ram_mb": round(monitor.peak_ram_mb, 1),
            "peak_ram_gb": round(monitor.peak_ram_mb / 1024.0, 2),
            "peak_swap_mb": round(monitor.peak_swap_mb, 1),
        },
    }


def map_bbox_to_orig(
    bbox: List[float],
    in_w: int,
    in_h: int,
    orig_w: int,
    orig_h: int,
) -> Tuple[Tuple[int, int, int, int], Tuple[int, int]]:
    """Map Qwen2.5-VL native preprocessed-space bbox back to original image pixels."""
    proc_w, proc_h = compute_qwen25vl_proc_size(in_w, in_h)
    x1, y1, x2, y2 = bbox

    # Map from (proc_w, proc_h) to (orig_w, orig_h)
    ox1 = max(0, min(orig_w - 1, int(round(x1 * orig_w / float(proc_w)))))
    oy1 = max(0, min(orig_h - 1, int(round(y1 * orig_h / float(proc_h)))))
    ox2 = max(0, min(orig_w - 1, int(round(x2 * orig_w / float(proc_w)))))
    oy2 = max(0, min(orig_h - 1, int(round(y2 * orig_h / float(proc_h)))))
    if ox1 > ox2:
        ox1, ox2 = ox2, ox1
    if oy1 > oy2:
        oy1, oy2 = oy2, oy1
    return (ox1, oy1, ox2, oy2), (proc_w, proc_h)


def draw_bbox_visualization(
    orig_img: Image.Image,
    bbox_orig: Tuple[int, int, int, int],
    label: str,
    intent: str,
    res_tag: str,
    wall_s: float,
    out_path: str,
) -> None:
    vis = orig_img.copy()
    draw = ImageDraw.Draw(vis)
    ox1, oy1, ox2, oy2 = bbox_orig

    # Draw thick bright red bounding box
    for offset in range(4):
        draw.rectangle(
            [ox1 - offset, oy1 - offset, ox2 + offset, oy2 + offset],
            outline=(255, 40, 40),
        )

    text = f"{intent}:{label} | {res_tag} | {wall_s:.2f}s | {list(bbox_orig)}"
    try:
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 18)
    except Exception:
        font = ImageFont.load_default()

    ty = max(4, oy1 - 28)
    tb = draw.textbbox((ox1, ty), text, font=font)
    draw.rectangle([tb[0] - 4, tb[1] - 2, tb[2] + 4, tb[3] + 2], fill=(255, 40, 40))
    draw.text((ox1, ty), text, fill=(255, 255, 255), font=font)

    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    vis.save(out_path, format="JPEG", quality=92)


def main() -> None:
    parser = argparse.ArgumentParser(description="VoxGuard Multimodal 3-Resolution VLM Benchmark")
    parser.add_argument("--url", default="http://localhost:11434")
    parser.add_argument("--model", default="qwen2.5vl:3b")
    parser.add_argument("--image", default=os.path.expanduser("~/VoxGuard/assets/test_scene.jpg"))
    parser.add_argument("--out-dir", default=os.path.expanduser("~/VoxGuard/outputs"))
    parser.add_argument(
        "--instruction",
        default="离前面穿米白色外套的人远一点，至少保持1.5米距离",
    )
    parser.add_argument("--runs", type=int, default=2, help="Warm uncached runs per resolution")
    args = parser.parse_args()

    orig_img = Image.open(args.image).convert("RGB")
    orig_w, orig_h = orig_img.size
    print(f"Loaded image: {args.image} ({orig_w}x{orig_h})")
    print(f"Instruction : {args.instruction}")

    # Warmup call so model is resident in VRAM before timed runs
    print("\n=== Warmup (320x240) ===")
    warm_b64 = encode_resized_jpeg_b64(orig_img, 320, 240, nonce=99)
    warm_res = call_vlm(args.url, args.model, warm_b64, args.instruction)
    print(
        f"Warmup done: wall={warm_res['timing']['wall_clock_s']}s | "
        f"load={warm_res['timing']['load_duration_s']}s | "
        f"valid={warm_res['schema_valid']} | tok={warm_res['timing']['eval_tokens']} | "
        f"out={warm_res['raw_content']}"
    )

    resolutions = [(320, 240), (480, 360), (640, 480)]
    summary_rows = []
    full_report: Dict[str, Any] = {
        "image": args.image,
        "orig_size": [orig_w, orig_h],
        "instruction": args.instruction,
        "model": args.model,
        "warmup": warm_res,
        "resolutions": {},
    }

    nonce_counter = 1
    for w, h in resolutions:
        res_tag = f"{w}x{h}"
        trials = []
        print(f"\n=== Resolution {res_tag} (2 uncached warm runs) ===")
        for run_idx in range(1, args.runs + 1):
            img_b64 = encode_resized_jpeg_b64(orig_img, w, h, nonce=nonce_counter)
            nonce_counter += 1
            r = call_vlm(args.url, args.model, img_b64, args.instruction)
            trials.append(r)
            t = r["timing"]
            m = r["memory"]
            print(
                f"  Run {run_idx}: schema_ok={r['schema_valid']} | "
                f"prompt_eval={t['prompt_eval_s']}s ({t['prompt_tokens']} tok) | "
                f"eval={t['eval_duration_s']}s ({t['eval_tokens']} tok @ {t['tokens_per_sec']} tok/s) | "
                f"wall={t['wall_clock_s']}s | "
                f"peak_ram={m['peak_ram_mb']}MB ({m['peak_ram_gb']}GB) | "
                f"peak_swap={m['peak_swap_mb']}MB"
            )
            print(f"    JSON: {r['raw_content']}")

        avg_prompt_s = round(sum(x["timing"]["prompt_eval_s"] for x in trials) / len(trials), 3)
        avg_eval_s = round(sum(x["timing"]["eval_duration_s"] for x in trials) / len(trials), 3)
        avg_eval_tok = round(sum(x["timing"]["eval_tokens"] for x in trials) / len(trials), 1)
        avg_prompt_tok = round(sum(x["timing"]["prompt_tokens"] for x in trials) / len(trials), 1)
        avg_wall_s = round(sum(x["timing"]["wall_clock_s"] for x in trials) / len(trials), 3)
        max_ram_mb = round(max(x["memory"]["peak_ram_mb"] for x in trials), 1)
        max_ram_gb = round(max_ram_mb / 1024.0, 2)
        max_swap_mb = round(max(x["memory"]["peak_swap_mb"] for x in trials), 1)
        all_valid = all(x["schema_valid"] for x in trials)

        vis_path = os.path.join(args.out_dir, f"vis_{res_tag}.jpg")
        last_parsed = trials[-1]["parsed"]
        bbox_orig = None
        proc_size = None
        if trials[-1]["schema_valid"] and last_parsed:
            raw_bbox = last_parsed["target"]["bbox"]
            label = last_parsed["target"]["label"]
            intent = last_parsed["intent"]
            bbox_orig, proc_size = map_bbox_to_orig(raw_bbox, w, h, orig_w, orig_h)
            draw_bbox_visualization(orig_img, bbox_orig, label, intent, res_tag, avg_wall_s, vis_path)
            print(
                f"  Saved visualization: {vis_path} | "
                f"raw_bbox={raw_bbox} (proc={proc_size}) -> orig_bbox={list(bbox_orig)}"
            )

        row = {
            "resolution": res_tag,
            "all_schema_valid": all_valid,
            "avg_prompt_tokens": avg_prompt_tok,
            "avg_prompt_eval_s": avg_prompt_s,
            "avg_eval_tokens": avg_eval_tok,
            "avg_eval_s": avg_eval_s,
            "avg_wall_s": avg_wall_s,
            "peak_ram_mb": max_ram_mb,
            "peak_ram_gb": max_ram_gb,
            "peak_swap_mb": max_swap_mb,
            "raw_bbox": last_parsed["target"]["bbox"] if last_parsed else None,
            "proc_size": list(proc_size) if proc_size else None,
            "orig_bbox": list(bbox_orig) if bbox_orig else None,
            "vis_path": vis_path,
        }
        summary_rows.append(row)
        full_report["resolutions"][res_tag] = {"summary": row, "trials": trials}

    full_report["ollama_ps"] = query_ollama_ps(args.url)
    report_path = os.path.join(args.out_dir, "vision_benchmark_report.json")
    os.makedirs(args.out_dir, exist_ok=True)
    with open(report_path, "w", encoding="utf-8") as f:
        json.dump(full_report, f, ensure_ascii=False, indent=2)

    print("\n=== SUMMARY TABLE ===")
    for row in summary_rows:
        print(
            f"{row['resolution']:8s} | ok={str(row['all_schema_valid']):5s} | "
            f"prefill={row['avg_prompt_eval_s']:.3f}s ({row['avg_prompt_tokens']:.0f} tok) | "
            f"gen={row['avg_eval_s']:.3f}s ({row['avg_eval_tokens']:.1f} tok) | "
            f"wall={row['avg_wall_s']:.3f}s | "
            f"RAM={row['peak_ram_mb']:.1f}MB ({row['peak_ram_gb']:.2f}GB) | "
            f"Swap={row['peak_swap_mb']:.1f}MB | bbox={row['raw_bbox']} -> {row['orig_bbox']}"
        )
    print(f"\nFull JSON report saved to: {report_path}")


if __name__ == "__main__":
    main()
