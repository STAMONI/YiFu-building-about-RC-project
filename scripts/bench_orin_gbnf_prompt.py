#!/usr/bin/env python3
"""
Orin CUDA llama-server Minimal Prompt + GBNF Grammar Benchmark (320x240 JPEG q=75).
Verifies:
  1) pred_n token count (max_tokens=24 without truncation)
  2) end-to-end latency on 3 distinct uncached images (~1.1s target)
  3) [0,1000] normalized bbox -> 320x240 pixel accuracy vs previous baseline
"""
import base64
import json
import re
import tempfile
import time
import urllib.request
from pathlib import Path

from PIL import Image, ImageDraw

API_URL = "http://127.0.0.1:11435/v1/chat/completions"

SYSTEM_PROMPT = """You are a bbox locator. Output exactly ONE line. No words, no explanation, no markdown.

Target present -> [x1,y1,x2,y2,m]
Target absent  -> NONE

Coordinates: integers 0-1000, normalized to image width/height. Top-left origin, x right, y down.
Never raw pixels. Never decimals. Tight box on the whole visible target. x1<x2, y1<y2.
m: safety distance in meters from the command, 0-9.9, at most one decimal.
cm -> m: 80cm -> 0.8. No distance stated -> 0.
Stop immediately after ] or NONE."""

USER_PROMPT = "Locate the person, keep 1.5m distance"

GBNF_GRAMMAR = r'''
root  ::= box | "NONE"
box   ::= "[" coord "," coord "," coord "," coord "," dist "]"
coord ::= "1000" | [1-9] [0-9] [0-9] | [1-9] [0-9] | [0-9]
dist  ::= [0-9] ("." [0-9])?
'''.strip()

PREV_BASELINE_BOXES = {
    "Image 1 (orig 320x240)": [1, 56, 308, 175],
    "Image 2 (flip+crop 320x240)": [192, 92, 243, 210],
    "Image 3 (crop+overlay 320x240)": [94, 103, 142, 218],
}


def compute_iou(a, b):
    ix1, iy1 = max(a[0], b[0]), max(a[1], b[1])
    ix2, iy2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0, ix2 - ix1) * max(0, iy2 - iy1)
    area_a = max(0, a[2] - a[0]) * max(0, a[3] - a[1])
    area_b = max(0, b[2] - b[0]) * max(0, b[3] - b[1])
    union = area_a + area_b - inter
    return inter / union if union > 0 else 0.0


def prepare_3_distinct_images(src_path: Path):
    tmp_dir = Path(tempfile.gettempdir()) / "voxguard_orin_gbnf_bench"
    tmp_dir.mkdir(parents=True, exist_ok=True)
    out1 = tmp_dir / "img1_orig_320x240.jpg"
    out2 = tmp_dir / "img2_flip_crop_320x240.jpg"
    out3 = tmp_dir / "img3_shifted_box_320x240.jpg"

    im = Image.open(src_path).convert("RGB")
    w, h = im.size
    im.resize((320, 240), Image.BICUBIC).save(out1, format="JPEG", quality=75)

    c2 = im.crop((int(w * 0.08), int(h * 0.05), w, int(h * 0.95)))
    c2 = c2.resize((320, 240), Image.BICUBIC).transpose(Image.FLIP_LEFT_RIGHT)
    c2.save(out2, format="JPEG", quality=75)

    c3 = im.crop((0, 0, int(w * 0.92), int(h * 0.92))).resize((320, 240), Image.BICUBIC)
    ImageDraw.Draw(c3).rectangle([10, 10, 90, 50], fill=(255, 180, 0))
    c3.save(out3, format="JPEG", quality=75)

    items = []
    for label, p in [
        ("Image 1 (orig 320x240)", out1),
        ("Image 2 (flip+crop 320x240)", out2),
        ("Image 3 (crop+overlay 320x240)", out3),
    ]:
        raw = p.read_bytes()
        b64 = base64.b64encode(raw).decode("ascii")
        items.append((label, f"data:image/jpeg;base64,{b64}", len(raw)))
    return items


def query_once(data_url: str) -> dict:
    payload = {
        "model": "qwen2.5vl-3b",
        "max_tokens": 24,
        "temperature": 0.0,
        "grammar": GBNF_GRAMMAR,
        "messages": [
            {"role": "system", "content": SYSTEM_PROMPT},
            {
                "role": "user",
                "content": [
                    {"type": "text", "text": USER_PROMPT},
                    {"type": "image_url", "image_url": {"url": data_url}},
                ],
            },
        ],
    }
    data = json.dumps(payload).encode("utf-8")
    req = urllib.request.Request(API_URL, data=data, headers={"Content-Type": "application/json"}, method="POST")
    t0 = time.perf_counter()
    with urllib.request.urlopen(req, timeout=120) as resp:
        body = json.loads(resp.read().decode("utf-8"))
    wall_ms = (time.perf_counter() - t0) * 1000.0
    timings = body.get("timings", {})
    choice = body["choices"][0]
    content = choice["message"]["content"].strip()
    finish_reason = choice.get("finish_reason", "")
    return {
        "wall_ms": wall_ms,
        "prompt_n": timings.get("prompt_n", 0),
        "cache_n": timings.get("cache_n", 0),
        "prompt_ms": timings.get("prompt_ms", 0.0),
        "predicted_n": timings.get("predicted_n", 0),
        "predicted_ms": timings.get("predicted_ms", 0.0),
        "finish_reason": finish_reason,
        "content": content,
    }


def main():
    src = Path.home() / "VoxGuard" / "assets" / "test_scene.jpg"
    images = prepare_3_distinct_images(src)
    results = []
    print("=== Orin CUDA llama-server Minimal Prompt + GBNF Benchmark (320x240 q=75) ===")
    for label, data_url, nbytes in images:
        r = query_once(data_url)
        r["label"] = label
        r["kb"] = round(nbytes / 1024.0, 1)

        m = re.fullmatch(r"\[(\d+),(\d+),(\d+),(\d+),(\d+(?:\.\d)?)\]", r["content"])
        if m:
            nx1, ny1, nx2, ny2 = (int(m.group(i)) for i in range(1, 5))
            dist_m = float(m.group(5))
            px_box = [round(nx1 * 320 / 1000), round(ny1 * 240 / 1000), round(nx2 * 320 / 1000), round(ny2 * 240 / 1000)]
            base_box = PREV_BASELINE_BOXES[label]
            iou = compute_iou(px_box, base_box)
            r["px_box_320x240"] = px_box
            r["dist_m"] = dist_m
            r["baseline_box"] = base_box
            r["iou_vs_baseline"] = round(iou, 3)
        else:
            r["px_box_320x240"] = None
            r["iou_vs_baseline"] = None

        results.append(r)
        print(
            f"  [{label} | {r['kb']} KB] "
            f"wall={r['wall_ms']:.1f}ms | prompt_n={r['prompt_n']} (cache={r['cache_n']}) | "
            f"prompt_ms={r['prompt_ms']:.1f}ms | pred_n={r['predicted_n']} ({r['finish_reason']}) | pred_ms={r['predicted_ms']:.1f}ms"
        )
        print(f"    raw={r['content']!r} -> px320x240={r['px_box_320x240']} vs prev={PREV_BASELINE_BOXES[label]} (IoU={r['iou_vs_baseline']})")

    avg_wall = sum(x["wall_ms"] for x in results) / len(results)
    avg_pm = sum(x["prompt_ms"] for x in results) / len(results)
    avg_em = sum(x["predicted_ms"] for x in results) / len(results)
    avg_pn = sum(x["predicted_n"] for x in results) / len(results)
    print(f"\n  [3-Image Avg] wall={avg_wall:.1f}ms | prompt_ms={avg_pm:.1f}ms | pred_ms={avg_em:.1f}ms (pred_n={avg_pn:.1f})")

    out_json = Path.home() / "VoxGuard" / "outputs" / "bench_orin_gbnf_result.json"
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"[saved] {out_json}")


if __name__ == "__main__":
    main()