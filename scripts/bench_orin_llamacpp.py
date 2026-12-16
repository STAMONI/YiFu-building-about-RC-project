#!/usr/bin/env python3
"""
Orin CUDA llama-server Uncached 3-Image VLM Latency Benchmark (320x240 JPEG q=75).
Matches the exact 3 distinct images and prompt used in Windows bench_llamacpp_latency.py.
"""
import base64
import json
import tempfile
import time
import urllib.request
from pathlib import Path

from PIL import Image, ImageDraw

API_URL = "http://127.0.0.1:11435/v1/chat/completions"
PROMPT = 'Locate the person in the image and return only JSON: {"bbox": [x1, y1, x2, y2]}'


def prepare_3_distinct_images(src_path: Path):
    tmp_dir = Path(tempfile.gettempdir()) / "voxguard_orin_llamacpp_bench"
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
        "max_tokens": 64,
        "temperature": 0.0,
        "messages": [
            {
                "role": "user",
                "content": [
                    {"type": "text", "text": PROMPT},
                    {"type": "image_url", "image_url": {"url": data_url}},
                ],
            }
        ],
    }
    data = json.dumps(payload).encode("utf-8")
    req = urllib.request.Request(API_URL, data=data, headers={"Content-Type": "application/json"}, method="POST")
    t0 = time.perf_counter()
    with urllib.request.urlopen(req, timeout=120) as resp:
        body = json.loads(resp.read().decode("utf-8"))
    wall_ms = (time.perf_counter() - t0) * 1000.0
    timings = body.get("timings", {})
    content = body["choices"][0]["message"]["content"]
    return {
        "wall_ms": wall_ms,
        "prompt_n": timings.get("prompt_n", 0),
        "prompt_ms": timings.get("prompt_ms", 0.0),
        "predicted_n": timings.get("predicted_n", 0),
        "predicted_ms": timings.get("predicted_ms", 0.0),
        "cache_n": timings.get("cache_n", 0),
        "content": content,
    }


def main():
    src = Path.home() / "VoxGuard" / "assets" / "test_scene.jpg"
    images = prepare_3_distinct_images(src)
    results = []
    print("=== Orin CUDA llama-server Uncached 3-Image Benchmark (320x240 JPEG q=75) ===")
    for label, data_url, nbytes in images:
        r = query_once(data_url)
        r["label"] = label
        r["kb"] = round(nbytes / 1024.0, 1)
        results.append(r)
        print(
            f"  [{label} | {r['kb']} KB] "
            f"wall={r['wall_ms']:.1f}ms | prompt_n={r['prompt_n']} (cache={r['cache_n']}) | "
            f"prompt_ms={r['prompt_ms']:.1f}ms | pred_n={r['predicted_n']} | pred_ms={r['predicted_ms']:.1f}ms"
        )
        print(f"    output: {r['content']!r}")

    avg_wall = sum(x["wall_ms"] for x in results) / len(results)
    avg_pm = sum(x["prompt_ms"] for x in results) / len(results)
    avg_em = sum(x["predicted_ms"] for x in results) / len(results)
    print(f"\n  [3-Image Uncached Avg] wall={avg_wall:.1f}ms | prompt_ms={avg_pm:.1f}ms | pred_ms={avg_em:.1f}ms")

    out_json = Path.home() / "VoxGuard" / "outputs" / "bench_orin_llamacpp_result.json"
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"[saved] {out_json}")


if __name__ == "__main__":
    main()