#!/usr/bin/env python3
"""Cross-platform offline verification runner for VoxGuard (Windows & Jetson Orin).

Runs:
  1. Repository-wide Python syntax compilation (py_compile)
  2. Offline 4-scenario curve lane benchmark (eval/test_offline_curves.py)
  3. 1.4s latency handover ablation benchmark (eval/test_latency_handover.py)
"""

from __future__ import annotations

from pathlib import Path
import py_compile
import subprocess
import sys


REPO_ROOT = Path(__file__).resolve().parent.parent


def check_py_compile() -> int:
    py_files = sorted(
        p for p in REPO_ROOT.rglob("*.py")
        if ".git" not in p.parts and "__pycache__" not in p.parts
    )
    for f in py_files:
        py_compile.compile(str(f), doraise=True)
    print(f"[PASS] py_compile: {len(py_files)} Python files compiled cleanly.")
    return 0


def run_script(rel_path: str) -> int:
    script = REPO_ROOT / rel_path
    if not script.is_file():
        print(f"[FAIL] Missing script: {script}")
        return 1
    print(f"\n=== Running {rel_path} ===")
    res = subprocess.run([sys.executable, str(script)], cwd=str(REPO_ROOT))
    if res.returncode != 0:
        print(f"[FAIL] {rel_path} exited with code {res.returncode}")
        return res.returncode
    print(f"[PASS] {rel_path}")
    return 0


def main() -> int:
    if check_py_compile() != 0:
        return 1
    if run_script("eval/test_offline_curves.py") != 0:
        return 1
    if run_script("eval/test_latency_handover.py") != 0:
        return 1
    print("\nALL OFFLINE CHECKS PASSED.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
