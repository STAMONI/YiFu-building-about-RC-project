#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

echo "=== 1. Python py_compile ==="
python3 -c '
import pathlib, py_compile
root = pathlib.Path(".")
files = sorted(p for p in root.rglob("*.py") if ".git" not in p.parts and "__pycache__" not in p.parts)
for f in files:
    py_compile.compile(str(f), doraise=True)
print(f"[PASS] py_compile: {len(files)} files")
'

echo "=== 2. Shell bash -n ==="
sh_count=0
while IFS= read -r -d '' f; do
  bash -n "$f"
  sh_count=$((sh_count + 1))
done < <(find "$REPO_ROOT" -maxdepth 3 -name "*.sh" -not -path "*/.git/*" -print0)
echo "[PASS] bash -n: ${sh_count} scripts"

echo "=== 3. Frontend JS syntax check ==="
js_count=0
if command -v node >/dev/null 2>&1; then
  while IFS= read -r -d '' f; do
    node --check "$f"
    js_count=$((js_count + 1))
  done < <(find "$REPO_ROOT/web_console/static/js" -name "*.js" -print0)
  echo "[PASS] node --check: ${js_count} JS files"
else
  echo "[WARN] node not found; skipped JS syntax check"
fi

echo "=== 4. Offline algorithm benchmarks ==="
python3 "$REPO_ROOT/eval/run_all_offline_checks.py"

echo "=== 5. Check read-only /home/nvidia/jetson_robot_ws ==="
if [ -d "/home/nvidia/jetson_robot_ws/.git" ]; then
  dirty="$(git -C /home/nvidia/jetson_robot_ws status --porcelain || true)"
  if [ -n "$dirty" ]; then
    echo "[WARN] /home/nvidia/jetson_robot_ws has uncommitted changes:"
    echo "$dirty"
  else
    echo "[PASS] /home/nvidia/jetson_robot_ws is clean (zero intrusion)"
  fi
fi

echo "=== ALL REPO VERIFICATION CHECKS PASSED ==="
