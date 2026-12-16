#!/usr/bin/env python3
"""Serve the VoxGuard CAD alignment canvas and reload its two Nav2 maps."""
from __future__ import annotations

import base64
import io
import json
import math
import os
import re
import tempfile
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

MAP_DIR = Path(__file__).resolve().parent.parent / "maps"
LAYERS = {
    "mask": ("lane_keepout_mask.yaml", "/keepout_mask_server/load_map", (35, 190, 244)),
    "markings": ("lane_markings_vis.yaml", "/lane_markings_vis_server/load_map", (255, 174, 52)),
}
PORT = 8081
HOSTS = {f"{host}:{PORT}" for host in ("192.168.50.2", "192.168.55.1", "100.109.116.59", "127.0.0.1", "localhost")}
ORIGIN = re.compile(rb"(?m)^origin[ \t]*:[ \t]*\[([^\]\r\n]*)\]")


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def png_data(image):
    output = io.BytesIO()
    image.save(output, format="PNG")
    return base64.b64encode(output.getvalue()).decode("ascii")


def cad_layer(path, color):
    import yaml
    from PIL import Image

    config = yaml.safe_load(path.read_bytes())
    with Image.open(path.parent / config["image"]) as source:
        gray = source.convert("L")
    occupied = config["occupied_thresh"]
    free = config["free_thresh"]
    levels = []
    for value in range(256):
        probability = (value if config["negate"] else 255 - value) / 255
        if config["mode"] == "trinary":
            opacity = 255 if probability > occupied else (0 if probability < free else 100)
        else:
            opacity = round(probability * 255)
        levels.append(opacity)
    image = Image.new("RGBA", gray.size, (*color, 255))
    image.putalpha(gray.point(levels))
    return {
        "width": image.width, "height": image.height, "resolution": config["resolution"],
        "png": png_data(image),
    }


def origin_match(data):
    matches = list(ORIGIN.finditer(data))
    if len(matches) != 1:
        raise ValueError("Expected one top-level inline YAML origin")
    return matches[0]


def read_origin(data):
    return tuple(float(value) for value in origin_match(data)[1].split(b","))


def replace_origin(data, origin):
    match = origin_match(data)
    if read_origin(data) == tuple(origin):
        return data
    values = ", ".join(repr(float(value)) for value in origin).encode("ascii")
    return data[:match.start(1)] + values + data[match.end(1):]


def atomic_write(path, data):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        temporary = Path(stream.name)
        try:
            os.chmod(temporary, path.stat().st_mode & 0o777)
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
            stream.close()
            os.replace(temporary, path)
        finally:
            temporary.unlink(missing_ok=True)


def parse_origin(value):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError("origin must contain x, y and yaw in radians")
    if any(type(item) not in (int, float) for item in value):
        raise ValueError("origin must contain three finite numbers")
    try:
        x, y, yaw = map(float, value)
    except OverflowError as exc:
        raise ValueError("origin must contain three finite numbers") from exc
    if not all(map(math.isfinite, (x, y, yaw))):
        raise ValueError("origin must contain three finite numbers")
    return x, y, math.atan2(math.sin(yaw), math.cos(yaw))


class Aligner:
    def __init__(self, node):
        from nav2_msgs.srv import LoadMap
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from tf2_ros import Buffer, TransformListener

        self.node = node
        self.load_map = LoadMap
        self.room = None
        self.map_revision = 0
        self.lock = threading.Lock()
        self.paths = {key: MAP_DIR / spec[0] for key, spec in LAYERS.items()}
        self.layers = {key: cad_layer(path, LAYERS[key][2]) for key, path in self.paths.items()}
        self.clients = {key: node.create_client(LoadMap, spec[1]) for key, spec in LAYERS.items()}
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.subscription = node.create_subscription(OccupancyGrid, "/map", self.on_map, qos)

    def on_map(self, msg):
        from PIL import Image

        width, height = msg.info.width, msg.info.height
        if not width or not height or len(msg.data) != width * height:
            return
        palette = bytes(156 if value > 100 else round(248 - 223 * value / 100)
                        for value in range(256))
        pixels = bytes(msg.data.tobytes()).translate(palette)
        image = Image.frombytes("L", (width, height), pixels)
        image = image.transpose(getattr(Image, "Transpose", Image).FLIP_TOP_BOTTOM)
        pose = msg.info.origin
        self.map_revision += 1
        self.room = {
            "revision": self.map_revision, "frame_id": msg.header.frame_id or "map",
            "width": width, "height": height, "resolution": msg.info.resolution,
            "origin": [pose.position.x, pose.position.y, yaw_of(pose.orientation)],
            "png": png_data(image),
        }

    def state(self, live, revision):
        from rclpy.time import Time
        from tf2_ros import TransformException

        room = self.room
        robot = None
        try:
            transform = self.tf.lookup_transform(room["frame_id"] if room else "map",
                                                 "base_link", Time()).transform
            robot = [transform.translation.x, transform.translation.y, yaw_of(transform.rotation)]
        except TransformException:
            pass
        result = {"robot": robot}
        if not live or (room and str(room["revision"]) != revision):
            result["map"] = room
        if not live:
            with self.lock:
                result["cad"] = {
                    key: dict(layer, origin=read_origin(self.paths[key].read_bytes()))
                    for key, layer in self.layers.items()
                }
        return result

    def reload(self, key):
        request = self.load_map.Request(map_url=str(self.paths[key]))
        client = self.clients[key]
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(4):
            client.remove_pending_request(future)
            raise RuntimeError(f"{LAYERS[key][1]} timed out")
        response = future.result()
        if response.result != self.load_map.Response.RESULT_SUCCESS:
            raise RuntimeError(f"{LAYERS[key][1]} returned result={response.result}")

    def apply(self, origin):
        with self.lock:
            if not self.clients["mask"].service_is_ready():
                raise RuntimeError("禁行区热重载服务离线，原点未写入")
            originals = {key: path.read_bytes() for key, path in self.paths.items()}
            updated = {key: replace_origin(data, origin) for key, data in originals.items()}
            reload_keys = [key for key, client in self.clients.items() if client.service_is_ready()]
            written, attempted = [], []
            try:
                for key, data in updated.items():
                    if data != originals[key]:
                        atomic_write(self.paths[key], data)
                        written.append(key)
                for key in reload_keys:
                    attempted.append(key)
                    self.reload(key)
            except Exception as error:
                recovery_errors = []
                for key in written:
                    try:
                        atomic_write(self.paths[key], originals[key])
                    except OSError as recovery:
                        recovery_errors.append(str(recovery))
                for key in attempted:
                    try:
                        self.reload(key)
                    except Exception as recovery:
                        recovery_errors.append(str(recovery))
                if recovery_errors:
                    raise RuntimeError(f"{error}。恢复失败：{'；'.join(recovery_errors)}") from error
                raise RuntimeError(f"{error}。已恢复保存前的原点") from error
            return {"origin": origin, "reloaded": [LAYERS[key][1] for key in reload_keys]}


class Handler(BaseHTTPRequestHandler):
    def log_request(self, code="-", size="-"):
        if code != 200 or not self.path.startswith("/api/state?live=1"):
            super().log_request(code, size)
    def setup(self):
        self.request.settimeout(10)
        super().setup()

    def send_content(self, status, content, content_type):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.end_headers()
        self.wfile.write(content)

    def send_json(self, status, payload):
        self.send_content(status, json.dumps(payload, allow_nan=False).encode(), "application/json")

    def do_GET(self):
        address = urlsplit(self.path)
        if self.headers.get("Host") not in HOSTS:
            self.send_json(403, {"error": "Unsupported Host"})
        elif address.path == "/":
            self.send_content(200, HTML.encode("utf-8"), "text/html; charset=utf-8")
        elif address.path == "/api/state":
            query = parse_qs(address.query)
            try:
                state = self.server.aligner.state(query.get("live") == ["1"],
                                                  query.get("map_revision", [""])[0])
                self.send_json(200, state)
            except (OSError, ValueError) as error:
                self.send_json(500, {"error": str(error)})
        else:
            self.send_json(404, {"error": "Not found"})

    def do_POST(self):
        if self.path != "/api/apply":
            self.send_json(404, {"error": "Not found"})
            return
        host = self.headers.get("Host")
        if host not in HOSTS or self.headers.get("Origin", f"http://{host}") != f"http://{host}":
            self.send_json(403, {"error": "Unsupported request origin"})
            return
        if self.headers.get_content_type() != "application/json":
            self.send_json(415, {"error": "Expected application/json"})
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 4096:
                raise ValueError("Invalid request size")
            payload = json.loads(self.rfile.read(size))
            origin = parse_origin(payload.get("origin") if isinstance(payload, dict) else None)
        except (ValueError, TimeoutError) as error:
            self.send_json(400, {"error": str(error)})
            return
        try:
            result = self.server.aligner.apply(origin)
        except (OSError, RuntimeError, ValueError) as error:
            self.send_json(503, {"error": str(error)})
        else:
            self.send_json(200, result)


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException

    rclpy.init()
    node = rclpy.create_node("web_map_aligner")
    try:
        with ThreadingHTTPServer(("0.0.0.0", PORT), Handler) as server:
            server.aligner = Aligner(node)
            worker = threading.Thread(target=server.serve_forever, daemon=True)
            worker.start()
            node.get_logger().info(f"Map aligner listening on 0.0.0.0:{PORT}")
            try:
                rclpy.spin(node)
            except (KeyboardInterrupt, ExternalShutdownException):
                pass
            finally:
                server.shutdown()
                worker.join()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


HTML = r"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>VoxGuard 地图对齐</title>
<style>
* { box-sizing: border-box; }
body { margin: 0; background: #101820; color: #e7edf2; font: 14px system-ui, sans-serif;
       height: 100dvh; display: flex; flex-direction: column; }
header { padding: 14px 20px; display: flex; flex-wrap: wrap; align-items: center; gap: 10px 20px; }
h1 { margin: 0; font-size: 20px; }
#origin { color: #8fe5ff; font: 15px ui-monospace, Consolas, monospace; }
#status { margin-left: auto; max-width: 100%; }
#status[data-error="true"] { color: #ff9e97; }
.toolbar { background: #1b2732; padding: 10px 20px; display: flex; flex-wrap: wrap;
           align-items: center; gap: 8px 16px; }
.group, label { display: inline-flex; flex-wrap: wrap; align-items: center; gap: 6px; }
button, select { background: #283b4b; color: inherit; border: 1px solid #4a6274;
                 border-radius: 5px; padding: 6px 9px; font: inherit; cursor: pointer; }
button:hover, select:hover { background: #365264; }
button:disabled, select:disabled { opacity: .55; cursor: default; }
#apply { color: #071c29; background: #7bdaf3; border-color: #7bdaf3; font-weight: 600; }
input { accent-color: #7bdaf3; }
canvas { display: block; width: 100%; flex: 1; min-height: 120px; touch-action: none; cursor: grab; }
canvas:active { cursor: grabbing; }
footer { padding: 7px 20px; color: #becad3; display: flex; flex-wrap: wrap; gap: 6px 20px; }
</style>
</head>
<body>
<header><h1>VoxGuard 地图对齐</h1><output id="origin"></output><span id="status" role="status">正在连接 Jetson…</span></header>
<div class="toolbar">
  <label>CAD 图层 <select id="layer"><option value="mask">纯净禁行区掩码</option><option value="markings">完整标线图</option></select></label>
  <label>透明度 <input id="opacity" type="range" min="0" max="100" value="55"><output id="opacityValue">55%</output></label>
  <label>旋转 <input id="yaw" type="range" min="-180" max="180" step="0.1" value="0"></label>
  <div class="group" aria-label="旋转微调">
    <button data-yaw="-90">−90°</button><button data-yaw="-1">−1°</button><button data-yaw="-0.5">−0.5°</button>
    <button data-yaw="0.5">+0.5°</button><button data-yaw="1">+1°</button><button data-yaw="90">+90°</button>
  </div>
  <div class="group">
    <button id="refresh">刷新底层 /map</button>
    <button id="reset">重置默认原点</button>
    <button id="apply" disabled>保存并应用到 Foxglove</button>
  </div>
</div>
<canvas id="view" aria-label="房间地图、CAD 和机器人位置"></canvas>
<footer><span>左键拖动 CAD · 右键或空格拖动视野 · 滚轮缩放</span><span id="tracking"></span></footer>
<script id="geometry">

function transformPoint(origin, x, y) {
  const c = Math.cos(origin[2]);
  const s = Math.sin(origin[2]);
  return [origin[0] + c * x - s * y, origin[1] + s * x + c * y];
}
function rotateAboutCenter(origin, width, height, yaw) {
  const center = transformPoint(origin, width / 2, height / 2);
  const offset = transformPoint([0, 0, yaw], width / 2, height / 2);
  return [center[0] - offset[0], center[1] - offset[1], yaw];
}
function screenDeltaToWorld(dx, dy, scale) {
  return [dx / scale, -dy / scale];
}
</script>
<script>
"use strict";
const $ = id => document.getElementById(id);
const canvas = $("view");
const ctx = canvas.getContext("2d");
const defaultOrigin = [-0.1, -0.1, 0];
const view = {x: 0, y: 0, scale: 60};
let origin = null, cad = null, room = null, robot = null, offline = false;
let drag = null, space = false, saving = false, fitNeeded = true, refreshing = false;
let width = 0, height = 0;
const degrees = rad => rad * 180 / Math.PI;
const radians = deg => deg * Math.PI / 180;
const wrapDegrees = deg => ((deg + 180) % 360 + 360) % 360 - 180;
const layer = () => cad && cad[$("layer").value];
const meters = image => [image.width * image.resolution, image.height * image.resolution];

function status(text, error = false) {
  $("status").textContent = text;
  $("status").dataset.error = error;
}

async function request(url, options) {
  const response = await fetch(url, options);
  const data = await response.json();
  if (!response.ok) throw Error(data.error || response.statusText);
  return data;
}

async function decode(record) {
  const image = new Image();
  image.src = "data:image/png;base64," + record.png;
  await image.decode();
  return {...record, image};
}

function screen(x, y) {
  return [view.x + x * view.scale, view.y - y * view.scale];
}

function fit() {
  const image = room || layer();
  if (!image || !width || !height) return;
  const [w, h] = meters(image);
  const pose = room ? room.origin : origin;
  const corners = [[0, 0], [w, 0], [0, h], [w, h]].map(([x, y]) => transformPoint(pose, x, y));
  const xs = corners.map(point => point[0]);
  const ys = corners.map(point => point[1]);
  view.scale = 0.88 * Math.min(width / (Math.max(...xs) - Math.min(...xs)),
                              height / (Math.max(...ys) - Math.min(...ys)));
  const [cx, cy] = transformPoint(pose, w / 2, h / 2);
  view.x = width / 2 - cx * view.scale;
  view.y = height / 2 + cy * view.scale;
}

function drawImage(image, pose, opacity, border) {
  const [w, h] = meters(image).map(value => value * view.scale);
  ctx.save();
  ctx.translate(...screen(pose[0], pose[1]));
  ctx.rotate(-pose[2]);
  ctx.globalAlpha = opacity;
  ctx.drawImage(image.image, 0, -h, w, h);
  if (border && opacity > 0) {
    ctx.globalAlpha = 1;
    ctx.strokeStyle = border;
    ctx.setLineDash([4, 5]);
    ctx.strokeRect(0, -h, w, h);
    ctx.fillStyle = border;
    ctx.fillRect(-2, -2, 4, 4);
  }
  ctx.restore();
}

function render() {
  ctx.clearRect(0, 0, width, height);
  ctx.imageSmoothingEnabled = false;
  if (room) drawImage(room, room.origin, 1);
  if (layer()) {
    drawImage(layer(), origin, Number($("opacity").value) / 100,
              $("layer").value === "mask" ? "#36c6fa" : "#ffb34b");
  }
  if (robot) {
    ctx.save();
    ctx.translate(...screen(robot[0], robot[1]));
    ctx.rotate(-robot[2]);
    ctx.beginPath();
    ctx.moveTo(15, 0);
    ctx.lineTo(-8, -8);
    ctx.lineTo(-4, 0);
    ctx.lineTo(-8, 8);
    ctx.closePath();
    ctx.fillStyle = "#66fa8c";
    ctx.strokeStyle = "#12321e";
    ctx.lineWidth = 2;
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }
  $("tracking").textContent = offline ? "Jetson 连接中断" :
    (room ? "/map " + room.width + "×" + room.height : "等待 /map") +
    (robot ? " · base_link 在线" : " · 等待 base_link TF");
  $("apply").disabled = saving || !origin || !room || offline;
  $("layer").disabled = saving || Boolean(drag);
  if (!origin) return;
  $("yaw").value = degrees(origin[2]).toFixed(1);
  $("origin").textContent = "[" + origin[0].toFixed(3) + " m, " +
    origin[1].toFixed(3) + " m, " + degrees(origin[2]).toFixed(1) + "°]";
}

new ResizeObserver(() => {
  const dpr = window.devicePixelRatio || 1;
  const rect = canvas.getBoundingClientRect();
  view.x += (rect.width - width) / 2;
  view.y += (rect.height - height) / 2;
  width = rect.width;
  height = rect.height;
  canvas.width = Math.round(width * dpr);
  canvas.height = Math.round(height * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  render();
}).observe(canvas);

function setYaw(value) {
  if (!layer() || saving || drag) return;
  origin = rotateAboutCenter(origin, ...meters(layer()), radians(wrapDegrees(value)));
  render();
}

$("yaw").addEventListener("input", event => setYaw(Number(event.target.value)));
for (const button of document.querySelectorAll("[data-yaw]")) {
  button.onclick = () => setYaw(degrees(origin?.[2] || 0) + Number(button.dataset.yaw));
}
$("opacity").oninput = () => {
  $("opacityValue").textContent = $("opacity").value + "%";
  render();
};
$("layer").onchange = render;
$("reset").onclick = () => {
  if (!origin || saving || drag) return;
  origin = [...defaultOrigin];
  status("已重置预览，点击保存后生效");
  render();
};

function pointer(event) {
  const rect = canvas.getBoundingClientRect();
  return [event.clientX - rect.left, event.clientY - rect.top];
}

function hitsLayer(x, y) {
  if (!layer()) return false;
  const [wx, wy] = screenDeltaToWorld(x - view.x, y - view.y, view.scale);
  const local = transformPoint([0, 0, -origin[2]], wx - origin[0], wy - origin[1]);
  const [w, h] = meters(layer());
  return local[0] >= 0 && local[0] <= w && local[1] >= 0 && local[1] <= h;
}

canvas.addEventListener("contextmenu", event => event.preventDefault());
canvas.addEventListener("pointerdown", event => {
  if (drag) return;
  const [x, y] = pointer(event);
  const pan = event.button === 2 || (event.button === 0 && space);
  if (!pan && (event.button !== 0 || saving || !hitsLayer(x, y))) return;
  event.preventDefault();
  drag = {id: event.pointerId, x, y, pan};
  canvas.setPointerCapture(event.pointerId);
  render();
});
canvas.addEventListener("pointermove", event => {
  if (drag?.id !== event.pointerId) return;
  const [x, y] = pointer(event);
  if (drag.pan) {
    view.x += x - drag.x;
    view.y += y - drag.y;
  } else {
    const [dx, dy] = screenDeltaToWorld(x - drag.x, y - drag.y, view.scale);
    origin = [origin[0] + dx, origin[1] + dy, origin[2]];
  }
  Object.assign(drag, {x, y});
  render();
});
for (const name of ["pointerup", "pointercancel", "lostpointercapture"]) {
  canvas.addEventListener(name, event => {
    if (drag?.id === event.pointerId) drag = null;
    render();
  });
}
window.addEventListener("keydown", event => {
  if (event.code === "Space" && !event.target.closest("input, button, select")) {
    event.preventDefault();
    space = true;
  }
});
window.addEventListener("keyup", event => { if (event.code === "Space") space = false; });
window.addEventListener("blur", () => { space = false; });
canvas.addEventListener("wheel", event => {
  event.preventDefault();
  const [x, y] = pointer(event);
  const next = Math.max(2, Math.min(3000, view.scale * Math.exp(-event.deltaY * 0.0015)));
  const ratio = next / view.scale;
  view.x = x - (x - view.x) * ratio;
  view.y = y - (y - view.y) * ratio;
  view.scale = next;
  render();
}, {passive: false});

async function sync(force = false) {
  if (refreshing) return false;
  refreshing = true;
  try {
    const data = await request(cad ? "/api/state?live=1&map_revision=" +
      (force ? "" : room?.revision ?? "") : "/api/state");
    if (data.cad) {
      const [mask, markings] = await Promise.all([decode(data.cad.mask), decode(data.cad.markings)]);
      cad = {mask, markings};
      origin = [...mask.origin];
    }
    if (data.map) room = await decode(data.map);
    robot = data.robot;
    if ((fitNeeded || force) && room) {
      fit();
      fitNeeded = false;
    }
    if (force || offline || $("status").textContent === "正在连接 Jetson…") {
      status(room ? (force ? "已刷新底层 /map" : "已连接 Jetson") : "等待 /map 发布");
    } else if (room && $("status").textContent === "等待 /map 发布") {
      status("已连接 Jetson");
    }
    offline = false;
    render();
    return true;
  } catch (error) {
    offline = true;
    robot = null;
    status("读取地图失败：" + error.message, true);
    render();
    return false;
  } finally {
    refreshing = false;
  }
}

$("refresh").onclick = async () => {
  if (refreshing) {
    // Let the ongoing poll finish before requesting a fresh copy of the raster.
    await pendingSync;
  }
  await sync(true);
};
$("apply").onclick = async () => {
  if (!origin || saving || drag) return;
  saving = true;
  status("正在保存并热重载…");
  render();
  try {
    const data = await request("/api/apply", {
      method: "POST",
      headers: {"Content-Type": "application/json"},
      body: JSON.stringify({origin}),
    });
    origin = data.origin;
    status(data.reloaded.length === 2 ? "已保存 · 掩码和标线图已热重载" :
      "已保存 · 掩码已热重载，标线图服务离线");
  } catch (error) {
    status("保存失败：" + error.message, true);
  } finally {
    saving = false;
    render();
  }
};

let pendingSync;
async function poll() {
  pendingSync = sync();
  await pendingSync;
  setTimeout(poll, 350);
}
poll();
</script>
</body>
</html>
"""


if __name__ == "__main__":
    main()
