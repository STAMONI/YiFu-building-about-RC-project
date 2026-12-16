// VoxGuard Web Console — Vision Camera Switcher, Lane Debug & Semantic BBox Overlay
function mapBboxToPreview(box, space, imageSize, viewport) {
  if (!Array.isArray(box) || box.length !== 4 || !Array.isArray(space) || space.length !== 2 ||
      ![...box, ...space, ...imageSize, ...viewport].every(Number.isFinite)) return null;
  const [x1, y1, x2, y2] = box, [w, h] = space;
  const [nw, nh] = imageSize, [cw, ch] = viewport;
  if (!(nw > 0 && nh > 0 && cw > 0 && ch > 0 &&
        0 <= x1 && x1 < x2 && x2 <= w && 0 <= y1 && y1 < y2 && y2 <= h)) return null;
  const scale = Math.min(cw / nw, ch / nh);
  const offset = [(cw - nw * scale) / 2, (ch - nh * scale) / 2];
  const imagePx = [x1 / w * nw, y1 / h * nh, x2 / w * nw, y2 / h * nh];
  const canvasPx = imagePx.map((value, i) => value * scale + offset[i % 2]);
  return {imagePx, canvasPx, offset};
}

function drawBbox(anchor) {
  const cv = document.getElementById('bboxCanvas');
  const r = cv.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  const cw = r.width, ch = r.height;
  const pixelW = Math.max(1, Math.round(cw * dpr)), pixelH = Math.max(1, Math.round(ch * dpr));
  if (cv.width !== pixelW || cv.height !== pixelH) { cv.width = pixelW; cv.height = pixelH; }
  const c = cv.getContext('2d');
  c.setTransform(dpr, 0, 0, dpr, 0, 0);
  c.clearRect(0, 0, cw, ch);
  if (!anchor || (bboxFrameMode ? !bboxFrameReady : !bboxLiveSourceMatches)) return;
  const img = document.getElementById(bboxFrameMode ? 'bbox-frame-img' : 'main-vid-img');
  const box = anchor.bbox_space ? anchor.bbox : anchor.bbox_320x240;
  const space = anchor.bbox_space || [320, 240];
  const mapped = mapBboxToPreview(box, space, [img.naturalWidth, img.naturalHeight], [cw, ch]);
  if (!mapped) return;
  const [bx, by, ex, ey] = mapped.canvasPx;
  const bw = ex - bx, bh = ey - by;
  const diagnostic = {
    mode: bboxFrameMode ? 'inference-frame' : 'live',
    raw_vlm_output: anchor.raw_vlm_output,
    source_topic: anchor.source_topic, bbox: box, bbox_space: space,
    image_size: [img.naturalWidth, img.naturalHeight], viewport: [cw, ch],
    ...mapped,
  };
  const signature = JSON.stringify(diagnostic);
  if (signature !== lastBboxDiagnostic) {
    lastBboxDiagnostic = signature;
    console.debug('[VoxGuard BBox]', diagnostic);
  }
  c.strokeStyle = '#16a34a';
  c.lineWidth = 2.5;
  c.strokeRect(bx, by, bw, bh);
  c.fillStyle = 'rgba(22, 163, 74, 0.14)';
  c.fillRect(bx, by, bw, bh);
  // Center crosshair marking the 3D depth sampling point
  const cx = bx + bw * 0.5, cy = by + bh * 0.5;
  c.strokeStyle = '#ef4444';
  c.lineWidth = 1.8;
  c.beginPath();
  c.moveTo(cx - 8, cy); c.lineTo(cx + 8, cy);
  c.moveTo(cx, cy - 8); c.lineTo(cx, cy + 8);
  c.stroke();
  c.beginPath();
  c.arc(cx, cy, 3, 0, Math.PI * 2);
  c.fillStyle = '#ef4444';
  c.fill();
  const depthTxt = (anchor.depth_m != null && Number(anchor.depth_m) > 0) ? `${Number(anchor.depth_m).toFixed(2)}m` : `${Number(anchor.safety_margin_m || 0).toFixed(1)}m`;
  const lbl = `${anchor.label || '目标'} ${depthTxt}`;
  c.font = '700 12px sans-serif';
  const tw = c.measureText(lbl).width + 12;
  const ly = Math.max(20, by);
  c.fillStyle = '#16a34a';
  c.fillRect(bx, ly - 20, tw, 20);
  c.fillStyle = '#ffffff';
  c.fillText(lbl, bx + 6, ly - 6);
}

function syncBboxPreview(anchor, sameSource = bboxLiveSourceMatches) {
  bboxAnchor = anchor;
  bboxLiveSourceMatches = sameSource;
  const button = document.getElementById('bbox-frame-btn');
  const img = document.getElementById('bbox-frame-img');
  const frameId = anchor?.bbox_frame_id;
  if (!frameId) bboxFrameMode = false;
  button.disabled = !frameId;
  button.textContent = bboxFrameMode ? '返回实时画面' : '推理帧自检';
  img.hidden = !bboxFrameMode;
  if (bboxFrameMode && img.dataset.frameId !== frameId) {
    bboxFrameReady = false;
    img.dataset.frameId = frameId;
    img.src = '/api/camera/anchor.jpg?id=' + encodeURIComponent(frameId);
  }
  drawBbox(anchor);
}

function toggleBboxFrame() {
  bboxFrameMode = !bboxFrameMode;
  syncBboxPreview(bboxAnchor);
}

const bboxPreviewImage = document.getElementById('bbox-frame-img');
bboxPreviewImage.addEventListener('load', () => {
  bboxFrameReady = true;
  drawBbox(bboxAnchor);
});
bboxPreviewImage.addEventListener('error', () => {
  bboxFrameMode = false;
  bboxFrameReady = false;
  delete bboxPreviewImage.dataset.frameId;
  syncBboxPreview(bboxAnchor);
  showToast('推理帧已过期', 'warn');
});
new ResizeObserver(() => drawBbox(bboxAnchor)).observe(document.getElementById('bboxCanvas'));

function handleVoxCmdKey(e) {
  const inp = e.target;
  if (e.isComposing || e.keyCode === 229) return;
  if (e.key === 'Enter') { e.preventDefault(); sendVoxCmd(); return; }
  if (e.key === 'ArrowUp' && _voxHistory.length) {
    e.preventDefault();
    _voxHistIdx = Math.min(_voxHistory.length - 1, _voxHistIdx + 1);
    inp.value = _voxHistory[_voxHistIdx];
  } else if (e.key === 'ArrowDown' && _voxHistory.length) {
    e.preventDefault();
    _voxHistIdx = Math.max(-1, _voxHistIdx - 1);
    inp.value = _voxHistIdx >= 0 ? _voxHistory[_voxHistIdx] : '';
  }
}

async function sendVoxCmd(preset) {
  const inp = document.getElementById('vox-cmd-inp');
  const cmd = (preset !== undefined ? preset : (inp ? inp.value : '')).trim();
  if (!cmd) { showToast('请输入语义安全指令', 'warn'); return; }
  if (preset === undefined && inp) inp.value = '';
  if (_voxHistory[0] !== cmd) { _voxHistory.unshift(cmd); if (_voxHistory.length > 20) _voxHistory.pop(); }
  _voxHistIdx = -1;
  try {
    const res = await postJson('/api/command', { command: cmd });
    const d = await res.json();
    if (!d.ok) {
      showToast(d.error || '指令发送失败', 'err');
    } else {
      showToast(`已下发慢脑指令: ${cmd}`, 'ok');
    }
  } catch (e) {
    showToast('网络异常，无法连接到 :8080 后端', 'err');
  }
}

async function clearVoxAnchor() {
  try {
    await postJson('/api/anchor/clear', {});
    syncBboxPreview(null);
    showToast('已清除当前目标锚定', 'info');
  } catch (e) {}
}

async function refreshCamSources() {
  try {
    const d = await (await fetch('/api/camera/sources', { cache: 'no-store' })).json();
    const sel = document.getElementById('cam-src-sel');
    if (!sel || !d.ok) return;
    const cur = d.source || sel.value || 'auto';
    const baseOpts = [
      ['auto', '自动检测'],
      ['csi', 'CSI 摄像头'],
      ['rgb', 'RGB 相机'],
      ['lane', '车道线叠加'],
    ];
    const dynOpts = (d.topics || []).map(t => [t.topic, `话题: ${t.topic}`]);
    sel.innerHTML = [...baseOpts, ...dynOpts].map(([v, l]) => `<option value="${escapeHtml(v)}" ${v===cur?'selected':''}>${escapeHtml(l)}</option>`).join('');
  } catch (e) {}
}

async function switchCamSource(src) {
  try {
    const r = await postJson('/api/camera/source', { source: src });
    const d = await r.json();
    if (d.ok) {
      reconnectMainCam(true);
      showToast(`已切换图像源: ${d.source} (${d.topic})`, 'ok');
    }
  } catch (e) { showToast('切换图像源失败', 'err'); }
}

let _vidFallbackTimer = null;
function onMainVidLoad() {
  if (!bboxFrameMode) drawBbox(bboxAnchor);
  const vidOff = document.getElementById('vid-offline');
  if (vidOff) vidOff.style.display = 'none';
}
function onMainVidError() {
  if (_vidFallbackTimer) return;
  _vidFallbackTimer = setTimeout(() => {
    _vidFallbackTimer = null;
    const img = document.getElementById('main-vid-img');
    if (img) img.src = '/api/camera/frame.jpg?t=' + Date.now();
  }, 800);
}
function reconnectMainCam(silent = false) {
  if (_vidFallbackTimer) { clearTimeout(_vidFallbackTimer); _vidFallbackTimer = null; }
  const img = document.getElementById('main-vid-img');
  if (img) img.src = '/api/camera/stream?t=' + Date.now();
  if (!silent) showToast('正在重新连接视频流...', 'info');
}


// --- 4-Feed Multi-Camera Grid Sync & Zero-Broken-Image Refresh ---
const _MCAM_SLOTS = [
  { key: 'rgb',   topic: '/camera/color/image_raw' },
  { key: 'depth', topic: '/camera/depth/image_raw' },
  { key: 'csi',   topic: '/csi_camera/image_raw' },
  { key: 'lane',  topic: '/lane_detect/image_debug' },
];
let _mcamOnlineMap = {};
let _mcamTimer = null;

window.syncMultiCamFeeds = function syncMultiCamFeeds(feeds, slowTopic) {
  if (!feeds || typeof feeds !== 'object') return;
  _mcamOnlineMap = feeds;
  for (const s of _MCAM_SLOTS) {
    const on = Boolean(feeds[s.topic]);
    const stEl = document.getElementById('mcam-st-' + s.key);
    const imgEl = document.getElementById('mcam-img-' + s.key);
    const offEl = document.getElementById('mcam-off-' + s.key);
    if (stEl) {
      stEl.textContent = on ? '● 在线' : '○ 未启动';
      stEl.className = 'badge mcam-st' + (on ? ' ok' : '');
    }
    if (offEl) offEl.style.display = on ? 'none' : 'block';
    if (imgEl && !on) {
      imgEl.style.display = 'none';
      imgEl.removeAttribute('src');
    }
  }
  const tagRgb = document.getElementById('mcam-bbox-rgb');
  const tagCsi = document.getElementById('mcam-bbox-csi');
  if (tagRgb) tagRgb.style.display = (!slowTopic || slowTopic === '/camera/color/image_raw') ? 'inline-block' : 'none';
  if (tagCsi) tagCsi.style.display = (slowTopic === '/csi_camera/image_raw') ? 'inline-block' : 'none';
};

function _refreshMultiCamImages() {
  if (!document.hidden) {
    const ts = Date.now();
    for (const s of _MCAM_SLOTS) {
      if (!_mcamOnlineMap[s.topic]) continue;
      const imgEl = document.getElementById('mcam-img-' + s.key);
      const offEl = document.getElementById('mcam-off-' + s.key);
      if (!imgEl) continue;
      const url = `/api/camera/frame.jpg?topic=${encodeURIComponent(s.topic)}&t=${ts}`;
      imgEl.onload = () => {
        imgEl.style.display = 'block';
        if (offEl) offEl.style.display = 'none';
      };
      imgEl.onerror = () => {
        imgEl.style.display = 'none';
        if (offEl) offEl.style.display = 'block';
      };
      imgEl.src = url;
    }
  }
  _mcamTimer = setTimeout(_refreshMultiCamImages, 350);
}
_refreshMultiCamImages();
