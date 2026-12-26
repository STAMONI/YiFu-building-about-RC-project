// VoxGuard Web Console — 2D SLAM Map & Standalone 2D LiDAR (/scan) Radar
let _lidarRangeM = 4;
let _lidarLive = true;
let _lidarTimer = null;
let _lidarData = { online: false, hz: 0, min_dist_m: null, points: [] };
function zoomMap(factor) { view.scale = Math.max(10, Math.min(260, view.scale * factor)); }

// Pure frontend map view rotation (does NOT touch backend map/localization data)
let _mapRotDeg = 0;
let _mapRotLoadedFor = '';
function _normMapRotDeg(deg) {
  let d = Number(deg);
  if (!Number.isFinite(d)) d = 0;
  d = ((d + 180) % 360 + 360) % 360 - 180;
  return Math.round(d * 10) / 10;
}
function _currentMapRotKey() {
  const mid = (typeof navPanel !== 'undefined' && navPanel.route && navPanel.route.map_id)
    || (typeof latest !== 'undefined' && latest && latest.map && latest.map.name)
    || 'global';
  return 'voxguard_map_rot_' + String(mid || 'global');
}
function getMapViewRotRad() { return (_mapRotDeg * Math.PI) / 180; }
function setMapViewRotDeg(deg, persist = true) {
  _mapRotDeg = _normMapRotDeg(deg);
  const inp = document.getElementById('map-rot-input');
  if (inp && document.activeElement !== inp) inp.value = String(_mapRotDeg);
  else if (inp && !persist) inp.value = String(_mapRotDeg);
  if (persist) {
    try {
      localStorage.setItem(_currentMapRotKey(), String(_mapRotDeg));
      localStorage.setItem('voxguard_map_rot_global', String(_mapRotDeg));
    } catch (_) {}
  }
}
function rotateMapView(deltaDeg) { setMapViewRotDeg(_mapRotDeg + Number(deltaDeg || 0), true); }
function _syncSavedMapRot() {
  const k = _currentMapRotKey();
  if (k === _mapRotLoadedFor) return;
  _mapRotLoadedFor = k;
  try {
    const v = localStorage.getItem(k) ?? localStorage.getItem('voxguard_map_rot_global');
    if (v !== null && v !== '') setMapViewRotDeg(Number(v), false);
  } catch (_) {}
}
(function _initMapRotInput() {
  const inp = document.getElementById('map-rot-input');
  if (inp) {
    inp.addEventListener('change', () => setMapViewRotDeg(inp.value, true));
    inp.addEventListener('keydown', (e) => {
      if (e.key === 'Enter') { setMapViewRotDeg(inp.value, true); inp.blur(); }
    });
  }
  _syncSavedMapRot();
})();
function resize() {
  const r = canvas.parentElement.getBoundingClientRect();
  canvas.width = Math.max(300, Math.floor(r.width));
  canvas.height = Math.max(220, Math.floor(r.height));
}
window.addEventListener('resize', resize); resize();
document.getElementById('reset-view').onclick = () => {
  window._mapAutoCentered = false;
  if (latest && latest.map && latest.map.available && latest.map.width > 0) {
    const m = latest.map;
    const mw = m.width * m.resolution, mh = m.height * m.resolution;
    const a = m.origin_yaw || 0;
    const cx = m.origin_x + (mw * Math.cos(a) - mh * Math.sin(a)) * 0.5;
    const cy = m.origin_y + (mw * Math.sin(a) + mh * Math.cos(a)) * 0.5;
    const fit = Math.min((canvas.width * 0.82) / Math.max(mw, 1.0), (canvas.height * 0.82) / Math.max(mh, 1.0));
    view.scale = Math.max(20, Math.min(140, fit));
    view.ox = -cx * view.scale;
    view.oy = cy * view.scale;
  } else {
    view = { scale: 55, ox: 0, oy: 0 };
  }
};
canvas.addEventListener('wheel', (e) => { e.preventDefault(); zoomMap(e.deltaY < 0 ? 1.15 : 0.87); });
canvas.addEventListener('mousedown', (e) => { dragging = true; lastX = e.clientX; lastY = e.clientY; });
window.addEventListener('mouseup', () => { dragging = false; });
window.addEventListener('mousemove', (e) => {
  if (!dragging) return;
  const ddx = e.clientX - lastX, ddy = e.clientY - lastY;
  const th = getMapViewRotRad();
  const c = Math.cos(th), s = Math.sin(th);
  view.ox += ddx * c + ddy * s;
  view.oy += -ddx * s + ddy * c;
  lastX = e.clientX; lastY = e.clientY;
});

function w2s(wx, wy) { return [canvas.width / 2 + view.ox + wx * view.scale, canvas.height / 2 + view.oy - wy * view.scale]; }
function s2w(sx, sy) {
  const cx = canvas.width / 2, cy = canvas.height / 2;
  const th = getMapViewRotRad();
  const c = Math.cos(th), s = Math.sin(th);
  const dx = sx - cx, dy = sy - cy;
  const ux = cx + dx * c + dy * s;
  const uy = cy - dx * s + dy * c;
  return [(ux - cx - view.ox) / view.scale, (cy + view.oy - uy) / view.scale];
}

function draw() {
  _syncSavedMapRot();
  // Light engineering blueprint canvas background
  ctx.fillStyle = '#e2e8f0'; ctx.fillRect(0, 0, canvas.width, canvas.height);
  const _rotRad = getMapViewRotRad();
  const _rcx = canvas.width / 2, _rcy = canvas.height / 2;
  ctx.save();
  if (_rotRad !== 0) {
    ctx.translate(_rcx, _rcy);
    ctx.rotate(_rotRad);
    ctx.translate(-_rcx, -_rcy);
  }
  const step = view.scale;
  if (step >= 12) {
    ctx.strokeStyle = 'rgba(100,116,139,0.22)'; ctx.beginPath();
    for (let x = (canvas.width/2 + view.ox) % step; x < canvas.width; x += step) { ctx.moveTo(x, 0); ctx.lineTo(x, canvas.height); }
    for (let y = (canvas.height/2 + view.oy) % step; y < canvas.height; y += step) { ctx.moveTo(0, y); ctx.lineTo(canvas.width, y); }
    ctx.stroke();
  }
  const drawOverlayGrid = (ov, img) => {
    if (!ov || !ov.available || !img || !img.complete) return;
    const [ox, oy] = w2s(ov.origin_x, ov.origin_y);
    const mw = ov.width * ov.resolution * view.scale;
    const mh = ov.height * ov.resolution * view.scale;
    ctx.save();
    ctx.translate(ox, oy);
    ctx.rotate(-(ov.origin_yaw || 0));
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(img, 0, -mh, mw, mh);
    ctx.restore();
  };
  if (latest) {
    drawOverlayGrid(latest.map, mapImg);
    drawOverlayGrid(latest.keepout, typeof keepoutImg !== 'undefined' ? keepoutImg : null);
    drawOverlayGrid(latest.lane_vis, typeof laneVisImg !== 'undefined' ? laneVisImg : null);
  }
  if (typeof drawNavRoutes === 'function') drawNavRoutes();
  let px = 0, py = 0, pyaw = 0;
  if (latest && latest.pose && latest.pose.available) {
    const nowMs = performance.now();
    const dt = window._lastDrawMs ? Math.min(0.1, Math.max(0.004, (nowMs - window._lastDrawMs) / 1000)) : 0.016;
    window._lastDrawMs = nowMs;
    const tx = latest.pose.x, ty = latest.pose.y, tyaw = latest.pose.yaw;
    if (!window._dispPose || Math.hypot(tx - window._dispPose.x, ty - window._dispPose.y) > 0.8) {
      window._dispPose = { x: tx, y: ty, yaw: tyaw };
    } else {
      // Time-based smooth tracking (tau=0.14s) eliminates jump-stop stutter between SSE frames
      const a = 1 - Math.exp(-dt / 0.035);
      window._dispPose.x += (tx - window._dispPose.x) * a;
      window._dispPose.y += (ty - window._dispPose.y) * a;
      const dy = Math.atan2(Math.sin(tyaw - window._dispPose.yaw), Math.cos(tyaw - window._dispPose.yaw));
      window._dispPose.yaw += dy * a;
    }
    px = window._dispPose.x; py = window._dispPose.y; pyaw = window._dispPose.yaw;
  }

  const [rx, ry] = w2s(px, py);
  const stopM = (latest && latest.params) ? (latest.params.stop_dist_m || 0.25) : 0.25;
  const brakeOn = latest && latest.autonomy && latest.autonomy.lidar_brake;
  ctx.save(); ctx.translate(rx, ry); ctx.rotate(-pyaw);
  ctx.fillStyle = brakeOn ? 'rgba(220,38,38,0.38)' : 'rgba(220,38,38,0.14)';
  ctx.strokeStyle = brakeOn ? '#dc2626' : 'rgba(220,38,38,0.55)';
  ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.moveTo(0, 0);
  ctx.arc(0, 0, stopM * view.scale, -35 * Math.PI / 180, 35 * Math.PI / 180);
  ctx.closePath(); ctx.fill(); ctx.stroke();
  ctx.restore();

  if (latest && latest.scan && latest.scan.points) {
    const c = Math.cos(pyaw), s = Math.sin(pyaw);
    ctx.fillStyle = '#0284c7';
    for (const pt of latest.scan.points) {
      const lx = pt[0] - 0.10, ly = pt[1];
      const [sx, sy] = w2s(px + lx*c - ly*s, py + lx*s + ly*c);
      ctx.fillRect(sx - 1.5, sy - 1.5, 3, 3);
    }
  }
  // VoxGuard 30Hz 动态目标、速度箭头与绿/黄/红安全膨胀圈（仅对 VLM 语义锚定且未 LOST 的目标画安全圈）
  const voxChk = document.getElementById('chk-vox-layer');
  if ((!voxChk || voxChk.checked) && latest && latest.voxguard && Array.isArray(latest.voxguard.targets)) {
    for (const t of latest.voxguard.targets) {
      if (typeof t.x !== 'number' || typeof t.y !== 'number') continue;
      const st = String(t.state || 'ACTIVE').toUpperCase();
      if (st === 'LOST') continue;
      const [tx, ty] = w2s(t.x, t.y);
      if (!t.has_semantic) {
        // Unanchored ordinary LiDAR cluster: subtle small dot only (no safety ring)
        ctx.save();
        ctx.fillStyle = 'rgba(100, 116, 139, 0.45)';
        ctx.beginPath(); ctx.arc(tx, ty, 3, 0, Math.PI * 2); ctx.fill();
        ctx.restore();
        continue;
      }
      const radM = Number(t.safety_radius_m ?? t.safetyMargin ?? t.safety_margin_m ?? t.margin_m ?? 1.0);
      const radPx = Math.max(8, radM * view.scale);
      const col = st === 'COASTING' ? '#d97706' : '#16a34a';
      const fill = st === 'COASTING' ? 'rgba(217,119,6,0.16)' : 'rgba(22,163,74,0.14)';
      ctx.save();
      ctx.fillStyle = fill;
      ctx.strokeStyle = col;
      ctx.lineWidth = 2;
      ctx.setLineDash(st === 'COASTING' ? [5, 4] : []);
      ctx.beginPath(); ctx.arc(tx, ty, radPx, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = col;
      ctx.beginPath(); ctx.arc(tx, ty, 5, 0, Math.PI * 2); ctx.fill();
      const vx = Number(t.vx || 0), vy = Number(t.vy || 0);
      if (Math.hypot(vx, vy) > 0.05) {
        const [ex, ey] = w2s(t.x + vx * 0.8, t.y + vy * 0.8);
        ctx.strokeStyle = col; ctx.lineWidth = 2;
        ctx.beginPath(); ctx.moveTo(tx, ty); ctx.lineTo(ex, ey); ctx.stroke();
      }
      const lbl = `${t.label || t.id || 'target'} · ${radM.toFixed(1)}m`;
      ctx.font = '700 11px sans-serif';
      ctx.fillStyle = '#0f172a';
      ctx.textAlign = 'center'; ctx.textBaseline = 'bottom';
      ctx.fillText(lbl, tx, ty - 8);
      ctx.restore();
    }
  }
  // 雷达正方向 (+X) 实时射线、坐标轴与醒目箭头
  ctx.save(); ctx.translate(rx, ry); ctx.rotate(-pyaw);
  const rayLen = Math.max(48, Math.min(180, 1.2 * view.scale));
  // 正前方虚线射线 (1.2m)
  ctx.strokeStyle = '#ea580c';
  ctx.lineWidth = 2.2;
  ctx.setLineDash([6, 4]);
  ctx.beginPath(); ctx.moveTo(10, 0); ctx.lineTo(rayLen, 0); ctx.stroke();
  ctx.setLineDash([]);
  // 射线末端箭头
  ctx.fillStyle = '#ea580c';
  ctx.beginPath();
  ctx.moveTo(rayLen + 9, 0); ctx.lineTo(rayLen - 3, -5.5); ctx.lineTo(rayLen - 3, 5.5);
  ctx.closePath(); ctx.fill();
  // 左侧 +Y 短辅助轴（绿色）
  ctx.strokeStyle = '#16a34a'; ctx.lineWidth = 1.8;
  ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(0, -24); ctx.stroke();
  // 雷达本体外圈 + 高对比朝向箭头
  ctx.fillStyle = 'rgba(255,255,255,0.92)';
  ctx.strokeStyle = '#ea580c'; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.arc(0, 0, 11, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
  ctx.fillStyle = '#ea580c';
  ctx.beginPath(); ctx.moveTo(15, 0); ctx.lineTo(-7, -7.5); ctx.lineTo(-3, 0); ctx.lineTo(-7, 7.5); ctx.closePath(); ctx.fill();
  ctx.restore();

  // 正前方文字标签（保持水平正向可读）
  const fx = rx + Math.cos(-pyaw) * (rayLen + 22);
  const fy = ry + Math.sin(-pyaw) * (rayLen + 22);
  ctx.save();
  if (_rotRad !== 0) {
    ctx.translate(fx, fy);
    ctx.rotate(-_rotRad);
    ctx.translate(-fx, -fy);
  }
  ctx.font = '700 11px sans-serif';
  ctx.fillStyle = '#c2410c';
  ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  ctx.fillText('正前', fx, fy);
  ctx.restore();
  ctx.restore(); // end pure frontend map view rotation

  // 右上角实时航向罗盘 HUD
  const cx = canvas.width - 42, cy = 42, cr = 26;
  ctx.save();
  ctx.fillStyle = 'rgba(255,255,255,0.88)';
  ctx.strokeStyle = '#cbd5e1'; ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.arc(cx, cy, cr, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
  ctx.font = '700 9px sans-serif'; ctx.fillStyle = '#64748b'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  ctx.fillText('+X', cx + cr - 8, cy);
  ctx.fillText('+Y', cx, cy - cr + 8);
  ctx.translate(cx, cy); ctx.rotate(-pyaw);
  ctx.fillStyle = '#ea580c';
  ctx.beginPath(); ctx.moveTo(cr - 7, 0); ctx.lineTo(-6, -5); ctx.lineTo(-3, 0); ctx.lineTo(-6, 5); ctx.closePath(); ctx.fill();
  ctx.restore();

  requestAnimationFrame(draw);
}
requestAnimationFrame(draw);

function setLidarRange(r) {
  _lidarRangeM = r;
  document.querySelectorAll('.lidar-range-btn').forEach(b => {
    b.className = 'lidar-range-btn' + (Number(b.getAttribute('data-r')) === r ? ' active' : '');
  });
  drawLidarRadar();
}

function toggleLidarLive() {
  _lidarLive = !_lidarLive;
  const btn = document.getElementById('ld-toggle-btn');
  if (btn) {
    btn.textContent = _lidarLive ? '⏸ 暂停查看' : '▶ 开启实时查看';
    btn.className = 'btn' + (_lidarLive ? ' active' : ' primary');
  }
  if (_lidarLive && !_lidarTimer) pollLidar();
}

async function quickStartLidar() {
  const btn = document.getElementById('ld-quick-start');
  if (btn) { btn.disabled = true; btn.textContent = '启动中...'; }
  try {
    const d = await postJson('/api/devices/lidar/start', {});
    if (!d || !d.ok) showToast((d && d.error) || '启动 2D 雷达失败', 'err');
    else {
      showToast('已启动 2D 激光雷达 (LD06)，正在等待 /scan 点云...', 'ok');
      if (!_lidarLive) toggleLidarLive();
    }
  } catch (e) {
    showToast('启动 2D 雷达请求异常', 'err');
  } finally {
    setTimeout(() => { if (btn) { btn.disabled = false; btn.textContent = '🚀 启动 2D 雷达'; } }, 2000);
  }
}

function drawLidarRadar() {
  const cv = document.getElementById('lidarCanvas');
  if (!cv) return;
  const rect = cv.parentElement.getBoundingClientRect();
  const dpr = Math.max(1, Math.min(2, window.devicePixelRatio || 1));
  const cssW = Math.max(260, Math.floor(rect.width));
  const cssH = Math.max(180, Math.floor(rect.height));
  if (cv.width !== Math.floor(cssW * dpr) || cv.height !== Math.floor(cssH * dpr)) {
    cv.width = Math.floor(cssW * dpr);
    cv.height = Math.floor(cssH * dpr);
  }
  const c = cv.getContext('2d');
  c.save();
  c.scale(dpr, dpr);
  c.fillStyle = '#f8fafc';
  c.fillRect(0, 0, cssW, cssH);

  const cx = cssW / 2.0;
  const cy = cssH / 2.0;
  const maxR = Math.min(cssW, cssH) * 0.46;
  const pxPerM = maxR / _lidarRangeM;

  // Concentric 1m distance rings
  c.lineWidth = 1;
  c.font = '600 10px ui-monospace, SFMono-Regular, Menlo, monospace';
  c.textAlign = 'left';
  c.textBaseline = 'middle';
  for (let m = 1; m <= _lidarRangeM; m++) {
    const rad = m * pxPerM;
    c.strokeStyle = (m === _lidarRangeM) ? '#cbd5e1' : '#e2e8f0';
    c.beginPath();
    c.arc(cx, cy, rad, 0, Math.PI * 2);
    c.stroke();
    c.fillStyle = '#64748b';
    c.fillText(`${m}m`, cx + 4, cy - rad + 8);
  }

  // Crosshair axes (+X up, +Y left)
  c.strokeStyle = '#cbd5e1';
  c.beginPath();
  c.moveTo(cx - maxR, cy); c.lineTo(cx + maxR, cy);
  c.moveTo(cx, cy - maxR); c.lineTo(cx, cy + maxR);
  c.stroke();

  // Front 60-degree camera FOV dashed sector (+X is up -> -90 deg in canvas)
  c.save();
  const fovHalf = 30 * Math.PI / 180;
  const a1 = -Math.PI / 2 - fovHalf;
  const a2 = -Math.PI / 2 + fovHalf;
  c.fillStyle = 'rgba(2, 132, 199, 0.08)';
  c.strokeStyle = 'rgba(2, 132, 199, 0.55)';
  c.lineWidth = 1.2;
  c.setLineDash([5, 4]);
  c.beginPath();
  c.moveTo(cx, cy);
  c.arc(cx, cy, maxR, a1, a2);
  c.closePath();
  c.fill();
  c.stroke();
  c.setLineDash([]);
  c.fillStyle = '#0369a1';
  c.font = '700 10px sans-serif';
  c.textAlign = 'center';
  c.fillText('相机 60° FOV (+X 前方)', cx, cy - maxR + 14);
  c.restore();

  // Points: body frame (+X forward -> canvas -Y, +Y left -> canvas -X)
  const d = _lidarData || {};
  const offOverlay = document.getElementById('lidar-offline-overlay');
  if (offOverlay) offOverlay.style.display = d.online ? 'none' : 'flex';
  if (d.online && Array.isArray(d.points) && d.points.length) {
    for (const pt of d.points) {
      const bx = Number(pt[0]), by = Number(pt[1]);
      if (!Number.isFinite(bx) || !Number.isFinite(by)) continue;
      const dist = Math.hypot(bx, by);
      if (dist > _lidarRangeM) continue;
      const sx = cx - by * pxPerM;
      const sy = cy - bx * pxPerM;
      c.fillStyle = dist < 0.6 ? '#dc2626' : (dist < 1.5 ? '#d97706' : '#0891b2');
      c.fillRect(sx - 2.2, sy - 2.2, 4.4, 4.4);
    }
  }

  // Ego vehicle outline & forward heading arrow at center
  c.save();
  c.translate(cx, cy);
  c.fillStyle = '#ffffff';
  c.strokeStyle = '#ea580c';
  c.lineWidth = 2;
  c.beginPath();
  c.roundRect ? c.roundRect(-8, -11, 16, 22, 4) : c.rect(-8, -11, 16, 22);
  c.fill();
  c.stroke();
  c.fillStyle = '#ea580c';
  c.beginPath();
  c.moveTo(0, -15);
  c.lineTo(-5, -4);
  c.lineTo(5, -4);
  c.closePath();
  c.fill();
  c.restore();

  c.restore();
}

async function pollLidar() {
  _lidarTimer = null;
  if (!_lidarLive || document.hidden) return;
  const ctrl = new AbortController();
  const tid = setTimeout(() => ctrl.abort(), 1500);
  try {
    const res = await fetch('/api/lidar/scan', { cache: 'no-store', signal: ctrl.signal });
    if (res.ok) {
      _lidarData = await res.json();
      const stEl = document.getElementById('ld-status');
      const hzEl = document.getElementById('ld-hz');
      const minEl = document.getElementById('ld-min');
      const ptsEl = document.getElementById('ld-pts');
      if (stEl) {
        stEl.textContent = _lidarData.online ? '在线' : '离线';
        stEl.className = 'badge' + (_lidarData.online ? ' ok' : '');
      }
      if (hzEl) hzEl.textContent = `${Number(_lidarData.hz || 0).toFixed(1)} Hz`;
      if (minEl) {
        const md = _lidarData.min_dist_m;
        minEl.textContent = md != null ? `最近: ${Number(md).toFixed(2)} m` : '最近: -- m';
        minEl.className = 'badge' + (md != null && md < 0.6 ? ' danger' : (md != null && md < 1.5 ? ' warn' : ''));
      }
      if (ptsEl) ptsEl.textContent = `${(_lidarData.points || []).length} 点`;
      drawLidarRadar();
    }
  } catch (e) {
  } finally {
    clearTimeout(tid);
    if (_lidarLive && !document.hidden) {
      _lidarTimer = setTimeout(pollLidar, 150);
    }
  }
}

document.addEventListener('visibilitychange', () => {
  if (document.hidden) {
    if (_lidarTimer) { clearTimeout(_lidarTimer); _lidarTimer = null; }
  } else if (_lidarLive && !_lidarTimer) {
    pollLidar();
  }
});
window.addEventListener('resize', drawLidarRadar);
drawLidarRadar();
pollLidar();
