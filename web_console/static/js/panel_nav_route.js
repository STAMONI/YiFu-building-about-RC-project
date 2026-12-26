// Controls and overlays for the existing map panel.
const navPanel = {
  nav: {}, route: {}, cfg: {}, path: [], points: [], trafficLights: [], tlSeq: null, selected: null, selecting: false, pickingPose: false, addingTL: false, tlDraft: null, addingSZ: false, szDraft: null, pickingR2: null, specialZones: [],
  pathSeq: null, routeSeq: null, pointerStart: null, pending: false, notice: '',
};
const navElem = id => document.getElementById(id);

async function navFetch(path, body) {
  const options = { cache: 'no-store', signal: AbortSignal.timeout(5000) };
  if (body !== undefined) {
    Object.assign(options, {
      method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
    });
  }
  const response = await fetch(path, options);
  const data = await response.json();
  if (!response.ok || data.ok === false) throw new Error(data.error || String(response.status));
  return data;
}


window.deleteTrafficLightItem = async function deleteTrafficLightItem(tlId) {
  if (!tlId) return;
  await navAction('/api/nav/traffic_lights/delete', { id: tlId });
};
window.deleteSpecialZone = async function deleteSpecialZone(zoneId) {
  if (!zoneId) return;
  await navAction('/api/route/special_zone/delete', { id: zoneId });
};

function renderTrafficLightLists() {
  const items = navPanel.trafficLights || [];
  const mainEl = navElem('nav-tl-list');
  const modalEl = navElem('tune-tl-list');
  const degTxt = (rad) => (Number(rad || 0) * 180 / Math.PI).toFixed(0) + '°';
  if (mainEl) {
    if (!items.length) {
      mainEl.style.display = 'none';
      mainEl.innerHTML = '';
    } else {
      mainEl.style.display = 'flex';
      mainEl.innerHTML = items.map((tl, idx) =>
        `<span style="display:inline-flex;align-items:center;gap:5px;padding:2px 7px;background:#fff;border:1px solid #cbd5e1;border-radius:999px;">`
        + `<span>🚦 <b>${tl.name || ('路口#' + (idx + 1))}</b> (${Number(tl.x).toFixed(2)}, ${Number(tl.y).toFixed(2)}) · ${degTxt(tl.approach_yaw)}</span>`
        + `<button type="button" onclick="deleteTrafficLightItem('${tl.id}')" style="border:none;background:#fee2e2;color:#b91c1c;border-radius:4px;padding:1px 6px;font-size:11px;cursor:pointer;font-weight:600;">删除</button>`
        + `</span>`
      ).join('');
    }
  }
  if (modalEl) {
    if (!items.length) {
      modalEl.innerHTML = '<span style="color:#64748b;">当前地图暂无红绿灯标注</span>';
    } else {
      modalEl.innerHTML = items.map((tl, idx) =>
        `<div style="display:flex;justify-content:space-between;align-items:center;padding:3px 6px;background:#fff;border:1px solid #e2e8f0;border-radius:5px;">`
        + `<span>🚦 <b>${tl.name || ('路口#' + (idx + 1))}</b> · 停止线 (${Number(tl.x).toFixed(2)}, ${Number(tl.y).toFixed(2)}) · 朝向 ${degTxt(tl.approach_yaw)}</span>`
        + `<button type="button" onclick="deleteTrafficLightItem('${tl.id}')" style="border:1px solid #fca5a5;background:#fef2f2;color:#b91c1c;border-radius:4px;padding:1px 8px;font-size:11px;cursor:pointer;font-weight:600;">删除</button>`
        + `</div>`
      ).join('');
    }
  }
}

function renderNavPanel() {
  const n = navPanel.nav;
  const r = navPanel.route;
  const busy = navPanel.pending || n.active || n.relocalizing;
  const target = navPanel.selected;
  const previewMatches = target && n.goal && n.goal[0] === target.x && n.goal[1] === target.y;
  navElem('nav-start').disabled = !previewMatches || n.state !== 'PREVIEW' || busy || r.recording;
  navElem('nav-select').disabled = !!busy || !!r.recording;
  navElem('nav-relocalize').disabled = !!busy || !!r.recording;
  if (navElem('nav-pick-pose')) navElem('nav-pick-pose').disabled = !!busy || !!r.recording;
  if (navElem('nav-add-tl')) navElem('nav-add-tl').disabled = !!busy || !!r.recording;
  if (navElem('nav-undo-tl')) navElem('nav-undo-tl').disabled = !!navPanel.pending || !(navPanel.trafficLights && navPanel.trafficLights.length);
  if (navElem('nav-clear-tl')) navElem('nav-clear-tl').disabled = !!navPanel.pending || !(navPanel.trafficLights && navPanel.trafficLights.length);
  renderTrafficLightLists();
  const tlBadge = navElem('nav-tl-badge');
  if (tlBadge) {
    const ts = n.tl_state || {};
    const lMap = { RED: '🔴 红灯', GREEN: '🟢 绿灯', YELLOW: '🟡 黄灯', NONE: '⚪ 无灯' };
    const aMap = { RIGHT_EXEMPT: '右转豁免通行', RED_WAIT: '路口红灯等待中', RED_APPROACH: '红灯减速靠近停止线', GREEN_GO: '绿灯放行', CLEARED: '本趟已放行', WATCHING: '路口看灯中' };
    const lightTxt = lMap[ts.light] || '⚪ 无灯';
    const actTxt = aMap[ts.action] || '';
    const cnt = (navPanel.trafficLights || []).length;
    tlBadge.textContent = `🚦 CSI:${lightTxt}${ts.area ? ' (' + ts.area + 'px)' : ''} · 已标注 ${cnt} 个路口` + (actTxt ? ` · ${ts.tl_name || ''}${actTxt}` : '（直/左看灯 · 右转豁免）');
    if (ts.action === 'RED_WAIT' || ts.light === 'RED') {
      tlBadge.style.background = '#fee2e2'; tlBadge.style.color = '#991b1b'; tlBadge.style.borderColor = '#fca5a5';
    } else if (ts.light === 'GREEN' || ts.action === 'GREEN_GO') {
      tlBadge.style.background = '#dcfce7'; tlBadge.style.color = '#166534'; tlBadge.style.borderColor = '#86efac';
    } else if (ts.action === 'RIGHT_EXEMPT') {
      tlBadge.style.background = '#e0f2fe'; tlBadge.style.color = '#075985'; tlBadge.style.borderColor = '#7dd3fc';
    } else {
      tlBadge.style.background = '#f1f5f9'; tlBadge.style.color = '#334155'; tlBadge.style.borderColor = '#cbd5e1';
    }
  }
  navElem('route-record').disabled = !!busy || !!r.recording;
  navElem('route-save').disabled = !!navPanel.pending || !r.recording || r.count < 3;
  navElem('route-clear').disabled = !!navPanel.pending || !r.count;
  navElem('route-loop').disabled = !!busy || !!r.recording || (r.count || 0) < 3;
  if (navElem('route-oneway')) navElem('route-oneway').disabled = !!busy || !!r.recording || (r.count || 0) < 3;
  const rs = navElem('route-stop');
  if (rs) {
    const canStop = !!(n.active || r.looping);
    rs.disabled = !canStop;
    rs.style.background = canStop ? '#dc2626' : '';
    rs.style.color = canStop ? '#ffffff' : '#b91c1c';
  }
  navElem('nav-message').textContent = navPanel.notice || (n.relocalizing ? '正在全局扫描匹配'
    : (n.state === 'IDLE' && n.relocalize_msg) || n.msg || '待机');
  if (typeof window.renderNavEventLogs === 'function' && Array.isArray(n.event_logs)) window.renderNavEventLogs(n.event_logs);
  const rSel = document.getElementById('route-select');
  if (rSel) {
    const rList = Array.isArray(r.routes) ? r.routes : [];
    const rKey = rList.map((x) => `${x.id}:${x.name}:${x.count}`).join('|') + '=>' + (r.active_route_id || '');
    if (rSel.dataset.rkey !== rKey) {
      rSel.dataset.rkey = rKey;
      rSel.innerHTML = rList.length
        ? rList.map((x) => `<option value="${x.id}">${x.name} (${Number(x.length_m || 0).toFixed(1)}m)</option>`).join('')
        : '<option value="">当前地图暂无路线</option>';
      if (r.active_route_id) rSel.value = r.active_route_id;
    }
    rSel.disabled = !!n.active || !!r.recording || !rList.length;
  }
  const szList = Array.isArray(navPanel.specialZones) ? navPanel.specialZones : [];
  const hasRoute = (r.count || 0) >= 3 && !r.recording;
  if (navElem('nav-add-sz')) navElem('nav-add-sz').disabled = !!navPanel.pending || !hasRoute;
  if (navElem('nav-undo-sz')) navElem('nav-undo-sz').disabled = !!navPanel.pending || szList.length === 0;
  if (navElem('nav-clear-sz')) navElem('nav-clear-sz').disabled = !!navPanel.pending || szList.length === 0;
  const szBadge = navElem('nav-sz-badge');
  if (szBadge) {
    const activeSz = n.special_zone;
    if (activeSz && activeSz.id) {
      szBadge.textContent = `↰ 正在强制左打满 (${activeSz.id}) · 距恢复点 ${Number(activeSz.end_dist_m || 0).toFixed(2)}m`;
      szBadge.style.background = '#fae8ff'; szBadge.style.color = '#86198f'; szBadge.style.borderColor = '#d946ef';
    } else {
      szBadge.textContent = `↰ 当前路线已标注 ${szList.length} 个强制左打满区间（起点打满 → 终点恢复）`;
      szBadge.style.background = '#f5f3ff'; szBadge.style.color = '#6b21a8'; szBadge.style.borderColor = '#d8b4fe';
    }
  }
  const szBox = navElem('nav-sz-list');
  if (szBox) {
    if (!szList.length) {
      szBox.style.display = 'none';
      szBox.innerHTML = '';
      szBox.dataset.szkey = '';
    } else {
      szBox.style.display = 'flex';
      const szKey = szList.map((z) => `${z.id}:${z.start.x},${z.start.y}->${z.end.x},${z.end.y}`).join('|');
      if (szBox.dataset.szkey !== szKey) {
        szBox.dataset.szkey = szKey;
        szBox.innerHTML = szList.map((z) =>
          `<span style="display:inline-flex;align-items:center;gap:4px;padding:2px 6px;background:#fff;border:1px solid #d8b4fe;border-radius:4px;">` +
          `<b style="color:#7e22ce;">↰ ${z.id}</b> ` +
          `<span class="mono">(${Number(z.start.x).toFixed(2)},${Number(z.start.y).toFixed(2)})→(${Number(z.end.x).toFixed(2)},${Number(z.end.y).toFixed(2)})</span>` +
          `<button type="button" class="btn" style="padding:0 5px;font-size:11px;border-color:#dc2626;color:#b91c1c;" onclick="deleteSpecialZone('${z.id}')">删除</button>` +
          `</span>`
        ).join('');
      }
    }
  }
    navElem('route-message').textContent = (r.count || 0) === 0 && !r.recording
    ? '当前地图暂无绑定路线'
    : [
        (r.count || 0) + ' 点', Number(r.length_m || 0).toFixed(2) + ' m',
        r.recording ? '采集中' : r.looping ? '第 ' + r.lap + ' 圈' : r.closed_loop ? '已闭环' : '',
      ].filter(Boolean).join(' · ');
}

async function syncNavDetails() {
  const n = await navFetch('/api/nav/status');
  navPanel.nav = n;
  navPanel.route = n.route;
  if (typeof window.renderNavEventLogs === 'function' && Array.isArray(n.event_logs)) window.renderNavEventLogs(n.event_logs);
  if (n.path_seq !== navPanel.pathSeq) {
    const full = await navFetch('/api/nav/state');
    navPanel.path = full.path;
    navPanel.pathSeq = full.path_seq;
  }
  if (n.route.seq !== navPanel.routeSeq) {
    const full = await navFetch('/api/route');
    navPanel.points = full.points;
    navPanel.specialZones = Array.isArray(full.special_zones) ? full.special_zones : [];
    navPanel.routeSeq = full.seq;
  }
  if (n.tl_seq !== navPanel.tlSeq) {
    const tlFull = await navFetch('/api/nav/traffic_lights');
    navPanel.trafficLights = tlFull.items || [];
    navPanel.tlSeq = tlFull.seq;
  }
  renderNavPanel();
}

function updateNavStream(frame) {
  if (frame.nav) Object.assign(navPanel.nav, frame.nav);
  if (frame.servo) {
    const s = frame.servo;
    navElem('servo-angle').value = s.d12_us;
    navElem('servo-value').textContent =
      s.d12_us + ' µs · ' + Number(s.steer_deg_est).toFixed(1) + '°' +
      (s.estimated ? (s.active ? ' · 估算' : ' · 等待遥测') : '');
  }
  renderNavPanel();
}

async function navAction(path, body = {}) {
  if (navPanel.pending) return;
  navPanel.pending = true;
  navPanel.notice = '';
  renderNavPanel();
  try {
    await navFetch(path, body);
    await syncNavDetails();
  } catch (error) {
    navPanel.notice = error.message;
  } finally {
    navPanel.pending = false;
    renderNavPanel();
  }
}

function navPosePick(enabled) {
  navPanel.pickingPose = enabled;
  if (enabled) navPanel.selecting = false;
  canvas.classList.toggle('nav-selecting', enabled || navPanel.selecting);
  if (navElem('nav-pick-pose')) navElem('nav-pick-pose').setAttribute('aria-pressed', String(enabled));
  navElem('nav-select').setAttribute('aria-pressed', String(navPanel.selecting));
  navPanel.notice = enabled ? '请在地图上点击小车当前大致位置（自动 360° 吸附对齐）' : '';
  renderNavPanel();
}

function navAddTL(enabled) {
  navPanel.addingTL = enabled;
  navPanel.tlDraft = null;
  if (enabled) {
    navPanel.selecting = false;
    navPanel.pickingPose = false;
    navPanel.addingSZ = false;
    navPanel.szDraft = null;
    if (navElem('nav-pick-pose')) navElem('nav-pick-pose').setAttribute('aria-pressed', 'false');
    if (navElem('nav-add-sz')) navElem('nav-add-sz').setAttribute('aria-pressed', 'false');
    navElem('nav-select').setAttribute('aria-pressed', 'false');
  }
  canvas.classList.toggle('nav-selecting', enabled || navPanel.selecting || navPanel.pickingPose);
  if (navElem('nav-add-tl')) navElem('nav-add-tl').setAttribute('aria-pressed', String(enabled));
  navPanel.notice = enabled ? '🚦 第 1 步：点击地图标注【红绿灯停止线】位置' : '';
  renderNavPanel();
}

function navAddSZ(enabled) {
  navPanel.addingSZ = enabled;
  navPanel.szDraft = null;
  if (enabled) {
    navPanel.selecting = false;
    navPanel.pickingPose = false;
    navPanel.addingTL = false;
    navPanel.tlDraft = null;
    if (navElem('nav-pick-pose')) navElem('nav-pick-pose').setAttribute('aria-pressed', 'false');
    if (navElem('nav-add-tl')) navElem('nav-add-tl').setAttribute('aria-pressed', 'false');
    navElem('nav-select').setAttribute('aria-pressed', 'false');
  }
  canvas.classList.toggle('nav-selecting', enabled || navPanel.selecting || navPanel.pickingPose || navPanel.addingTL);
  if (navElem('nav-add-sz')) navElem('nav-add-sz').setAttribute('aria-pressed', String(enabled));
  navPanel.notice = enabled ? '↰ 第 1 步：点击地图标注【开始左打满】起点' : '';
  renderNavPanel();
}

function _getActiveRoutePolyline() {
  if (Array.isArray(navPanel.points) && navPanel.points.length >= 2) return navPanel.points;
  if (Array.isArray(navPanel.path) && navPanel.path.length >= 2) return navPanel.path;
  return [];
}

function projectPointToPolylineArcS(pts, x, y) {
  if (!Array.isArray(pts) || pts.length < 2) return null;
  let cumS = 0;
  let bestDist2 = Infinity;
  let bestS = 0;
  let bestX = pts[0][0];
  let bestY = pts[0][1];
  for (let i = 0; i < pts.length - 1; i++) {
    const x1 = Number(pts[i][0]), y1 = Number(pts[i][1]);
    const x2 = Number(pts[i + 1][0]), y2 = Number(pts[i + 1][1]);
    const dx = x2 - x1, dy = y2 - y1;
    const segLen2 = dx * dx + dy * dy;
    const segLen = Math.sqrt(segLen2);
    let t = 0;
    if (segLen2 > 1e-12) {
      t = Math.max(0, Math.min(1, ((x - x1) * dx + (y - y1) * dy) / segLen2));
    }
    const px = x1 + t * dx;
    const py = y1 + t * dy;
    const d2 = (x - px) * (x - px) + (y - py) * (y - py);
    if (d2 < bestDist2) {
      bestDist2 = d2;
      bestS = cumS + t * segLen;
      bestX = px;
      bestY = py;
    }
    cumS += segLen;
  }
  return { s_m: bestS, x: bestX, y: bestY, dist_m: Math.sqrt(bestDist2), total_m: cumS };
}

function samplePolylineAtArcS(pts, targetS) {
  if (!Array.isArray(pts) || pts.length < 2) return null;
  const sGoal = Math.max(0, Number(targetS || 0));
  let cumS = 0;
  for (let i = 0; i < pts.length - 1; i++) {
    const x1 = Number(pts[i][0]), y1 = Number(pts[i][1]);
    const x2 = Number(pts[i + 1][0]), y2 = Number(pts[i + 1][1]);
    const segLen = Math.hypot(x2 - x1, y2 - y1);
    if (cumS + segLen >= sGoal || i === pts.length - 2) {
      const ratio = segLen > 1e-9 ? Math.max(0, Math.min(1, (sGoal - cumS) / segLen)) : 0;
      return [x1 + ratio * (x2 - x1), y1 + ratio * (y2 - y1)];
    }
    cumS += segLen;
  }
  return [Number(pts[pts.length - 1][0]), Number(pts[pts.length - 1][1])];
}

function renderR2SpecialBadge() {
  const cfg = (navPanel.nav && navPanel.nav.cfg) || navPanel.cfg || {};
  const ovS = Number(cfg.r2_overtake_voice_s_m || 0);
  const stS = Number(cfg.r2_stop_s_m || 0);
  const waitS = Number(cfg.r2_stop_wait_s || 10);
  const ovTxt = ovS > 0 ? `s=${ovS.toFixed(2)}m` : '未设置';
  const stTxt = stS > 0 ? `s=${stS.toFixed(2)}m (${waitS.toFixed(0)}s)` : '未设置';
  const badge = navElem('nav-r2-badge');
  if (badge) badge.textContent = `📍 路线2特殊点: 超车播报 ${ovTxt} · 停车10s ${stTxt}`;
  const sum = navElem('tune-r2-summary');
  if (sum) sum.textContent = `当前生效：超车播报 ${ovTxt} · 停车10s ${stTxt}`;
}

async function saveR2SpecialArcS(key, val) {
  const numVal = Math.max(0, Math.round(Number(val || 0) * 100) / 100);
  const payload = { [key]: numVal };
  try {
    const res = await navFetch('/api/nav/config/save', payload);
    const updatedCfg = (res && res.cfg) ? res.cfg : Object.assign({}, navPanel.cfg, payload);
    navPanel.cfg = Object.assign({}, navPanel.cfg, updatedCfg);
    if (navPanel.nav && navPanel.nav.cfg) navPanel.nav.cfg[key] = numVal;
    const rEl = document.getElementById('tr-' + key);
    const nEl = document.getElementById('tn-' + key);
    if (rEl) rEl.value = numVal;
    if (nEl) nEl.value = numVal;
    renderR2SpecialBadge();
    const label = key === 'r2_overtake_voice_s_m' ? '超车播报点' : '停车10s点';
    const msg = numVal > 0 ? `已设置路线2 ${label}: s=${numVal.toFixed(2)}m（已保存生效）` : `已清除路线2 ${label}`;
    navPanel.notice = msg;
    if (typeof showToast === 'function') showToast(msg, 'ok');
    renderNavPanel();
  } catch (e) {
    navPanel.notice = '保存路线2特殊点失败: ' + e.message;
    if (typeof showToast === 'function') showToast('保存失败: ' + e.message, 'err');
    renderNavPanel();
  }
}

function navPickR2(mode) {
  const next = mode || null;
  navPanel.pickingR2 = next;
  if (next) {
    const modal = document.getElementById('nav-tune-modal');
    if (modal) modal.style.display = 'none';
    navPanel.selecting = false;
    navPanel.pickingPose = false;
    navPanel.addingTL = false;
    navPanel.tlDraft = null;
    navPanel.addingSZ = false;
    navPanel.szDraft = null;
    if (navElem('nav-pick-pose')) navElem('nav-pick-pose').setAttribute('aria-pressed', 'false');
    if (navElem('nav-add-tl')) navElem('nav-add-tl').setAttribute('aria-pressed', 'false');
    if (navElem('nav-add-sz')) navElem('nav-add-sz').setAttribute('aria-pressed', 'false');
    if (navElem('nav-select')) navElem('nav-select').setAttribute('aria-pressed', 'false');
  }
  canvas.classList.toggle('nav-selecting', Boolean(next) || navPanel.selecting || navPanel.pickingPose || navPanel.addingTL || navPanel.addingSZ);
  if (navElem('nav-pick-r2-ov')) navElem('nav-pick-r2-ov').setAttribute('aria-pressed', String(next === 'overtake'));
  if (navElem('nav-pick-r2-stop')) navElem('nav-pick-r2-stop').setAttribute('aria-pressed', String(next === 'stop'));
  if (next === 'overtake') {
    navPanel.notice = '🔊 请在地图上点击路线 2 上的【超车播报点】位置，按 Esc 取消';
  } else if (next === 'stop') {
    navPanel.notice = '🛑 请在地图上点击路线 2 上的【停车 10s 点】位置，按 Esc 取消';
  } else {
    navPanel.notice = '';
  }
  renderNavPanel();
}

window.addEventListener('keydown', (e) => {
  if (e.key === 'Escape' && navPanel.pickingR2) {
    navPickR2(null);
  }
});

function navSelect(enabled) {
  navPanel.selecting = enabled;
  if (enabled) navPanel.pickingPose = false;
  if (navElem('nav-pick-pose')) navElem('nav-pick-pose').setAttribute('aria-pressed', 'false');
  canvas.classList.toggle('nav-selecting', enabled);
  navElem('nav-select').setAttribute('aria-pressed', String(enabled));
  navPanel.notice = enabled ? '点击地图选择目标，先预览路线' : '';
  renderNavPanel();
}

canvas.addEventListener('pointerdown', event => { navPanel.pointerStart = [event.clientX, event.clientY]; });
canvas.addEventListener('click', event => {
  const start = navPanel.pointerStart;
  if ((!navPanel.selecting && !navPanel.pickingPose && !navPanel.addingTL && !navPanel.addingSZ && !navPanel.pickingR2) || !start || Math.hypot(event.clientX - start[0], event.clientY - start[1]) > 5) return;
  const rect = canvas.getBoundingClientRect();
  const sx = (event.clientX - rect.left) * canvas.width / rect.width;
  const sy = (event.clientY - rect.top) * canvas.height / rect.height;
  const [x, y] = (typeof s2w === 'function')
    ? s2w(sx, sy)
    : [(sx - canvas.width / 2 - view.ox) / view.scale, (canvas.height / 2 + view.oy - sy) / view.scale];
  if (navPanel.pickingR2) {
    const mode = navPanel.pickingR2;
    const pts = _getActiveRoutePolyline();
    if (pts.length < 2) {
      navPickR2(null);
      navPanel.notice = '当前地图尚未加载路线折线，请先选择路线 2 再点选';
      if (typeof showToast === 'function') showToast('请先选择路线 2 再在地图上点选', 'err');
      renderNavPanel();
      return;
    }
    const proj = projectPointToPolylineArcS(pts, x, y);
    navPickR2(null);
    if (proj) {
      const sVal = Math.max(0.05, Math.round(proj.s_m * 100) / 100);
      const key = mode === 'overtake' ? 'r2_overtake_voice_s_m' : 'r2_stop_s_m';
      saveR2SpecialArcS(key, sVal);
    }
    return;
  }
  if (navPanel.addingSZ) {
    if (!navPanel.szDraft) {
      navPanel.szDraft = { x, y };
      navPanel.notice = `↰ 第 2 步：已定起点 (${x.toFixed(2)}, ${y.toFixed(2)})，请点击地图标注【恢复循迹】终点`;
      renderNavPanel();
      return;
    }
    const d = navPanel.szDraft;
    navAddSZ(false);
    navAction('/api/route/special_zone/add', {
      start: { x: d.x, y: d.y, radius_m: 0.35 },
      end: { x, y, radius_m: 0.40 },
    });
    return;
  }
    if (navPanel.addingTL) {
    if (!navPanel.tlDraft) {
      navPanel.tlDraft = { x, y };
      navPanel.notice = `🚦 第 2 步：已定停止线 (${x.toFixed(2)}, ${y.toFixed(2)})，请沿驶入路口方向再点一下`;
      renderNavPanel();
      return;
    }
    const d = navPanel.tlDraft;
    const yaw = Math.atan2(y - d.y, x - d.x);
    navAddTL(false);
    navAction('/api/nav/traffic_lights/add', { x: d.x, y: d.y, approach_yaw: yaw });
    return;
  }
  if (navPanel.pickingPose) {
    navPosePick(false);
    navAction('/api/nav/relocalize', { x, y });
    return;
  }
  navPanel.selected = { x, y };
  navSelect(false);
  navAction('/api/nav/goal', { x, y, dry_run: true });
});

function drawNavRoutes() {
  const polyline = (path, color, dash = []) => {
    if (!Array.isArray(path) || path.length < 2) return;
    ctx.beginPath();
    ctx.strokeStyle = color;
    ctx.lineWidth = 3;
    ctx.setLineDash(dash);
    path.forEach(([x, y], index) => {
      const [sx, sy] = w2s(x, y);
      if (index) ctx.lineTo(sx, sy); else ctx.moveTo(sx, sy);
    });
    ctx.stroke();
  };
  const dot = (point, color, radius) => {
    if (!point) return;
    ctx.beginPath();
    ctx.fillStyle = color;
    ctx.arc(...w2s(point[0], point[1]), radius, 0, Math.PI * 2);
    ctx.fill();
  };
  ctx.save();
  polyline(navPanel.points, '#a21caf', [4, 4]);
  polyline(navPanel.path, '#2563eb');
  const selected = navPanel.selected;
  dot(selected && [selected.x, selected.y], '#1e40af', 6);
  dot(navPanel.nav.lookahead, '#f59e0b', 5);
  // Draw annotated traffic light stop lines & approach arrows
  const tlLive = (navPanel.nav.tl_state && navPanel.nav.tl_state.light) || 'NONE';
  const tlColor = tlLive === 'RED' ? '#dc2626' : tlLive === 'GREEN' ? '#16a34a' : tlLive === 'YELLOW' ? '#eab308' : '#64748b';
  (navPanel.trafficLights || []).forEach((tl) => {
    const [sx, sy] = w2s(tl.x, tl.y);
    const ay = Number(tl.approach_yaw || 0);
    const ca = Math.cos(ay), sa = Math.sin(ay);
    // Stop line perpendicular to approach_yaw (real full-road width = 2 * tl_stopline_half_width_m)
    const slHalfW = Number(tl.stopline_half_width_m || (navPanel.nav && navPanel.nav.tl_stopline_half_width_m) || 0.80);
    const [lx1, ly1] = w2s(tl.x - sa * slHalfW, tl.y + ca * slHalfW);
    const [lx2, ly2] = w2s(tl.x + sa * slHalfW, tl.y - ca * slHalfW);
    ctx.beginPath();
    ctx.strokeStyle = '#dc2626';
    ctx.lineWidth = 4;
    ctx.setLineDash([]);
    ctx.moveTo(lx1, ly1); ctx.lineTo(lx2, ly2);
    ctx.stroke();
    // Approach arrow (from 0.55m behind stop line to stop line)
    const [ax0, ay0] = w2s(tl.x - ca * 0.55, tl.y - sa * 0.55);
    ctx.beginPath();
    ctx.strokeStyle = '#0f766e';
    ctx.lineWidth = 2;
    ctx.setLineDash([4, 3]);
    ctx.moveTo(ax0, ay0); ctx.lineTo(sx, sy);
    ctx.stroke();
    // Status dot & label
    ctx.beginPath();
    ctx.fillStyle = tlColor;
    ctx.arc(sx, sy, 6, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 1.5; ctx.setLineDash([]); ctx.stroke();
    ctx.fillStyle = '#0f172a';
    ctx.font = 'bold 11px sans-serif';
    ctx.fillText('🚦' + (tl.name || '路口'), sx + 8, sy - 6);
  });
  // Draw special force_left_full zones (start -> end)
  const activeSzId = navPanel.nav && navPanel.nav.special_zone && navPanel.nav.special_zone.id;
  (navPanel.specialZones || []).forEach((z) => {
    if (!z || !z.start || !z.end) return;
    const [sx1, sy1] = w2s(z.start.x, z.start.y);
    const [sx2, sy2] = w2s(z.end.x, z.end.y);
    const r1 = Math.max(8, Number(z.start.radius_m || 0.35) * view.scale);
    const r2 = Math.max(8, Number(z.end.radius_m || 0.40) * view.scale);
    const isAct = activeSzId && activeSzId === z.id;
    ctx.beginPath();
    ctx.strokeStyle = isAct ? '#d946ef' : '#9333ea';
    ctx.lineWidth = isAct ? 3.5 : 2.5;
    ctx.setLineDash([6, 4]);
    ctx.moveTo(sx1, sy1); ctx.lineTo(sx2, sy2);
    ctx.stroke();
    ctx.beginPath();
    ctx.fillStyle = isAct ? 'rgba(217, 70, 239, 0.24)' : 'rgba(147, 51, 234, 0.14)';
    ctx.strokeStyle = isAct ? '#d946ef' : '#9333ea';
    ctx.lineWidth = isAct ? 3 : 2;
    ctx.setLineDash([4, 3]);
    ctx.arc(sx1, sy1, r1, 0, Math.PI * 2);
    ctx.fill(); ctx.stroke();
    ctx.beginPath();
    ctx.fillStyle = 'rgba(2, 132, 199, 0.14)';
    ctx.strokeStyle = '#0284c7';
    ctx.lineWidth = 2;
    ctx.setLineDash([4, 3]);
    ctx.arc(sx2, sy2, r2, 0, Math.PI * 2);
    ctx.fill(); ctx.stroke();
    ctx.setLineDash([]);
    dot([z.start.x, z.start.y], '#9333ea', 5);
    dot([z.end.x, z.end.y], '#0284c7', 5);
    ctx.font = 'bold 11px sans-serif';
    ctx.fillStyle = '#6b21a8';
    ctx.fillText('↰左打满起 ' + (z.id || ''), sx1 + 8, sy1 - 6);
    ctx.fillStyle = '#0369a1';
    ctx.fillText('✓恢复循迹', sx2 + 8, sy2 - 6);
  });
  if (navPanel.szDraft) {
    dot([navPanel.szDraft.x, navPanel.szDraft.y], '#9333ea', 7);
  }
    if (navPanel.tlDraft) {
    dot([navPanel.tlDraft.x, navPanel.tlDraft.y], '#f59e0b', 7);
  }
  // Draw Route 2 special waypoint markers (overtake voice & 10s station stop)
  const r2Pts = _getActiveRoutePolyline();
  const r2Cfg = (navPanel.nav && navPanel.nav.cfg) || navPanel.cfg || {};
  if (r2Pts.length >= 2) {
    const drawR2Pin = (arcS, fillColor, strokeColor, labelText) => {
      if (!(arcS > 0)) return;
      const pt = samplePolylineAtArcS(r2Pts, arcS);
      if (!pt) return;
      const [sx, sy] = w2s(pt[0], pt[1]);
      ctx.save();
      ctx.beginPath();
      ctx.fillStyle = fillColor + '33';
      ctx.strokeStyle = strokeColor;
      ctx.lineWidth = 2;
      ctx.setLineDash([4, 3]);
      ctx.arc(sx, sy, Math.max(11, 0.35 * view.scale), 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.beginPath();
      ctx.fillStyle = fillColor;
      ctx.arc(sx, sy, 7, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = '#ffffff';
      ctx.lineWidth = 2;
      ctx.stroke();
      const _invRot = (typeof getMapViewRotRad === 'function') ? -getMapViewRotRad() : 0;
      if (_invRot !== 0) {
        ctx.translate(sx, sy);
        ctx.rotate(_invRot);
        ctx.translate(-sx, -sy);
      }
      ctx.font = 'bold 12px sans-serif';
      const padX = 5, padY = 3;
      const tw = ctx.measureText(labelText).width;
      const bx = sx + 10, by = sy - 18;
      ctx.fillStyle = 'rgba(255,255,255,0.92)';
      ctx.strokeStyle = strokeColor;
      ctx.lineWidth = 1.2;
      ctx.fillRect(bx, by, tw + padX * 2, 18);
      ctx.strokeRect(bx, by, tw + padX * 2, 18);
      ctx.fillStyle = strokeColor;
      ctx.fillText(labelText, bx + padX, by + 13);
      ctx.restore();
    };
    const ovS = Number(r2Cfg.r2_overtake_voice_s_m || 0);
    const stS = Number(r2Cfg.r2_stop_s_m || 0);
    const waitS = Number(r2Cfg.r2_stop_wait_s || 10);
    if (ovS > 0) drawR2Pin(ovS, '#ea580c', '#c2410c', `🔊超车播报 (${ovS.toFixed(1)}m)`);
    if (stS > 0) drawR2Pin(stS, '#dc2626', '#991b1b', `🛑停车${waitS.toFixed(0)}s (${stS.toFixed(1)}m)`);
  }
  ctx.restore();
}

navElem('nav-select').onclick = () => navSelect(!navPanel.selecting);
navElem('nav-start').onclick = () => {
  if (navPanel.selected && confirm('确认车辆和场地安全，允许车辆开始行驶？')) {
    navAction('/api/nav/goal', { ...navPanel.selected, motion_confirmed: true });
  }
};
navElem('nav-cancel').onclick = () => {
  navPanel.selected = null;
  navSelect(false);
  navAction('/api/nav/cancel');
};
navElem('nav-relocalize').onclick = () => navAction('/api/nav/relocalize');
if (navElem('nav-pick-pose')) navElem('nav-pick-pose').onclick = () => navPosePick(!navPanel.pickingPose);
if (navElem('nav-add-tl')) navElem('nav-add-tl').onclick = () => navAddTL(!navPanel.addingTL);
if (navElem('nav-undo-tl')) navElem('nav-undo-tl').onclick = () => navAction('/api/nav/traffic_lights/undo');
if (navElem('nav-clear-tl')) navElem('nav-clear-tl').onclick = () => {
  if (confirm('清空当前地图已标注的所有红绿灯路口？')) navAction('/api/nav/traffic_lights/clear');
};
if (navElem('nav-add-sz')) navElem('nav-add-sz').onclick = () => navAddSZ(!navPanel.addingSZ);
if (navElem('nav-undo-sz')) navElem('nav-undo-sz').onclick = () => navAction('/api/route/special_zone/delete', { id: 'last' });
if (navElem('nav-clear-sz')) navElem('nav-clear-sz').onclick = () => {
  if (confirm('清空当前路线已标注的所有强制左打满区间？')) navAction('/api/route/special_zone/clear');
};
if (navElem('nav-pick-r2-ov')) navElem('nav-pick-r2-ov').onclick = () => navPickR2(navPanel.pickingR2 === 'overtake' ? null : 'overtake');
if (navElem('nav-clear-r2-ov')) navElem('nav-clear-r2-ov').onclick = () => saveR2SpecialArcS('r2_overtake_voice_s_m', 0);
if (navElem('nav-pick-r2-stop')) navElem('nav-pick-r2-stop').onclick = () => navPickR2(navPanel.pickingR2 === 'stop' ? null : 'stop');
if (navElem('nav-clear-r2-stop')) navElem('nav-clear-r2-stop').onclick = () => saveR2SpecialArcS('r2_stop_s_m', 0);
if (navElem('tune-pick-r2-ov')) navElem('tune-pick-r2-ov').onclick = () => navPickR2('overtake');
if (navElem('tune-clear-r2-ov')) navElem('tune-clear-r2-ov').onclick = () => saveR2SpecialArcS('r2_overtake_voice_s_m', 0);
if (navElem('tune-pick-r2-stop')) navElem('tune-pick-r2-stop').onclick = () => navPickR2('stop');
if (navElem('tune-clear-r2-stop')) navElem('tune-clear-r2-stop').onclick = () => saveR2SpecialArcS('r2_stop_s_m', 0);
// Load nav config once on page init so Route 2 markers render immediately on map
navFetch('/api/nav/config').then((d) => {
  const c = (d && d.cfg) ? d.cfg : d;
  if (c && typeof c === 'object') {
    navPanel.cfg = Object.assign({}, navPanel.cfg, c);
    renderR2SpecialBadge();
  }
}).catch(() => {});
const _routeSelEl = document.getElementById('route-select');
if (_routeSelEl) {
  _routeSelEl.onchange = () => {
    const rid = _routeSelEl.value;
    if (rid) navAction('/api/route/select', { route_id: rid });
  };
}
navElem('route-record').onclick = () => navAction('/api/route/record/start');
navElem('route-save').onclick = () => {
  const cnt = (navPanel.route && Array.isArray(navPanel.route.routes)) ? navPanel.route.routes.length : 0;
  const defName = `路线${cnt + 1}`;
  const nm = prompt('请输入新路线名称（保存至当前地图，不覆盖已有路线）：', defName);
  if (nm === null) return;
  navAction('/api/route/record/stop', { name: nm.trim() || defName });
};
navElem('route-clear').onclick = () => {
  const curName = (navPanel.route && navPanel.route.active_route_name) || '当前路线';
  if (confirm(`确认删除当前选中的「${curName}」？（同地图其他路线不受影响）`)) {
    navAction('/api/route/delete', { route_id: (navPanel.route && navPanel.route.active_route_id) || '' });
  }
};
navElem('route-loop').onclick = () => {
  if (confirm('确认车辆和场地安全，允许车辆循环巡航？')) {
    navAction('/api/route/loop', { motion_confirmed: true });
  }
};

async function pollNavPanel() {
  try {
    if (!document.hidden) await syncNavDetails();
  } catch (error) {
    navElem('nav-message').textContent = '导航状态读取失败 · ' + error.message;
  } finally {
    setTimeout(pollNavPanel, 750);
  }
}
pollNavPanel();


async function syncNavTuning() {
  const payload = {
    max_vx: Number(navElem('nav-cfg-vx')?.value || 180),
    lookahead_m: Number(navElem('nav-cfg-la')?.value || 0.36),
    kp: Number(navElem('nav-cfg-kp')?.value || 1.2),
    kd: Number(navElem('nav-cfg-kd')?.value || 0.10),
    use_keepout: !!navElem('nav-cfg-ko')?.checked,
  };
  try {
    await navFetch('/api/nav/config', payload);
    if (typeof showToast === 'function') showToast(`已更新循迹参数：vx=${payload.max_vx} 前瞻=${payload.lookahead_m}m Kp=${payload.kp}`, 'ok');
  } catch (e) {
    if (typeof showToast === 'function') showToast('参数更新失败: ' + e.message, 'err');
  }
}
if (navElem('route-oneway')) {
  navElem('route-oneway').onclick = () => {
    if (confirm('确认车辆和场地安全，沿已保存路线【单程行驶到终点停靠】？')) {
      navAction('/api/route/loop', { motion_confirmed: true, one_way: true });
    }
  };
}

if (navElem('route-stop')) {
  navElem('route-stop').onclick = () => {
    navAction('/api/nav/cancel', { reason: '用户点击停止循环' });
    if (typeof showToast === 'function') showToast('已停止循环巡航并停车', 'warn');
  };
}

/* === Protection & PID Live Tuning Modal === */
(function initNavTuneModal() {
  let rowsBuilt = false;

  function buildTuneRows() {
    if (rowsBuilt) return;
    rowsBuilt = true;
    document.querySelectorAll('#nav-tune-modal .tune-row').forEach((el) => {
      const k = el.dataset.key;
      const min = el.dataset.min;
      const max = el.dataset.max;
      const step = el.dataset.step;
      const label = el.dataset.label || k;
      const hint = el.dataset.hint || '';
      el.innerHTML =
        `<div style="display:flex;justify-content:space-between;align-items:center;gap:6px;">`
        + `<span style="font-weight:600;">${label}</span>`
        + `<span style="color:#64748b;font-size:10.5px;">${hint}</span>`
        + `</div>`
        + `<div style="display:flex;align-items:center;gap:6px;margin-top:2px;">`
        + `<input id="tr-${k}" type="range" min="${min}" max="${max}" step="${step}" style="flex:1;" />`
        + `<input id="tn-${k}" type="number" min="${min}" max="${max}" step="${step}" style="width:72px;padding:2px 4px;border:1px solid #cbd5e1;border-radius:5px;font-family:monospace;font-size:11.5px;" />`
        + `</div>`;
      const rEl = document.getElementById('tr-' + k);
      const nEl = document.getElementById('tn-' + k);
      rEl.addEventListener('input', () => { nEl.value = rEl.value; });
      nEl.addEventListener('input', () => { rEl.value = nEl.value; });
    });
  }

  function fillTuneForm(cfg) {
    if (!cfg) return;
    navPanel.cfg = Object.assign({}, navPanel.cfg, cfg);
    renderR2SpecialBadge();
    buildTuneRows();
    ['obs_enabled', 'obs_auto_resume', 'obs_detour_enabled', 'obs_ignore_static_wall', 'behind_enabled', 'tl_enabled', 'tl_stop_on_yellow', 'tl_draw_overlay', 'voice_enabled', 'overtake_enabled', 'overtake_voice_enabled', 'r2_special_enabled', 'r2_start_voice_enabled'].forEach((bk) => {
      const cb = document.getElementById('t-' + bk);
      if (cb && cfg[bk] !== undefined) cb.checked = !!cfg[bk];
    });
    document.querySelectorAll('#nav-tune-modal .tune-row').forEach((el) => {
      const k = el.dataset.key;
      if (cfg[k] === undefined || cfg[k] === null) return;
      const rEl = document.getElementById('tr-' + k);
      const nEl = document.getElementById('tn-' + k);
      if (rEl) rEl.value = cfg[k];
      if (nEl) nEl.value = cfg[k];
    });
  }

  function collectTuneForm() {
    const out = {};
    ['obs_enabled', 'obs_auto_resume', 'obs_detour_enabled', 'obs_ignore_static_wall', 'behind_enabled', 'tl_enabled', 'tl_stop_on_yellow', 'tl_draw_overlay', 'voice_enabled', 'overtake_enabled', 'overtake_voice_enabled', 'r2_special_enabled', 'r2_start_voice_enabled'].forEach((bk) => {
      const cb = document.getElementById('t-' + bk);
      if (cb) out[bk] = !!cb.checked;
    });
    document.querySelectorAll('#nav-tune-modal .tune-row').forEach((el) => {
      const k = el.dataset.key;
      const nEl = document.getElementById('tn-' + k);
      if (nEl && nEl.value !== '') out[k] = Number(nEl.value);
    });
    return out;
  }

  let _evLogFilter = 'all';
  let _evLogCache = [];
  let _evLogLastKey = '';

  function _escHtml(s) {
    return String(s || '').replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
  }

  function renderNavEventLogs(logs) {
    if (Array.isArray(logs)) _evLogCache = logs;
    const listEl = document.getElementById('nav-event-log-list');
    const cntEl = document.getElementById('evlog-count');
    if (!listEl) return;
    const filtered = _evLogCache.filter((it) => {
      if (_evLogFilter === 'all') return true;
      if (_evLogFilter === 'tl') return it.tag === 'TL';
      if (_evLogFilter === 'obs') return it.tag === 'OBS' || it.tag === 'DETOUR';
      if (_evLogFilter === 'err') return it.level === 'error' || it.level === 'warn' || it.tag === 'SAFETY';
      return true;
    });
    const lastSeq = filtered.length ? filtered[filtered.length - 1].seq : 0;
    const key = `${_evLogFilter}:${filtered.length}:${lastSeq}`;
    if (key === _evLogLastKey) return;
    _evLogLastKey = key;
    if (cntEl) cntEl.textContent = `${filtered.length} 条`;
    if (!filtered.length) {
      listEl.innerHTML = '<div style="color:#64748b;">暂无匹配的巡航事件记录</div>';
      return;
    }
    const tagColors = {
      TL: '#f59e0b',
      OBS: '#fb923c',
      DETOUR: '#c084fc',
      VOICE: '#38bdf8',
      SAFETY: '#f87171',
      NAV: '#34d399',
    };
    const lvlColors = {
      error: '#fca5a5',
      warn: '#fde68a',
      ok: '#86efac',
      info: '#e2e8f0',
    };
    listEl.innerHTML = filtered.map((it) => {
      const tc = tagColors[it.tag] || '#94a3b8';
      const lc = lvlColors[it.level] || '#e2e8f0';
      return `<div style="display:flex;gap:6px;padding:1.5px 0;border-bottom:1px solid rgba(51,65,85,0.45);">`
        + `<span style="color:#64748b;flex-shrink:0;">[${_escHtml(it.ts)}]</span>`
        + `<span style="color:${tc};font-weight:700;min-width:52px;flex-shrink:0;">${_escHtml(it.tag)}</span>`
        + `<span style="color:${lc};word-break:break-word;">${_escHtml(it.msg)}</span>`
        + `</div>`;
    }).join('');
    const autoEl = document.getElementById('evlog-autoscroll');
    if (!autoEl || autoEl.checked) {
      listEl.scrollTop = listEl.scrollHeight;
    }
  }

  window.renderNavEventLogs = renderNavEventLogs;
  fetch('/api/nav/logs?since_seq=0&limit=60&t=' + Date.now())
    .then((r) => r.json())
    .then((d) => { if (d && Array.isArray(d.logs)) renderNavEventLogs(d.logs); })
    .catch(() => {});

  window.setNavLogFilter = function setNavLogFilter(flt) {
    _evLogFilter = flt || 'all';
    _evLogLastKey = '';
    document.querySelectorAll('#evlog-filters .evlog-flt').forEach((btn) => {
      const on = btn.dataset.flt === _evLogFilter;
      btn.style.background = on ? '#334155' : '';
      btn.style.color = on ? '#f8fafc' : '';
      btn.style.borderColor = on ? '#475569' : '';
    });
    renderNavEventLogs();
  };

  window.clearNavEventLogs = async function clearNavEventLogs() {
    try {
      await fetch('/api/nav/logs/clear', { method: 'POST' });
    } catch (e) {}
    _evLogCache = [];
    _evLogLastKey = '';
    renderNavEventLogs([]);
  };

  function updateTuneLiveDiag(nav) {
    if (nav && Array.isArray(nav.event_logs)) renderNavEventLogs(nav.event_logs);
    if (!nav) return;
    const pill = document.getElementById('nav-stop-diag-pill');
    if (pill) {
      if (nav.stop_reason && nav.state && nav.state !== 'NAVIGATING' && nav.state !== 'IDLE' && nav.state !== 'ARRIVED') {
        pill.style.display = 'inline-block';
        pill.textContent = `⚠ ${nav.state}: ${nav.stop_reason}`;
      } else if (nav.stop_reason) {
        pill.style.display = 'inline-block';
        pill.textContent = `上次停机: ${nav.stop_reason}`;
      } else {
        pill.style.display = 'none';
      }
    }
    const modal = document.getElementById('nav-tune-modal');
    if (!modal || modal.style.display === 'none') return;
    const banner = document.getElementById('tune-diag-banner');
    if (banner) {
      const isStop = ['OBSTACLE_STOP', 'BEHIND_STOP', 'STOPPED', 'UART_ERROR', 'OBSTACLE_PAUSE'].includes(nav.state);
      const isDetour = nav.state === 'OBSTACLE_DETOUR';
      const stateDisp = isDetour
        ? `OBSTACLE_DETOUR (${nav.detour_side === 'RIGHT' ? '右借道' : '左借道'})`
        : (nav.state || 'IDLE');
      banner.style.background = isStop ? '#fef3c7' : (isDetour ? '#ede9fe' : (nav.active ? '#dcfce7' : '#e0f2fe'));
      banner.style.color = isStop ? '#92400e' : (isDetour ? '#5b21b6' : (nav.active ? '#166534' : '#075985'));
      banner.style.borderColor = isStop ? '#fcd34d' : (isDetour ? '#c4b5fd' : (nav.active ? '#86efac' : '#7dd3fc'));
      banner.textContent = `当前状态 [${stateDisp}]：${nav.msg || '待机'}`
        + (nav.stop_reason ? ` ｜ 最近停车原因：${nav.stop_reason}` : '');
    }
    const setTxt = (id, v) => { const e = document.getElementById(id); if (e) e.textContent = v; };
    const liveStTxt = nav.state === 'OBSTACLE_DETOUR'
      ? `OBSTACLE_DETOUR (${nav.detour_side === 'RIGHT' ? '右借道' : '左借道'})`
      : (nav.state || 'IDLE');
    setTxt('tune-live-state', liveStTxt);
    setTxt('tune-live-cte', nav.cte_cm != null ? `${Number(nav.cte_cm).toFixed(1)} cm` : '--');
    setTxt('tune-live-alpha', nav.alpha_deg != null ? `${Number(nav.alpha_deg).toFixed(1)}°` : '--');
    setTxt('tune-live-out', `${nav.vx ?? 0} / ${nav.steer ?? 0}`);
    setTxt('tune-live-front', nav.front_min_m != null ? `${Number(nav.front_min_m).toFixed(2)} m` : '无障碍');
    const histEl = document.getElementById('tune-stop-history');
    if (histEl) {
      const h = nav.stop_history || [];
      histEl.innerHTML = h.length
        ? h.map((x) => `[${x.ts}] <b>${x.state}</b>: ${x.reason}`).join('<br/>')
        : '暂无停车/暂停记录';
    }
  }

  window.openNavTuneModal = async function openNavTuneModal() {
    buildTuneRows();
    const modal = document.getElementById('nav-tune-modal');
    if (modal) modal.style.display = 'flex';
    const fb = document.getElementById('tune-feedback');
    if (fb) fb.textContent = '正在读取当前参数...';
    try {
      const [cfgRes, stRes] = await Promise.all([
        fetch('/api/nav/config?t=' + Date.now()),
        fetch('/api/nav/status?t=' + Date.now()),
      ]);
      const cfgD = await cfgRes.json();
      const stD = await stRes.json();
      if (cfgD.ok && cfgD.cfg) fillTuneForm(cfgD.cfg);
      if (stD) updateTuneLiveDiag(stD);
      if (fb) fb.textContent = '';
    } catch (e) {
      if (fb) fb.textContent = '读取参数失败：' + e;
    }
  };


  window.testVoiceFromModal = async function testVoiceFromModal() {
    const fb = document.getElementById('tune-feedback');
    const sel = document.getElementById('tune-voice-test-key');
    const key = (sel && sel.value) || 'tl_green_go';
    try {
      // Hot-apply current modal voice settings before auditioning so volume changes are heard immediately
      await fetch('/api/nav/config', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(collectTuneForm()),
      });
      const res = await fetch('/api/voice/test', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ key, force: true }),
      });
      const d = await res.json();
      if (fb) {
        fb.textContent = d.ok
          ? `🔊 已触发车端试听：${(d.voice && d.voice.last_voice_text) || key} (音量 ${d.voice && d.voice.volume_pct != null ? d.voice.volume_pct : '--'}%)`
          : '试听触发失败';
      }
    } catch (e) {
      if (fb) fb.textContent = '试听请求失败：' + e;
    }
  };

  window.closeNavTuneModal = function closeNavTuneModal() {
    const modal = document.getElementById('nav-tune-modal');
    if (modal) modal.style.display = 'none';
  };

  window.applyNavTuneHot = async function applyNavTuneHot() {
    const fb = document.getElementById('tune-feedback');
    try {
      const res = await fetch('/api/nav/config', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(collectTuneForm()),
      });
      const d = await res.json();
      if (d.ok) {
        fillTuneForm(d.cfg);
        if (fb) fb.textContent = '⚡ 已热生效（未重启服务、未断开串口，导航保持当前状态）';
      } else {
        if (fb) fb.textContent = '❌ 应用失败：' + (d.error || '未知错误');
      }
    } catch (e) {
      if (fb) fb.textContent = '❌ 请求异常：' + e;
    }
  };

  window.saveNavTuneDefault = async function saveNavTuneDefault() {
    const fb = document.getElementById('tune-feedback');
    try {
      const res = await fetch('/api/nav/config/save', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(collectTuneForm()),
      });
      const d = await res.json();
      if (d.ok) {
        fillTuneForm(d.cfg);
        if (fb) fb.textContent = `💾 已保存为默认配置：${d.path}（下次重启自动加载且保持待机不自动起步）`;
      } else {
        if (fb) fb.textContent = '❌ 保存失败：' + (d.error || '未知错误');
      }
    } catch (e) {
      if (fb) fb.textContent = '❌ 请求异常：' + e;
    }
  };

  window.resetNavTuneDefault = async function resetNavTuneDefault() {
    if (!confirm('确认恢复全部保护参数与寻迹 PID 为出厂默认并写入配置文件吗？')) return;
    const fb = document.getElementById('tune-feedback');
    try {
      const res = await fetch('/api/nav/config/reset', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ save_disk: true }),
      });
      const d = await res.json();
      if (d.ok) {
        fillTuneForm(d.cfg);
        if (fb) fb.textContent = '↩️ 已恢复出厂默认配置并同步落盘';
      } else {
        if (fb) fb.textContent = '❌ 重置失败：' + (d.error || '未知错误');
      }
    } catch (e) {
      if (fb) fb.textContent = '❌ 请求异常：' + e;
    }
  };

  // Periodically refresh live telemetry inside the modal & header pill
  setInterval(() => {
    const nav = (typeof navPanel !== 'undefined' && navPanel.nav) || (window.latest && window.latest.nav) || window._lastNavSlim || null;
    if (nav) {
      updateTuneLiveDiag(nav);
    } else {
      const modal = document.getElementById('nav-tune-modal');
      if (modal && modal.style.display !== 'none') {
        fetch('/api/nav/status?t=' + Date.now()).then((r) => r.json()).then(updateTuneLiveDiag).catch(() => {});
      }
    }
  }, 500);
})();
