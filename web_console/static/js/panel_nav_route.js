// Controls and overlays for the existing map panel.
const navPanel = {
  nav: {}, route: {}, path: [], points: [], trafficLights: [], tlSeq: null, selected: null, selecting: false, pickingPose: false, addingTL: false, tlDraft: null,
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
  navElem('route-message').textContent = [
    (r.count || 0) + ' 点', Number(r.length_m || 0).toFixed(2) + ' m',
    r.recording ? '采集中' : r.looping ? '第 ' + r.lap + ' 圈' : r.closed_loop ? '已闭环' : '',
  ].filter(Boolean).join(' · ');
}

async function syncNavDetails() {
  const n = await navFetch('/api/nav/status');
  navPanel.nav = n;
  navPanel.route = n.route;
  if (n.path_seq !== navPanel.pathSeq) {
    const full = await navFetch('/api/nav/state');
    navPanel.path = full.path;
    navPanel.pathSeq = full.path_seq;
  }
  if (n.route.seq !== navPanel.routeSeq) {
    const full = await navFetch('/api/route');
    navPanel.points = full.points;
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
    if (navElem('nav-pick-pose')) navElem('nav-pick-pose').setAttribute('aria-pressed', 'false');
    navElem('nav-select').setAttribute('aria-pressed', 'false');
  }
  canvas.classList.toggle('nav-selecting', enabled || navPanel.selecting || navPanel.pickingPose);
  if (navElem('nav-add-tl')) navElem('nav-add-tl').setAttribute('aria-pressed', String(enabled));
  navPanel.notice = enabled ? '🚦 第 1 步：点击地图标注【红绿灯停止线】位置' : '';
  renderNavPanel();
}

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
  if ((!navPanel.selecting && !navPanel.pickingPose && !navPanel.addingTL) || !start || Math.hypot(event.clientX - start[0], event.clientY - start[1]) > 5) return;
  const rect = canvas.getBoundingClientRect();
  const sx = (event.clientX - rect.left) * canvas.width / rect.width;
  const sy = (event.clientY - rect.top) * canvas.height / rect.height;
  const x = (sx - canvas.width / 2 - view.ox) / view.scale;
  const y = (canvas.height / 2 + view.oy - sy) / view.scale;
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
  if (navPanel.tlDraft) {
    dot([navPanel.tlDraft.x, navPanel.tlDraft.y], '#f59e0b', 7);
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
navElem('route-record').onclick = () => navAction('/api/route/record/start');
navElem('route-save').onclick = () => navAction('/api/route/record/stop');
navElem('route-clear').onclick = () => {
  if (confirm('清除已采集的展示路线？')) navAction('/api/route/clear');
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
    buildTuneRows();
    ['obs_enabled', 'obs_auto_resume', 'behind_enabled', 'tl_enabled', 'tl_stop_on_yellow', 'tl_draw_overlay', 'voice_enabled'].forEach((bk) => {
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
    ['obs_enabled', 'obs_auto_resume', 'behind_enabled', 'tl_enabled', 'tl_stop_on_yellow', 'tl_draw_overlay', 'voice_enabled'].forEach((bk) => {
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

  function updateTuneLiveDiag(nav) {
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
      banner.style.background = isStop ? '#fef3c7' : (nav.active ? '#dcfce7' : '#e0f2fe');
      banner.style.color = isStop ? '#92400e' : (nav.active ? '#166534' : '#075985');
      banner.style.borderColor = isStop ? '#fcd34d' : (nav.active ? '#86efac' : '#7dd3fc');
      banner.textContent = `当前状态 [${nav.state || 'IDLE'}]：${nav.msg || '待机'}`
        + (nav.stop_reason ? ` ｜ 最近停车原因：${nav.stop_reason}` : '');
    }
    const setTxt = (id, v) => { const e = document.getElementById(id); if (e) e.textContent = v; };
    setTxt('tune-live-state', nav.state || 'IDLE');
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
    const nav = (window.latest && window.latest.nav) || window._lastNavSlim || null;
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
