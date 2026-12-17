// Controls and overlays for the existing map panel.
const navPanel = {
  nav: {}, route: {}, path: [], points: [], selected: null, selecting: false, pickingPose: false,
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
  if ((!navPanel.selecting && !navPanel.pickingPose) || !start || Math.hypot(event.clientX - start[0], event.clientY - start[1]) > 5) return;
  const rect = canvas.getBoundingClientRect();
  const sx = (event.clientX - rect.left) * canvas.width / rect.width;
  const sy = (event.clientY - rect.top) * canvas.height / rect.height;
  const x = (sx - canvas.width / 2 - view.ox) / view.scale;
  const y = (canvas.height / 2 + view.oy - sy) / view.scale;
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
