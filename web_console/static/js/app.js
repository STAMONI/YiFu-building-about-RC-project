// VoxGuard Web Console — Core State, Polling, UART & Voice
const canvas = document.getElementById('mapCanvas');
const ctx = canvas.getContext('2d');
let view = { scale: 55, ox: 0, oy: 0 };
let dragging = false, lastX = 0, lastY = 0;
let mapImg = null, mapVersion = -1, keepoutImg = null, keepoutVersion = -1, laneVisImg = null, laneVisVersion = -1, latest = null, estopState = false;
let paramsInited = false, aiCfgInited = false, ttsInited = false, lastAiMsgCount = 0;
let modBusy = {}, manualAlert = '', customRules = [];

async function postJson(url, obj) {
  return fetch(url, { method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(obj) });
}

const _voxHistory = [];
let _voxHistIdx = -1;
let _lastVoxSysStatus = '';

function escapeHtml(s) {
  return String(s ?? '').replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;').replace(/'/g, '&#39;');
}

function showToast(msg, type = 'info') {
  const wrap = document.getElementById('toast-wrap');
  if (!wrap) return;
  const el = document.createElement('div');
  el.className = 'toast' + (type === 'ok' ? ' ok' : (type === 'warn' ? ' warn' : (type === 'err' ? ' err' : '')));
  el.textContent = msg;
  wrap.appendChild(el);
  setTimeout(() => { el.style.opacity = '0'; el.style.transition = 'opacity .25s'; setTimeout(() => el.remove(), 260); }, 3000);
}

let bboxAnchor = null, bboxFrameMode = false, bboxFrameReady = false, bboxLiveSourceMatches = false;
let lastBboxDiagnostic = '';

async function startVoxSystem() {
  const btn = document.getElementById('btn-vox-start');
  if (btn) { btn.disabled = true; btn.className = 'btn primary'; btn.innerHTML = '<span class="spinner"></span>启动中...'; }
  try {
    const r = await postJson('/api/system/start', {});
    const d = await r.json();
    if (!d.ok) showToast(d.message || '启动请求被拒绝', 'warn');
    else showToast('正在一键启动满血 CUDA 慢脑与快脑节点（:8080 保持在线）...', 'info');
  } catch (e) {
    showToast('一键启动请求异常', 'err');
  }
}

let alwaysListenState = true;
function toggleAlwaysListen() {
  alwaysListenState = !alwaysListenState;
  postJson('/api/voice', { text: alwaysListenState ? '__ALWAYS_ON__' : '__ALWAYS_OFF__' });
}

function sendVoice(text) { postJson('/api/voice', { text }); }
function setMode(m) { postJson('/api/control', { mode: m }); }
let driveEpoch = null, driveSeq = 0, estopRequest = false, estopGeneration = 0;

function showLog(name) {
  const m = latest && latest.modules ? latest.modules[name] : null;
  document.getElementById('log-title').textContent = (m ? m.label : name) + ' — 最近日志';
  const lines = (m && m.recent_logs && m.recent_logs.length) ? m.recent_logs.join('\n') : '(暂无日志输出)';
  document.getElementById('log-body').textContent = (m && m.error_msg ? ('[诊断] ' + m.error_msg + '\n\n') : '') + lines;
  stopDrive();
  document.getElementById('log-modal').style.display = 'flex';
}

async function uartSwitchPort(forcePort) {
  const port = forcePort || document.getElementById('uart-port-sel').value;
  const baud = parseInt(document.getElementById('uart-baud-sel').value || '115200', 10);
  const r = await postJson('/api/uart/port', { port, baud });
  const d = await r.json();
  if (!d.ok && d.error) manualAlert = '切换 Type-C/串口失败：' + d.error;
}
function buildV2Hex(st, fl, vx, steer) {
  const toI16 = v => { const n = Math.max(-32768, Math.min(32767, parseInt(v||0,10))); const u = n < 0 ? 65536 + n : n; return [(u >> 8) & 0xFF, u & 0xFF]; };
  const [vxH, vxL] = toI16(vx);
  const [sH, sL] = toI16(steer);
  const body = [0x7B, st & 0xFF, fl & 0xFF, vxH, vxL, 0, 0, sH, sL];
  let bcc = 0; for (const b of body) bcc ^= b;
  const full = [...body, bcc, 0x7D];
  return full.map(x => x.toString(16).toUpperCase().padStart(2, '0')).join(' ');
}
function updateUartPreview() {
  const st = parseInt(document.getElementById('ub-state').value, 10);
  const fl = parseInt(document.getElementById('ub-flags').value, 10);
  const vx = parseInt(document.getElementById('ub-vx').value || '0', 10);
  const steer = parseInt(document.getElementById('ub-steer').value || '0', 10);
  const hex = buildV2Hex(st, fl, vx, steer);
  const el = document.getElementById('ub-preview');
  if (el) el.textContent = hex;
  return { st, fl, vx, steer, hex };
}
async function uartSendStructured() {
  const { st, fl, vx, steer } = updateUartPreview();
  const vxC = Math.max(-300, Math.min(300, vx));
  const stC = Math.max(-1500, Math.min(1500, steer));
  const r = await sendDriveFrame({state: st, flags: fl, vx: vxC, vy: 0, steer: stC});
  const d = await r.json();
  if (!d.ok && d.error) manualAlert = 'UART 发送失败：' + d.error;
}
async function uartQuick(st, fl, vx, steer) {
  document.getElementById('ub-state').value = String(st);
  document.getElementById('ub-flags').value = String(fl);
  document.getElementById('ub-vx').value = String(vx);
  document.getElementById('ub-steer').value = String(steer);
  await uartSendStructured();
}
async function uartSendChassis() {
  const r = await postJson('/api/uart/send', { mode: 'chassis', lin: 150, ang: -50, flags: 1 });
  const d = await r.json();
  if (!d.ok && d.error) manualAlert = 'UART 发送失败：' + d.error;
}
async function uartSendBurst() {
  const r = await postJson('/api/uart/send', { mode: 'burst', count: 5 });
  const d = await r.json();
  if (!d.ok && d.error) manualAlert = 'UART 环回测试失败：' + d.error;
}
async function uartSendCustom() {
  const mode = document.getElementById('uart-send-mode').value;
  const inp = document.getElementById('uart-send-inp');
  const data = inp.value.trim();
  if (!data) return;
  const r = await postJson('/api/uart/send', { mode, data });
  const d = await r.json();
  if (!d.ok && d.error) manualAlert = 'UART 发送失败：' + d.error;
  else inp.value = '';
}
async function uartStopSending() {
  await postJson('/api/uart/periodic', { action: 'stop' });
}
async function uartPeriodic() {
  const um = (latest && latest.uart_mon) || {};
  if (um.periodic) { await postJson('/api/uart/periodic', {action:'stop'}); return; }
  const v = document.getElementById('uart-send-inp').value.trim() || (document.getElementById('ub-preview') ? document.getElementById('ub-preview').textContent.trim() : '7B 00 03 00 00 00 00 00 00 78 7D');
  await postJson('/api/uart/periodic', {action:'start', data: v, interval: 0.1});
}
async function uartClear() {
  await postJson('/api/uart/clear', {});
}
async function toggleSubVision(subName) {
  const mods = (latest && latest.modules) || {};
  const m = mods[subName] || {};
  const action = m.running ? 'stop' : 'start';
  const res = await postJson('/api/modules', { module: subName, action });
  const d = await res.json();
  if (!d.ok && d.error) manualAlert = '切换摄像头失败：' + d.error;
}
async function toggleCsiFlip() {
  const nextFlip = (window._csiFlip === 2) ? 0 : 2;
  await fetch('/api/csi/config', { method:'POST', headers:{'Content-Type':'application/json'}, body: JSON.stringify({flip_method: nextFlip}) });
}
async function reconnectCsi() {
  await fetch('/api/csi/config', { method:'POST', headers:{'Content-Type':'application/json'}, body: JSON.stringify({reconnect: true}) });
  const img = document.getElementById('csi-img');
  if (img) img.src = '/video_feed_csi?t=' + Date.now();
}
async function saveCurrentMap() {
  const autoFitEl = document.getElementById('chk-auto-cad-fit');
  const autoFit = !autoFitEl || autoFitEl.checked;
  const res = await postJson('/api/map/save', { stop_slam: false });
  const d = await res.json();
  if (d.ok && d.saved) {
    if (autoFit && d.fit_url) {
      window.location.href = d.fit_url;
      return;
    }
    alert(`地图已保存！\n名称：${d.map_id || d.name}\n尺寸：${d.size} (${d.size_m || ''})\n有效栅格：占据 ${d.occupied_cells ?? '-'} / 空闲 ${d.free_cells ?? '-'}`);
    refreshMapLibrary();
  } else {
    alert('保存地图失败：' + (d.error || '未知错误'));
  }
}
async function finishMappingAndFitCad() {
  const btn = document.getElementById('btn-finish-cad-fit');
  if (btn) { btn.disabled = true; btn.textContent = '⏳ 正在校验存图并停止建图...'; }
  try {
    const res = await postJson('/api/map/save', { stop_slam: true });
    const d = await res.json();
    if (d.ok && d.saved && d.fit_url) {
      window.location.href = d.fit_url;
      return;
    }
    alert('未能结束建图（建图已保持运行）：' + (d.error || '地图保存失败'));
  } catch (e) {
    alert('请求异常（建图未中断）：' + e);
  } finally {
    if (btn) { btn.disabled = false; btn.textContent = '🏁 结束建图并拟合 CAD'; }
  }
}
function toggleMapLibrary() {
  const el = document.getElementById('map-library-panel');
  if (!el) return;
  const open = (el.style.display === 'none' || !el.style.display);
  el.style.display = open ? 'block' : 'none';
  if (open) refreshMapLibrary();
}
async function refreshMapLibrary() {
  const listEl = document.getElementById('map-lib-list');
  const cntEl = document.getElementById('map-lib-count');
  if (!listEl) return;
  listEl.innerHTML = '<div style="font-size:12px;color:#64748b;">正在加载地图列表...</div>';
  try {
    const res = await fetch('/api/maps?t=' + Date.now());
    const d = await res.json();
    const maps = d.maps || [];
    if (cntEl) cntEl.textContent = `共 ${maps.length} 张`;
    if (!maps.length) {
      listEl.innerHTML = '<div style="font-size:12px;color:#64748b;">暂无已保存地图。请先点击“保存当前地图”或从本地导入 .pgm + .yaml。</div>';
      return;
    }
    listEl.innerHTML = maps.map(m => {
      const isAct = (d.active_map && d.active_map === m.name);
      const badge = isAct ? '<span style="background:#dcfce7;color:#15803d;font-size:11px;padding:1px 6px;border-radius:999px;font-weight:600;">当前定位中</span>' : '';
      const dims = (m.width && m.height) ? `${m.width}×${m.height}` : '--';
      const reso = m.resolution ? `${m.resolution}m/px` : '--';
      const prevUrl = `/api/maps/preview?name=${encodeURIComponent(m.name)}&t=${Date.now()}`;
      const safeName = escapeHtml(m.name);
      const jsName = escapeHtml(JSON.stringify(m.name));
      return `<div style="background:#ffffff;border:1px solid ${isAct ? '#16a34a' : '#e2e8f0'};border-radius:10px;padding:10px;display:flex;flex-direction:column;gap:8px;">
        <div style="display:flex;align-items:center;justify-content:space-between;gap:6px;">
          <b style="font-size:12.5px;color:#0f172a;word-break:break-all;">${safeName}</b>${badge}
        </div>
        <div onclick="openMapPreview(${jsName})" style="cursor:pointer;height:130px;background:#f1f5f9;border:1px solid #e2e8f0;border-radius:6px;display:flex;align-items:center;justify-content:center;overflow:hidden;">
          <img src="${prevUrl}" alt="${safeName}" style="max-width:100%;max-height:100%;object-fit:contain;image-rendering:pixelated;" />
        </div>
        <div style="font-size:11.5px;color:#64748b;display:flex;justify-content:space-between;">
          <span>${escapeHtml(dims)} · ${escapeHtml(reso)} · ${escapeHtml(m.size_kb)}KB</span>
          <span>${escapeHtml((m.mtime || '').slice(5,16))}</span>
        </div>
        <div style="display:flex;gap:6px;flex-wrap:wrap;">
          <button class="btn" style="flex:1;padding:4px 8px;font-size:11.5px;" onclick="openMapPreview(${jsName})">查看大图</button>
          <button class="btn primary" style="flex:1.4;padding:4px 8px;font-size:11.5px;" onclick="loadSavedMap(${jsName})">导入并定位</button>
          <button class="btn" style="padding:4px 8px;font-size:11.5px;color:#dc2626;border-color:#fecaca;" onclick="deleteSavedMap(${jsName})">删</button>
        </div>
      </div>`;
    }).join('');
  } catch (e) {
    listEl.innerHTML = '<div style="font-size:12px;color:#dc2626;">加载地图列表失败：' + escapeHtml(e) + '</div>';
  }
}
function openMapPreview(name) {
  const modal = document.getElementById('map-preview-modal');
  const title = document.getElementById('map-preview-title');
  const img = document.getElementById('map-preview-img');
  const btn = document.getElementById('map-preview-load-btn');
  if (!modal) return;
  title.textContent = '地图预览：' + name;
  img.src = `/api/maps/preview?name=${encodeURIComponent(name)}&t=${Date.now()}`;
  btn.onclick = () => { modal.style.display = 'none'; loadSavedMap(name); };
  stopDrive();
  modal.style.display = 'flex';
}
async function loadSavedMap(name) {
  if (!confirm(`确认导入地图「${name}」并切换为 AMCL 实时 2D 雷达定位吗？\n（会停止当前建图并加载此地图）`)) return;
  const res = await postJson('/api/map/load', { name });
  const d = await res.json();
  if (d.ok) {
    alert(`已导入地图「${d.name}」并启动 AMCL 实时定位！\n约 5 秒后请轻推小车移动 0.3m 让粒子收敛。`);
    refreshMapLibrary();
  } else {
    alert('导入地图失败：' + (d.error || '未知错误'));
  }
}
async function deleteSavedMap(name) {
  if (!confirm(`确认永久删除地图「${name}」(.yaml + .pgm) 吗？`)) return;
  const res = await postJson('/api/map/delete', { name });
  const d = await res.json();
  if (d.ok) {
    refreshMapLibrary();
  } else {
    alert('删除失败：' + (d.error || '未知错误'));
  }
}
async function handleMapFileSelect(input) {
  const files = Array.from(input.files || []);
  input.value = '';
  const st = document.getElementById('map-upload-status');
  const yamlFile = files.find(f => /\.ya?ml$/i.test(f.name));
  const pgmFile = files.find(f => /\.pgm$/i.test(f.name));
  if (!yamlFile || !pgmFile) {
    alert('请按住 Command/Ctrl 同时选中一对 .pgm 和 .yaml 文件！');
    return;
  }
  const mapName = yamlFile.name.replace(/\.ya?ml$/i, '');
  if (st) { st.style.display = 'block'; st.textContent = `正在上传地图「${mapName}」...`; }
  try {
    const yamlText = await yamlFile.text();
    const pgmB64 = await new Promise((resolve, reject) => {
      const r = new FileReader();
      r.onload = () => resolve(r.result);
      r.onerror = reject;
      r.readAsDataURL(pgmFile);
    });
    const autoLoad = confirm(`地图「${mapName}」准备上传。\n点「确定」：上传后立即导入并开启 AMCL 定位；\n点「取消」：仅保存到地图库。`);
    const res = await postJson('/api/map/upload', { name: mapName, yaml_text: yamlText, pgm_b64: pgmB64, auto_load: autoLoad });
    const d = await res.json();
    if (d.ok) {
      if (st) st.textContent = autoLoad ? `✅ 已上传并启动「${d.name}」实时定位！` : `✅ 已导入地图库：${d.name}`;
      refreshMapLibrary();
    } else {
      if (st) st.textContent = '❌ 上传失败：' + (d.error || '未知错误');
    }
  } catch (e) {
    if (st) st.textContent = '❌ 上传异常：' + e;
  }
}
function opLog(msg, pct = null, state = 'busy') {
  const st = document.getElementById('op-status-text');
  const dot = document.getElementById('op-dot');
  const fill = document.getElementById('op-prog-fill');
  const pctEl = document.getElementById('op-prog-pct');
  const box = document.getElementById('op-cout-box');
  if (st) st.textContent = msg;
  if (dot) dot.style.background = state === 'ok' ? '#16a34a' : (state === 'err' ? '#dc2626' : '#f59e0b');
  if (pct !== null && fill && pctEl) {
    const p = Math.max(0, Math.min(100, Math.round(pct)));
    fill.style.width = p + '%';
    fill.style.background = state === 'ok' ? '#16a34a' : (state === 'err' ? '#dc2626' : '#2563eb');
    pctEl.textContent = p + '%';
  }
  if (box) {
    const now = new Date();
    const ts = now.toTimeString().slice(0, 8);
    const row = document.createElement('div');
    row.style.color = state === 'err' ? '#b91c1c' : (state === 'ok' ? '#047857' : '#334155');
    row.textContent = `[${ts}] ${msg}`;
    box.appendChild(row);
    while (box.children.length > 20) box.removeChild(box.firstChild);
    box.scrollTop = box.scrollHeight;
  }
}
function opStart(msg, pct = 15) { opLog(msg, pct, 'busy'); }

async function oneClickEkfSlam() {
  const btn = document.getElementById('btn-ekf-slam');
  if (btn) { btn.disabled = true; btn.textContent = '⏳ 正在启动 EKF 建图...'; }
  opStart('▶ 步骤 1/3：切换建图模式为 EKF 融合（LD06 0.26~3.8m + IMU）...', 20);
  try {
    await setSlamMode('ekf_fusion');
    opLog('▶ 步骤 2/3：拉起 EKF 融合建图节点（rf2o + EKF + slam_toolbox）...', 55, 'busy');
    const res = await postJson('/api/modules', { module: 'slam', action: 'start' });
    const d = await res.json();
    if (!d.ok && d.error) {
      manualAlert = '启动 EKF 融合建图失败：' + d.error;
      opLog('✖ 启动 EKF 融合建图失败：' + d.error, 0, 'err');
      showToast('启动失败：' + d.error, 'err');
    } else if (d.already_running) {
      opLog('✅ EKF 融合建图已在运行中（如需清空旧图请点「🔄 重新建图」）', 100, 'ok');
      showToast('EKF 融合建图已在运行中', 'ok');
    } else {
      window._opWaitMap = true;
      opLog('✓ 步骤 3/3：节点已启动，等待雷达 10Hz 与首帧地图回传...', 75, 'busy');
      showToast('EKF 融合建图已启动，等待首帧出图...', 'ok');
    }
  } catch (e) {
    opLog('✖ 启动请求异常：' + e, 0, 'err');
    showToast('启动请求异常', 'err');
  } finally {
    if (btn) { btn.disabled = false; btn.textContent = '一键开启 EKF 融合扫描建图'; }
  }
}

async function stopSlamWithFeedback() {
  const btn = document.getElementById('btn-stop-slam');
  if (btn) { btn.disabled = true; btn.textContent = '⏳ 停止中...'; }
  opStart('⏹ 正在停止建图 / 定位节点...', 35);
  try {
    await toggleMod('slam', false);
    window._opWaitMap = false;
    opLog('✅ 已停止全部建图与定位节点', 100, 'ok');
    showToast('已停止建图', 'warn');
  } catch (e) {
    opLog('✖ 停止失败：' + e, 0, 'err');
  } finally {
    if (btn) { btn.disabled = false; btn.textContent = '停止建图'; }
  }
}
async function setSlamMode(mode) {
  modBusy['slam'] = Date.now() + 3000;
  manualAlert = '';
  const sn = document.getElementById('sm-normal'); if (sn) sn.className = 'sub-pill' + (mode === 'normal' ? ' active' : '');
  const sf = document.getElementById('sm-rgbd_fusion'); if (sf) sf.className = 'sub-pill' + (mode === 'rgbd_fusion' ? ' active' : '');
  const smEkf = document.getElementById('sm-ekf_fusion'); if (smEkf) smEkf.className = 'sub-pill' + (mode === 'ekf_fusion' ? ' active' : '');
  const res = await postJson('/api/modules', { module: 'slam', action: 'set_mode', mode });
  const data = await res.json();
  if (!data.ok && data.error) manualAlert = '切换建图模式失败：' + data.error;
}

async function toggleMod(name, enable) {
  modBusy[name] = Date.now() + 2200;
  manualAlert = '';
  const res = await postJson('/api/modules', { module: name, action: enable ? 'start' : 'stop' });
  const data = await res.json();
  if (!data.ok && data.error) {
    manualAlert = `启动失败：${data.error}`;
    delete modBusy[name];
    const sw = document.getElementById('sw-' + name);
    if (sw) sw.checked = false;
  }
}

function pushParams(save) {
  const payload = {
    roi_top_ratio: parseFloat(document.getElementById('p-roi').value),
    mask_thresh: parseFloat(document.getElementById('p-thr').value),
    kp: parseFloat(document.getElementById('p-kp').value),
    base_speed: parseFloat(document.getElementById('p-spd').value),
    stop_dist_m: parseFloat(document.getElementById('p-stp').value) / 100.0,
    yolo_conf: parseFloat(document.getElementById('p-yc').value),
    save: !!save,
  };
  document.getElementById('lv-roi').textContent = payload.roi_top_ratio.toFixed(2);
  document.getElementById('lv-thr').textContent = payload.mask_thresh.toFixed(2);
  document.getElementById('lv-kp').textContent = payload.kp.toFixed(1);
  document.getElementById('lv-spd').textContent = payload.base_speed.toFixed(2);
  document.getElementById('lv-stp').textContent = Math.round(payload.stop_dist_m * 100);
  document.getElementById('lv-yc').textContent = payload.yolo_conf.toFixed(2);
  postJson('/api/params', payload).then(() => {
    if (save) {
      const el = document.getElementById('save-msg');
      el.textContent = '✓ 已保存到 config/runtime_params.json';
      setTimeout(() => { el.textContent = ''; }, 2500);
    }
  });
}

function pushTtsCfg() {
  const payload = {
    voice: document.getElementById('tts-voice').value,
    volume: parseInt(document.getElementById('tts-vol').value, 10),
    rate: parseInt(document.getElementById('tts-rate').value, 10),
    enabled: document.getElementById('tts-en').checked,
  };
  document.getElementById('lv-tvol').textContent = payload.volume + '%';
  document.getElementById('lv-trate').textContent = (payload.rate >= 0 ? '+' : '') + payload.rate + '%';
  postJson('/api/tts/config', payload);
}

function toggleAiCfg() {
  const el = document.getElementById('ai-cfg');
  el.style.display = (el.style.display === 'grid') ? 'none' : 'grid';
}
async function saveAiCfg() {
  await postJson('/api/ai/config', {
    cloud_base_url: document.getElementById('ai-url').value.trim(),
    cloud_api_key: document.getElementById('ai-key').value.trim(),
    cloud_model: document.getElementById('ai-cmodel').value.trim(),
    ollama_model: document.getElementById('ai-omodel').value.trim(),
  });
  document.getElementById('ai-cfg').style.display = 'none';
}
function appendAiMsg(role, text) {
  const box = document.getElementById('ai-log');
  const div = document.createElement('div');
  div.className = 'ai-msg ' + role;
  div.textContent = text;
  box.appendChild(div);
  box.scrollTop = box.scrollHeight;
}
async function askAi(preset) {
  const inp = document.getElementById('ai-input');
  const text = (preset !== undefined ? preset : inp.value).trim();
  if (!text) return;
  if (preset === undefined) inp.value = '';
  try {
    await postJson('/api/ai/chat', { text });
  } catch (e) { appendAiMsg('s', '请求失败，请检查服务状态。'); }
}

async function loadCustomRules() {
  try {
    const d = await (await fetch('/api/voice/rules', { cache: 'no-store' })).json();
    customRules = d.rules || [];
    renderCustomRules();
    // --- Hardware Device Management Bar & SLAM Exclusive Mode Sync ---
    const devs = vg.devices || {};
    if (window.syncDeviceSwitches) window.syncDeviceSwitches(devs);
    if (window.syncMultiCamFeeds) window.syncMultiCamFeeds(vg.camera_feeds || {}, vg.slow_brain_image_topic || '');
    [['csi','/csi_camera/image_raw'],['depth','RGB + Depth'], ['lidar','/scan'], ['voice','CI1302 + ASR/TTS']].forEach(([k, sub]) => {
      if (window['_devBusy_' + k]) return;
      const info = devs[k] || {};
      const run = !!info.running;
      const card = document.getElementById('dev-card-' + k);
      const desc = document.getElementById('dev-desc-' + k);
      const sw = document.getElementById('dev-sw-' + k);
      if (card) card.className = 'mod-card' + (run ? ' on' : '');
      if (desc) {
        const extra = (k === 'lidar' && info.online) ? ` · ${Number(info.hz || 0).toFixed(1)} Hz` : '';
        desc.textContent = `${sub} · ${run ? '已启动' : '未启动'}${extra}`;
      }
      if (sw) { sw.disabled = false; sw.checked = run; }
    });
    const sm = vg.slam_mode || 'off';
    const smBadge = document.getElementById('slam-mode-badge');
    if (smBadge) {
      smBadge.textContent = sm === 'standard' ? '建图: 普通 SLAM' : (sm === 'ekf' ? '建图: EKF 多传感' : '建图: 已停止');
      smBadge.className = 'badge' + (sm === 'off' ? '' : ' ok');
    }
    const bStd = document.getElementById('btn-slam-std'), bEkf = document.getElementById('btn-slam-ekf');
    if (bStd) bStd.className = 'btn' + (sm === 'standard' ? ' active' : '');
    if (bEkf) bEkf.className = 'btn' + (sm === 'ekf' ? ' active' : '');
    const recMod = (latest.modules && latest.modules.bag_record) || {};
    const recBadge = document.getElementById('rec-status-badge');
    if (recBadge) {
      recBadge.textContent = recMod.running ? '录制中' : '未录制';
      recBadge.className = 'badge' + (recMod.running ? ' ok' : '');
    }
    const recPids = document.getElementById('rec-pids');
    if (recPids) recPids.textContent = recMod.running ? ('PID: ' + (recMod.pids || []).join(',')) : 'PID: --';
  } catch (e) {}
}
function renderCustomRules() {
  const box = document.getElementById('cv-list');
  if (!box) return;
  box.innerHTML = '';
  customRules.forEach((r, idx) => {
    const row = document.createElement('div');
    row.className = 'cv-item';
    row.innerHTML = `<span><b>${escapeHtml(r.name)}</b> <span class="mono">[${escapeHtml(r.trigger_hex)}]</span> → ${escapeHtml(r.action)} · ${escapeHtml(r.reply_label || '无')}</span>`
      + `<span style="display:flex;gap:4px;"><button class="log-btn" onclick="runCustomRule(${idx})">测试</button><button class="log-btn" onclick="delCustomRule(${idx})">删</button></span>`;
    box.appendChild(row);
  });
}
async function addCustomRule() {
  const name = document.getElementById('cv-name').value.trim() || '自定义规则';
  const trigger_hex = document.getElementById('cv-tx').value.trim().toUpperCase();
  const action = document.getElementById('cv-act').value;
  const [reply_hex, reply_label] = document.getElementById('cv-reply').value.split('|');
  customRules.push({ id: 'r' + Date.now(), name, trigger_hex, action, reply_hex, reply_label });
  await postJson('/api/voice/rules', { rules: customRules });
  document.getElementById('cv-name').value = '';
  renderCustomRules();
}
async function delCustomRule(idx) {
  customRules.splice(idx, 1);
  await postJson('/api/voice/rules', { rules: customRules });
  renderCustomRules();
}
function runCustomRule(idx) { if (customRules[idx]) postJson('/api/voice', { text: customRules[idx] }); }

const _heldKeys = new Set();
let _drvKeepAliveTimer = null;

async function poll() {
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), 6000);
  const generation = estopGeneration;
  try {
    const response = await fetch('/api/status', {cache: 'no-store', signal: controller.signal});
    if (!response.ok) throw new Error('状态请求失败');
    const nextStatus = await response.json();
    if (latest && (Date.now() - (window._lastSseTs || 0)) < 1500) {
      if (latest.pose) nextStatus.pose = latest.pose;
      if (latest.scan) nextStatus.scan = latest.scan;
      if (latest.rates && nextStatus.rates) nextStatus.rates.scan_hz = latest.rates.scan_hz;
    }
    latest = nextStatus;
    const r = latest.rates || {}, au = latest.autonomy || {}, li = latest.lane_info || {}, det = latest.detections || {}, vo = latest.voice || {};
    const vg = latest.voxguard || {};
    if (!estopRequest && generation === estopGeneration) {
      if (driveEpoch && driveEpoch !== vg.drive_epoch) clearDriveKeys();
      driveEpoch = vg.drive_epoch || null;
      estopState = !!(au.estop || vg.estop_latched);
      if (estopState && _heldKeys.size) stopDrive();
      syncEstopUI();
    }

    if (!paramsInited && latest.params) {
      paramsInited = true;
      const p = latest.params;
      document.getElementById('p-roi').value = p.roi_top_ratio; document.getElementById('lv-roi').textContent = p.roi_top_ratio.toFixed(2);
      document.getElementById('p-thr').value = p.mask_thresh; document.getElementById('lv-thr').textContent = p.mask_thresh.toFixed(2);
      document.getElementById('p-kp').value = p.kp; document.getElementById('lv-kp').textContent = p.kp.toFixed(1);
      document.getElementById('p-spd').value = p.base_speed; document.getElementById('lv-spd').textContent = p.base_speed.toFixed(2);
      document.getElementById('p-stp').value = Math.round(p.stop_dist_m * 100); document.getElementById('lv-stp').textContent = Math.round(p.stop_dist_m * 100);
      document.getElementById('p-yc').value = p.yolo_conf; document.getElementById('lv-yc').textContent = p.yolo_conf.toFixed(2);
    }
    if (!ttsInited && latest.tts_config) {
      ttsInited = true;
      const tc = latest.tts_config;
      document.getElementById('tts-voice').value = tc.voice || 'zh-CN-XiaoxiaoNeural';
      document.getElementById('tts-vol').value = tc.volume ?? 45; document.getElementById('lv-tvol').textContent = (tc.volume ?? 45) + '%';
      document.getElementById('tts-rate').value = tc.rate ?? 10; document.getElementById('lv-trate').textContent = ((tc.rate ?? 10) >= 0 ? '+' : '') + (tc.rate ?? 10) + '%';
      document.getElementById('tts-en').checked = tc.enabled !== false;
    }

    const bScan = document.getElementById('b-scan');
    bScan.textContent = `LiDAR: ${r.scan_hz || 0} Hz`; bScan.className = 'badge' + (r.scan_hz > 0 ? ' ok' : '');
    const bMap = document.getElementById('b-map');
    bMap.textContent = latest.map.available ? `Map: ${latest.map.width}×${latest.map.height}` : 'Map: 等待';
    bMap.className = 'badge' + (latest.map.available ? ' ok' : '');
    const bFront = document.getElementById('b-front');
    bFront.textContent = au.front_min_cm != null ? `前方: ${au.front_min_cm} cm` : '前方: --';
    bFront.className = 'badge' + (au.lidar_brake ? ' danger' : (au.front_min_cm != null ? ' ok' : ''));
    const bLane = document.getElementById('b-lane');
    bLane.textContent = `视觉: ${li.fps || 0} / ${det.yolo_fps || 0} FPS`;
    bLane.className = 'badge' + (latest.lane_fresh ? ' ok' : '');

    if (latest.modules) {
      const nowMs = Date.now();
      for (const [k, m] of Object.entries(latest.modules)) {
        const card = document.getElementById('mc-' + k);
        const sw = document.getElementById('sw-' + k);
        const desc = document.getElementById('md-' + k);
        const cls = m.health === 'error' ? ' err' : (m.health === 'warn' ? ' warn' : (m.running ? ' on' : ''));
        if (card) card.className = 'mod-card' + cls;
        if (sw && !(modBusy[k] && nowMs < modBusy[k]) && !(modBusy['all'] && nowMs < modBusy['all'])) sw.checked = !!m.running;
        if (k === 'slam' && m.mode && !(modBusy['slam'] && nowMs < modBusy['slam'])) {
          const sn = document.getElementById('sm-normal');
          const sf = document.getElementById('sm-rgbd_fusion');
          if (sn) sn.className = 'sub-pill' + (m.mode === 'normal' ? ' active' : '');
          if (sf) sf.className = 'sub-pill' + (m.mode === 'rgbd_fusion' ? ' active' : '');
        }
        if (desc) {
          if (m.error_msg) {
            desc.className = m.health === 'error' ? 'mod-err' : 'mod-warn';
            desc.textContent = (m.health === 'error' ? '✖ ' : '⚠ ') + m.error_msg;
          } else {
            desc.className = 'mod-desc';
            desc.textContent = m.running ? ('运行中 · PID ' + (m.pids || []).join(',')) : m.desc;
          }
          desc.title = m.error_msg || m.desc;
        }
      }
      const errs = Object.values(latest.modules).filter(m => m.health === 'error' && m.error_msg).map(m => `${m.label}: ${m.error_msg}`);
      if (manualAlert && !errs.some(e => e.includes(manualAlert))) errs.unshift(manualAlert);
      const ab = document.getElementById('alert-banner');
      if (ab) { ab.style.display = errs.length ? 'block' : 'none'; ab.textContent = '⚠ 故障诊断：' + errs.join('  |  '); }
    }

    if (latest.chat_seq !== undefined && latest.chat_seq !== lastAiMsgCount) {
      lastAiMsgCount = latest.chat_seq;
      const box = document.getElementById('ai-log');
      if (box) {
        box.innerHTML = '';
        const list = latest.chat_feed || [];
        if (list.length === 0) {
          appendAiMsg('s', '暂无交互记录，喊“小创小创”或输入问题即可实时显示。');
        } else {
          for (const m of list) {
            const div = document.createElement('div');
            div.className = 'ai-msg ' + (m.role === 'user' ? 'u' : (m.role === 'assistant' ? 'a' : 's'));
            if (m.role === 'system') {
              div.textContent = `[${m.time}] ${m.source} ${m.content}`;
            } else {
              const meta = document.createElement('span');
              meta.className = 'ai-meta';
              meta.textContent = `${m.source} · ${m.time}`;
              const body = document.createElement('span');
              body.textContent = m.content;
              div.appendChild(meta);
              div.appendChild(body);
            }
            box.appendChild(div);
          }
          box.scrollTop = box.scrollHeight;
        }
      }
    }
    if (latest.ai_status) {
      const ai = latest.ai_status;
      const b = document.getElementById('ai-mode-badge');
      if (b) {
        if (ai.active_mode === 'CLOUD') { b.textContent = '☁ 云端 (DeepSeek)'; b.className = 'badge ok'; }
        else if (ai.active_mode === 'LOCAL_OLLAMA') { b.textContent = '⚡ 离线 Ollama'; b.className = 'badge warn'; }
        else { b.textContent = '🛡 离线本地兜底'; b.className = 'badge'; }
      }
      if (!aiCfgInited && ai.config) {
        aiCfgInited = true;
        document.getElementById('ai-url').value = ai.config.cloud_base_url || '';
        document.getElementById('ai-key').placeholder = ai.config.has_api_key ? ('已配置: ' + ai.config.cloud_api_key_masked) : '填入云端 API Key';
        document.getElementById('ai-cmodel').value = ai.config.cloud_model || '';
        document.getElementById('ai-omodel').value = ai.config.ollama_model || '';
      }
    }

    const st = au.fsm_state || 'MANUAL';
    const bFsm = document.getElementById('b-fsm');
    bFsm.textContent = `FSM: ${st}`;
    bFsm.className = 'badge ' + (st === 'CRUISE' ? 'ok' : (st === 'E_STOP' || st === 'EMERGENCY_BRAKE' ? 'danger' : 'warn'));
    ['MANUAL','CRUISE','WAIT_LIGHT','OBSTACLE_AVOID','EMERGENCY_BRAKE','E_STOP'].forEach(id => {
      const el = document.getElementById('fsm-' + id);
      if (el) el.className = 'fsm-node' + (st === id ? (' on-' + id) : '');
    });
    document.getElementById('v-reason').textContent = `决策原因：${au.reason || '--'}`;
    document.getElementById('v-uart').textContent = `TX: ${au.uart_hex || '--'}`;
    document.getElementById('uart-mode').textContent = `UART: ${au.uart_mode || 'MOCK'}`;
    
    if (vo.always_listen !== undefined) {
      alwaysListenState = !!vo.always_listen;
      const ba = document.getElementById('btn-always');
      if (ba) {
        ba.textContent = alwaysListenState ? '🎙 免唤醒实时: 开' : '🎙 免唤醒实时: 关';
        ba.className = 'chip' + (alwaysListenState ? ' ctl' : '');
      }
    }

    document.getElementById('v-voice').textContent = vo.last_cmd || '语音待命';
    document.getElementById('v-voice-hex').textContent = vo.last_hex || '--';
    document.getElementById('mic-fill').style.width = Math.min(100, vo.mic_level || 0) + '%';


    renderServoSweepUI();
    document.getElementById('btn-manual').className = 'btn' + (au.mode === 'MANUAL' ? ' active' : '');
    document.getElementById('btn-auto').className = 'btn' + (au.mode === 'AUTO' ? ' active' : '');

    document.getElementById('v-cmd').textContent = `${(au.linear_m_s||0).toFixed(2)} / ${(au.angular_rad_s||0).toFixed(2)}`;
    document.getElementById('v-pose').textContent = latest.pose.available ? `(${latest.pose.x.toFixed(2)}, ${latest.pose.y.toFixed(2)})` : '--';
    const deg = latest.pose.available ? (latest.pose.yaw * 180 / Math.PI) : 0;
    const yEl = document.getElementById('v-yaw');
    if (yEl) yEl.textContent = latest.pose.available ? `${deg.toFixed(1)}°` : '--';
    document.getElementById('v-off').textContent = li.offset_px !== undefined ? `${li.offset_px} px` : '--';
    document.getElementById('d-front').textContent = au.front_min_cm != null ? `${au.front_min_cm} cm` : '-- cm';
    document.getElementById('d-stop').textContent = `${Math.round((au.stop_dist_cm || 25))} cm`;
    document.getElementById('v-yolo').textContent = `${(det.items||[]).length} 个` + (det.closest_obstacle_cm != null ? ` (${det.closest_obstacle_cm}cm)` : '');
    document.getElementById('v-vid-fps').textContent = `Lane ${li.fps || 0} · YOLO ${det.yolo_fps || 0} FPS` + (det.depth_fused ? ' · 真实深度' : '');
    document.getElementById('v-backends').textContent = `${li.backend || '-'} + ${det.yolo_backend || '-'}`;
    const vsub = (latest.modules && latest.modules.vision && latest.modules.vision.sub) || {};
    const bCsi = document.getElementById('vc-csi');
    const bOrb = document.getElementById('vc-orbbec');
    if (bCsi) bCsi.className = 'sub-pill' + (vsub.csi ? ' active' : '');
    if (bOrb) bOrb.className = 'sub-pill' + (vsub.orbbec ? ' active' : '');
        const um = latest.uart_mon || {};
    const uBadge = document.getElementById('uart-hw-badge');
    if (uBadge) {
      if (um.open) {
        uBadge.textContent = `${um.port} @ ${um.baud}`;
        uBadge.style.background = '#dcfce7'; uBadge.style.color = '#15803d'; uBadge.style.borderColor = '#86efac';
      } else {
        uBadge.textContent = um.error || '串口未打开';
        uBadge.style.background = '#fef2f2'; uBadge.style.color = '#b91c1c'; uBadge.style.borderColor = '#fecaca';
      }
            const c6 = um.c63a || {};
      const elMV = document.getElementById('c63a-mode-v');
      if (elMV) {
        if (c6.active) {
          const imuTag = c6.imu_valid ? 'IMU✓' : 'IMU✗';
          const battTag = c6.batt_latch ? ' 欠压锁存!' : '';
          elMV.textContent = `${c6.mode || '--'} · ${(c6.voltage_v||0).toFixed(2)}V · ${imuTag}${battTag}`;
          elMV.style.color = c6.batt_latch ? '#dc2626' : '#0f172a';
          const g = c6.gyro || [0,0,0], a = c6.acc || [0,0,0], cnt = c6.counts || {};
          document.getElementById('c63a-gyro').textContent = `${g[0].toFixed(3)}, ${g[1].toFixed(3)}, ${g[2].toFixed(3)}`;
          document.getElementById('c63a-acc').textContent = `${a[0].toFixed(3)}, ${a[1].toFixed(3)}, ${a[2].toFixed(3)}`;
          document.getElementById('c63a-cnts').textContent = `IMU:${cnt.imu||0} · 状态:${cnt.status||0} · 旧:${cnt.legacy||0}`;
        } else {
          elMV.textContent = '等待底盘数据...';
        }
      }
      const pSel = document.getElementById('uart-port-sel');
      if (pSel && Array.isArray(um.ports)) {
        const key = um.ports.map(x => x.port).join('|') + '@' + um.port;
        if (window._uartPortsKey !== key) {
          window._uartPortsKey = key;
          pSel.innerHTML = um.ports.map(x => `<option value="${escapeHtml(x.port)}" ${x.port===um.port?'selected':''}>${escapeHtml(x.label)}</option>`).join('');
        }
      }
      document.getElementById('uart-tx-cnt').textContent = um.tx_count || 0;
      const pb = document.getElementById('uart-per-btn'); if (pb) pb.textContent = um.periodic ? `停止定时发送 (已发${um.periodic.sent})` : '定时发送(100ms)';
      document.getElementById('uart-rx-cnt').textContent = um.rx_count || 0;
      if (um.seq !== window._uartSeq) {
        window._uartSeq = um.seq;
        const box = document.getElementById('uart-log-box');
        const logs = um.logs || [];
        if (!logs.length) {
          box.innerHTML = '<div style="color:var(--muted);padding:10px 0;text-align:center;">暂无收发记录，点击上方按钮发送测试帧</div>';
        } else {
          box.innerHTML = logs.map(r => {
            const cls = r.dir === 'TX' ? 'tx' : 'rx';
            return `<div class="uart-row ${cls}"><span class="uart-dir">${escapeHtml(r.dir)}</span><span style="color:#64748b;font-size:11px;">${escapeHtml(r.ts)}</span><span class="uart-hex">${escapeHtml(r.hex)}</span><span class="uart-note">${escapeHtml(r.note || '')}</span></div>`;
          }).join('');
          box.scrollTop = box.scrollHeight;
        }
      }
    }
    const csi = latest.csi || {};
    const csiBadge = document.getElementById('csi-badge');
    if (csiBadge) {
      if (csi.connected) {
        csiBadge.textContent = '在线';
        csiBadge.style.background = '#dcfce7'; csiBadge.style.color = '#15803d'; csiBadge.style.borderColor = '#86efac';
      } else {
        csiBadge.textContent = '未连接';
        csiBadge.style.background = '#fef2f2'; csiBadge.style.color = '#b91c1c'; csiBadge.style.borderColor = '#fecaca';
      }
      const _cs = document.getElementById('csi-sid'); if (_cs) _cs.textContent = csi.connected ? `CAM1 TRT车道线 · 偏移 ${li.offset_px ?? 0}px` : (csi.error || 'CAM1 已关闭');
      const _cf = document.getElementById('csi-fps'); if (_cf) _cf.textContent = `FPS: ${csi.fps || 0}`;
      window._csiFlip = csi.flip_method || 0;
    }

    if (latest.map.available && latest.map.version !== mapVersion) {
      mapVersion = latest.map.version;
      const img = new Image(); img.src = `/api/map.png?v=${mapVersion}`; img.onload = () => { mapImg = img; };
    }
    if (latest.keepout && latest.keepout.available && latest.keepout.version !== keepoutVersion) {
      keepoutVersion = latest.keepout.version;
      const ki = new Image(); ki.src = `/api/keepout.png?v=${keepoutVersion}`; ki.onload = () => { keepoutImg = ki; };
    }
    if (latest.lane_vis && latest.lane_vis.available && latest.lane_vis.version !== laneVisVersion) {
      laneVisVersion = latest.lane_vis.version;
      const li = new Image(); li.src = `/api/lane_vis.png?v=${laneVisVersion}`; li.onload = () => { laneVisImg = li; };
    }

    // --- VoxGuard Fast-Slow Brain UI Sync ---
    const svcs = vg.services || {};
    [['vlm','VLM:11435'],['slow','Slow'],['tracker','Tracker'],['detector','Detector'],['nav2','Nav2']].forEach(([k, name]) => {
      const el = document.getElementById('vp-' + k);
      if (el) el.className = 'vox-pill' + (svcs[k] ? ' on' : '');
    });
    const orinEl = document.getElementById('vp-orin');
    if (orinEl && vg.mem) {
      const tStr = (vg.temp_c != null) ? ` · ${vg.temp_c}°C` : '';
      orinEl.textContent = `Orin: ${vg.mem.avail_gb}/${vg.mem.total_gb}GB 空闲${tStr}`;
      orinEl.className = 'badge' + (vg.mem.avail_gb < 1.2 ? ' warn' : ' ok');
    }
    const sBtn = document.getElementById('btn-vox-start');
    if (sBtn) {
      const st = vg.system_status || 'idle';
      if (_lastVoxSysStatus === 'starting' && st === 'running') showToast('VoxGuard 快慢双脑一键启动成功！', 'ok');
      else if (_lastVoxSysStatus === 'starting' && st === 'error') showToast('VoxGuard 启动失败，请查看日志后点击重试', 'err');
      _lastVoxSysStatus = st;
      if (st === 'starting') { sBtn.disabled = true; sBtn.className = 'btn primary'; sBtn.innerHTML = '<span class="spinner"></span>启动中...'; }
      else if (st === 'running') { sBtn.disabled = false; sBtn.className = 'btn vox-running'; sBtn.textContent = '✓ 双脑已运行'; }
      else if (st === 'error') { sBtn.disabled = false; sBtn.className = 'btn vox-error'; sBtn.textContent = '✖ 启动失败 · 重试'; }
      else { sBtn.disabled = false; sBtn.className = 'btn primary'; sBtn.textContent = '⚡ 一键启动'; }
    }
    const estopBanner = document.getElementById('estop-banner');
    if (estopBanner) estopBanner.style.display = estopState ? 'block' : 'none';
    const fpsTl = document.getElementById('vid-fps-tl'), topicTl = document.getElementById('vid-topic-tl'), vidOff = document.getElementById('vid-offline');
    if (fpsTl) fpsTl.textContent = `${Number(vg.camera_fps || 0).toFixed(1)} FPS`;
    if (topicTl) topicTl.textContent = vg.camera_topic || '/csi_camera/image_raw';
    if (vidOff) vidOff.style.display = (vg.camera_online || Number(vg.camera_fps || 0) > 0) ? 'none' : 'flex';
    const slowSrcEl = document.getElementById('vox-slow-src-badge');
    if (slowSrcEl) {
      const sTopic = vg.slow_brain_image_topic || '';
      const sLabel = vg.slow_brain_image_label || '未收到图像';
      slowSrcEl.textContent = `慢脑图像源: ${sLabel}`;
      if (!sTopic) {
        slowSrcEl.className = 'badge';
      } else if (!vg.camera_frame_topic || sTopic !== vg.camera_frame_topic) {
        slowSrcEl.className = 'badge warn';
        slowSrcEl.title = `注意：当前预览(${vg.camera_frame_topic || "无实时帧"})与慢脑推理源(${sTopic})不一致`;
      } else {
        slowSrcEl.className = 'badge ok';
        slowSrcEl.title = '预览画面与慢脑推理图像源一致';
      }
    }
    const laneBadge = document.getElementById('lane-detect-badge');
    if (laneBadge) {
      const ld = vg.lane_detect || {};
      if (!ld.online) {
        laneBadge.textContent = '车道: 离线';
        laneBadge.className = 'badge';
      } else if (ld.detected) {
        const off = Number(ld.offset_px || 0).toFixed(1);
        const conf = Math.round(Number(ld.confidence || 0) * 100);
        laneBadge.textContent = `车道: 已检测 | 偏差 ${off}px | 置信度 ${conf}%`;
        laneBadge.className = 'badge ok';
      } else {
        laneBadge.textContent = `车道: 未检测到 (${ld.mode || 'dual_lane'})`;
        laneBadge.className = 'badge warn';
      }
    }
    const anc = vg.anchor || {};
    syncBboxPreview(anc, Boolean(anc.source_topic && anc.source_topic === vg.camera_frame_topic));
    const pMs = Number(anc.prompt_ms || 0), dMs = Number(anc.decode_ms || 0), tMs = Number(anc.total_ms || (pMs + dMs));
    const latTxt = document.getElementById('vox-lat-txt');
    if (latTxt) {
      if (vg.inferring) {
        const elapsed = Math.max(0, (Date.now() / 1000.0) - Number(vg.infer_start_ts || 0));
        latTxt.textContent = `⏳ 慢脑推理中 (${elapsed.toFixed(1)}s)...`;
      } else {
        latTxt.textContent = tMs > 0 ? `编码 ${Math.round(pMs)}ms + 解码 ${Math.round(dMs)}ms = ${(tMs/1000).toFixed(2)}s` : '编码 --ms + 解码 --ms = --s';
      }
    }
    const pPct = tMs > 0 ? Math.min(100, Math.max(5, (pMs / tMs) * 100)) : 30;
    const segP = document.getElementById('lat-seg-p'), segD = document.getElementById('lat-seg-d');
    if (segP && segD) { segP.style.width = pPct.toFixed(1) + '%'; segD.style.width = (100 - pPct).toFixed(1) + '%'; }
    const ancBadge = document.getElementById('vox-anchor-badge');
    if (ancBadge) {
      if (vg.inferring) {
        ancBadge.textContent = `推理中: ${vg.infer_cmd || '...'}`;
        ancBadge.className = 'badge warn';
      } else if (anc.label) {
        ancBadge.textContent = `锚定: ${anc.label} · ${Number(anc.safety_margin_m || 0).toFixed(1)}m`;
        ancBadge.className = 'badge ok';
      } else {
        ancBadge.textContent = '锚定: 等待指令';
        ancBadge.className = 'badge';
      }
    }
  } catch (e) {
    if (_heldKeys.size) stopDrive();
    driveEpoch = null;
  } finally {
    clearTimeout(timeout);
    setTimeout(poll, 600);
  }
}
function applyFastPose(fp) {
  if (!fp) return;
  if (!latest) latest = { map: {}, pose: {}, scan: { points: [] }, rates: {}, autonomy: {}, params: {}, voxguard: { targets: [] } };
  window._lastSseTs = Date.now();
  if (fp.pose) {
    latest.pose = fp.pose;
    const vp = document.getElementById('v-pose');
    if (vp) vp.textContent = fp.pose.available ? `(${fp.pose.x.toFixed(2)}, ${fp.pose.y.toFixed(2)})` : '--';
    const vy = document.getElementById('v-yaw');
    if (vy && fp.pose.available) vy.textContent = `${(fp.pose.yaw * 180 / Math.PI).toFixed(1)}°`;
  }
  if (fp.scan) latest.scan = fp.scan;
  if (fp.rates) {
    if (latest.rates) {
      latest.rates.scan_hz = fp.rates.scan_hz;
      latest.rates.map_hz = fp.rates.map_hz;
    }
    const sh = document.getElementById('v-scan-hz');
    if (sh) {
      const hz = Number(fp.rates.scan_hz || 0);
      sh.textContent = `${hz.toFixed(1)}Hz`;
      sh.style.color = hz > 1.0 ? '#0369a1' : '#b91c1c';
    }
  }
  if (fp.map) {
    latest.map = fp.map;
    const ms = document.getElementById('v-map-stat');
    if (ms) {
      if (fp.map.available) {
        const wm = (fp.map.width * fp.map.resolution).toFixed(1);
        const hm = (fp.map.height * fp.map.resolution).toFixed(1);
        ms.textContent = `v${fp.map.version} (${wm}×${hm}m)`;
        ms.style.color = '#047857';
      } else {
        ms.textContent = '等待扫图...';
        ms.style.color = '#b45309';
      }
    }
    if (fp.map.available && (fp.map.version !== mapVersion || !mapImg)) {
      mapVersion = fp.map.version;
      const img = new Image();
      img.onload = () => {
        mapImg = img;
        if (!window._mapAutoCentered && fp.map.width > 0 && fp.map.height > 0 && typeof canvas !== 'undefined') {
          window._mapAutoCentered = true;
          const mw = fp.map.width * fp.map.resolution;
          const mh = fp.map.height * fp.map.resolution;
          const a = fp.map.origin_yaw || 0;
          const cx = fp.map.origin_x + (mw * Math.cos(a) - mh * Math.sin(a)) * 0.5;
          const cy = fp.map.origin_y + (mw * Math.sin(a) + mh * Math.cos(a)) * 0.5;
          const fit = Math.min((canvas.width * 0.82) / Math.max(mw, 1.0), (canvas.height * 0.82) / Math.max(mh, 1.0));
          view.scale = Math.max(20, Math.min(140, fit));
          view.ox = -cx * view.scale;
          view.oy = cy * view.scale;
        }
      };
      img.src = `/api/map.png?v=${mapVersion}&t=${Date.now()}`;
      if (window._opWaitMap) {
        window._opWaitMap = false;
        const wm = (fp.map.width * fp.map.resolution).toFixed(1);
        const hm = (fp.map.height * fp.map.resolution).toFixed(1);
        const hz = Number((fp.rates && fp.rates.scan_hz) || 0).toFixed(1);
        opLog(`✅ 建图已就绪！雷达 ${hz}Hz · 地图 v${fp.map.version} (${wm}×${hm}m) 实时出图中`, 100, 'ok');
      }
    }
  }
}
function startPoseStream() {
  try {
    const es = new EventSource('/api/pose_stream');
    es.onmessage = (ev) => {
      try {
        const frame = JSON.parse(ev.data);
        applyFastPose(frame);
        if (typeof updateNavStream === 'function') updateNavStream(frame);
      } catch (e) {}
    };
    es.onerror = () => {
      es.close();
      setTimeout(startPoseStream, 1500);
    };
  } catch (e) {
    setTimeout(startPoseStream, 2000);
  }
}
startPoseStream();


async function toggleServoSweep() {
  const sw = (latest && latest.servo_sweep) || {};
  const isAct = !!sw.active;
  const url = isAct ? '/api/servo/sweep/stop' : '/api/servo/sweep/start';
  const payload = isAct ? {} : {
    mode: document.getElementById('servo-sweep-mode')?.value || 'right_center',
    max_steer: Number(document.getElementById('servo-sweep-max')?.value || 1425),
    dwell_s: 2.0,
  };
  try {
    const r = await postJson(url, payload);
    const d = await r.json();
    if (!r.ok || d.ok === false) {
      showToast(d.error || '舵机测试请求失败', 'err');
      return;
    }
    if (latest && d.servo_sweep) latest.servo_sweep = d.servo_sweep;
    renderServoSweepUI();
    showToast(isAct ? '已停止舵机循环测试并下发安全零帧' : '已启动舵机自动循环测试 (最右 2s ↔ 中间 2s)', isAct ? 'warn' : 'ok');
  } catch (e) {
    showToast('舵机测试请求异常: ' + e, 'err');
  }
}

function renderServoSweepUI() {
  const sw = (latest && latest.servo_sweep) || {};
  const btn = document.getElementById('btn-servo-sweep');
  const st = document.getElementById('servo-sweep-status');
  const c6 = (latest && latest.uart_mon && latest.uart_mon.c63a) || {};
  if (btn) {
    if (sw.active) {
      btn.textContent = '⏹ 停止舵机测试';
      btn.style.background = '#dc2626';
      btn.style.borderColor = '#dc2626';
      btn.style.color = '#ffffff';
    } else {
      btn.textContent = '🔁 一键舵机循环测试 (最右 2s ↔ 中间 2s)';
      btn.style.background = '';
      btn.style.borderColor = '';
      btn.style.color = '';
    }
  }
  if (st) {
    if (sw.active) {
      const d12 = c6.d12_us ? ` · D12=${c6.d12_us}µs` : '';
      const vv = c6.voltage_v ? ` · ${Number(c6.voltage_v).toFixed(2)}V` : '';
      st.textContent = `🟢 第${sw.cycles || 1}轮 · ${sw.phase || '运行中'} (steer=${sw.cur_steer || 0})${d12}${vv}`;
      st.style.color = '#b45309';
    } else {
      st.textContent = sw.phase && sw.phase !== '待机' ? sw.phase : '待机（零车速，点击上方按钮自动循环打舵）';
      st.style.color = '#0369a1';
    }
  }
}
