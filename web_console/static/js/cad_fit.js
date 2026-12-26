'use strict';

const state = {
  mapId: '',
  cadId: 'default',
  slamMeta: null,
  cadMeta: null,
  slamImg: null,
  keepoutImg: null,
  markingsImg: null,
  dx: 0,
  dy: 0,
  yaw: 0,
  scale: 1.0,
  candidates: [],
  activeCandIdx: -1,
  lastMetrics: null,
  view: { panX: 0, panY: 0, zoom: 1.0, dragging: false, lastX: 0, lastY: 0 },
  sourceMaps: [],
  boundRoutes: [],
  selectedBoundIds: new Set(),
};

function qs(id) { return document.getElementById(id); }

function setBanner(kind, text) {
  const el = qs('hint-banner');
  el.className = 'banner ' + kind;
  el.textContent = text;
}

function normYaw(deg) {
  let y = ((deg + 180) % 360 + 360) % 360 - 180;
  return Math.round(y * 100) / 100;
}

function loadImage(url) {
  return new Promise((resolve, reject) => {
    const img = new Image();
    img.onload = () => resolve(img);
    img.onerror = () => reject(new Error('图片加载失败: ' + url));
    img.src = url + (url.includes('?') ? '&' : '?') + 't=' + Date.now();
  });
}

function syncControls() {
  qs('sl-dx').value = state.dx.toFixed(3);
  qs('sl-dy').value = state.dy.toFixed(3);
  qs('sl-yaw').value = state.yaw.toFixed(2);
  qs('sl-scale').value = state.scale.toFixed(3);
  qs('val-dx').textContent = state.dx.toFixed(3);
  qs('val-dy').textContent = state.dy.toFixed(3);
  qs('val-yaw').textContent = state.yaw.toFixed(2);
  qs('val-scale').textContent = state.scale.toFixed(3);
  renderCanvas();
}

function nudge(field, delta) {
  if (field === 'dx') state.dx = Math.round((state.dx + delta) * 1000) / 1000;
  if (field === 'dy') state.dy = Math.round((state.dy + delta) * 1000) / 1000;
  if (field === 'yaw') state.yaw = normYaw(state.yaw + delta);
  syncControls();
}

function flip180() {
  state.yaw = normYaw(state.yaw + 180);
  syncControls();
  setBanner('info', `已执行一键翻转 180°（当前 Yaw = ${state.yaw.toFixed(2)}°），请核对车位/拱桥方向后保存。`);
}

function resetView() {
  state.view.panX = 0;
  state.view.panY = 0;
  state.view.zoom = 1.0;
  renderCanvas();
}

function applyCandidate(idx) {
  const c = state.candidates[idx];
  if (!c) return;
  state.activeCandIdx = idx;
  state.dx = Number(c.dx) || 0;
  state.dy = Number(c.dy) || 0;
  state.yaw = normYaw(Number(c.yaw_deg) || 0);
  state.scale = Number(c.scale) || 1.0;
  state.lastMetrics = {
    score: c.score,
    overlap_ratio: c.overlap_ratio,
    median_residual_cm: c.median_residual_cm,
  };
  renderCandidates();
  syncControls();
}

function renderCandidates() {
  const box = qs('cand-list');
  if (!state.candidates.length) {
    box.innerHTML = '<div style="font-size:12px;color:#64748b;">尚无候选解</div>';
    return;
  }
  box.innerHTML = '';
  state.candidates.forEach((c, idx) => {
    const btn = document.createElement('button');
    btn.className = 'cand-btn' + (idx === state.activeCandIdx ? ' active' : '');
    btn.innerHTML = `<b>${c.label || ('候选 #' + (idx + 1))}</b><br/>`
      + `<span class="mono">dx=${Number(c.dx).toFixed(3)}m dy=${Number(c.dy).toFixed(3)}m yaw=${Number(c.yaw_deg).toFixed(1)}°</span><br/>`
      + `<span class="mono">得分 ${Number(c.score).toFixed(3)} | 重叠 ${(Number(c.overlap_ratio) * 100).toFixed(1)}% | 中位残差 ${Number(c.median_residual_cm).toFixed(1)}cm</span>`;
    btn.onclick = () => applyCandidate(idx);
    box.appendChild(btn);
  });
}

function renderCanvas() {
  const canvas = qs('fit-canvas');
  const wrap = qs('canvas-wrap');
  const dpr = window.devicePixelRatio || 1;
  const cw = wrap.clientWidth || 640;
  const ch = wrap.clientHeight || 480;
  if (canvas.width !== Math.round(cw * dpr) || canvas.height !== Math.round(ch * dpr)) {
    canvas.width = Math.round(cw * dpr);
    canvas.height = Math.round(ch * dpr);
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.fillStyle = '#cbd5e1';
  ctx.fillRect(0, 0, cw, ch);

  if (!state.slamMeta || !state.slamImg) return;
  const sm = state.slamMeta;
  const slamWm = sm.width * sm.resolution;
  const slamHm = sm.height * sm.resolution;
  const basePxPerM = Math.min((cw - 40) / Math.max(slamWm, 1), (ch - 40) / Math.max(slamHm, 1));
  const pxPerM = basePxPerM * state.view.zoom;

  const slamCx = sm.origin[0] + 0.5 * slamWm;
  const slamCy = sm.origin[1] + 0.5 * slamHm;
  const worldToScreen = (wx, wy) => [
    cw * 0.5 + state.view.panX + (wx - slamCx) * pxPerM,
    ch * 0.5 + state.view.panY - (wy - slamCy) * pxPerM,
  ];

  const [tlx, tly] = worldToScreen(sm.origin[0], sm.origin[1] + slamHm);
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(state.slamImg, tlx, tly, slamWm * pxPerM, slamHm * pxPerM);

  if (state.cadMeta) {
    const cm = state.cadMeta;
    const cadWm = cm.width * cm.resolution * state.scale;
    const cadHm = cm.height * cm.resolution * state.scale;
    const [ccx, ccy] = worldToScreen(state.dx, state.dy);
    const alpha = parseFloat(qs('rng-alpha').value || '0.72');
    ctx.save();
    ctx.translate(ccx, ccy);
    ctx.rotate(-state.yaw * Math.PI / 180);
    ctx.globalAlpha = alpha;
    ctx.imageSmoothingEnabled = false;
    if (qs('chk-show-keepout').checked && state.keepoutImg) {
      ctx.drawImage(state.keepoutImg, -0.5 * cadWm * pxPerM, -0.5 * cadHm * pxPerM, cadWm * pxPerM, cadHm * pxPerM);
    }
    if (qs('chk-show-markings').checked && state.markingsImg) {
      ctx.drawImage(state.markingsImg, -0.5 * cadWm * pxPerM, -0.5 * cadHm * pxPerM, cadWm * pxPerM, cadHm * pxPerM);
    }
    ctx.globalAlpha = 0.95;
    ctx.strokeStyle = '#ef4444';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(-10, 0); ctx.lineTo(18, 0);
    ctx.moveTo(0, -10); ctx.lineTo(0, 10);
    ctx.stroke();
    // Dashed preview of checked CAD-bound routes (live rigid overlay)
    const palette = ['#2563eb', '#d97706', '#9333ea', '#059669'];
    const applyChk = qs('chk-apply-cad-routes');
    if (!applyChk || applyChk.checked) {
      (state.boundRoutes || []).forEach((rt, idx) => {
        if (!state.selectedBoundIds.has(rt.id)) return;
        const pts = rt.cad_points || [];
        if (pts.length < 2) return;
        ctx.save();
        ctx.strokeStyle = palette[idx % palette.length];
        ctx.lineWidth = 2.6;
        ctx.setLineDash([7, 4]);
        ctx.beginPath();
        pts.forEach((pt, pi) => {
          const lx = Number(pt[0]) * state.scale * pxPerM;
          const ly = -Number(pt[1]) * state.scale * pxPerM;
          if (pi === 0) ctx.moveTo(lx, ly); else ctx.lineTo(lx, ly);
        });
        if (rt.closed_loop) ctx.closePath();
        ctx.stroke();
        ctx.restore();
      });
    }
    ctx.restore();
  }

  const m = state.lastMetrics;
  qs('fit-hud').textContent =
    `Map: ${state.mapId} (${sm.width}x${sm.height} @ ${sm.resolution}m)\n`
    + `dx=${state.dx.toFixed(3)}m  dy=${state.dy.toFixed(3)}m  yaw=${state.yaw.toFixed(2)}°  scale=${state.scale.toFixed(3)}`
    + (m ? `\nscore=${Number(m.score).toFixed(3)}  overlap=${(Number(m.overlap_ratio) * 100).toFixed(1)}%  med=${Number(m.median_residual_cm).toFixed(1)}cm` : '');
}

async function runAutofit() {
  if (!state.mapId) return;
  const btn = qs('btn-autofit');
  btn.disabled = true;
  setBanner('info', '正在执行多候选 2D 刚体自动拟合（0° / 180° / 90° / 270°，锁定 scale=1.0）...');
  try {
    const unlockScale = qs('chk-unlock-scale').checked;
    const res = await fetch('/api/map/cad/autofit', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        map_id: state.mapId,
        cad_id: state.cadId,
        allow_scale: unlockScale,
        scale: unlockScale ? state.scale : 1.0,
      }),
    });
    const d = await res.json();
    if (!d.ok) {
      setBanner('warn', '自动拟合未能完成：' + (d.error || '未知错误') + '（您仍可手动微调或导入 CAD）');
      return;
    }
    state.candidates = d.candidates || [];
    applyCandidate(0);
    const kind = (d.score_gap_180 !== undefined && d.score_gap_180 < 0.08) ? 'warn' : 'ok';
    setBanner(kind, `${d.hint || '自动拟合完成'}（耗时 ${d.elapsed_ms} ms）`);
  } catch (e) {
    setBanner('warn', '自动拟合请求异常：' + e);
  } finally {
    btn.disabled = false;
  }
}

async function confirmSaveAlignment() {
  const btn = qs('btn-save-align');
  btn.disabled = true;
  try {
    const payload = {
      map_id: state.mapId,
      cad_id: state.cadId,
      dx: state.dx,
      dy: state.dy,
      yaw_deg: state.yaw,
      scale: state.scale,
      score: state.lastMetrics ? state.lastMetrics.score : null,
      overlap_ratio: state.lastMetrics ? state.lastMetrics.overlap_ratio : null,
      median_residual_cm: state.lastMetrics ? state.lastMetrics.median_residual_cm : null,
      confirmed_by_user: true,
      auto_apply_routes: qs('chk-apply-cad-routes') ? !!qs('chk-apply-cad-routes').checked : true,
      selected_route_ids: Array.from(state.selectedBoundIds || []),
    };
    const res = await fetch('/api/map/cad/alignment', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(payload),
    });
    const d = await res.json();
    if (d.ok) {
      const proj = d.projected_routes;
      const projTxt = (proj && proj.ok && Number(proj.applied_count || 0) > 0)
        ? `；已同步映射覆盖 ${proj.applied_count} 条路线 (${(proj.route_names || []).join('、')})`
        : '';
      setBanner('ok', `✅ 对齐结果已保存至 config/map_alignments/${state.mapId}.json${projTxt}。`);
      qs('save-result').textContent = `已保存：${d.path} (${d.alignment.updated_at})${projTxt}`;
      await loadSourceMapsAndRoutes();
    } else {
      setBanner('warn', '保存对齐失败：' + (d.error || '未知错误'));
    }
  } catch (e) {
    setBanner('warn', '保存请求异常：' + e);
  } finally {
    btn.disabled = false;
  }
}

async function loadCadAssets(cadId) {
  state.cadId = cadId || 'default';
  const res = await fetch('/api/map/cad/default?cad_id=' + encodeURIComponent(state.cadId));
  const meta = await res.json();
  if (!meta.ok) {
    state.cadMeta = null;
    state.keepoutImg = null;
    state.markingsImg = null;
    qs('cad-badge').textContent = 'CAD: 不可用';
    setBanner('warn', (meta.error || '默认 CAD 暂不可用') + '，可在下方展开「手动导入 CAD」上传。');
    renderCanvas();
    return false;
  }
  state.cadMeta = meta;
  qs('cad-badge').textContent = `CAD: ${meta.cad_id} (${meta.width_m}x${meta.height_m}m)`;
  state.keepoutImg = await loadImage(meta.keepout_png_url);
  state.markingsImg = meta.markings_png_url ? await loadImage(meta.markings_png_url) : null;
  renderCanvas();
  return true;
}

async function uploadCustomCad() {
  const fileEl = qs('file-cad');
  if (!fileEl.files || !fileEl.files[0]) {
    alert('请先选择一个 .pgm 或 .png CAD 图像文件');
    return;
  }
  const f = fileEl.files[0];
  const resVal = parseFloat(qs('inp-cad-res').value || '0.02');
  const reader = new FileReader();
  reader.onload = async () => {
    const resp = await fetch('/api/map/cad/upload', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ name: f.name, image_b64: reader.result, resolution: resVal }),
    });
    const d = await resp.json();
    if (!d.ok) {
      alert('上传 CAD 失败：' + (d.error || '未知错误'));
      return;
    }
    await loadCadAssets(d.cad_id);
    await loadBoundCadRoutes();
    await runAutofit();
  };
  reader.readAsDataURL(f);
}

async function init() {
  const params = new URLSearchParams(window.location.search);
  let mapId = params.get('map') || params.get('map_id') || '';
  const wantAutofit = params.get('autofit') !== '0';

  if (!mapId) {
    const lr = await fetch('/api/maps');
    const ld = await lr.json();
    if (ld.maps && ld.maps.length > 0) mapId = ld.maps[0].name;
  }
  if (!mapId) {
    setBanner('warn', '未指定地图且地图库为空，请先返回主页采集并保存一张地图。');
    return;
  }
  state.mapId = mapId;
  qs('hdr-meta').textContent = `目标地图：${mapId}（按地图独立保存对齐，不覆盖全局默认配置）`;

  const smRes = await fetch('/api/map/slam/meta?map_id=' + encodeURIComponent(mapId));
  const sm = await smRes.json();
  if (!sm.ok) {
    setBanner('warn', '加载 SLAM 地图失败：' + (sm.error || '未知错误'));
    return;
  }
  state.slamMeta = sm;
  qs('map-badge').textContent = `SLAM: ${sm.map_id} (${sm.width_m}x${sm.height_m}m)`;
  state.slamImg = await loadImage(sm.image_url);

  const cx = sm.origin[0] + 0.5 * sm.width_m;
  const cy = sm.origin[1] + 0.5 * sm.height_m;
  qs('sl-dx').min = (cx - 8).toFixed(1);
  qs('sl-dx').max = (cx + 8).toFixed(1);
  qs('sl-dy').min = (cy - 8).toFixed(1);
  qs('sl-dy').max = (cy + 8).toFixed(1);

  const cadOk = await loadCadAssets('default');
  await loadSourceMapsAndRoutes();
  await loadBoundCadRoutes();
  const alRes = await fetch('/api/map/cad/alignment?map_id=' + encodeURIComponent(mapId));
  const al = await alRes.json();
  if (al.ok && al.exists && al.alignment && !params.has('autofit')) {
    state.dx = Number(al.alignment.dx) || cx;
    state.dy = Number(al.alignment.dy) || cy;
    state.yaw = normYaw(Number(al.alignment.yaw_deg) || 0);
    state.scale = Number(al.alignment.scale) || 1.0;
    syncControls();
    setBanner('ok', `已加载该地图已保存对齐（更新于 ${al.alignment.updated_at}），可继续微调或重新自动拟合。`);
  } else if (cadOk && wantAutofit) {
    await runAutofit();
  } else {
    state.dx = cx;
    state.dy = cy;
    syncControls();
  }
}

['sl-dx', 'sl-dy', 'sl-yaw', 'sl-scale'].forEach((id) => {
  qs(id).addEventListener('input', () => {
    state.dx = parseFloat(qs('sl-dx').value);
    state.dy = parseFloat(qs('sl-dy').value);
    state.yaw = parseFloat(qs('sl-yaw').value);
    state.scale = parseFloat(qs('sl-scale').value);
    syncControls();
  });
});
qs('chk-unlock-scale').addEventListener('change', (e) => {
  qs('sl-scale').disabled = !e.target.checked;
  if (!e.target.checked) {
    state.scale = 1.0;
    syncControls();
  }
});
['chk-show-keepout', 'chk-show-markings', 'rng-alpha'].forEach((id) => {
  qs(id).addEventListener('input', renderCanvas);
});

const wrap = qs('canvas-wrap');
wrap.addEventListener('mousedown', (e) => {
  state.view.dragging = true;
  state.view.lastX = e.clientX;
  state.view.lastY = e.clientY;
});
window.addEventListener('mouseup', () => { state.view.dragging = false; });
window.addEventListener('mousemove', (e) => {
  if (!state.view.dragging) return;
  state.view.panX += e.clientX - state.view.lastX;
  state.view.panY += e.clientY - state.view.lastY;
  state.view.lastX = e.clientX;
  state.view.lastY = e.clientY;
  renderCanvas();
});
wrap.addEventListener('wheel', (e) => {
  e.preventDefault();
  const f = e.deltaY < 0 ? 1.12 : 0.89;
  state.view.zoom = Math.max(0.25, Math.min(8.0, state.view.zoom * f));
  renderCanvas();
}, { passive: false });
window.addEventListener('resize', renderCanvas);

init();


function renderSourceRouteOptions() {
  const mapSel = qs('sel-src-map');
  const rtSel = qs('sel-src-route');
  if (!mapSel || !rtSel) return;
  const mid = mapSel.value;
  const found = (state.sourceMaps || []).find((m) => m.map_id === mid);
  const routes = found ? (found.routes || []) : [];
  rtSel.innerHTML = '';
  if (!routes.length) {
    const opt = document.createElement('option');
    opt.value = '';
    opt.textContent = '该地图暂无路线';
    rtSel.appendChild(opt);
    return;
  }
  routes.forEach((rt, i) => {
    const opt = document.createElement('option');
    opt.value = rt.id;
    opt.textContent = `${i + 1}. ${rt.name} (${Number(rt.length_m || 0).toFixed(1)}m · ${rt.point_count}点)`;
    rtSel.appendChild(opt);
  });
}

async function loadSourceMapsAndRoutes() {
  const mapSel = qs('sel-src-map');
  if (!mapSel) return;
  const prevMid = mapSel.value;
  try {
    const d = await (await fetch('/api/cad/source_routes', { cache: 'no-store' })).json();
    state.sourceMaps = (d && d.ok && Array.isArray(d.maps)) ? d.maps : [];
    mapSel.innerHTML = '';
    if (!state.sourceMaps.length) {
      const opt = document.createElement('option');
      opt.value = '';
      opt.textContent = '暂无已采集路线的地图';
      mapSel.appendChild(opt);
    } else {
      state.sourceMaps.forEach((m) => {
        const opt = document.createElement('option');
        opt.value = m.map_id;
        const tag = m.has_alignment ? '✓已对齐' : '⚠未对齐';
        opt.textContent = `${m.map_id} [${tag} · ${(m.routes || []).length}条]`;
        mapSel.appendChild(opt);
      });
      if (prevMid && state.sourceMaps.some((m) => m.map_id === prevMid)) {
        mapSel.value = prevMid;
      }
    }
    mapSel.onchange = renderSourceRouteOptions;
    renderSourceRouteOptions();
  } catch (e) {
    if (qs('cad-route-msg')) qs('cad-route-msg').textContent = '加载源地图路线失败: ' + e;
  }
}

function renderBoundRoutesList() {
  const box = qs('bound-routes-list');
  if (!box) return;
  const list = state.boundRoutes || [];
  const palette = ['#2563eb', '#d97706', '#9333ea', '#059669'];
  if (!list.length) {
    box.innerHTML = '<div style="font-size:11.5px;color:#64748b;">暂无已绑定路线（请从上方选择源地图与路线绑定）</div>';
    return;
  }
  box.innerHTML = '';
  list.forEach((rt, idx) => {
    const row = document.createElement('div');
    row.style.cssText = 'display:flex;align-items:center;justify-content:space-between;gap:6px;padding:5px 7px;background:#fff;border:1px solid #cbd5e1;border-radius:6px;font-size:11.5px;';
    const left = document.createElement('label');
    left.style.cssText = 'display:flex;align-items:center;gap:6px;cursor:pointer;flex:1;min-width:0;';
    const cb = document.createElement('input');
    cb.type = 'checkbox';
    cb.checked = state.selectedBoundIds.has(rt.id);
    cb.onchange = () => {
      if (cb.checked) state.selectedBoundIds.add(rt.id);
      else state.selectedBoundIds.delete(rt.id);
      renderCanvas();
    };
    const dot = document.createElement('span');
    dot.style.cssText = `display:inline-block;width:9px;height:9px;border-radius:50%;flex-shrink:0;background:${palette[idx % palette.length]};`;
    const txt = document.createElement('span');
    txt.style.cssText = 'overflow:hidden;text-overflow:ellipsis;white-space:nowrap;';
    txt.title = `来源: ${rt.source_map_id || '-'} | ${rt.point_count}点 | ${Number(rt.length_m || 0).toFixed(2)}m`;
    txt.textContent = `${rt.name} (${Number(rt.length_m || 0).toFixed(1)}m · ${rt.source_map_id || ''})`;
    left.appendChild(cb);
    left.appendChild(dot);
    left.appendChild(txt);
    const delBtn = document.createElement('button');
    delBtn.className = 'btn sm';
    delBtn.style.cssText = 'color:#b91c1c;border-color:#fca5a5;';
    delBtn.textContent = '✕ 解绑';
    delBtn.onclick = () => unbindCadRoute(rt.id);
    row.appendChild(left);
    row.appendChild(delBtn);
    box.appendChild(row);
  });
}

async function loadBoundCadRoutes() {
  try {
    const cid = state.cadId || 'default';
    const d = await (await fetch('/api/cad/routes?include_points=1&cad_id=' + encodeURIComponent(cid), { cache: 'no-store' })).json();
    if (d && d.ok) {
      const prevIds = new Set((state.boundRoutes || []).map((r) => r.id));
      state.boundRoutes = Array.isArray(d.routes) ? d.routes : [];
      state.boundRoutes.forEach((r) => {
        if (!prevIds.has(r.id)) state.selectedBoundIds.add(r.id);
      });
      const curIds = new Set(state.boundRoutes.map((r) => r.id));
      Array.from(state.selectedBoundIds).forEach((id) => {
        if (!curIds.has(id)) state.selectedBoundIds.delete(id);
      });
      const chk = qs('chk-apply-cad-routes');
      if (chk && d.auto_apply !== undefined) {
        chk.checked = !!d.auto_apply;
        chk.onchange = () => renderCanvas();
      }
      renderBoundRoutesList();
      renderCanvas();
    }
  } catch (e) {
    if (qs('cad-route-msg')) qs('cad-route-msg').textContent = '加载已绑定路线失败: ' + e;
  }
}

async function bindSelectedSourceRoute() {
  const mapSel = qs('sel-src-map');
  const rtSel = qs('sel-src-route');
  const msgEl = qs('cad-route-msg');
  const btn = qs('btn-bind-cad-route');
  const srcMid = mapSel ? mapSel.value : '';
  const rid = rtSel ? rtSel.value : '';
  if (!srcMid || !rid) {
    if (msgEl) msgEl.textContent = '请先选择有效的源地图与路线';
    return;
  }
  if (btn) btn.disabled = true;
  try {
    const res = await fetch('/api/cad/routes/bind', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        source_map_id: srcMid,
        route_id: rid,
        cad_id: state.cadId || 'default',
      }),
    });
    const d = await res.json();
    if (d.ok) {
      const rname = (d.route && d.route.name) || rid;
      if (msgEl) msgEl.textContent = `✅ 已将「${rname}」(${srcMid}) 绑定到 CAD (${d.cad_id})，共 ${d.point_count} 点`;
      await loadBoundCadRoutes();
    } else {
      if (msgEl) msgEl.textContent = '⚠ 绑定失败：' + (d.error || '未知错误');
    }
  } catch (e) {
    if (msgEl) msgEl.textContent = '⚠ 绑定请求异常：' + e;
  } finally {
    if (btn) btn.disabled = false;
  }
}

async function unbindCadRoute(routeId) {
  const msgEl = qs('cad-route-msg');
  try {
    const cid = state.cadId || 'default';
    const res = await fetch(`/api/cad/routes/${encodeURIComponent(routeId)}?cad_id=${encodeURIComponent(cid)}`, {
      method: 'DELETE',
    });
    const d = await res.json();
    if (d.ok) {
      if (msgEl) msgEl.textContent = `已解绑路线 ${routeId}`;
      await loadBoundCadRoutes();
    } else {
      if (msgEl) msgEl.textContent = '⚠ 解绑失败：' + (d.error || '未知错误');
    }
  } catch (e) {
    if (msgEl) msgEl.textContent = '⚠ 解绑异常：' + e;
  }
}
