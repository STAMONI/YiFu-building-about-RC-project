'use strict';
const byId = id => document.getElementById(id);
const clamp = (value, min, max) => Math.min(max, Math.max(min, value));
const lerp = (a, b, t) => a + (b - a) * t;
const finite = value => typeof value === 'number' && Number.isFinite(value);
const pointList = data => Array.isArray(data) ? data.filter(p => Array.isArray(p) && p.length >= 2 && finite(p[0]) && finite(p[1])) : [];
const reduceMotion = matchMedia('(prefers-reduced-motion: reduce)');
let noticeTimer;
function notice(value) {
  byId('notice').textContent = value;
  clearTimeout(noticeTimer);
  noticeTimer = setTimeout(() => { byId('notice').textContent = ''; }, 4200);
}
async function api(path, body, token) {
  const options = { cache: 'no-store', signal: AbortSignal.timeout(7000) };
  if (body !== undefined) Object.assign(options, { method: 'POST', headers: {'Content-Type':'application/json'}, body: JSON.stringify(body) });
  if (token) options.headers = {...options.headers, Authorization: `Bearer ${token}`};
  const response = await fetch(path, options);
  const data = await response.json();
  if (!response.ok || data.ok === false) {
    const error = new Error(data.error || `HTTP ${response.status}`);
    error.status = response.status;
    throw error;
  }
  return data;
}
function setPlatformLinks() {
  document.querySelectorAll('[data-port]').forEach(link => {
    const url = new URL(location.href);
    url.port = link.dataset.port;
    url.pathname = '/'; url.search = ''; url.hash = '';
    link.href = url.href;
  });
}
function fitCanvas(canvas, limit = 2) {
  const width = canvas.clientWidth, height = canvas.clientHeight;
  const ratio = Math.min(limit, window.devicePixelRatio || 1);
  if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
    canvas.width = Math.round(width * ratio); canvas.height = Math.round(height * ratio);
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  return {ctx, width, height};
}
function strokePath(ctx, points, project, color, width = 1, dash = []) {
  if (!points.length) return;
  ctx.beginPath(); ctx.setLineDash(dash); ctx.strokeStyle = color; ctx.lineWidth = width;
  points.forEach((p, i) => {
    const xy = project(p);
    if (i) ctx.lineTo(...xy); else ctx.moveTo(...xy);
  });
  ctx.stroke(); ctx.setLineDash([]);
}
function pathPoint(points, unit) {
  if (points.length < 2) return points[0] || [0,0];
  const value = clamp(unit, 0, 1) * (points.length - 1);
  const i = Math.min(points.length - 2, Math.floor(value));
  return [lerp(points[i][0], points[i+1][0], value - i), lerp(points[i][1], points[i+1][1], value - i)];
}
function updateClock() {
  byId('clock').textContent = new Date().toLocaleTimeString('zh-CN', {hour12:false});
}
setPlatformLinks();
updateClock();
setInterval(updateClock, 1000);
