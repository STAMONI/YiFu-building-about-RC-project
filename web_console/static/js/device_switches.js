// VoxGuard Web Console — 4-Device Green Toggle Switches & Exclusive SLAM/Record
const _DEV_SUB_MAP = {
  csi: '/csi_camera/image_raw',
  depth: 'RGB + Depth',
  lidar: '/scan',
  voice: 'CI1302 + ASR/TTS',
};
const _devGuardUntil = {};

window.syncDeviceSwitches = function syncDeviceSwitches(devs) {
  if (!devs || typeof devs !== 'object') return;
  const now = Date.now();
  for (const k of ['csi', 'depth', 'lidar', 'voice']) {
    if (window['_devBusy_' + k] || (_devGuardUntil[k] && now < _devGuardUntil[k])) continue;
    const item = devs[k];
    const running = Boolean(typeof item === 'object' && item !== null ? item.running : item);
    const sw = document.getElementById('dev-sw-' + k);
    const card = document.getElementById('dev-card-' + k);
    const desc = document.getElementById('dev-desc-' + k);
    if (sw && sw.checked !== running) sw.checked = running;
    if (card) card.className = 'mod-card' + (running ? ' on' : '');
    if (desc) {
      let extra = '';
      if (k === 'lidar' && running && item && Number(item.hz || 0) > 0) {
        extra = ` (${Number(item.hz).toFixed(1)}Hz)`;
      }
      desc.textContent = `${_DEV_SUB_MAP[k] || ''} · ${running ? '已启动' : '未启动'}${extra}`;
    }
  }
};

async function toggleDevice(dev, enable) {
  const action = enable ? 'start' : 'stop';
  const sw = document.getElementById('dev-sw-' + dev);
  const card = document.getElementById('dev-card-' + dev);
  const desc = document.getElementById('dev-desc-' + dev);
  window['_devBusy_' + dev] = true;
  _devGuardUntil[dev] = Date.now() + 2500;
  if (sw) sw.disabled = true;
  if (card) card.className = 'mod-card' + (enable ? ' on' : '');
  if (desc) desc.textContent = `${_DEV_SUB_MAP[dev] || ''} · ${enable ? '已启动' : '未启动'}`;
  try {
    const d = await postJson(`/api/devices/${dev}/${action}`, {});
    if (!d || !d.ok) {
      _devGuardUntil[dev] = 0;
      if (sw) sw.checked = !enable;
      if (card) card.className = 'mod-card' + (!enable ? ' on' : '');
      if (desc) desc.textContent = `${_DEV_SUB_MAP[dev] || ''} · ${!enable ? '已启动' : '未启动'}`;
      showToast((d && d.error) || `操作 ${dev} 失败`, 'err');
    } else {
      showToast(`${dev.toUpperCase()} ${enable ? '已启动' : '已关闭'}`, 'ok');
    }
  } catch (e) {
    _devGuardUntil[dev] = 0;
    if (sw) sw.checked = !enable;
    if (card) card.className = 'mod-card' + (!enable ? ' on' : '');
    if (desc) desc.textContent = `${_DEV_SUB_MAP[dev] || ''} · ${!enable ? '已启动' : '未启动'}`;
    showToast(`请求 ${dev} 失败`, 'err');
  } finally {
    if (sw) sw.disabled = false;
    window['_devBusy_' + dev] = false;
  }
}

async function setSlamExclusive(mode) {
  const devs = (latest && latest.voxguard && latest.voxguard.devices) || {};
  if (mode !== 'off' && !(devs.lidar && devs.lidar.running)) {
    showToast('提示：2D 激光雷达器件尚未开启，建图节点将尝试自动拉起雷达或等待 /scan', 'warn');
  }
  try {
    const d = await postJson('/api/slam/mode', { mode });
    if (!d || !d.ok) showToast((d && d.error) || '切换建图模式失败', 'err');
    else showToast(mode === 'off' ? '已停止建图' : `已切换至 ${mode === 'ekf' ? 'EKF 多传感器建图' : '普通 SLAM 建图'}`, 'ok');
  } catch (e) {
    showToast('切换建图模式请求异常', 'err');
  }
}

async function toggleRecord(enable) {
  try {
    const d = await postJson('/api/modules', { module: 'bag_record', action: enable ? 'start' : 'stop' });
    if (!d || !d.ok) showToast((d && d.error) || '数据录制操作失败', 'err');
    else showToast(enable ? '已开始数据录制 (ros2 bag)' : '已停止数据录制', 'ok');
  } catch (e) {
    showToast('数据录制请求异常', 'err');
  }
}

async function initialSyncDeviceSwitches() {
  try {
    const res = await fetch('/api/devices/status', { cache: 'no-store' });
    if (res.ok) {
      const data = await res.json();
      if (data && data.devices) window.syncDeviceSwitches(data.devices);
    }
  } catch (e) {}
}

if (document.readyState === 'loading') {
  document.addEventListener('DOMContentLoaded', initialSyncDeviceSwitches);
} else {
  initialSyncDeviceSwitches();
}

loadCustomRules();
refreshCamSources();
poll();
