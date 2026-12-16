/**
 * ============================================================================
 * [RED ZONE - DO NOT MODIFY IN FEATURE BRANCHES]
 * VoxGuard Chassis Safety Guard:
 *   - E-STOP latch / release (HTTP 423 Locked protection)
 *   - WASD teleop with monotonic seq anti-reorder (HTTP 409)
 *   - Blur / contextmenu / visibilitychange automatic stopDrive()
 * ============================================================================
 */
function syncEstopUI() {
  const btn = document.getElementById('btn-estop');
  btn.textContent = estopState ? '急停已锁存 (SPACE)' : '红色一键急停 (SPACE)';
  btn.classList.toggle('tripped', estopState);
  document.getElementById('btn-estop-release').disabled = estopRequest || !estopState;
  document.getElementById('estop-banner').style.display = estopState ? 'block' : 'none';
}

async function changeEstop(latch) {
  if (estopRequest && !latch) return;
  const generation = ++estopGeneration;
  estopRequest = true;
  if (latch) {
    estopState = true;
    stopDrive();
  }
  syncEstopUI();
  try {
    const res = await postJson(latch ? '/api/estop' : '/api/control', latch ? {} : {estop: false, epoch: driveEpoch});
    const result = await res.json();
    if (!res.ok || !result.ok || result.estop_latched !== latch) throw new Error();
    if (generation !== estopGeneration) return;
    estopState = result.estop_latched;
    driveEpoch = result.drive_epoch || null;
    showToast(latch ? '急停已锁存' : '已解除急停', latch ? 'warn' : 'ok');
    if (!result.uart_zero) showToast('急停已锁存，UART 零速写入未确认', 'err');
  } catch (e) {
    if (generation === estopGeneration) showToast('急停操作未获确认，请检查连接', 'err');
  } finally {
    if (generation === estopGeneration) {
      estopRequest = false;
      syncEstopUI();
    }
  }
}

function triggerEstop() { return changeEstop(true); }
function releaseEstop() { return changeEstop(false); }

let lastLockNotice = 0;
function sendDriveFrame(frame) {
  if (!driveEpoch) return Promise.reject(new Error('遥控状态尚未同步'));
  driveSeq = Math.max(driveSeq + 1, Date.now() * 1000);
  return postJson('/api/uart/send', {mode: 'structured', ...frame, epoch: driveEpoch, seq: driveSeq});
}

let steeringCalibration = null;
fetch('/static/steering_calibration.json', {cache: 'no-store'})
  .then(response => {
    if (!response.ok) throw new Error('转向标定读取失败');
    return response.json();
  })
  .then(config => {
    const {left_limit_cmd: left, center_cmd: center, right_limit_cmd: right} = config;
    if (![left, center, right].every(Number.isInteger) ||
        !(-1500 <= left && left < center && center < right && right <= 1500)) {
      throw new Error('转向标定超出允许范围');
    }
    steeringCalibration = {left, center, right};
  })
  .catch(error => showToast(error.message, 'err'));

function calibratedKeyboardSteer(command) {
  const {left, center, right} = steeringCalibration;
  const fraction = Math.max(-1, Math.min(1, command / 1500));
  const span = fraction < 0 ? center - left : right - center;
  return center + Math.round(fraction * span);
}

function drive(lin, ang) {
  if (!driveEpoch || ((lin || ang) && (estopState || estopRequest || !steeringCalibration))) return;
  const maxVx = Number(document.getElementById('drv-vx').value);
  const maxSt = Number(document.getElementById('drv-st').value);
  const steer = (lin || ang) ? calibratedKeyboardSteer(-Math.sign(ang) * maxSt) : 0;
  sendDriveFrame({state: 0, flags: 0, vx: Math.sign(lin) * maxVx,
                  vy: 0, steer}).then(res => {
    if (res.status === 423 && (lin || ang)) {
      estopState = true;
      stopDrive();
      syncEstopUI();
      if (Date.now() - lastLockNotice > 1500) {
        lastLockNotice = Date.now();
        showToast('急停已锁存，请先解除急停', 'err');
      }
    } else if (res.status === 409 && (lin || ang)) {
      clearDriveKeys();
    }
  }).catch(() => clearDriveKeys());
}


function clearDriveKeys() {
  _heldKeys.clear();
  clearInterval(_drvKeepAliveTimer);
  _drvKeepAliveTimer = null;
}

function stopDrive() {
  clearDriveKeys();
  drive(0, 0);
}

function keyVelocity() {
  return [
    Number(_heldKeys.has('w')) - Number(_heldKeys.has('s')),
    Number(_heldKeys.has('a')) - Number(_heldKeys.has('d')),
  ];
}

function syncKeyDrive() {
  const velocity = keyVelocity();
  drive(...velocity);
  if (velocity.some(Boolean)) {
    if (_drvKeepAliveTimer === null) _drvKeepAliveTimer = setInterval(() => drive(...keyVelocity()), 120);
  } else {
    clearInterval(_drvKeepAliveTimer);
    _drvKeepAliveTimer = null;
  }
}

function isEditable(target) {
  return !!(target instanceof Element && (target.isContentEditable || target.closest('input, select, textarea')));
}

window.addEventListener('keydown', e => {
  if (isEditable(e.target) || e.ctrlKey || e.altKey || e.metaKey || e.isComposing ||
      e.defaultPrevented || e.repeat) return;
  const key = e.key.toLowerCase();
  if (key === ' ') {
    e.preventDefault();
    triggerEstop();
    return;
  }
  if (!driveEpoch || estopState || estopRequest ||
      ['log-modal', 'map-preview-modal'].some(id => document.getElementById(id).style.display === 'flex')) return;
  if (['w', 'a', 's', 'd'].includes(key)) {
    _heldKeys.add(key);
    syncKeyDrive();
  }
});
window.addEventListener('keyup', e => {
  if (_heldKeys.delete(e.key.toLowerCase())) syncKeyDrive();
});
window.addEventListener('blur', stopDrive);
window.addEventListener('contextmenu', stopDrive);
document.addEventListener('visibilitychange', () => { if (document.hidden) stopDrive(); });
document.addEventListener('focusin', e => { if (isEditable(e.target)) stopDrive(); });

