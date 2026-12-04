/* ============================================================
   腕の画面（DetailedDesign-arm.md §5）。素の JavaScript。
   DOM に触れない部分（送る JSON の形・押している間の送信の
   開始と停止・ping）は純関数／クラスに分け、Node の組み込みの
   試験（web/tests/web.test.js）で確かめる。

   ここで守ること
   1. 押している間だけ動く操作（hold・jog）は、押した瞬間に送り、
      100 ms ごとに送り続け、離したら（pointerup / pointercancel /
      pointerleave / blur / ページが隠れた）必ず止める。
   2. ping を 200 ms ごとに送り続ける（接続の確かめ。途切れると止まる）。
   ============================================================ */

const HOLD_PERIOD_MS = 100;   // hold / jog を送り続ける周期（§5）
const PING_PERIOD_MS = 200;   // ping を送り続ける周期（§5）

/* --- 送る JSON（詳細設計 §5 の表） --- */

function gotoMessage(pos) {
  return {t: 'goto', pos: pos};
}

function holdMessage(dir) {
  return {t: 'hold', dir: dir};
}

function jogMessage(dir) {
  return {t: 'jog', dir: dir};
}

function stopMessage() {
  return {t: 'stop'};
}

function estopMessage() {
  return {t: 'estop'};
}

function clearMessage(seq) {
  return {t: 'clear', seq: Number(seq)};
}

function calMessage(point, stowAngleDeg) {
  const msg = {t: 'cal', point: point};
  if (stowAngleDeg !== undefined && stowAngleDeg !== null && stowAngleDeg !== '') {
    msg.stow_angle_deg = Number(stowAngleDeg);
  }
  return msg;
}

function pingMessage() {
  return {t: 'ping'};
}

function holdKindMessage(kind, dir) {
  return kind === 'jog' ? jogMessage(dir) : holdMessage(dir);
}

/* --- 押している間の送信（開始と停止） --- */

class HoldSender {
  constructor(send, setIntervalFn, clearIntervalFn) {
    this.send = send;
    this.setIntervalFn = setIntervalFn || setInterval;
    this.clearIntervalFn = clearIntervalFn || clearInterval;
    this.active = null;
    this.timer = null;
  }

  isActive() {
    return this.active !== null;
  }

  start(kind, dir) {
    if (this.active !== null) return false;
    this.active = {kind: kind, dir: dir};
    const msg = holdKindMessage(kind, dir);
    this.send(msg);
    this.timer = this.setIntervalFn(() => this.send(msg), HOLD_PERIOD_MS);
    return true;
  }

  stop() {
    if (this.active === null) return false;
    if (this.timer !== null) {
      this.clearIntervalFn(this.timer);
      this.timer = null;
    }
    this.active = null;
    return true;
  }
}

/**
 * 押している間だけ動くボタンへの結び付け。
 * pointerup / pointercancel / pointerleave で止める。
 * win / doc を渡せば、blur / ページが隠れたでも止める（既定は実物の window / document）。
 */
function attachHoldButton(el, sender, kind, dir, win, doc) {
  const stop = () => {
    sender.stop();
    if (el.classList) el.classList.remove('held');
  };
  el.addEventListener('pointerdown', (event) => {
    if (event && event.preventDefault) event.preventDefault();
    if (el.classList) el.classList.add('held');
    sender.start(kind, dir);
  });
  el.addEventListener('pointerup', stop);
  el.addEventListener('pointercancel', stop);
  el.addEventListener('pointerleave', stop);
  const w = win !== undefined ? win : (typeof window !== 'undefined' ? window : null);
  const d = doc !== undefined ? doc : (typeof document !== 'undefined' ? document : null);
  if (w && w.addEventListener) w.addEventListener('blur', stop);
  if (d && d.addEventListener) d.addEventListener('visibilitychange', () => {
    if (d.hidden) stop();
  });
}

/* --- ping の送り続け --- */

class PingSender {
  constructor(send, setIntervalFn, clearIntervalFn) {
    this.send = send;
    this.setIntervalFn = setIntervalFn || setInterval;
    this.clearIntervalFn = clearIntervalFn || clearInterval;
    this.timer = null;
  }

  isRunning() {
    return this.timer !== null;
  }

  start() {
    if (this.timer !== null) return false;
    this.send(pingMessage());
    this.timer = this.setIntervalFn(() => this.send(pingMessage()), PING_PERIOD_MS);
    return true;
  }

  stop() {
    if (this.timer === null) return false;
    this.clearIntervalFn(this.timer);
    this.timer = null;
    return true;
  }
}

/* --- 表示の文言 --- */

function triText(value) {
  if (value === true) return 'true';
  if (value === false) return 'false';
  return '分からない';
}

function boolText(value) {
  return value ? '押されている' : '離れている';
}

const REASON_TEXT = {
  LIMIT_DEPLOY: '展開位置のスイッチが押された（起こし過ぎ）',
  ANGLE_RANGE: '腕の角度が読めない',
  ESTOP: '非常停止',
  STALL: '回しているのに角度が変わらない',
  TIMEOUT: '動きが時間切れになった',
  SW_MISMATCH: 'スイッチと角度が食い違う',
  LIFT_LINK: '昇降部との通信が切れた',
  UI_LINK: '画面との通信が切れた',
};

function reasonText(reason) {
  if (!reason || reason === 'NONE') return '—';
  return REASON_TEXT[reason] || ('止まりました（理由が分かりません: ' + reason + ')');
}

/* --- DOM の結び付け（ブラウザだけ） --- */

let lastState = null;

function setText(id, text) {
  const el = document.getElementById(id);
  if (el) el.textContent = text;
}

function render(state) {
  lastState = state;
  setText('stState', state.state || '—');
  setText('opState', state.state || '—');
  setText('stAngle', state.angle_ok ? (Number(state.angle_deg).toFixed(1) + '°') : '読めない');
  setText('stAdc', String(state.adc));
  setText('stStowSw', boolText(state.stow_sw));
  setText('stDeploySw', boolText(state.deploy_sw));
  setText('stDuty', (Number(state.duty) * 100).toFixed(0) + ' %');
  setText('stReason', reasonText(state.reason));
  setText('stCal', state.calibrated ? '済んでいる' : '済んでいない');
  setText('stLiftLink', triText(state.link));
  setText('stLiftOut', triText(state.out));
  const stopbar = document.getElementById('stopbar');
  if (stopbar) {
    stopbar.textContent = state.reason && state.reason !== 'NONE' ? reasonText(state.reason) : '';
    stopbar.className = 'stopbar' + (state.reason && state.reason !== 'NONE' ? ' ng' : '');
  }
  const precheck = document.getElementById('precheckNote');
  if (precheck) {
    precheck.textContent = state.precheck_failed ? '昇降部が腕を覚えていない（昇降部に繋がっていないと起こせません）' : '';
    precheck.className = 'stopbar' + (state.precheck_failed ? ' warn' : '');
  }
  const liftBadge = document.getElementById('bLift');
  if (liftBadge) {
    liftBadge.textContent = '昇降部 link ' + triText(state.link) + ' / out ' + triText(state.out);
  }
}

function initDom() {
  const ws = new WebSocket((location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + '/ws/ui');
  const send = (msg) => {
    if (ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(msg));
  };
  const pingSender = new PingSender(send);
  const holdSender = new HoldSender(send);

  ws.addEventListener('open', () => {
    const badge = document.getElementById('bWs');
    if (badge) badge.className = 'badge ok';
    setText('bWs', '接続中');
    pingSender.start();
  });
  ws.addEventListener('close', () => {
    pingSender.stop();
    holdSender.stop();
    const badge = document.getElementById('bWs');
    if (badge) badge.className = 'badge ng';
    setText('bWs', '接続切れ');
  });
  ws.addEventListener('message', (event) => {
    try {
      render(JSON.parse(event.data));
    } catch (e) { /* 読めないものは捨てる */ }
  });

  const on = (id, event, fn) => {
    const el = document.getElementById(id);
    if (el) el.addEventListener(event, fn);
  };
  on('btnDeploy', 'click', () => send(gotoMessage('deploy')));
  on('btnStow', 'click', () => send(gotoMessage('stow')));
  on('btnStop', 'click', () => send(stopMessage()));
  on('btnEstop', 'click', () => send(estopMessage()));
  on('btnClear', 'click', () => send(clearMessage(lastState ? lastState.seq : 0)));
  on('btnCalStow', 'click', () => {
    const input = document.getElementById('stowAngle');
    send(calMessage('stow', input ? input.value : undefined));
  });
  on('btnCalLevel', 'click', () => {
    const input = document.getElementById('stowAngle');
    send(calMessage('level', input ? input.value : undefined));
  });

  const hold = (id, kind, dir) => {
    const el = document.getElementById(id);
    if (el) attachHoldButton(el, holdSender, kind, dir);
  };
  hold('holdRaise', 'hold', 'raise');
  hold('holdStow', 'hold', 'stow');
  hold('jogUp', 'jog', 'raise');
  hold('jogDown', 'jog', 'stow');
}

if (typeof document !== 'undefined' && typeof window !== 'undefined') {
  if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', initDom);
  } else {
    initDom();
  }
}

if (typeof module !== 'undefined' && module.exports) {
  module.exports = {
    HOLD_PERIOD_MS, PING_PERIOD_MS,
    gotoMessage, holdMessage, jogMessage, stopMessage, estopMessage,
    clearMessage, calMessage, pingMessage, holdKindMessage,
    HoldSender, PingSender, attachHoldButton,
    triText, boolText, reasonText,
  };
}
