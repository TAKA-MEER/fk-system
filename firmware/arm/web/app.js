/* ============================================================
   腕の画面（DetailedDesign-arm.md §5）。素の JavaScript。
   DOM に触れない部分（送る JSON の形・押している間の送信の
   開始と停止・ping・図の姿勢・押せない理由）は純関数／クラスに分け、Node の組み込みの
   試験（web/tests/web.test.js）で確かめる。

   ここで守ること
   1. 押している間だけ動く操作（hold・jog）は、押した瞬間に送り、
      100 ms ごとに送り続け、離したら（pointerup / pointercancel /
      pointerleave / blur / ページが隠れた）必ず止める。
   2. 押せないボタンは理由を出すだけで、何も送らない。
   3. ping を 200 ms ごとに送り続ける（接続の確かめ。途切れると止まる）。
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

/* --- 先端（詳細設計 §12） --- */

function tipMessage(dir) {
  return {t: 'tip', dir: dir};
}

// 接触の文言（tip_contact がオフなら「接触の検知なし」。§12.2）
function tipContactText(contact) {
  if (contact === null || contact === undefined) return '接触の検知なし';
  return contact ? '押されている' : '離れている';
}

// 距離の文言（オフ・読めなければ「—」）
function tipRangeText(rangeMm) {
  if (rangeMm === null || rangeMm === undefined) return '—';
  return Number(rangeMm) + ' mm';
}

/* --- 付いている機器（詳細設計 §11） --- */

const EQUIP_KEYS = ['stow_sw', 'deploy_sw', 'tip_drive', 'tip_contact', 'tip_range'];

const EQUIP_LABELS = {
  stow_sw: '格納位置のスイッチ',
  deploy_sw: '展開位置のスイッチ',
  tip_drive: '先端の上下',
  tip_contact: '先端の接触のスイッチ',
  tip_range: '先端の距離計',
};

// 押すと 5 つ全部を送る（§11.2。5 つそろったものだけ受けられる）
function equipMessage(equip) {
  const msg = {t: 'equip'};
  for (const key of EQUIP_KEYS) {
    msg[key] = equip ? Boolean(equip[key]) : true;
  }
  return msg;
}

// 付いていない機器の名前の一覧（空の配列は全部付いている）
function missingEquip(equip) {
  const missing = [];
  for (const key of EQUIP_KEYS) {
    if (equip && !equip[key]) missing.push(EQUIP_LABELS[key]);
  }
  return missing;
}

function missingEquipText(equip) {
  const missing = missingEquip(equip);
  return missing.length > 0 ? '付いていない機器があります: ' + missing.join('・') : '';
}

// 動いている間（PRECHECK・MOVING・先端が動いている間）は切り替えを受けない
// （ファーム側 §11.2・§12.2。画面は補助）
function canSendEquip(state) {
  const s = state && state.state;
  if (s === 'PRECHECK' || s === 'MOVING') return false;
  if (state && state.tip && state.tip.dir !== null && state.tip.dir !== undefined) return false;
  if (isMeasuring(state)) return false;  // 測定の流れの間も受けない（§13.2。ファーム側）
  return true;
}

/* --- 本システムからの指示と測定の流れ（詳細設計 §13） --- */

// 測定の流れの間か（phase が idle でないか）
function isMeasuring(state) {
  return !!(state && state.meas && state.meas.phase && state.meas.phase !== 'idle');
}

const MEAS_PHASE_TEXT = {
  idle: '待機',
  lower: '大まかに下げる',
  contact: '先端で当てる',
  saved: '値の保存',
  tip_up: '先端を上げる',
  raise_back: '昇降機を上げ戻す',
};

function measPhaseText(phase) {
  return MEAS_PHASE_TEXT[phase] || '—';
}

const MEAS_RESULT_TEXT = {
  done: '測れました',
  not_reached: '届かず（下げる量の上限）',
  no_contact: '当たらず（先端の上限）',
  stopped: '止めました',
  fault: '故障で止めました',
  rejected: '受け付けられませんでした',
};

function measResultText(result) {
  if (!result) return '—';
  return MEAS_RESULT_TEXT[result] || result;
}

/* --- 中間発表までの特例（DetailedDesign-arm §14） --- */

// meas_touch が false なら先端で当てずに止める（W-3）
function measTouchText(measTouch) {
  return measTouch ? '先端で当てる' : '当てずに止めます（中間発表までの特例）';
}

// 最後の流れで当てたか（touched が null なら流していない）
function measTouchedText(touched) {
  if (touched === null || touched === undefined) return '—';
  return touched ? '当てました' : '当てていません';
}

// 格納の確かめ（W-4）。stow_confirmed が立っている間は「格納は人が確かめた」
function stowConfirmedText(state) {
  if (state && state.stow_confirmed) return '格納は人が確かめた（中間発表までの特例）';
  if (state && state.stow_confirm_wait) return '格納の確かめ待ち（本システムの仮の画面で人が「格納を確かめた」を押すと格納したことになります）';
  return '—';
}

/* --- 警告の音（詳細設計 §16.4） --- */

// 鳴らすよう頼んでいるのに鳴っていないか（目立つ表示にする）
function warnIsAlert(state) {
  const w = state && state.warn;
  return !!(w && w.on && w.audible !== true);
}

// 状態の帯に出す文言。頼んでいない間（warn が無い・on でない）は何も出さない。
// 鳴っていないときは理由を付け、待ちの段では「2秒後に動きます」を付ける
function warnNoteText(state) {
  const w = state && state.warn;
  if (!w || !w.on) return '';
  let text = '';
  if (w.audible === true) {
    text = '警告の音: 鳴らしています';
  } else {
    text = '警告の音が鳴りません' + (w.reason ? '（' + w.reason + '）' : '');
  }
  if (w.preroll) text += '（2秒後に動きます）';
  return text;
}

// 測定の流れの間はドラム（展開・格納・起こす・格納する・寸動）のご操作を
// 受けない（§13.2。ファーム側。画面は補助）。止める・非常停止は受け付ける
function canSendDrum(state) {
  return !isMeasuring(state);
}

/* --- ファームのネットワーク経由の更新（DetailedDesign-arm §15.5） --- */

// 更新の途中（ArduinoOTA が loop を止めている間）は操作のボタンを無効にする。
// 再起動のあとは通常の再接続で消える
let isUpdating = false;
let updateNoteText = '';

function isUpdateFrame(msg) {
  return !!(msg && msg.t === 'update');
}

// update フレーム（{"t":"update","phase":"start"|"failed"}）の文言。
// start なら更新中、failed なら元に戻す
function updateText(phase) {
  if (phase === 'start') return 'ファームを更新中です。終わるとアームの制御器が再起動します';
  if (phase === 'failed') return '更新に失敗しました（前の版のまま動いています）';
  return '';
}

// update フレームを受け取ったら状態を変え、出す文言を返す
function applyUpdatePhase(phase) {
  isUpdating = phase === 'start';
  updateNoteText = updateText(phase);
  return updateNoteText;
}

function isUpdatingNow() {
  return isUpdating;
}

function holdKindMessage(kind, dir) {
  if (kind === 'jog') return jogMessage(dir);
  if (kind === 'tip') return tipMessage(dir);
  return holdMessage(dir);
}

/* --- 押している間の送信（開始と停止） --- */

// 既定のタイマ。setInterval をそのまま this.setIntervalFn に入れて呼ぶと、ブラウザでは
// this が window でないので「Illegal invocation」で落ちる（最初の 1 回だけ送られ、
// ping も hold も続かなかった）。呼ぶたびに大域の関数として呼び直す
function defaultSetInterval(fn, ms) {
  return setInterval(fn, ms);
}

function defaultClearInterval(id) {
  clearInterval(id);
}

class HoldSender {
  constructor(send, setIntervalFn, clearIntervalFn) {
    this.send = send;
    this.setIntervalFn = setIntervalFn || defaultSetInterval;
    this.clearIntervalFn = clearIntervalFn || defaultClearInterval;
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
 * blocked(el) が真なら（押せないとき）何も送らない。
 * win / doc を渡せば、blur / ページが隠れたでも止める（既定は実物の window / document）。
 */
function attachHoldButton(el, sender, kind, dir, win, doc, blocked) {
  const stop = () => {
    sender.stop();
    if (el.classList) el.classList.remove('held');
  };
  el.addEventListener('pointerdown', (event) => {
    if (event && event.preventDefault) event.preventDefault();
    if (blocked && blocked(el)) return;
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
    this.setIntervalFn = setIntervalFn || defaultSetInterval;
    this.clearIntervalFn = clearIntervalFn || defaultClearInterval;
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
  OVER_RAISE: '展開位置のスイッチが無い（角度が水平を少し越えた）',
  LIFT_LINK: '昇降部との通信が切れた',
  UI_LINK: '画面との通信が切れた',
  PC_LINK: '本システムとの通信が切れた',
};

function reasonText(reason) {
  if (!reason || reason === 'NONE') return '—';
  return REASON_TEXT[reason] || ('止まりました（理由が分かりません: ' + reason + ')');
}

/* --- 画面（DetailedDesign-arm §5.1） --- */

const STATE_TEXT = {
  BOOT: '起動中',
  IDLE: '止まっている',
  PRECHECK: '昇降部の確かめ待ち',
  MOVING: '動いている',
  HOLD: '保持している',
  FAULT: '止まりました（解除が要ります）',
  ESTOP: '非常停止中（解除が要ります）',
};

// 状態の言葉。IDLE で格納していれば「格納位置で待機」。知らない値はそのまま
function stateText(state) {
  const s = state && state.state;
  if (!s) return '—';
  if (s === 'IDLE' && state.stowed) return '格納位置で待機';
  return STATE_TEXT[s] || s;
}

// 解除が要るか（FAULT・ESTOP の間だけヘッダに「解除」を出す）
function needsClear(state) {
  const s = state && state.state;
  return s === 'FAULT' || s === 'ESTOP';
}

function angleText(state) {
  if (!state || !state.angle_ok) return '読めない';
  return Number(state.angle_deg).toFixed(1) + '°';
}

// 最初に状態を受けたとき、設定の「基準合わせ」を開くか（基準合わせが済んでいない）
function shouldOpenCal(state) {
  return !!state && state.calibrated === false;
}

function isTipMoving(state) {
  return !!(state && state.tip && state.tip.dir);
}

/* --- 押せない理由（判定はファーム側。画面は補助。null なら押せる） --- */

const CUT_TEXT = 'アームの制御器と切断しています';

// どの操作にも当てはまる理由（切断・更新中）
function commonWhy(state, env) {
  if (env && env.stale) return CUT_TEXT;
  if (env && env.updating) return 'ファームを更新中です';
  return null;
}

// 寸動（基準合わせが済んでいなくても動かせる）
function jogWhy(state, env) {
  const why = commonWhy(state, env);
  if (why) return why;
  if (needsClear(state)) return '先に「解除」を押してください';
  if (!canSendDrum(state)) return '本システムが測定しています';
  if (isTipMoving(state)) return '先端が動いています';
  return null;
}

// 展開・格納・起こす・格納する
function drumWhy(state, env) {
  const why = jogWhy(state, env);
  if (why) return why;
  if (state && state.calibrated === false) return '基準合わせが済んでいません（設定）';
  return null;
}

function tipWhy(dir, state, env) {
  const why = commonWhy(state, env);
  if (why) return why;
  if (state && state.equip && !state.equip.tip_drive) return '先端の上下が付いていません';
  if (!canSendDrum(state)) return '本システムが測定しています';
  const s = state && state.state;
  if (s === 'ESTOP' || (s === 'FAULT' && dir === 'down')) return '先に「解除」を押してください';
  if (s === 'PRECHECK' || s === 'MOVING') return '腕が動いています';
  if (dir === 'down' && state && state.tip && state.tip.contact === true) return '先端が触れています';
  return null;
}

// 停止・非常停止は、届くか分からないときも送る（配信は無線の詰まりで 1〜2 秒遅れることがある）。
// 送らないのは更新中だけ。warn は押したときに添える注意
function stopAction(env) {
  if (env && env.updating) return {send: false, warn: '押せません　ファームを更新中です'};
  if (env && env.stale) return {send: true, warn: '届いたか確かめられません。止まらなければ機体の非常停止ボタンを押してください'};
  return {send: true, warn: ''};
}

function equipWhy(state, env) {
  return commonWhy(state, env) || (canSendEquip(state) ? null : '動いている間は切り替えられません');
}

function calWhy(point, state, env) {
  const why = commonWhy(state, env);
  if (why) return why;
  if (point === 'stow' && state && state.equip && state.equip.stow_sw && !state.stow_sw) {
    return '格納位置のスイッチが押されていません';
  }
  return null;
}

/* --- ヘッダ --- */

// 起こす向きなら 1、下ろす向きなら -1、出力が無ければ 0
function armDirection(state) {
  const d = Number(state && state.duty);
  return d > 0 ? 1 : (d < 0 ? -1 : 0);
}

// 状態の札。止まっていれば出さない
function pillFor(state, env) {
  if (env && env.stale) return {text: '状態不明', tone: 'warn'};
  if (env && env.updating) return {text: '更新中', tone: 'warn'};
  if (!state) return {text: '', tone: ''};
  const s = state.state;
  if (s === 'ESTOP') return {text: '腕の非常停止中', tone: 'warn'};
  if (s === 'FAULT') return {text: '解除が要ります', tone: 'warn'};
  if (isMeasuring(state)) return {text: '測定中', tone: 'go'};
  if (s === 'PRECHECK') return {text: '昇降部の確かめ待ち', tone: 'go'};
  if (s === 'MOVING') {
    if (state.warn && state.warn.preroll) return {text: '2秒後に動きます', tone: 'go'};
    const d = armDirection(state);
    return {text: d > 0 ? '起こしています' : (d < 0 ? '格納しています' : '動いている'), tone: 'go'};
  }
  if (isTipMoving(state)) return {text: state.tip.dir === 'up' ? '先端を上げています' : '先端を下げています', tone: 'go'};
  if (s === 'BOOT') return {text: '起動中', tone: ''};
  return {text: '', tone: ''};
}

// ヘッダの下段に出す異常（平常は空）
function headerAlerts(state, env) {
  const alerts = [];
  if (env && env.updateNote) alerts.push({cls: 'ab', text: env.updateNote});
  if (env && env.stale && !env.updating) alerts.push({cls: 'ab', text: CUT_TEXT + '。つなぎ直しています'});
  if (!state || (env && env.stale)) return alerts;
  if (state.state === 'ESTOP') alerts.push({cls: 'em', text: '腕の非常停止'});
  else if (state.state === 'FAULT') alerts.push({cls: 'ab', text: '止まりました: ' + reasonText(state.reason)});
  const missing = missingEquip(state.equip);
  if (missing.length > 0) {
    // ほかの異常と並ぶときは数だけ（名前は設定にある）
    alerts.push({cls: 'ab', text: alerts.length > 0 ? '付いていない\n機器 ' + missing.length : missingEquipText(state.equip)});
  }
  return alerts;
}

const RECENT_FAULT_MS = 180000;  // 直近の異常を残す時間（hve・th と同じ）

function recentFaultText(recent, nowMs) {
  if (!recent || nowMs - recent.at >= RECENT_FAULT_MS) return '';
  const d = new Date(recent.at);
  const time = [d.getHours(), d.getMinutes(), d.getSeconds()].map((v) => String(v).padStart(2, '0')).join(':');
  return '直近の異常：' + recent.text + ' ' + time;
}

/* --- 主表示 --- */

// 図の下端の帯（上から最初に当てはまったもの）。切断はヘッダに出す
function bandFor(state, env) {
  if (!state || (env && env.stale)) return '';
  if (state.precheck_failed) return '昇降部が腕を覚えていないので、起こせません。昇降部とつながっているか確かめてください';
  if (warnIsAlert(state)) return warnNoteText(state);
  if (state.stow_confirm_wait) return '格納の確かめ待ち。本システムの仮の画面で「格納を確かめた」を押してください';
  if (state.meas && state.meas.tip_clear === false && !isMeasuring(state)) return '先端が下がったままです。「▲ 上げる」で上げてください';
  if (state.calibrated === false) return '基準合わせが済んでいません。設定の「基準合わせ」で合わせてください';
  return '';
}

// 機器の状態の一覧（mark: ok / ng / on / off / na）
function switchStat(pressed, fitted) {
  if (!fitted) return {mark: 'na', text: 'スイッチなし'};
  return pressed ? {mark: 'on', text: '押されている'} : {mark: 'off', text: '離れている'};
}

function liftStat(state) {
  if (state.link === false) return {mark: 'ng', text: '切れている'};
  if (state.link !== true) return {mark: 'na', text: '分からない'};
  if (state.out === true) return {mark: 'ok', text: '通信中（腕が出ている）'};
  if (state.out === false) return {mark: 'ok', text: '通信中（腕は格納）'};
  return {mark: 'ok', text: '通信中'};
}

function warnStat(state) {
  const w = state.warn;
  if (!w || !w.on) return {mark: 'na', text: '鳴らしていない'};
  return w.audible === true ? {mark: 'ok', text: '鳴らしている'} : {mark: 'ng', text: '鳴らない'};
}

// 測定の工程（通らない工程は skip。W-3 のとき当てる・先端を上げるを通らない）
const MEAS_STEPS = [
  ['lower', '大まかに下げる'], ['contact', '先端で当てる'], ['saved', '値の保存'], ['tip_up', '先端を上げる'], ['raise_back', '上げ戻す'],
];

function measSteps(state) {
  const meas = (state && state.meas) || {};
  const at = MEAS_STEPS.findIndex((s) => s[0] === meas.phase);
  const finished = at < 0 && meas.result === 'done';
  const noTouch = !!state && state.meas_touch === false;
  return MEAS_STEPS.map(([key, text], i) => {
    if (noTouch && (key === 'contact' || key === 'tip_up')) return {text, cls: 'skip'};
    if (i === at) return {text, cls: 'now'};
    return {text, cls: finished || i < at ? 'done' : ''};
  });
}

function measSummary(state) {
  if (!state) return '—';
  if (isMeasuring(state)) return '腕と先端のボタンは押せません。「停止する」は押せます';
  const meas = state.meas || {};
  if (meas.result) return '前の結果: ' + measResultText(meas.result);
  return state.meas_ready === false ? '距離計が付いていないので測れません' : '指示を待っています';
}

/* --- 機体の図（1 単位 5 mm。index.html の SVG と同じ寸法） --- */

const FIG = {
  mmPerUnit: 5,
  liftFullMm: 845,      // 昇降機の動く量（hve の lift_gauge_full_mm）
  reach: 337,           // 支点から測定器まで（機体の中心から 1760 mm）
  tipY: 47,             // 腕の軸から先端の下面まで
  tipTravel: 16,        // 先端の伸びの見た目の上限（実寸ではない。ストロークが未定 FK-V1）
  tipFullSteps: 4096,   // ARM_MEAS_TIP_MAX_STEPS
};

// 腕と一緒に回る座標 → 支点からの座標（90° が左向きの水平、0° が真下）
function rotateArm(x, y, angleDeg) {
  const r = -(90 - angleDeg) * Math.PI / 180;
  return {x: x * Math.cos(r) - y * Math.sin(r), y: x * Math.sin(r) + y * Math.cos(r)};
}

// 状態 → 図の姿勢。分からない値は null（推測の姿を描かない）
function figurePose(state) {
  const s = state || {};
  const num = (v) => (v === null || v === undefined || !Number.isFinite(Number(v)) ? null : Number(v));
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
  const lift = num(s.lift_height_mm);
  const angle = s.angle_ok ? num(s.angle_deg) : null;
  const tip = s.tip || {};
  const driven = !s.equip || s.equip.tip_drive !== false;
  const range = num(tip.range_mm);
  return {
    liftUnits: lift === null ? null : clamp(lift, 0, FIG.liftFullMm) / FIG.mmPerUnit,
    angle: angle === null ? null : clamp(angle, -10, 110),
    direction: s.state === 'MOVING' ? armDirection(s) : 0,
    tipUnits: driven ? clamp((num(tip.steps) || 0) / FIG.tipFullSteps, 0, 1) * FIG.tipTravel : 0,
    tipDir: tip.dir || null,
    rangeUnits: range === null ? null : range / FIG.mmPerUnit,
    contact: tip.contact === true,
  };
}

const STATE_TIMEOUT_MS = 1000;  // 状態がこの間届かなければ切断とみなす（hve の ui_state_timeout_ms）

function isStale(lastAtMs, nowMs) {
  return lastAtMs === null || nowMs - lastAtMs > STATE_TIMEOUT_MS;
}

/* --- DOM の結び付け（ブラウザだけ） --- */

let lastState = null;
let lastStateAt = null;   // 最後に状態を受けた時刻（切断したら null）
let lastEquipKey = null;  // チェックへ書き写した配信の equip（人が触っている途中では書き換えない）
let calOpenDecided = false;  // 設定の「基準合わせ」を最初に開くかを決めたか（その後は人の操作を上書きしない）
let recentFault = null;   // 直近の異常 {text, at}

const WARN_SVG = '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M12 3l10 18H2z"/><path d="M12 10v5"/><circle cx="12" cy="18" r=".6" fill="currentColor"/></svg>';

const $ = (id) => document.getElementById(id);

function setText(id, text) {
  const el = $(id);
  if (el && el.textContent !== text) el.textContent = text;
}

// 目印つきの文（文字は textContent で入れる。昇降部などから来た文字を HTML として読まない）
function setStat(id, stat) {
  const el = $(id);
  const key = stat.mark + stat.text;
  if (el.dataset.key === key) return;
  el.dataset.key = key;
  const mark = document.createElement('span');
  mark.className = 'mark ' + stat.mark;
  mark.textContent = {ok: '✓', ng: '×', na: '—'}[stat.mark] || '';
  el.replaceChildren(mark, stat.text);
}

function alertEl(tag, cls, text, icon) {
  const el = document.createElement(tag);
  el.className = cls;
  if (icon) el.innerHTML = WARN_SVG;
  const span = document.createElement('span');
  span.textContent = text;
  el.append(span);
  return el;
}

function currentEnv() {
  return {stale: isStale(lastStateAt, performance.now()), updating: isUpdating, updateNote: updateNoteText};
}

/* 固定の大きさの画面を、縦横比を保って拡大する（hve と同じ） */
function fit() {
  const app = $('app');
  const portrait = innerWidth < innerHeight;
  app.classList.toggle('portrait', portrait);
  const k = Math.min(innerWidth / (portrait ? 960 : 1280), innerHeight / (portrait ? 1280 : 720));
  app.style.transform = 'scale(' + k + ')';
}

/* 押せない理由の吹き出し */
let whyEl = null;
let whyTimer = 0;

function setWhy(id, why) {
  const el = $(id);
  el.classList.toggle('dis', !!why);
  el.setAttribute('aria-disabled', why ? 'true' : 'false');
  el.dataset.why = why || '';
}

// 押せなければ理由を出して true
function blocked(el) {
  if (!el.dataset.why) return false;
  showBubble(el, '押せません　' + el.dataset.why);
  return true;
}

function showBubble(el, text) {
  const app = $('app');
  if (whyEl) whyEl.remove();
  whyEl = document.createElement('div');
  whyEl.className = 'why';
  whyEl.setAttribute('role', 'status');
  whyEl.textContent = text;
  app.append(whyEl);
  const a = app.getBoundingClientRect();
  const r = el.getBoundingClientRect();
  const k = a.width / app.offsetWidth;
  const left = Math.min((r.left - a.left) / k, app.offsetWidth - whyEl.offsetWidth - 12);
  const above = (r.top - a.top) / k - whyEl.offsetHeight - 10;
  whyEl.style.left = left + 'px';
  whyEl.style.top = (above < 4 ? (r.bottom - a.top) / k + 10 : above) + 'px';
  clearTimeout(whyTimer);
  whyTimer = setTimeout(() => whyEl.remove(), 2500);
}

function renderHeader(state, env) {
  const pill = pillFor(state, env);
  setText('statePill', pill.text);
  $('statePill').dataset.tone = pill.tone;
  const alerts = headerAlerts(state, env);
  const now = Date.now();
  // 付いていない機器は異常ではなく構成なので、直近の異常には残さない
  const fault = alerts.find((a) => !a.text.startsWith('付いていない'));
  // 開いてから一度も状態を受けていない間の「切断」は、異常ではなくつなぎ始め
  if (fault && state) recentFault = {text: fault.text, at: now};
  const past = alerts.length === 0 ? recentFaultText(recentFault, now) : '';
  const key = JSON.stringify([alerts, past]);
  const box = $('faultBox');
  if (box.dataset.key !== key) {
    box.dataset.key = key;
    box.replaceChildren(...alerts.map((a) => alertEl('div', 'al ' + a.cls, a.text, true)),
      ...(past ? [alertEl('div', 'al past', past, false)] : []));
  }
  $('btnClear').hidden = !needsClear(state) || env.stale;
}

const ARROW_UP = 'M0 -20L15 4H-15Z';

function renderFigure(state, env) {
  const pose = figurePose(state);
  const fig = $('fig');
  const lift = pose.liftUnits === null ? 0 : pose.liftUnits;
  const known = pose.angle !== null;
  fig.classList.toggle('nolift', pose.liftUnits === null);
  fig.classList.toggle('moving', pose.direction !== 0);
  fig.classList.toggle('lowering', pose.direction < 0);
  fig.classList.toggle('tipmoving', !!pose.tipDir);
  fig.classList.toggle('contact', pose.contact);
  $('figLift').style.transform = 'translateY(' + -lift + 'px)';
  $('figLiftMark').style.transform = 'translateY(' + -lift + 'px)';
  setText('figLiftText', pose.liftUnits === null ? '高さ不明' : Math.round(state.lift_height_mm) + ' mm');

  // 腕の動く範囲（真下〜水平）
  const at = (angle, r) => rotateArm(-r, 0, angle);
  const arc = (a0, a1, r) => {
    const p = at(a0, r);
    const q = at(a1, r);
    return 'M' + p.x + ' ' + p.y + 'A' + r + ' ' + r + ' 0 0 ' + (a1 > a0 ? 1 : 0) + ' ' + q.x + ' ' + q.y;
  };
  $('figArc').setAttribute('d', arc(14, 90, FIG.reach));
  $('figArm').style.display = known ? '' : 'none';
  $('figRope').style.display = known ? '' : 'none';
  $('figUnknown').style.display = known ? 'none' : '';
  $('figUnknown').querySelector('path').setAttribute('d', arc(14, 90, FIG.reach) + 'L0 0Z');
  $('figUnknown').querySelector('text').textContent = state && state.calibrated === false ? '基準合わせ前' : '角度が読めない';
  const shown = known ? pose.angle : 90;
  $('figArm').style.transform = 'rotate(' + -(90 - shown) + 'deg)';
  const ropeEnd = rotateArm(-250, -11, shown);
  $('figRope').setAttribute('d', 'M30 -52L-6 -40L' + ropeEnd.x + ' ' + ropeEnd.y);

  // 動いている向き（腕の先の少し内側に、進む向きの矢印）
  let dirPath = '';
  let headPath = '';
  if (known && pose.direction !== 0) {
    const d = pose.direction;
    dirPath = arc(shown + d * 7, shown + d * 17, 215);
    const tip = at(shown + d * 23, 215);
    const b1 = at(shown + d * 17, 198);
    const b2 = at(shown + d * 17, 232);
    headPath = 'M' + tip.x + ' ' + tip.y + 'L' + b1.x + ' ' + b1.y + 'L' + b2.x + ' ' + b2.y + 'Z';
  }
  $('figDir').setAttribute('d', dirPath);
  $('figDirHead').setAttribute('d', headPath);

  // 先端・距離。距離の線は腕と一緒に回し、文字だけは回さない
  $('figTip').style.transform = 'translateY(' + pose.tipUnits + 'px)';
  const face = FIG.tipY + pose.tipUnits;
  const hasRange = known && pose.rangeUnits !== null;
  $('figBeam').setAttribute('d', hasRange ? 'M-337 ' + face + 'v' + pose.rangeUnits : '');
  $('figSurface').setAttribute('d', hasRange ? 'M-362 ' + (face + pose.rangeUnits + 3) + 'h50' : '');
  const label = rotateArm(-337, 0, shown);
  const text = !known ? '' : (pose.contact ? '接触' : (hasRange ? Math.round(state.tip.range_mm) + ' mm' : ''));
  const range = $('figRange');
  range.textContent = text;
  // 水平に近ければ先端の右（腕の下）、垂れていれば先端の左上。床の下・枠の外へ出さない
  range.setAttribute('x', Math.max(label.x + (shown > 60 ? 84 : -30), -335));
  range.setAttribute('y', Math.min(label.y + (shown > 60 ? 70 : -40), 330 + lift));
  const tipArrow = $('figTipDir');
  tipArrow.setAttribute('d', known && pose.tipDir ? ARROW_UP : '');
  const beside = rotateArm(-296, 34, shown);
  tipArrow.setAttribute('transform', 'translate(' + beside.x + ' ' + beside.y + ') rotate(' +
    (-(90 - shown) + (pose.tipDir === 'down' ? 180 : 0)) + ')');
  document.querySelector('.armmain').classList.toggle('stale', env.stale);
}

function setBig(id, value, unit) {
  const el = $(id);
  const key = value + '|' + (unit || '');
  if (el.dataset.key === key) return;
  el.dataset.key = key;
  el.className = /\d/.test(value) ? '' : 'none';
  el.textContent = value;
  if (unit) {
    const small = document.createElement('small');
    small.textContent = unit;
    el.append(small);
  }
}

function renderMain(state, env, holding) {
  renderFigure(state, env);
  const band = bandFor(state, env);
  const bandEl = $('band');
  if (bandEl.dataset.key !== band) {
    bandEl.dataset.key = band;
    bandEl.replaceChildren(...(band ? [alertEl('span', 'al', band, true)] : []));
    bandEl.classList.toggle('show', !!band);
  }
  const equip = (state && state.equip) || {};
  const tip = (state && state.tip) || {};
  if (state) {
    setText('stText', needsClear(state) ? '止まっている' : stateText(state));
    setStat('stStow', switchStat(state.stow_sw, equip.stow_sw));
    setStat('stDeploy', switchStat(state.deploy_sw, equip.deploy_sw));
    setStat('stContact', switchStat(tip.contact, equip.tip_contact));
    setStat('stLift', liftStat(state));
    setStat('stPc', state.pc_link ? {mark: 'ok', text: '通信中'} : {mark: 'na', text: 'つながっていない'});
    setStat('stWarn', warnStat(state));
  }
  setBig('angleText', !state || env.stale ? '—' : angleText(state));
  const hasRange = state && !env.stale && tip.range_mm !== null && tip.range_mm !== undefined;
  setBig('rangeText', hasRange ? String(tip.range_mm) : (equip.tip_range === false ? '距離計なし' : '—'), hasRange ? 'mm' : '');

  const measuring = isMeasuring(state);
  $('flow').classList.toggle('active', measuring);
  setText('flowText', measSummary(state));
  const steps = measSteps(state);
  const key = JSON.stringify(steps);
  if ($('flowSteps').dataset.key !== key) {
    $('flowSteps').dataset.key = key;
    $('flowSteps').replaceChildren(...steps.map((s) => {
      const li = document.createElement('li');
      li.textContent = s.text;
      li.className = s.cls;
      if (s.cls === 'now') li.setAttribute('aria-current', 'step');
      return li;
    }));
  }

  // トグル。塗るのは「次に押すと効く」側だけ
  const drum = drumWhy(state, env);
  const common = commonWhy(state, env);
  const s = state && state.state;
  const moving = s === 'MOVING' || s === 'PRECHECK' || measuring || isTipMoving(state);
  setWhy('btnDeploy', drum);
  setWhy('btnStow', drum);
  setWhy('btnClear', common);
  $('btnDeploy').classList.toggle('can', !drum && !moving && !state.deployed);
  $('btnStow').classList.toggle('can', !drum && !moving && !state.stowed);
  $('btnStop').classList.toggle('can', !common && moving);
  setWhy('holdRaise', drum);
  setWhy('holdStow', drum);
  setWhy('tipUp', tipWhy('up', state, env));
  setWhy('tipDown', tipWhy('down', state, env));
  // 自分で動いている間だけ緑の枠（押している間だけの操作では出さない）
  $('app').classList.toggle('auto', !env.stale && !holding && (s === 'MOVING' || s === 'PRECHECK' || measuring));
}

function renderSettings(state, env) {
  const jog = jogWhy(state, env);
  setWhy('jogUp', jog);
  setWhy('jogDown', jog);
  setWhy('btnCalStow', calWhy('stow', state, env));
  setWhy('btnCalLevel', calWhy('level', state, env));
  setWhy('btnEquip', equipWhy(state, env));
  if (!state) return;
  const mm = (v) => (v === undefined || v === null ? '—' : v + ' mm');
  const or = (v) => (v === undefined || v === null ? '—' : String(v));
  const equip = state.equip || {};
  const meas = state.meas || {};
  const tip = state.tip || {};
  setText('calSummary', state.calibrated ? '済んでいる' : '済んでいない');
  setText('calAngle', angleText(state));
  setText('calAdc', or(state.adc));
  setText('calNote', equip.stow_sw === false
    ? '格納位置のスイッチが無いので、格納位置にあることを目で確かめてから押す。'
    : '格納位置のスイッチが押されているときだけ保存できる。');
  setText('equipNote', state.equip_rejected ? '動いている間は切り替えられません。止めてから押してください。' : '');
  setText('measPhase', measPhaseText(meas.phase));
  setText('measResult', measResultText(meas.result));
  setText('measReason', meas.reason || '—');
  setText('measStart', mm(meas.start_height_mm));
  setText('measLowered', mm(meas.lowered_mm));
  setText('measTipSteps', or(meas.tip_steps));
  setText('measId', or(meas.id));
  setText('measTipClear', meas.tip_clear === undefined ? '—' : (meas.tip_clear ? '上がっている' : '下がったまま'));
  setText('measTouch', measTouchText(state.meas_touch));
  setText('measTouched', measTouchedText(meas.touched));
  setText('stowConfirmed', stowConfirmedText(state));
  setText('stState', state.state || '—');
  setText('stAngle', angleText(state));
  setText('stAdc', or(state.adc));
  setText('stStowSw', equip.stow_sw === false ? '付いていない' : boolText(state.stow_sw));
  setText('stDeploySw', equip.deploy_sw === false ? '付いていない' : boolText(state.deploy_sw));
  setText('stDuty', (Number(state.duty) * 100).toFixed(0) + ' %');
  setText('stReason', reasonText(state.reason));
  setText('stTipSteps', or(tip.steps));
  setText('stStowed', state.stowed ? '格納し終えている' : '格納していない');
  setText('stDeployed', state.deployed ? '展開している' : '展開していない');
  setText('stLiftLink', state.link === true ? 'つながっている' : (state.link === false ? '切れている' : '分からない'));
  setText('stLiftOut', state.out === true ? '出ている' : (state.out === false ? '格納' : '分からない'));
  // チェックの初期値は配信された equip（配信が変わったときだけ上書きし、
  // 人が触っている途中では書き換えない）
  if (state.equip) {
    const key = EQUIP_KEYS.map((k) => (state.equip[k] ? '1' : '0')).join('');
    if (key !== lastEquipKey) {
      lastEquipKey = key;
      for (const k of EQUIP_KEYS) $('eq_' + k).checked = Boolean(state.equip[k]);
    }
  }
}

function readEquipChecks() {
  const equip = {};
  for (const k of EQUIP_KEYS) equip[k] = Boolean($('eq_' + k).checked);
  return equip;
}

const RECONNECT_MS = 1000;  // 切れたらこの間を置いてつなぎ直す（ファームの書き込み・再起動のあとも使えるように）
const TICK_MS = 250;        // 状態が届かないことに気づくための描き直し

function initDom() {
  let ws = null;
  const send = (msg) => {
    if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(msg));
  };
  const pingSender = new PingSender(send);
  const holdSender = new HoldSender(send);

  const renderAll = () => {
    const env = currentEnv();
    renderHeader(lastState, env);
    renderMain(lastState, env, holdSender.isActive());
    renderSettings(lastState, env);
  };

  const stopHold = () => {
    holdSender.stop();
    for (const el of document.querySelectorAll('.held')) el.classList.remove('held');
  };

  const showScreen = (settings) => {
    stopHold();  // 画面を切り替えたら、押している途中でも止める（§5.1）
    $('scMain').classList.toggle('show', !settings);
    $('scSet').classList.toggle('show', settings);
    setText('screenName', settings ? '設定' : '腕');
  };
  const showSection = (name) => {
    stopHold();
    for (const b of document.querySelectorAll('#secList button')) b.classList.toggle('on', b.dataset.sec === name);
    for (const p of document.querySelectorAll('.pane')) p.classList.toggle('show', p.dataset.pane === name);
  };

  const connect = () => {
    ws = new WebSocket((location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + '/ws/ui');
    ws.addEventListener('open', () => pingSender.start());
    ws.addEventListener('close', () => {
      pingSender.stop();
      stopHold();
      lastStateAt = null;
      renderAll();
      setTimeout(connect, RECONNECT_MS);
    });
    ws.addEventListener('message', (event) => {
      let msg = null;
      try { msg = JSON.parse(event.data); } catch (e) { return; /* 読めないものは捨てる */ }
      if (isUpdateFrame(msg)) {
        applyUpdatePhase(msg.phase);  // 更新の途中（§15.5）。状態の配信とは別枠
      } else if (msg && msg.state) {
        // 更新のあとに起き直すとつながりが切れるので、切断のあとに状態が来たら更新中を解く
        if (lastStateAt === null && updateNoteText) applyUpdatePhase('');
        lastState = msg;
        lastStateAt = performance.now();
        if (!calOpenDecided) {
          calOpenDecided = true;
          if (shouldOpenCal(msg)) { showScreen(true); showSection('cal'); }
        }
      }
      renderAll();
    });
  };

  const press = (id, message) => {
    const el = $(id);
    el.addEventListener('click', () => {
      if (!blocked(el)) send(message());
    });
  };
  press('btnDeploy', () => gotoMessage('deploy'));
  press('btnStow', () => gotoMessage('stow'));
  const pressStop = (id, message) => $(id).addEventListener('click', () => {
    const action = stopAction(currentEnv());
    if (action.send) send(message());
    if (action.warn) showBubble($(id), action.warn);
  });
  pressStop('btnStop', stopMessage);
  pressStop('btnEstop', estopMessage);
  press('btnClear', () => clearMessage(lastState ? lastState.seq : 0));
  press('btnCalStow', () => calMessage('stow', $('stowAngle').value));
  press('btnCalLevel', () => calMessage('level', $('stowAngle').value));
  press('btnEquip', () => equipMessage(readEquipChecks()));

  const hold = (id, kind, dir) => attachHoldButton($(id), holdSender, kind, dir, undefined, undefined, blocked);
  hold('holdRaise', 'hold', 'raise');
  hold('holdStow', 'hold', 'stow');
  hold('jogUp', 'jog', 'raise');
  hold('jogDown', 'jog', 'stow');
  hold('tipUp', 'tip', 'up');
  hold('tipDown', 'tip', 'down');

  $('openSettings').addEventListener('click', () => showScreen(true));
  $('setBack').addEventListener('click', () => showScreen(false));
  for (const b of document.querySelectorAll('#secList button')) b.addEventListener('click', () => showSection(b.dataset.sec));
  document.addEventListener('contextmenu', (event) => event.preventDefault());  // 長押しのメニューで指が離れた扱いにしない
  window.addEventListener('resize', fit);
  fit();
  renderAll();
  connect();
  setInterval(renderAll, TICK_MS);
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
    clearMessage, calMessage, pingMessage, tipMessage, tipContactText, tipRangeText,
    holdKindMessage, equipMessage,
    EQUIP_KEYS, EQUIP_LABELS, missingEquip, missingEquipText, canSendEquip,
    isMeasuring, measPhaseText, measResultText, canSendDrum,
    measTouchText, measTouchedText, stowConfirmedText,
    isUpdateFrame, updateText, applyUpdatePhase, isUpdatingNow,
    HoldSender, PingSender, attachHoldButton,
    boolText, reasonText,
    STATE_TEXT, stateText, needsClear, angleText, shouldOpenCal,
    warnIsAlert, warnNoteText,
    drumWhy, jogWhy, tipWhy, equipWhy, calWhy, stopAction,
    pillFor, headerAlerts, recentFaultText, RECENT_FAULT_MS, bandFor,
    switchStat, liftStat, warnStat, measSteps, measSummary,
    FIG, rotateArm, figurePose, isStale, STATE_TIMEOUT_MS,
  };
}
