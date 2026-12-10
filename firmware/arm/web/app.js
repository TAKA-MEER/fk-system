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
  OVER_RAISE: '展開位置のスイッチが無い（角度が水平を少し越えた）',
  LIFT_LINK: '昇降部との通信が切れた',
  UI_LINK: '画面との通信が切れた',
  PC_LINK: '本システムとの通信が切れた',
};

function reasonText(reason) {
  if (!reason || reason === 'NONE') return '—';
  return REASON_TEXT[reason] || ('止まりました（理由が分かりません: ' + reason + ')');
}

/* --- 画面の並び（DetailedDesign-arm §5.1） --- */

const STATE_TEXT = {
  BOOT: '起動中',
  IDLE: '止まっている',
  PRECHECK: '昇降部の確かめ待ち',
  MOVING: '動いている',
  HOLD: '保持している',
  FAULT: '止まりました（解除が要ります）',
  ESTOP: '非常停止中（解除が要ります）',
};

// 状態の帯の大きな言葉。IDLE で格納していれば「格納位置で待機」。知らない値はそのまま
function stateText(state) {
  const s = state && state.state;
  if (!s) return '—';
  if (s === 'IDLE' && state.stowed) return '格納位置で待機';
  return STATE_TEXT[s] || s;
}

// 解除が要るか（FAULT・ESTOP の間だけ帯の中に「解除」を出す）
function needsClear(state) {
  const s = state && state.state;
  return s === 'FAULT' || s === 'ESTOP';
}

// 状態の帯の色の種類
function statusKind(state) {
  const s = state && state.state;
  if (needsClear(state)) return 'fault';
  if (s === 'MOVING' || s === 'PRECHECK') return 'moving';
  if (s === 'IDLE' || s === 'HOLD') return 'ready';
  return '';
}

// 角度の棒の割合（0〜100°をそのまま 0〜100 %。読めなければ 0）
function angleFillPercent(state) {
  if (!state || !state.angle_ok) return 0;
  const a = Number(state.angle_deg);
  if (!Number.isFinite(a)) return 0;
  return Math.max(0, Math.min(100, a));
}

function angleText(state) {
  if (!state || !state.angle_ok) return '読めない';
  return Number(state.angle_deg).toFixed(1) + '°';
}

// 格納／展開しているか（状態の帯の小さな言葉）
function posText(state) {
  if (!state) return '';
  if (state.stowed) return '格納している';
  if (state.deployed) return '展開している';
  return '';
}

// 測定の流れの欄を出すか（流れの間・結果がある・格納の確かめ待ち／確かめ済み）
function showMeasCard(state) {
  if (!state) return false;
  if (isMeasuring(state)) return true;
  if (state.meas && state.meas.result) return true;
  return !!(state.stow_confirm_wait || state.stow_confirmed);
}

// 最初に状態を受けたとき、予備の操作と基準合わせを開くか（基準合わせが済んでいない）
function shouldOpenCalFolds(state) {
  return !!state && state.calibrated === false;
}

function liftLinkWord(value) {
  if (value === true) return 'つながっている';
  if (value === false) return '切れ';
  return '分からない';
}

// 見出しの昇降部の印
function liftBadgeText(state) {
  const link = state ? state.link : null;
  let text = '昇降部 ' + liftLinkWord(link);
  if (link === true) {
    if (state.out === true) text += '・腕が出ていると覚えている';
    else if (state.out === false) text += '・腕は格納と覚えている';
  }
  return text;
}

/* --- DOM の結び付け（ブラウザだけ） --- */

let lastState = null;
let lastEquipKey = null;  // チェックへ書き写した配信の equip（人が触っている途中では書き換えない）
let foldsInitialized = false;  // 折りたたみを最初に開くかを決めたか（その後は人の開け閉めを上書きしない）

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
  // 状態の帯（§5.1）
  setText('stateText', stateText(state));
  setText('posText', posText(state));
  setText('angleText', angleText(state));
  const fill = document.getElementById('angleFill');
  if (fill) fill.style.width = angleFillPercent(state) + '%';
  const band = document.getElementById('statusBand');
  if (band) {
    const kind = statusKind(state);
    band.className = 'statusband' + (kind ? ' ' + kind : '');
  }
  const faultLine = document.getElementById('faultLine');
  if (faultLine) faultLine.hidden = !needsClear(state);
  setText('faultReason', reasonText(state.reason));
  setText('calSummary', state.calibrated ? '済んでいる' : '済んでいない');
  const precheck = document.getElementById('precheckNote');
  if (precheck) {
    precheck.textContent = state.precheck_failed ? '昇降部が腕を覚えていない（昇降部に繋がっていないと起こせません）' : '';
    precheck.className = 'stopbar' + (state.precheck_failed ? ' warn' : '');
  }
  // 警告の音（§16.4）。鳴らしていない間は何も出さない
  const warnNote = document.getElementById('warnNote');
  if (warnNote) {
    const text = warnNoteText(state);
    warnNote.textContent = text;
    warnNote.className = 'stopbar' + (warnIsAlert(state) ? ' ng' : (text ? ' warn' : ''));
    warnNote.hidden = !text;
  }
  const liftBadge = document.getElementById('bLift');
  if (liftBadge) {
    liftBadge.textContent = liftBadgeText(state);
    liftBadge.className = 'badge' + (state.link === true ? ' ok' : (state.link === false ? ' ng' : ''));
  }
  const measCard = document.getElementById('measCard');
  if (measCard) measCard.hidden = !showMeasCard(state);
  if (!foldsInitialized) {
    foldsInitialized = true;
    if (shouldOpenCalFolds(state)) {
      for (const id of ['foldSpare', 'foldCal']) {
        const el = document.getElementById(id);
        if (el) el.open = true;
      }
    }
  }
  const pcBadge = document.getElementById('bPc');
  if (pcBadge) {
    pcBadge.textContent = '本システム ' + (state.pc_link ? '接続中' : '切れ');
    pcBadge.className = 'badge' + (state.pc_link ? ' ok' : ' ng');
  }
  setText('stStowed', state.stowed ? '格納し終えています' : '格納していません');
  setText('stDeployed', state.deployed ? '展開しています' : '展開していません');
  const meas = state.meas || {};
  setText('measPhase', measPhaseText(meas.phase));
  setText('measResult', measResultText(meas.result));
  setText('measReason', meas.reason || '—');
  setText('measStart', meas.start_height_mm === undefined ? '—' : String(meas.start_height_mm) + ' mm');
  setText('measLowered', meas.lowered_mm === undefined ? '—' : String(meas.lowered_mm) + ' mm');
  setText('measTipSteps', meas.tip_steps === undefined ? '—' : String(meas.tip_steps));
  setText('measId', meas.id === null || meas.id === undefined ? '—' : String(meas.id));
  setText('measTipClear', meas.tip_clear === undefined ? '—' : (meas.tip_clear ? '上がっています' : '下がったまま'));
  setText('measTouch', measTouchText(state.meas_touch));
  setText('measTouched', measTouchedText(meas.touched));
  setText('stowConfirmed', state.stow_confirmed || state.stow_confirm_wait ? stowConfirmedText(state) : '');
  // ファームの更新中（§15.5）は画面の上に「更新中」を出し、操作のボタンを無効にする。
  // failed なら文言を出して元に戻す
  const updateNote = document.getElementById('updateNote');
  if (updateNote) {
    updateNote.textContent = updateNoteText;
    updateNote.className = 'stopbar' + (isUpdating ? ' warn' : (updateNoteText ? ' ng' : ''));
    updateNote.hidden = !updateNoteText;
  }
  // 測定の流れの間はドラムのボタンと先端のボタンを押せなくする（判定はファーム側 §13.2）
  // 更新中も全部押せなくする（再起動のあとは通常の再接続で消える）
  const drumOk = canSendDrum(state) && !isUpdating;
  for (const id of ['btnDeploy', 'btnStow', 'holdRaise', 'holdStow', 'jogUp', 'jogDown']) {
    const btn = document.getElementById(id);
    if (btn) btn.disabled = !drumOk;
  }
  for (const id of ['btnStop', 'btnEstop', 'btnClear', 'btnCalStow', 'btnCalLevel']) {
    const btn = document.getElementById(id);
    if (btn) btn.disabled = isUpdating;
  }
  const measNote = document.getElementById('measNote');
  if (measNote) {
    measNote.textContent = isMeasuring(state)
      ? '本システムが測定の流れを行っています。ドラムと先端のボタンは押せません（止める・非常停止は受け付けます）。'
      : '';
    measNote.className = 'stopbar' + (isMeasuring(state) ? ' warn' : '');
  }
  // 先端の欄（§12.5）。tip_drive オフならボタンを押せなくする
  const tip = state.tip || {};
  setText('tipState', tip.dir === 'up' ? '上げている' : (tip.dir === 'down' ? '下げている' : '止まっている'));
  setText('stTipContact', tipContactText(tip.contact));
  setText('stTipRange', tipRangeText(tip.range_mm));
  setText('stTipSteps', String(tip.steps === undefined ? '—' : tip.steps));
  const tipDriven = state.equip && state.equip.tip_drive;
  const tipNote = document.getElementById('tipNote');
  if (tipNote) {
    tipNote.textContent = (state.equip && !state.equip.tip_drive) ? '先端の上下が付いていないので動かせません' : '';
    tipNote.className = 'stopbar' + ((state.equip && !state.equip.tip_drive) ? ' warn' : '');
  }
  const tipCard = document.getElementById('tipCard');
  if (tipCard) tipCard.style.opacity = tipDriven === false ? '0.55' : '';
  for (const id of ['tipUp', 'tipDown']) {
    const btn = document.getElementById(id);
    if (btn) btn.disabled = tipDriven === false || !canSendDrum(state) || isUpdating;
  }
  // 付いていない機器の上端の表示（§11.4）。全部付いていなければ色を変えて出し続ける
  const banner = document.getElementById('equipBanner');
  if (banner) {
    const text = missingEquipText(state.equip);
    banner.textContent = text;
    banner.className = 'equipbar' + (text ? ' ng' : '');
    banner.hidden = !text;
  }
  // 動いている間は「切り替える」を押せなくする（§11.4）
  const btnEquip = document.getElementById('btnEquip');
  if (btnEquip) {
    btnEquip.disabled = !canSendEquip(state) || isUpdating;
  }
  const equipNote = document.getElementById('equipNote');
  if (equipNote) {
    equipNote.textContent = state.equip_rejected ? '動いている間は切り替えられません。止めてから押してください。' : '';
    equipNote.className = 'stopbar' + (state.equip_rejected ? ' warn' : '');
  }
  // チェックの初期値は配信された equip（配信が変わったときだけ上書きし、
  // 人が触っている途中では書き換えない）
  if (state.equip) {
    const key = EQUIP_KEYS.map((k) => (state.equip[k] ? '1' : '0')).join('');
    if (key !== lastEquipKey) {
      lastEquipKey = key;
      for (const k of EQUIP_KEYS) {
        const el = document.getElementById('eq_' + k);
        if (el) el.checked = Boolean(state.equip[k]);
      }
    }
  }
}

function readEquipChecks() {
  const equip = {};
  for (const k of EQUIP_KEYS) {
    const el = document.getElementById('eq_' + k);
    equip[k] = el ? Boolean(el.checked) : true;
  }
  return equip;
}

const RECONNECT_MS = 1000;  // 切れたらこの間を置いてつなぎ直す（ファームの書き込み・再起動のあとも使えるように）

function initDom() {
  let ws = null;
  const send = (msg) => {
    if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(msg));
  };
  const pingSender = new PingSender(send);
  const holdSender = new HoldSender(send);

  const connect = () => {
    ws = new WebSocket((location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + '/ws/ui');
    ws.addEventListener('open', () => {
      const badge = document.getElementById('bWs');
      if (badge) badge.className = 'badge ok';
      setText('bWs', '画面 つながっている');
      pingSender.start();
    });
    ws.addEventListener('close', () => {
      pingSender.stop();
      holdSender.stop();
      const badge = document.getElementById('bWs');
      if (badge) badge.className = 'badge ng';
      setText('bWs', '画面 切れ（つなぎ直しています）');
      setTimeout(connect, RECONNECT_MS);
    });
    ws.addEventListener('message', (event) => {
      try {
        const msg = JSON.parse(event.data);
        if (isUpdateFrame(msg)) {
          // 更新の途中（§15.5）。状態の配信とは別枠なので render しない
          applyUpdatePhase(msg.phase);
          const updateNote = document.getElementById('updateNote');
          if (updateNote) {
            updateNote.textContent = updateNoteText;
            updateNote.className = 'stopbar' + (isUpdating ? ' warn' : (updateNoteText ? ' ng' : ''));
            updateNote.hidden = !updateNoteText;
          }
          if (lastState) render(lastState);  // ボタンの無効をすぐ効かせる
          return;
        }
        render(msg);
      } catch (e) { /* 読めないものは捨てる */ }
    });
  };
  connect();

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
  on('btnEquip', 'click', () => send(equipMessage(readEquipChecks())));

  const hold = (id, kind, dir) => {
    const el = document.getElementById(id);
    if (el) attachHoldButton(el, holdSender, kind, dir);
  };
  hold('holdRaise', 'hold', 'raise');
  hold('holdStow', 'hold', 'stow');
  hold('jogUp', 'jog', 'raise');
  hold('jogDown', 'jog', 'stow');
  hold('tipUp', 'tip', 'up');
  hold('tipDown', 'tip', 'down');

  // 予備の操作の折りたたみを閉じたら、押している途中でも止める（§5.1）
  const spare = document.getElementById('foldSpare');
  if (spare) spare.addEventListener('toggle', () => {
    if (!spare.open) {
      holdSender.stop();
      for (const el of spare.querySelectorAll('.held')) el.classList.remove('held');
    }
  });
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
    triText, boolText, reasonText,
    STATE_TEXT, stateText, needsClear, statusKind, angleFillPercent, angleText,
    posText, showMeasCard, shouldOpenCalFolds, liftBadgeText,
    warnIsAlert, warnNoteText,
  };
}
