/* 腕の画面（firmware/arm/web）の DOM に触れない部分を確かめる。
   Node の組み込みの試験だけを使う。
   使い方: node --test firmware/arm/web/tests/web.test.js */
const {test} = require('node:test');
const assert = require('node:assert/strict');

const app = require('../app.js');

/* --- 送る JSON の形（DetailedDesign-arm §5） --- */

test('送る goto は展開・格納だけを持つ', () => {
  assert.deepEqual(app.gotoMessage('deploy'), {t: 'goto', pos: 'deploy'});
  assert.deepEqual(app.gotoMessage('stow'), {t: 'goto', pos: 'stow'});
});

test('送る hold / jog は向きだけを持つ', () => {
  assert.deepEqual(app.holdMessage('raise'), {t: 'hold', dir: 'raise'});
  assert.deepEqual(app.holdMessage('stow'), {t: 'hold', dir: 'stow'});
  assert.deepEqual(app.jogMessage('raise'), {t: 'jog', dir: 'raise'});
  assert.deepEqual(app.jogMessage('stow'), {t: 'jog', dir: 'stow'});
  assert.deepEqual(app.holdKindMessage('hold', 'raise'), {t: 'hold', dir: 'raise'});
  assert.deepEqual(app.holdKindMessage('jog', 'stow'), {t: 'jog', dir: 'stow'});
});

test('送る stop / estop / clear / ping は決まった形', () => {
  assert.deepEqual(app.stopMessage(), {t: 'stop'});
  assert.deepEqual(app.estopMessage(), {t: 'estop'});
  assert.deepEqual(app.clearMessage(7), {t: 'clear', seq: 7});
  assert.deepEqual(app.pingMessage(), {t: 'ping'});
});

test('送る cal は格納位置の角度を付けられる', () => {
  assert.deepEqual(app.calMessage('level', 30), {t: 'cal', point: 'level', stow_angle_deg: 30});
  assert.deepEqual(app.calMessage('stow', '45'), {t: 'cal', point: 'stow', stow_angle_deg: 45});
  assert.deepEqual(app.calMessage('level'), {t: 'cal', point: 'level'});
});

/* --- 押している間の送信の開始と停止 --- */

function fakeTimers() {
  const timers = [];
  return {
    timers,
    setIntervalFn: (fn, ms) => {
      const timer = {fn, ms, cleared: false};
      timers.push(timer);
      return timer;
    },
    clearIntervalFn: (timer) => {
      timer.cleared = true;
    },
  };
}

test('送る tip は向きだけを持つ（先端の手動操作）', () => {
  assert.deepEqual(app.tipMessage('up'), {t: 'tip', dir: 'up'});
  assert.deepEqual(app.tipMessage('down'), {t: 'tip', dir: 'down'});
  assert.deepEqual(app.holdKindMessage('tip', 'up'), {t: 'tip', dir: 'up'});
  assert.deepEqual(app.holdKindMessage('tip', 'down'), {t: 'tip', dir: 'down'});
});

test('押した瞬間に送り、100 ms ごとに送り続ける', () => {
  const sent = [];
  const fake = fakeTimers();
  const sender = new app.HoldSender((m) => sent.push(m), fake.setIntervalFn, fake.clearIntervalFn);
  assert.equal(sender.start('hold', 'raise'), true);
  assert.deepEqual(sent, [{t: 'hold', dir: 'raise'}]);
  assert.equal(fake.timers.length, 1);
  assert.equal(fake.timers[0].ms, app.HOLD_PERIOD_MS);
  assert.equal(app.HOLD_PERIOD_MS, 100);
  fake.timers[0].fn();
  fake.timers[0].fn();
  assert.equal(sent.length, 3);
  assert.equal(sender.isActive(), true);
});

test('押しているあいだに二度目を始めない（1 つの送信だけ）', () => {
  const sent = [];
  const fake = fakeTimers();
  const sender = new app.HoldSender((m) => sent.push(m), fake.setIntervalFn, fake.clearIntervalFn);
  sender.start('jog', 'stow');
  assert.equal(sender.start('hold', 'raise'), false);
  assert.equal(sent.length, 1);
});

test('止めると送り続けが止まり、また押せる', () => {
  const sent = [];
  const fake = fakeTimers();
  const sender = new app.HoldSender((m) => sent.push(m), fake.setIntervalFn, fake.clearIntervalFn);
  sender.start('hold', 'raise');
  assert.equal(sender.stop(), true);
  assert.equal(fake.timers[0].cleared, true);
  assert.equal(sender.isActive(), false);
  assert.equal(sender.stop(), false);
  sender.start('hold', 'stow');
  assert.deepEqual(sent[sent.length - 1], {t: 'hold', dir: 'stow'});
});

function fakeEl() {
  const listeners = {};
  const classes = new Set();
  return {
    listeners,
    classes,
    classList: {
      add: (c) => classes.add(c),
      remove: (c) => classes.delete(c),
    },
    addEventListener: (name, fn) => {
      listeners[name] = fn;
    },
    dispatch: (name) => {
      assert.ok(listeners[name], name + ' の受け手が無い');
      listeners[name]({preventDefault: () => {}});
    },
  };
}

test('pointerup で押している間の送信を止める', () => {
  const sent = [];
  const fake = fakeTimers();
  const sender = new app.HoldSender((m) => sent.push(m), fake.setIntervalFn, fake.clearIntervalFn);
  const el = fakeEl();
  app.attachHoldButton(el, sender, 'hold', 'raise', null, null);
  el.dispatch('pointerdown');
  assert.equal(sender.isActive(), true);
  el.dispatch('pointerup');
  assert.equal(sender.isActive(), false);
});

test('pointercancel / pointerleave でも押している間の送信を止める', () => {
  for (const name of ['pointercancel', 'pointerleave']) {
    const fake = fakeTimers();
    const sender = new app.HoldSender(() => {}, fake.setIntervalFn, fake.clearIntervalFn);
    const el = fakeEl();
    app.attachHoldButton(el, sender, 'jog', 'raise', null, null);
    el.dispatch('pointerdown');
    assert.equal(sender.isActive(), true);
    el.dispatch(name);
    assert.equal(sender.isActive(), false);
  }
});

test('blur / ページが隠れたでも押している間の送信を止める', () => {
  const fake = fakeTimers();
  const sender = new app.HoldSender(() => {}, fake.setIntervalFn, fake.clearIntervalFn);
  const el = fakeEl();
  const winListeners = {};
  const win = {addEventListener: (name, fn) => { winListeners[name] = fn; }};
  const docListeners = {};
  const doc = {hidden: false, addEventListener: (name, fn) => { docListeners[name] = fn; }};
  app.attachHoldButton(el, sender, 'hold', 'stow', win, doc);
  el.dispatch('pointerdown');
  winListeners.blur();
  assert.equal(sender.isActive(), false);

  el.dispatch('pointerdown');
  doc.hidden = true;
  docListeners.visibilitychange();
  assert.equal(sender.isActive(), false);
});

/* --- ping --- */

test('ping を 200 ms ごとに送り続ける', () => {
  const sent = [];
  const fake = fakeTimers();
  const sender = new app.PingSender((m) => sent.push(m), fake.setIntervalFn, fake.clearIntervalFn);
  assert.equal(app.PING_PERIOD_MS, 200);
  assert.equal(sender.start(), true);
  assert.deepEqual(sent, [{t: 'ping'}]);
  assert.equal(fake.timers[0].ms, 200);
  fake.timers[0].fn();
  assert.deepEqual(sent, [{t: 'ping'}, {t: 'ping'}]);
  assert.equal(sender.start(), false);
  assert.equal(sender.stop(), true);
  assert.equal(fake.timers[0].cleared, true);
  assert.equal(sender.isRunning(), false);
});

/* --- 表示の文言 --- */

/* --- 付いている機器（DetailedDesign-arm §11） --- */

const fullEquip = {stow_sw: true, deploy_sw: true, tip_drive: true, tip_contact: true, tip_range: true};

test('送る equip は 5 つ全部を持つ', () => {
  assert.deepEqual(app.equipMessage(fullEquip),
                   {t: 'equip', stow_sw: true, deploy_sw: true, tip_drive: true, tip_contact: true, tip_range: true});
  assert.deepEqual(app.equipMessage({stow_sw: false, deploy_sw: true, tip_drive: true, tip_contact: true, tip_range: true}),
                   {t: 'equip', stow_sw: false, deploy_sw: true, tip_drive: true, tip_contact: true, tip_range: true});
  assert.deepEqual(app.EQUIP_KEYS, ['stow_sw', 'deploy_sw', 'tip_drive', 'tip_contact', 'tip_range']);
  assert.equal(app.EQUIP_LABELS.deploy_sw, '展開位置のスイッチ');
});

test('付いていない機器の表示（全部オンなら出すものが無い）', () => {
  assert.deepEqual(app.missingEquip(fullEquip), []);
  assert.equal(app.missingEquipText(fullEquip), '');
  const off = {...fullEquip, deploy_sw: false, tip_range: false};
  assert.deepEqual(app.missingEquip(off), ['展開位置のスイッチ', '先端の距離計']);
  assert.equal(app.missingEquipText(off), '付いていない機器があります: 展開位置のスイッチ・先端の距離計');
});

test('動いている間は切り替えを押せない（PRECHECK・MOVING）', () => {
  assert.equal(app.canSendEquip({state: 'IDLE'}), true);
  assert.equal(app.canSendEquip({state: 'HOLD'}), true);
  assert.equal(app.canSendEquip({state: 'FAULT'}), true);
  assert.equal(app.canSendEquip({state: 'ESTOP'}), true);
  assert.equal(app.canSendEquip({state: 'BOOT'}), true);
  assert.equal(app.canSendEquip({state: 'PRECHECK'}), false);
  assert.equal(app.canSendEquip({state: 'MOVING'}), false);
});

test('先端が動いている間も切り替えを押せない（§12.2）', () => {
  assert.equal(app.canSendEquip({state: 'IDLE', tip: {dir: null}}), true);
  assert.equal(app.canSendEquip({state: 'IDLE', tip: {dir: 'down'}}), false);
  assert.equal(app.canSendEquip({state: 'IDLE', tip: {dir: 'up'}}), false);
  assert.equal(app.canSendEquip({state: 'FAULT', tip: {dir: 'up'}}), false);
  assert.equal(app.canSendEquip({state: 'FAULT', tip: {dir: null}}), true);
});

test('先端の接触と距離の文言', () => {
  assert.equal(app.tipContactText(null), '接触の検知なし');
  assert.equal(app.tipContactText(true), '押されている');
  assert.equal(app.tipContactText(false), '離れている');
  assert.equal(app.tipRangeText(null), '—');
  assert.equal(app.tipRangeText(456), '456 mm');
});

test('OVER_RAISE の文言', () => {
  assert.equal(app.reasonText('OVER_RAISE'), '展開位置のスイッチが無い（角度が水平を少し越えた）');
});

test('状態の文言（3 値・スイッチ・理由）', () => {
  assert.equal(app.triText(true), 'true');
  assert.equal(app.triText(false), 'false');
  assert.equal(app.triText(null), '分からない');
  assert.equal(app.boolText(true), '押されている');
  assert.equal(app.boolText(false), '離れている');
  assert.equal(app.reasonText('NONE'), '—');
  assert.equal(app.reasonText('STALL'), '回しているのに角度が変わらない');
  assert.equal(app.reasonText('LIFT_LINK'), '昇降部との通信が切れた');
});

/* --- 本システムからの指示と測定の流れ（DetailedDesign-arm §13） --- */

test('測定の流れの間はドラムと先端のボタンを押せない（§13.2）', () => {
  assert.equal(app.isMeasuring({meas: {phase: 'idle'}}), false);
  assert.equal(app.isMeasuring({meas: {phase: 'lower'}}), true);
  assert.equal(app.isMeasuring({meas: {phase: 'contact'}}), true);
  assert.equal(app.isMeasuring({meas: {phase: 'saved'}}), true);
  assert.equal(app.isMeasuring({meas: {phase: 'tip_up'}}), true);
  assert.equal(app.isMeasuring({meas: {phase: 'raise_back'}}), true);
  assert.equal(app.isMeasuring({}), false);
  assert.equal(app.isMeasuring(null), false);
  assert.equal(app.canSendDrum({meas: {phase: 'idle'}}), true);
  assert.equal(app.canSendDrum({meas: {phase: 'lower'}}), false);
  assert.equal(app.canSendDrum({meas: {phase: 'raise_back'}}), false);
});

test('測定の流れの間は切り替えも押せない（§13.2）', () => {
  assert.equal(app.canSendEquip({state: 'HOLD', meas: {phase: 'idle'}}), true);
  assert.equal(app.canSendEquip({state: 'HOLD', meas: {phase: 'contact'}}), false);
});

test('測定の流れの工程と結果の文言', () => {
  assert.equal(app.measPhaseText('idle'), '待機');
  assert.equal(app.measPhaseText('lower'), '大まかに下げる');
  assert.equal(app.measPhaseText('contact'), '先端で当てる');
  assert.equal(app.measPhaseText('saved'), '値の保存');
  assert.equal(app.measPhaseText('tip_up'), '先端を上げる');
  assert.equal(app.measPhaseText('raise_back'), '昇降機を上げ戻す');
  assert.equal(app.measResultText(null), '—');
  assert.equal(app.measResultText('done'), '測れました');
  assert.equal(app.measResultText('not_reached'), '届かず（下げる量の上限）');
  assert.equal(app.measResultText('no_contact'), '当たらず（先端の上限）');
  assert.equal(app.measResultText('stopped'), '止めました');
  assert.equal(app.reasonText('PC_LINK'), '本システムとの通信が切れた');
});

/* --- 中間発表までの特例（DetailedDesign-arm §14） --- */

test('meas_touch が false なら当てずに止める表示（W-3）', () => {
  assert.equal(app.measTouchText(true), '先端で当てる');
  assert.equal(app.measTouchText(false), '当てずに止めます（中間発表までの特例）');
  assert.equal(app.measTouchedText(null), '—');
  assert.equal(app.measTouchedText(false), '当てていません');
  assert.equal(app.measTouchedText(true), '当てました');
});

test('格納の確かめの表示（W-4）', () => {
  assert.equal(app.stowConfirmedText({stow_confirmed: true}), '格納は人が確かめた（中間発表までの特例）');
  assert.equal(app.stowConfirmedText({stow_confirmed: false, stow_confirm_wait: true}),
               '格納の確かめ待ち（本システムの仮の画面で人が「格納を確かめた」を押すと格納したことになります）');
  assert.equal(app.stowConfirmedText({stow_confirmed: false, stow_confirm_wait: false}), '—');
  assert.equal(app.stowConfirmedText({}), '—');
});

/* --- ファームのネットワーク経由の更新（DetailedDesign-arm §15.5） --- */

test('update フレームは状態の配信と別枠（t が update のものだけ）', () => {
  assert.equal(app.isUpdateFrame({t: 'update', phase: 'start'}), true);
  assert.equal(app.isUpdateFrame({t: 'update', phase: 'failed'}), true);
  assert.equal(app.isUpdateFrame({state: 'IDLE'}), false);
  assert.equal(app.isUpdateFrame(null), false);
  assert.equal(app.isUpdateFrame(undefined), false);
});

test('update の文言（start は更新中、failed は元に戻す）', () => {
  assert.equal(app.updateText('start'), 'ファームを更新中です。終わるとアームの制御器が再起動します');
  assert.equal(app.updateText('failed'), '更新に失敗しました（前の版のまま動いています）');
  assert.equal(app.updateText('other'), '');
  assert.equal(app.updateText(undefined), '');
});

test('start で更新中になり、failed で元に戻る', () => {
  assert.equal(app.applyUpdatePhase('start'), 'ファームを更新中です。終わるとアームの制御器が再起動します');
  assert.equal(app.isUpdatingNow(), true);
  assert.equal(app.applyUpdatePhase('failed'), '更新に失敗しました（前の版のまま動いています）');
  assert.equal(app.isUpdatingNow(), false);
  assert.equal(app.applyUpdatePhase('start'), 'ファームを更新中です。終わるとアームの制御器が再起動します');
  assert.equal(app.isUpdatingNow(), true);
});

/* --- 既定のタイマ（ブラウザの Illegal invocation） --- */

test('タイマを渡さないときも、setInterval を大域の関数として呼ぶ（HoldSender・PingSender）', () => {
  // ブラウザの setInterval は this が window でないと Illegal invocation で落ちる。
  // Node では落ちないので、同じ振る舞いの偽物に差し替えて確かめる
  const origSet = globalThis.setInterval;
  const origClear = globalThis.clearInterval;
  const calls = [];
  globalThis.setInterval = function (fn, ms) {
    if (this !== undefined && this !== globalThis) throw new TypeError('Illegal invocation');
    calls.push(ms);
    return 42;
  };
  globalThis.clearInterval = function (id) {
    if (this !== undefined && this !== globalThis) throw new TypeError('Illegal invocation');
    calls.push('clear:' + id);
  };
  try {
    const sent = [];
    const hold = new app.HoldSender((m) => sent.push(m));
    assert.equal(hold.start('jog', 'stow'), true);
    assert.equal(hold.stop(), true);
    const ping = new app.PingSender((m) => sent.push(m));
    assert.equal(ping.start(), true);
    assert.equal(ping.stop(), true);
    assert.deepEqual(calls, [app.HOLD_PERIOD_MS, 'clear:42', app.PING_PERIOD_MS, 'clear:42']);
  } finally {
    globalThis.setInterval = origSet;
    globalThis.clearInterval = origClear;
  }
});

/* --- 画面の並び（DetailedDesign-arm §5.1） --- */

test('状態の帯の言葉（IDLE で格納していれば格納位置で待機・知らない値はそのまま）', () => {
  assert.equal(app.stateText({state: 'IDLE', stowed: true}), '格納位置で待機');
  assert.equal(app.stateText({state: 'IDLE', stowed: false}), '止まっている');
  assert.equal(app.stateText({state: 'MOVING'}), '動いている');
  assert.equal(app.stateText({state: 'FAULT'}), '止まりました（解除が要ります）');
  assert.equal(app.stateText({state: 'ESTOP'}), '非常停止中（解除が要ります）');
  assert.equal(app.stateText({state: 'WHAT'}), 'WHAT');
  assert.equal(app.stateText(null), '—');
});

test('解除は FAULT・ESTOP の間だけ出す', () => {
  assert.equal(app.needsClear({state: 'FAULT'}), true);
  assert.equal(app.needsClear({state: 'ESTOP'}), true);
  for (const s of ['BOOT', 'IDLE', 'PRECHECK', 'MOVING', 'HOLD']) {
    assert.equal(app.needsClear({state: s}), false, s);
  }
  assert.equal(app.needsClear(null), false);
});

test('状態の帯の色の種類', () => {
  assert.equal(app.statusKind({state: 'FAULT'}), 'fault');
  assert.equal(app.statusKind({state: 'ESTOP'}), 'fault');
  assert.equal(app.statusKind({state: 'MOVING'}), 'moving');
  assert.equal(app.statusKind({state: 'PRECHECK'}), 'moving');
  assert.equal(app.statusKind({state: 'IDLE'}), 'ready');
  assert.equal(app.statusKind({state: 'HOLD'}), 'ready');
  assert.equal(app.statusKind({state: 'BOOT'}), '');
});

test('角度の棒は 0〜100 % に収め、読めなければ 0', () => {
  assert.equal(app.angleFillPercent({angle_ok: true, angle_deg: 45.5}), 45.5);
  assert.equal(app.angleFillPercent({angle_ok: true, angle_deg: -3}), 0);
  assert.equal(app.angleFillPercent({angle_ok: true, angle_deg: 120}), 100);
  assert.equal(app.angleFillPercent({angle_ok: false, angle_deg: 50}), 0);
  assert.equal(app.angleFillPercent({angle_ok: true, angle_deg: 'x'}), 0);
  assert.equal(app.angleText({angle_ok: true, angle_deg: 30}), '30.0°');
  assert.equal(app.angleText({angle_ok: false}), '読めない');
});

test('測定の流れの欄は流れの間・結果がある・格納の確かめのときだけ出す', () => {
  assert.equal(app.showMeasCard({meas: {phase: 'idle'}}), false);
  assert.equal(app.showMeasCard({meas: {phase: 'lower'}}), true);
  assert.equal(app.showMeasCard({meas: {phase: 'idle', result: 'done'}}), true);
  assert.equal(app.showMeasCard({meas: {phase: 'idle'}, stow_confirm_wait: true}), true);
  assert.equal(app.showMeasCard({meas: {phase: 'idle'}, stow_confirmed: true}), true);
  assert.equal(app.showMeasCard({}), false);
  assert.equal(app.showMeasCard(null), false);
});

test('基準合わせが済んでいなければ最初に予備の操作と基準合わせを開く', () => {
  assert.equal(app.shouldOpenCalFolds({calibrated: false}), true);
  assert.equal(app.shouldOpenCalFolds({calibrated: true}), false);
  assert.equal(app.shouldOpenCalFolds({}), false);
});

test('見出しの昇降部の印は言葉で出す', () => {
  assert.equal(app.liftBadgeText({link: true, out: true}), '昇降部 つながっている・腕が出ていると覚えている');
  assert.equal(app.liftBadgeText({link: true, out: false}), '昇降部 つながっている・腕は格納と覚えている');
  assert.equal(app.liftBadgeText({link: true, out: null}), '昇降部 つながっている');
  assert.equal(app.liftBadgeText({link: false, out: true}), '昇降部 切れ');
  assert.equal(app.liftBadgeText({link: null}), '昇降部 分からない');
});

/* --- 警告の音（DetailedDesign-arm §16.4） --- */

test('警告の音は頼んでいる間だけ出し、待ちの段では2秒後と出す', () => {
  assert.equal(app.warnNoteText({warn: {on: false, preroll: false, audible: false, reason: 'no_reply'}}), '');
  assert.equal(app.warnNoteText({}), '');
  assert.equal(app.warnNoteText(null), '');
  assert.equal(app.warnNoteText({warn: {on: true, preroll: true, audible: true, reason: ''}}),
    '警告の音: 鳴らしています（2秒後に動きます）');
  assert.equal(app.warnNoteText({warn: {on: true, preroll: false, audible: true, reason: ''}}),
    '警告の音: 鳴らしています');
});

test('警告の音が鳴らないときは理由付きで目立つ表示にする', () => {
  const silent = {warn: {on: true, preroll: false, audible: false, reason: 'no_reply'}};
  assert.equal(app.warnIsAlert(silent), true);
  assert.equal(app.warnNoteText(silent), '警告の音が鳴りません（no_reply）');
  assert.equal(app.warnNoteText({warn: {on: true, preroll: true, audible: false, reason: 'muted'}}),
    '警告の音が鳴りません（muted）（2秒後に動きます）');
  assert.equal(app.warnIsAlert({warn: {on: true, preroll: false, audible: true, reason: ''}}), false);
  assert.equal(app.warnIsAlert({warn: {on: false, preroll: false, audible: false, reason: 'no_reply'}}), false);
  assert.equal(app.warnIsAlert({}), false);
});
