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
