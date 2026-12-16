/* 腕の画面をブラウザで開いて確かめる（DetailedDesign-arm.md §5.1）。アームの制御器は要らない（偽の WebSocket）。
   使い方: PLAYWRIGHT_PATH=<.../node_modules/playwright> node firmware/arm/web/tests/check_screen.js [画像を置くフォルダ]
   横長・縦長 × 状態 × 画面で、はみ出し・小さい押す的を見る。そのあと押して送る JSON を見る。 */
const path = require('node:path');
const assert = require('node:assert/strict');
const {chromium} = require(process.env.PLAYWRIGHT_PATH || 'playwright');

const url = 'file://' + path.resolve(__dirname, '../index.html');
const shots = process.argv[2];

const equip = {stow_sw: true, deploy_sw: true, tip_drive: true, tip_contact: true, tip_range: true};
const noEquip = {stow_sw: false, deploy_sw: false, tip_drive: false, tip_contact: false, tip_range: true};
const base = {t: 'state', state: 'IDLE', angle_deg: 30, angle_ok: true, adc: 1234, stow_sw: true, deploy_sw: false, duty: 0,
  reason: 'NONE', seq: 3, calibrated: true, link: true, out: false, lift_height_mm: 0, precheck_failed: false, equip, equip_full: true,
  equip_rejected: false, tip: {dir: null, steps: 0, contact: false, range_mm: null}, stowed: true, deployed: false, pc_link: true,
  meas_ready: true, meas_touch: true, stow_confirm_wait: false, stow_confirmed: false, stow_confirm_rejected: false,
  meas: {phase: 'idle', result: null, reason: null, start_height_mm: 0, lowered_mm: 0, tip_steps: 0, id: null, tip_clear: true, touched: null},
  warn: {on: false, preroll: false, audible: false, reason: ''}};
const out = {...base, stow_sw: false, stowed: false, out: true};
const STATES = {
  stowed: base,
  raising: {...out, state: 'MOVING', angle_deg: 58, duty: 0.34, lift_height_mm: 420, warn: {on: true, preroll: false, audible: true, reason: ''}},
  deployed: {...out, state: 'HOLD', angle_deg: 90, deployed: true, lift_height_mm: 845, tip: {dir: null, steps: 0, contact: false, range_mm: 430}},
  contact: {...out, state: 'HOLD', angle_deg: 89.6, deployed: true, lift_height_mm: 610, tip: {dir: 'down', steps: 2600, contact: true, range_mm: 95},
    meas: {...base.meas, phase: 'contact', start_height_mm: 845, lowered_mm: 235, id: 7, tip_clear: false}},
  fault: {...out, state: 'FAULT', angle_deg: 47, reason: 'OVER_RAISE', lift_height_mm: 300, equip: noEquip, equip_full: false, meas_touch: false,
    meas: {...base.meas, result: 'not_reached', tip_clear: false, reason: 'LOWER_MAX'}},
  estop: {...out, state: 'ESTOP', angle_deg: 70, reason: 'ESTOP', lift_height_mm: null, link: false, out: null},
  unknown: {...out, angle_ok: false, angle_deg: 0, lift_height_mm: null, link: null, out: null, pc_link: false, equip: noEquip, equip_full: false,
    stow_confirm_wait: true, precheck_failed: true, warn: {on: true, preroll: true, audible: false, reason: 'no_reply'}},
};

async function open(browser, viewport, state) {
  const page = await browser.newPage({viewport});
  page.on('pageerror', (e) => { console.error(e); process.exitCode = 1; });
  await page.addInitScript((first) => {
    window.sent = [];
    window.fakeState = first;
    window.WebSocket = class extends EventTarget {
      constructor() {
        super();
        window.ws = this;
        this.readyState = 1;
        setTimeout(() => this.dispatchEvent(new Event('open')));
        setInterval(() => { if (window.fakeState) this.push(window.fakeState); }, 100);
      }
      push(msg) { this.dispatchEvent(new MessageEvent('message', {data: JSON.stringify(msg)})); }
      send(text) { const m = JSON.parse(text); if (m.t !== 'ping') window.sent.push(m); }
    };
    window.WebSocket.OPEN = 1;
  }, state);
  await page.goto(url);
  await page.waitForTimeout(350);
  return page;
}

const measure = () => {
  const bad = [];
  const app = document.getElementById('app');
  const k = app.getBoundingClientRect().width / app.offsetWidth;
  const shown = (el) => el.offsetParent !== null;
  for (const el of app.querySelectorAll('*')) {
    if (el.closest('svg') || !shown(el) || el.tagName === 'INPUT') continue;
    if (el.clientWidth && (el.scrollHeight > el.clientHeight + 3 || el.scrollWidth > el.clientWidth + 1) && getComputedStyle(el).display !== 'inline') {
      bad.push(`overflow ${el.tagName} ${el.id || el.className} ${el.scrollWidth}x${el.scrollHeight}>${el.clientWidth}x${el.clientHeight}`);
    }
  }
  for (const el of app.querySelectorAll('button, .chk, input[type=number]')) {
    if (!shown(el)) continue;
    const r = el.getBoundingClientRect();
    if (r.height / k < 55.5) bad.push(`small ${el.id}`);
    const a = app.getBoundingClientRect();
    if (r.right > a.right + 1 || r.bottom > a.bottom + 1) bad.push(`outside ${el.id}`);
  }
  // 図の中の文字が枠の外へ出ていないか
  const box = document.getElementById('fig').getBoundingClientRect();
  if (box.width) for (const t of document.querySelectorAll('#fig text')) {
    const r = t.getBoundingClientRect();
    if (r.width && (r.left < box.left - 1 || r.right > box.right + 1 || r.top < box.top - 1 || r.bottom > box.bottom + 1)) bad.push('fig text ' + t.textContent);
  }
  return bad;
};

(async () => {
  const browser = await chromium.launch({executablePath: process.env.CHROME_PATH || '/usr/bin/google-chrome', args: ['--no-sandbox']});
  let fail = 0;
  let count = 0;
  const check = async (page, label) => {
    count += 1;
    const bad = await page.evaluate(measure);
    if (bad.length) { fail += 1; console.log('NG', label, bad.join(' | ')); }
    if (shots) await page.screenshot({path: path.join(shots, label.replaceAll(' ', '-') + '.png')});
  };
  for (const [orient, viewport] of Object.entries({land: {width: 1280, height: 720}, port: {width: 960, height: 1280}})) {
    for (const [name, state] of Object.entries(STATES)) {
      const page = await open(browser, viewport, state);
      await check(page, `${orient} main ${name}`);
      await page.click('#openSettings');
      for (const sec of ['cal', 'equip', 'meas', 'detail']) {
        await page.click(`#secList [data-sec=${sec}]`);
        await check(page, `${orient} ${sec} ${name}`);
      }
      await page.close();
    }
  }

  // --- 押して送るもの ---
  const page = await open(browser, {width: 1280, height: 720}, base);
  const sent = () => page.evaluate(() => window.sent.splice(0));
  const set = async (state) => { await page.evaluate((s) => { window.fakeState = s; }, state); await page.waitForTimeout(250); };
  await page.click('#btnDeploy');
  await page.click('#btnStow');
  await page.click('#btnStop');
  await page.click('#btnEstop');
  assert.deepEqual(await sent(), [{t: 'goto', pos: 'deploy'}, {t: 'goto', pos: 'stow'}, {t: 'stop'}, {t: 'estop'}]);

  const press = async (id) => { const b = await page.locator(id).boundingBox(); await page.mouse.move(b.x + 20, b.y + 20); await page.mouse.down(); };
  for (const [id, msg] of [['#holdRaise', {t: 'hold', dir: 'raise'}], ['#holdStow', {t: 'hold', dir: 'stow'}], ['#tipUp', {t: 'tip', dir: 'up'}], ['#tipDown', {t: 'tip', dir: 'down'}]]) {
    await press(id);
    await page.waitForTimeout(250);
    await page.mouse.up();
    const got = await sent();
    assert.ok(got.length >= 2, id);
    for (const m of got) assert.deepEqual(m, msg);
    await page.waitForTimeout(250);
    assert.deepEqual(await sent(), [], id + ' は離したら送らない');
  }

  await set({...base, state: 'FAULT', reason: 'STALL', seq: 9});
  // force: 押せない印（aria-disabled）のボタンを、playwright は待ち続けて押さない
  await page.click('#btnDeploy', {force: true});
  assert.deepEqual(await sent(), [], '止まっている間の展開は送らない');
  assert.match(await page.textContent('.why'), /解除/);
  await page.click('#btnClear');
  assert.deepEqual(await sent(), [{t: 'clear', seq: 9}]);

  // 測定の流れの間: 腕は押せず、停止は押せる
  await set(STATES.contact);
  await press('#holdRaise');
  await page.waitForTimeout(150);
  await page.mouse.up();
  await page.click('#btnStop');
  assert.deepEqual(await sent(), [{t: 'stop'}]);

  // 状態が届かなくなる: 図を薄くし、停止・非常停止はそれでも送る
  await set(null);
  await page.waitForTimeout(1300);
  assert.equal(await page.textContent('#statePill'), '状態不明');
  await page.click('#btnEstop');
  await page.click('#btnDeploy', {force: true});
  assert.deepEqual(await sent(), [{t: 'estop'}]);
  if (shots) await page.screenshot({path: path.join(shots, 'land-stale.png')});

  // 寸動は設定。押したまま画面を切り替えたら止まる
  await set(base);
  await page.click('#openSettings');
  await press('#jogUp');
  await page.waitForTimeout(150);
  await page.evaluate(() => document.getElementById('setBack').click());
  await sent();
  await page.waitForTimeout(250);
  assert.deepEqual(await sent(), [], '画面を切り替えたら送らない');
  await page.mouse.up();
  await page.click('#openSettings');
  await page.click('#btnCalStow');
  await page.click('#btnCalLevel');
  await page.click('[data-sec=equip]');
  await page.uncheck('#eq_tip_range');
  await page.waitForTimeout(250);  // 配信で書き戻されない
  await page.click('#btnEquip');
  assert.deepEqual(await sent(), [{t: 'cal', point: 'stow', stow_angle_deg: 30}, {t: 'cal', point: 'level', stow_angle_deg: 30},
    {t: 'equip', ...equip, tip_range: false}]);
  await page.close();

  // 基準合わせが済んでいなければ設定から始まる
  const fresh = await open(browser, {width: 1280, height: 720}, {...base, calibrated: false, angle_ok: false, stowed: false});
  assert.equal(await fresh.isVisible('[data-pane=cal]'), true);
  await browser.close();
  console.log(`${count - fail}/${count} OK、押して送るもの OK`);
  if (fail) process.exitCode = 1;
})().catch((error) => { console.error(error); process.exit(1); });
