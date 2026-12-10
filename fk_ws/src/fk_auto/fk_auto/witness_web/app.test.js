// Node の試験: 仮の画面の描き分け（ページの描き分けは Node の試験で (WP-WIT-02)）
'use strict';
const { test } = require('node:test');
const assert = require('node:assert/strict');
const { witnessLines, stowConfirmVisible } = require('./app.js');
const { shouldApplyDefaults, shouldSendPresence, nextReconnectMs, resolveRosbridgePort } = require('./page.js');

const baseView = {
  phase: 'IDLE', halt_reason: '', gate_reason: '', message: '', result: '',
  th_mode: 'AT_PANEL', th_state: 'WORKING', lift_height_mm: 500.0,
  arm_state: 'IDLE', arm_stowed: true, arm_deployed: false, meas_ready: true,
  skip_measure: false, lift_home_failed: false, side: '', show_stow_confirm: false,
  meas_touch: true, meas_touched: null,
};

test('仮の流れの注意を常に出す', () => {
  const lines = witnessLines(baseView);
  assert.ok(lines.some(l => l.includes('ss が無い間の仮の流れです')));
});

test('止まった理由とメッセージを出す', () => {
  const lines = witnessLines({...baseView, phase: 'HALT', halt_reason: 'arm_link_lost',
    message: '腕の画面で先端を上げてから「続ける」'});
  assert.ok(lines.some(l => l.includes('止まった理由: arm_link_lost')));
  assert.ok(lines.some(l => l.includes('先端を上げてから')));
});

test('先端の機器が付いていなければ押す前から飛ばすことを出す', () => {
  const lines = witnessLines({...baseView, skip_measure: true});
  assert.ok(lines.some(l => l.includes('先端の機器が付いていないので当てる手順を飛ばします')));
});

test('腕の警告の音が鳴らないときだけ「鳴りません」を出す', () => {
  assert.ok(!witnessLines(baseView).some(l => l.includes('腕の警告の音が鳴りません')));
  const lines = witnessLines({...baseView, show_arm_warn_silent: true, arm_warn_reason: 'no_reply'});
  assert.ok(lines.some(l => l.includes('腕の警告の音が鳴りません（no_reply）（鳴らなくても動きます）')));
});

test('格納を確かめたボタンは show_stow_confirm のときだけ出す', () => {
  assert.equal(stowConfirmVisible(baseView), false);
  assert.equal(stowConfirmVisible({...baseView, show_stow_confirm: true}), true);
});

test('測定の結果を出す', () => {
  const lines = witnessLines({...baseView, result: 'done',
    message: '値を保存しました（当てていません）'});
  assert.ok(lines.some(l => l.includes('測定の結果: done')));
  assert.ok(lines.some(l => l.includes('当てていません')));
});

test('段と th・昇降機・腕の様子を出す', () => {
  const lines = witnessLines(baseView);
  assert.ok(lines.some(l => l.includes('段: IDLE')));
  assert.ok(lines.some(l => l.includes('th: AT_PANEL WORKING')));
  assert.ok(lines.some(l => l.includes('昇降機の高さ（下端から）: 500 mm')));
  assert.ok(lines.some(l => l.includes('腕: IDLE 格納位置')));
});

test('高さが読めないときは読めませんと出す', () => {
  const lines = witnessLines({...baseView, lift_height_mm: null});
  assert.ok(lines.some(l => l.includes('昇降機の高さ（下端から）: 読めません')));
});

test('既定値は最初の 1 回だけ入れ、2 回目の更新では入れ直さない', () => {
  let applied = false;
  // 1 回目の更新
  assert.equal(shouldApplyDefaults(applied), true);
  applied = true; // ページ側は入れたあと true にする
  // 2 回目の更新: 入れ直さない（人が入れた値を消さない）
  assert.equal(shouldApplyDefaults(applied), false);
  assert.equal(shouldApplyDefaults(true), false);
});

test('在席は前面のときだけ送る', () => {
  assert.equal(shouldSendPresence('visible'), true);
  assert.equal(shouldSendPresence('hidden'), false);
  assert.equal(shouldSendPresence('prerender'), false);
  assert.equal(shouldSendPresence(undefined), false);
});

test('WebSocket が閉じたら 1 秒後につなぎ直す', () => {
  assert.equal(nextReconnectMs(), 1000);
});

test('rosbridge のポートは defaults.th_rosbridge_port（無ければ 9090）', () => {
  assert.equal(resolveRosbridgePort({th_rosbridge_port: 1234}), 1234);
  assert.equal(resolveRosbridgePort({}), 9090);
  assert.equal(resolveRosbridgePort(null), 9090);
  assert.equal(resolveRosbridgePort(undefined), 9090);
});
