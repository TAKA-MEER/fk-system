// 仮の画面（fk_auto.witness_web）の描き分け。DOM に触れない純関数だけここに置き、
// Node の試験 (app.test.js) とブラウザの両方で使える形にする。
'use strict';

function witnessLines(v) {
  const lines = [];
  lines.push('段: ' + (v.phase || ''));
  if (v.halt_reason) {
    lines.push('止まった理由: ' + v.halt_reason);
  }
  if (v.message) {
    lines.push(v.message);
  }
  lines.push('th: ' + (v.th_mode || '') + ' ' + (v.th_state || ''));
  lines.push('昇降機の高さ（下端から）: ' + (v.lift_height_mm === null || v.lift_height_mm === undefined
    ? '読めません' : v.lift_height_mm + ' mm'));
  lines.push('腕: ' + (v.arm_state || '') + (v.arm_stowed ? ' 格納位置' : '') + (v.arm_deployed ? ' 展開位置' : ''));
  lines.push('測定の結果: ' + (v.result || 'まだありません'));
  // 動く前の警告の音（DetailedDesign-arm.md §16.4）。on:true かつ鳴っていないときだけ出す（止めない）
  if (v.show_arm_warn_silent) {
    lines.push('腕の警告の音が鳴りません' + (v.arm_warn_reason ? '（' + v.arm_warn_reason + '）' : '')
      + '（鳴らなくても動きます）');
  }
  // §4: 先端の機器が付いていないなら押す前から出す（meas_ready でない間ずっと）
  if (v.skip_measure) {
    lines.push('先端の機器が付いていないので当てる手順を飛ばします');
  }
  // WAIVER(demo): W-3 の文面は WitnessRunner.view().message（witness.py）が作る
  // （「当てずに天面から 180 mm で止めます（中間発表までの特例）」）。ここでは出さない。
  lines.push('ss が無い間の仮の流れです（盤の位置を確かめません）');
  return lines;
}

// WAIVER(demo): W-4 格納の確かめ（§8.2）。stow_confirm_wait かつ段が IDLE／STOW_CONFIRM のときだけ出す。
function stowConfirmVisible(v) {
  return !!v.show_stow_confirm;
}

if (typeof module !== 'undefined' && module.exports) {
  module.exports = { witnessLines, stowConfirmVisible };
}
