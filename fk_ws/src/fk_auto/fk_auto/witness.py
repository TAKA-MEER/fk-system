"""お立会試験の仮の流れの判定 WitnessRunner（DetailedDesign-witness.md §2。ROS なし）。

ss が無い間のお立会試験の仮の流れ（docs/plan/spec/Spec-arm.md §5）のうち、本システムの
判定（状態機械・関門・口の抽象）だけ。口から集めた Snapshot を core の純関数（関門）に
渡し、返った判断だけを口へ流す（Runner と同じ作り）。送るものはすべて関門を通す。
WAIVER(demo): W-2 ss の盤の位置を確かめない仮の流れ（§2.1 の IDLE → CLEAR_SIDE）。
"""
from __future__ import annotations

import math
import os
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from fk_auto import core
from fk_auto.ports import ArmCtlPort, LiftPort, ThPort

# WAIVER(demo): W-2 ss が無い間の仮の流れ。盤の位置を確かめずに測る（Spec-arm.md §5）。
# ss-system の調整が済んだら Digest の手順（Spec.md §1.1.1）へ戻す。

_DONE = "DONE"
_TURN_PHASES = ("TURN_OUT", "TURN_FRONT", "TURN_BACK", "TURN_HOME")
_TURN_DONE_PHASES = ("CLEAR_SIDE", "TURN_OUT", "TURN_FRONT", "TURN_BACK", "TURN_HOME")


@dataclass
class WitnessReply:
    accepted: bool
    reject_reason: str = ""


@dataclass
class WitnessView:
    """画面に出す様子（DetailedDesign-witness.md §4）。"""
    now_ms: float = 0.0
    phase: str = "IDLE"
    halt_reason: str = ""
    gate_reason: str = ""
    message: str = ""
    result: str = ""                # 測定の結果（"" はまだ無い）
    th_mode: str = ""
    th_state: str = ""
    lift_height_mm: Optional[float] = None
    arm_state: str = ""
    arm_stowed: bool = False
    arm_deployed: bool = False
    meas_ready: bool = False
    skip_measure: bool = False      # 先端の機器が付いていないので MEASURE を飛ばす
    lift_home_failed: bool = False  # 昇降機を戻せなかった（LIFT_HOME）
    side: str = ""                  # 腕を振る側（LEFT / RIGHT）
    # WAIVER(demo): W-4 格納の確かめ（§8.2）。ボタンを出すか（stow_confirm_wait かつ段が IDLE／STOW_CONFIRM）
    show_stow_confirm: bool = False
    # WAIVER(demo): W-3 当てずに止める（§8.1）。meas_touch は当てられるか、meas_touched は当てたか
    meas_touch: Optional[bool] = None
    meas_touched: Optional[bool] = None
    # 動く前の警告の音（DetailedDesign-arm.md §16.4）。on:true かつ audible:false のときだけ出す。止めない
    arm_warn_on: Optional[bool] = None
    arm_warn_audible: Optional[bool] = None
    arm_warn_reason: Optional[str] = None
    show_arm_warn_silent: bool = False


def _base36(n: int) -> str:
    digits = "0123456789abcdefghijklmnopqrstuvwxyz"
    if n == 0:
        return "0"
    out = ""
    while n:
        n, r = divmod(n, 36)
        out = digits[r] + out
    return out


def _default_prefix() -> str:
    return _base36(int.from_bytes(os.urandom(8), "big"))


class WitnessRunner:
    def __init__(self, th: Optional[ThPort], lift: Optional[LiftPort], arm: Optional[ArmCtlPort],
                 runner=None, params: Optional[core.Params] = None,
                 command_id_prefix: Optional[str] = None):
        self.p = params or core.Params()
        self._cmd_prefix = command_id_prefix if command_id_prefix is not None else _default_prefix()
        self._th, self._lift, self._arm = th, lift, arm
        self._runner = runner
        self._now = 0.0
        self._snap = core.Snapshot(now_ms=0.0)
        self._cmd_seq = 0
        self._phase = "IDLE"
        self._phase_since = 0.0
        self._halted_phase = ""
        self._halt_reason = ""
        self._gate_reason = ""
        self._halt_gate_reason = ""
        self._halt_gate_reason = ""
        self._blocked_message = ""
        self._result = ""
        self._side = ""
        self._yaw0: Optional[float] = None
        self._h0: Optional[float] = None
        self._raise: Optional[float] = None
        self._range_target: Optional[float] = None
        self._lower_max: Optional[float] = None
        self._skip_measure = False
        self._lift_home_failed = False
        self._finished = False
        self._sent: Dict[str, str] = {}
        # 旋回
        self._turn_target: Optional[float] = None
        self._turn_id: Optional[str] = None
        self._turn_done = False
        self._turn_cancelled = False
        self._turn_rejected = ""
        self._turn_retries = 0
        # 範囲の問い合わせ
        self._clear_id = ""
        self._clear_sent_ms = 0.0
        self._clear_results: Dict[str, str] = {}
        self._clear_asked = False
        self._clear_sides: Tuple[str, ...] = ()   # 今の問い合わせで聞いた側（出し直しの「揃った」判定用）
        # 昇降機・腕・測定
        self._lift_sent = False
        self._arm_sent = False
        self._measure_sent = False
        self._meas_id_seq = 0
        self._current_meas_id: Optional[int] = None
        self._done_id: Optional[str] = None
        self._done_sent = False
        self._done_received = False
        self._done_rejected = ""
        self._resume_lift_pending = False
        self._last_arm_stowed: Optional[bool] = None
        # WAIVER(demo): W-4 格納の確かめ（§8.2）。押した時刻（押す前は締め切りなし）
        self._stow_confirm_sent = False
        self._stow_confirm_sent_ms = 0.0

    # ------------------------------------------------------------------ 公開

    @property
    def phase(self) -> str:
        return self._phase

    def view(self) -> WitnessView:
        s = self._snap
        th, lift, arm = s.th, s.lift, s.arm
        msg = self._message()
        return WitnessView(
            now_ms=self._now, phase=self._phase, halt_reason=self._halt_reason,
            gate_reason=self._halt_gate_reason if self._phase == "HALT" else self._gate_reason,
            message=msg, result=self._result,
            th_mode=(th.mode or "") if th else "", th_state=(th.state or "") if th else "",
            lift_height_mm=lift.height_mm if lift else None,
            arm_state=(arm.state or "") if arm else "",
            arm_stowed=bool(arm and arm.stowed), arm_deployed=bool(arm and arm.deployed),
            meas_ready=bool(arm and arm.meas_ready is True),
            skip_measure=self._skip_measure or bool(arm is not None and arm.meas_ready is not True),
            lift_home_failed=self._lift_home_failed, side=self._side,
            # WAIVER(demo): W-4 stow_confirm_wait かつ段が IDLE／STOW_CONFIRM ならボタン
            show_stow_confirm=bool(arm is not None and arm.stow_confirm_wait is True
                                  and self._phase in ("IDLE", "STOW_CONFIRM")),
            # WAIVER(demo): W-3 meas_touch・meas_touched の表示
            meas_touch=arm.meas_touch if arm is not None else None,
            meas_touched=arm.meas_touched if arm is not None else None,
            arm_warn_on=arm.warn_on if arm is not None else None,
            arm_warn_audible=arm.warn_audible if arm is not None else None,
            arm_warn_reason=arm.warn_reason if arm is not None else None,
            show_arm_warn_silent=bool(arm is not None and arm.warn_on is True
                                     and arm.warn_audible is False))

    def _message(self) -> str:
        if (self._phase == "HALT" and self._halted_phase == "MEASURE"
                and self._snap.arm is not None and self._snap.arm.tip_clear is False):
            return "腕の画面で先端を上げてから「続ける」"
        if self._blocked_message:
            return self._blocked_message
        if self._finished:
            base = "測定を終えました"
            return base + "（昇降機を戻せませんでした）" if self._lift_home_failed else base
        # WAIVER(demo): W-3 done で meas.touched が false なら「値を保存しました（当てていません）」
        if (self._result == "done" and self._snap.arm is not None
                and self._snap.arm.meas_touched is False):
            return "値を保存しました（当てていません）"
        # WAIVER(demo): W-3 meas_touch が false なら押す前から「当てずに…180 mm で止めます」
        # （数は witness_range_target_mm。§8.1）
        if self._snap.arm is not None and self._snap.arm.meas_touch is False:
            target = self._range_target if self._range_target is not None else self.p.witness_range_target_mm
            return (f"当てずに天面から {target:g} mm で止めます（中間発表までの特例）")
        if self._skip_measure and self._phase in ("TURN_BACK", "CHECK_STOW", "STOW",
                                                  "TURN_HOME", "LIFT_HOME", "DONE"):
            return "先端の機器が付いていないので当てる手順を飛ばしました"
        return ""

    # ------------------------------------------------------------------ 画面からの指示

    def start(self, raise_height_mm: float, range_target_mm: float,
              lower_max_mm: float) -> WitnessReply:
        if self._phase != "IDLE":
            return WitnessReply(False, "phase_not_accepting")
        self._now = max(self._now, 0.0)
        self._snap = self._read(self._now)
        self._gate_reason = ""
        ctx = self._make_ctx(raise_height_mm=raise_height_mm, range_target_mm=range_target_mm,
                             lower_max_mm=lower_max_mm)
        g = core.gate(core.CMD_WITNESS_START, self._snap, self.p, ctx)
        if not g.allowed:
            self._gate_reason = g.reason or ""
            return WitnessReply(False, g.reason or "state_unreadable")
        th, lift = self._snap.th, self._snap.lift
        self._yaw0 = th.yaw
        self._h0 = lift.height_mm
        self._raise = float(raise_height_mm)
        self._range_target = float(range_target_mm)
        self._lower_max = float(lower_max_mm)
        self._side = ""
        self._result = ""
        self._halt_reason = ""
        self._blocked_message = ""
        self._skip_measure = False
        self._lift_home_failed = False
        self._finished = False
        self._clear_results = {}
        self._clear_asked = False
        self._last_arm_stowed = self._snap.arm.stowed if self._snap.arm else None
        self._enter("CLEAR_SIDE")
        return WitnessReply(True)

    def stop(self) -> WitnessReply:
        if self._phase == "IDLE":
            return WitnessReply(False, "phase_not_accepting")
        if self._phase == "HALT":
            return WitnessReply(True)
        self._halt("stopped")
        return WitnessReply(True)

    def continue_(self) -> WitnessReply:
        if self._phase != "HALT":
            return WitnessReply(False, "phase_not_accepting")
        self._snap = self._read(self._now)
        if not core._witness_arm_ok(self._snap, self.p) and self._last_arm_stowed is not True:
            self._gate_reason = "arm_link_lost"
            return WitnessReply(False, "arm_link_lost")
        hp = self._halted_phase
        self._halt_reason = ""
        # WP-WIT-05（§9 #2）: TURN_FRONT/TURN_BACK で腕が deployed かつ高さが足りなければ、
        # MEASURE のあとと同じく昇降機を LIFT_UP の高さへ上げてから旋回する。
        if hp in ("TURN_FRONT", "TURN_BACK"):
            arm = self._snap.arm
            low = False
            if arm is not None and arm.deployed is True and self._raise is not None:
                if not core._witness_lift_height_ok(self._snap, self.p):
                    low = True
                elif (self._snap.lift is not None and self._snap.lift.height_mm is not None
                      and self._snap.lift.height_mm < self._raise - self.p.witness_height_tol_mm):
                    low = True
            if low:
                g = core.gate(core.CMD_LIFT_GOTO_RESUME, self._snap, self.p, self._make_ctx())
                if not g.allowed:
                    self._gate_reason = g.reason or ""
                    return WitnessReply(False, g.reason or "state_unreadable")
                self._halted_phase = ""
                self._resume_lift_pending = True
                self._enter(hp, reset_turn=True)
                return WitnessReply(True)
        if hp == "MEASURE":
            # MEASURE で止まったあとは、昇降機を LIFT_UP の高さへ上げてから TURN_BACK へ。
            # 先端が下がったまま（tip_clear でない）では旋回の関門で通らない
            gt = core.gate(core.CMD_WITNESS_TURN, self._snap, self.p, self._make_ctx())
            if not gt.allowed:
                self._gate_reason = gt.reason or ""
                return WitnessReply(False, gt.reason or "state_unreadable")
            g = core.gate(core.CMD_LIFT_GOTO_RESUME, self._snap, self.p, self._make_ctx())
            if not g.allowed:
                self._gate_reason = g.reason or ""
                return WitnessReply(False, g.reason or "state_unreadable")
            self._halted_phase = ""
            self._resume_lift_pending = True
            self._enter("TURN_BACK", reset_turn=True)
            return WitnessReply(True)
        # WP-WIT-05（§9 #3）: DEPLOY → CHECK_DEPLOY、STOW → CHECK_STOW からやり直す
        target = {"DEPLOY": "CHECK_DEPLOY", "STOW": "CHECK_STOW"}.get(hp, hp)
        # その段の関門をもう一度通す（CHECK 系は問い合わせ直しのため素通し）
        check = {"TURN_OUT": core.CMD_WITNESS_TURN, "TURN_FRONT": core.CMD_WITNESS_TURN,
                 "TURN_BACK": core.CMD_WITNESS_TURN, "TURN_HOME": core.CMD_WITNESS_TURN,
                 "LIFT_UP": core.CMD_LIFT_GOTO_UP, "LIFT_HOME": core.CMD_LIFT_GOTO_HOME,
                 # WAIVER(demo): W-4 STOW_CONFIRM の待ちへ戻るときも関門をもう一度通す（§2.3）
                 "STOW_CONFIRM": core.CMD_ARM_STOW_CONFIRM}.get(target)
        if check is not None:
            g = core.gate(check, self._snap, self.p, self._make_ctx())
            if not g.allowed:
                self._gate_reason = g.reason or ""
                return WitnessReply(False, g.reason or "state_unreadable")
        self._halted_phase = ""
        self._enter(target, reset_turn=target in _TURN_PHASES)
        # WAIVER(demo): W-4 STOW_CONFIRM の待ちへ戻る（「続ける」は待ちへ戻る。§8.2）
        # CHECK / CLEAR は問い合わせからやり直す
        if target in ("CLEAR_SIDE", "CHECK_DEPLOY", "CHECK_STOW"):
            self._clear_results = {}
            self._clear_asked = False
        return WitnessReply(True)

    # WAIVER(demo): W-4 格納の確かめ（§8.2）。人の操作の入口。IDLE でも受ける。
    def stow_confirm(self) -> WitnessReply:
        if self._phase not in ("IDLE", "STOW_CONFIRM"):
            return WitnessReply(False, "phase_not_accepting")
        self._snap = self._read(self._now)
        g = core.gate(core.CMD_ARM_STOW_CONFIRM, self._snap, self.p, self._make_ctx())
        if not g.allowed:
            self._gate_reason = g.reason or ""
            return WitnessReply(False, g.reason or "state_unreadable")
        if not self._emit(core.CMD_ARM_STOW_CONFIRM):
            return WitnessReply(False, self._gate_reason or "state_unreadable")
        return WitnessReply(True)

    def abort(self) -> WitnessReply:
        if self._phase == "IDLE":
            return WitnessReply(False, "phase_not_accepting")
        if self._phase != "HALT":
            self._halt("aborted")
        self._enter("IDLE")
        self._halt_reason = ""
        self._halted_phase = ""
        return WitnessReply(True)

    # ------------------------------------------------------------------ 送り口

    def _make_ctx(self, raise_height_mm=None, range_target_mm=None, lower_max_mm=None) -> core.WitnessCtx:
        who = self._runner.phase if self._runner is not None else "IDLE"
        snap_moving = bool(self._snap.lift is not None and self._snap.lift.moving)
        own_moving = bool(self._lift_sent and self._lift is not None
                          and self._lift.goto_status() is None)
        lift_moving = snap_moving or own_moving
        age = None
        if self._clear_asked:
            age = self._now - self._clear_sent_ms
        clear_result = None
        # 今の段が見る側の結果（CLEAR_SIDE は左右、CHECK 系は CURRENT）
        if self._phase in ("CLEAR_SIDE",):
            vals = [self._clear_results.get(s) for s in ("LEFT", "RIGHT")]
            clear_result = vals[0] if vals[0] is not None else vals[1]
            if clear_result is None:
                clear_result = None
        elif self._phase in ("CHECK_DEPLOY", "CHECK_STOW", "DEPLOY", "STOW"):
            clear_result = self._clear_results.get("CURRENT")
        side_yaw = None
        if self._yaw0 is not None and self._side in ("LEFT", "RIGHT"):
            side_yaw = core.wrap_angle(self._yaw0 + (math.pi / 2.0 if self._side == "LEFT" else -math.pi / 2.0))
        return core.WitnessCtx(
            yaw0=self._yaw0, side_yaw=side_yaw,
            raise_height_mm=raise_height_mm if raise_height_mm is not None else self._raise,
            range_target_mm=range_target_mm if range_target_mm is not None else self._range_target,
            lower_max_mm=lower_max_mm if lower_max_mm is not None else self._lower_max,
            clearance_result=clear_result, clearance_age_ms=age,
            runner_idle=(who == "IDLE"), lift_moving=lift_moving,
            # WAIVER(demo): W-4 関門が見る段（IDLE か STOW_CONFIRM か）。止まったあとの
            # 「続ける」は止まった段へ戻るので、HALT のときは止まった段を見る
            witness_phase=(self._halted_phase if self._phase == "HALT" else self._phase))

    def _th_adjust_lag(self) -> bool:
        """関門が通らなかった理由が、th の結果と状態の配信のずれ（WP-PANEL-04）か。

        th は旋回の DONE を返したあと、状態の配信が ADJUST から WORKING へ
        変わるまで少し遅れる。そのあいだは関門が th_not_at_panel で通らない。
        止まらずに待つ（出さずに次の周期でもう一度。段の締め切りは効く）。
        PAUSE・ESTOP などそれ以外の理由では止まる。PanelWorker と同じ判定で、
        関門の通す条件自体は変えない。
        """
        th = self._snap.th
        return (self._gate_reason == "th_not_at_panel"
                and th is not None and th.state == "ADJUST")

    def _emit(self, command: str, **kw) -> bool:
        """関門（core.gate）を通してから口へ出す。通らなければ False。"""
        if self._phase == "HALT" and command not in ("meas.stop", core.CMD_LIFT_STOP, core.CMD_ARM_STOP):
            return False
        g = core.gate(command, self._snap, self.p, self._make_ctx())
        if not g.allowed:
            self._gate_reason = g.reason or ""
            return False
        self._gate_reason = ""
        if command == core.CMD_WITNESS_TURN:
            if self._th is None:
                return False
            self._cmd_seq += 1
            cid = f"{self._cmd_prefix}-w{self._cmd_seq}"
            self._sent[cid] = "turn"
            self._turn_id, self._turn_done, self._turn_cancelled, self._turn_rejected = cid, False, False, ""
            self._th.send(cid, "meas.turn", "", 0.0, 0.0, 0.0, kw["angle_rad"])
            return True
        if command == core.CMD_WITNESS_DONE:
            if self._th is None:
                return False
            self._cmd_seq += 1
            cid = f"{self._cmd_prefix}-w{self._cmd_seq}"
            self._sent[cid] = "done"
            self._done_id, self._done_sent, self._done_received, self._done_rejected = cid, True, False, ""
            self._th.send(cid, "meas.done")
            return True
        if command == "meas.stop":
            if self._th is None:
                return False
            self._cmd_seq += 1
            cid = f"{self._cmd_prefix}-w{self._cmd_seq}"
            self._sent[cid] = "stop"
            self._th.send(cid, "meas.stop")
            return True
        if command in (core.CMD_LIFT_GOTO_UP, core.CMD_LIFT_GOTO_RESUME, core.CMD_LIFT_GOTO_HOME):
            if self._lift is None:
                return False
            target = kw["target_mm"]
            # 昇降機の口の goto の決まり（DetailedDesign-panel.md §2.2）: その意図の最初の 1 回だけ
            # new=True。_lift_sent が False の間が最初の 1 回（段に入ると False に戻る）。
            # 測定の流れのあとの上げ戻し（CMD_LIFT_GOTO_RESUME）も、前の結果を使わない。
            self._lift.goto(target, new=not self._lift_sent)
            self._lift_sent = True
            return True
        if command in (core.CMD_ARM_GOTO_DEPLOY, core.CMD_ARM_GOTO_STOW):
            if self._arm is None:
                return False
            self._arm.goto(kw["pos"])
            self._arm_sent = True
            return True
        if command == core.CMD_ARM_STOW_CONFIRM:
            # WAIVER(demo): W-4 関門を通してから腕の制御器へ stow_confirm を出す
            if self._arm is None:
                return False
            self._arm.stow_confirm()
            self._stow_confirm_sent = True
            self._stow_confirm_sent_ms = self._now
            return True
        if command == core.CMD_ARM_MEASURE:
            if self._arm is None:
                return False
            self._meas_id_seq += 1
            self._current_meas_id = self._meas_id_seq
            self._arm.measure(self._range_target, self._lower_max, self._current_meas_id)
            self._measure_sent = True
            return True
        if command == core.CMD_LIFT_STOP:
            if self._lift is not None:
                self._lift.stop()
            return True
        if command == core.CMD_ARM_STOP:
            if self._arm is not None:
                self._arm.stop()
            return True
        return False

    # ------------------------------------------------------------------ 読む

    def _read(self, now_ms: float) -> core.Snapshot:
        arm = self._arm.status() if self._arm is not None else None
        if arm is not None and arm.stowed is not None and core._witness_arm_ok(
                core.Snapshot(now_ms=now_ms, arm=arm), self.p):
            self._last_arm_stowed = arm.stowed
        runner_phase = self._runner.phase if self._runner is not None else ""
        return core.Snapshot(now_ms=now_ms, th=self._th.status() if self._th else None,
                             lift=self._lift.status() if self._lift else None,
                             arm=arm, runner_phase=runner_phase)

    def _drain(self) -> None:
        if self._th is not None:
            for r in self._th.poll_replies():
                purpose = self._sent.get(r.command_id)
                if not r.accepted:
                    if purpose == "turn" and r.command_id == self._turn_id:
                        self._turn_rejected = r.reject_reason or "rejected"
                    elif purpose == "done" and r.command_id == self._done_id:
                        self._done_rejected = r.reject_reason or "rejected"
                    elif purpose == "stop" and self._phase == "HALT":
                        pass
                    elif purpose is not None and self._phase != "HALT" and purpose not in ("stop",):
                        self._turn_rejected = self._turn_rejected or r.reject_reason or "rejected"
            for r in self._th.poll_results():
                purpose = self._sent.get(r.command_id)
                if purpose == "turn" and r.command_id == self._turn_id:
                    if r.result == "DONE":
                        self._turn_done = True
                    elif r.result == "CANCELLED":
                        self._turn_cancelled = True
                elif purpose == "done" and r.command_id == self._done_id:
                    if r.result == "DONE":
                        self._done_received = True
            for r in self._th.poll_clearances():
                if r.request_id == self._clear_id:
                    self._clear_results[r.side] = r.result
        if self._arm is not None:
            pass

    # ------------------------------------------------------------------ 段の遷移

    def _enter(self, phase: str, reset_turn: bool = False) -> None:
        old = self._phase
        self._phase = phase
        self._phase_since = self._now
        if reset_turn or (phase in _TURN_PHASES and phase != old):
            self._turn_target = None
            self._turn_id = None
            self._turn_done = False
            self._turn_cancelled = False
            self._turn_rejected = ""
            self._turn_retries = 0
        self._lift_sent = False
        self._arm_sent = False
        if phase in ("CLEAR_SIDE", "CHECK_DEPLOY", "CHECK_STOW"):
            self._clear_asked = False
            self._clear_results = {}
            self._clear_sides = ()
        if phase != "MEASURE":
            self._measure_sent = False
        if phase == "STOW_CONFIRM":
            # WAIVER(demo): W-4 待ちに入ったら「押したあと」の締め切りはまだ立っていない
            self._stow_confirm_sent = False
        if phase == "MEASURE":
            self._current_meas_id = None   # 送る前の前の結果を読まない
        if phase not in ("LIFT_HOME", "DONE"):
            self._done_sent = False

    def _halt(self, reason: str) -> None:
        if self._phase == "HALT":
            return
        self._halted_phase = self._phase
        self._phase = "HALT"
        self._halt_reason = reason
        self._halt_gate_reason = self._gate_reason
        # 止まるとき：昇降機と腕へ stop、th が ADJUST なら meas.stop
        s = self._snap
        self._emit(core.CMD_LIFT_STOP)
        self._emit(core.CMD_ARM_STOP)
        if s.th is not None and s.th.state == "ADJUST":
            self._emit("meas.stop")

    def _deadline_ms(self) -> Optional[float]:
        p = self.p
        if self._phase in _TURN_PHASES:
            return p.witness_turn_timeout_ms
        if self._phase in ("LIFT_UP", "LIFT_HOME"):
            return p.witness_lift_timeout_ms
        if self._phase in ("DEPLOY", "STOW", "CHECK_DEPLOY", "CHECK_STOW", "CLEAR_SIDE"):
            return p.witness_arm_move_timeout_ms
        # WAIVER(demo): W-4 人を待つ間は締め切りなし、押してからは arm_move の締め切り
        if self._phase == "STOW_CONFIRM":
            return p.witness_arm_move_timeout_ms if self._stow_confirm_sent else None
        if self._phase == "MEASURE":
            return p.witness_measure_timeout_ms
        return None

    # ------------------------------------------------------------------ 1 回

    def step(self, now_ms: float) -> None:
        self._now = now_ms
        self._gate_reason = ""
        self._snap = self._read(now_ms)
        self._drain()
        s = self._snap
        if self._done_received and self._phase == "DONE":
            self._finished = True
            self._enter("IDLE")
            return
        if self._phase in ("IDLE", "HALT", "DONE"):
            return
        # どの段からでも効く止まり
        th = s.th
        if th is not None and (th.mode != "AT_PANEL" or th.state not in ("WORKING", "ADJUST")):
            self._halt("th_not_at_panel")
            return
        if th is None or not core._th_readable(s, self.p):
            self._halt("state_unreadable")
            return
        if not core._witness_arm_ok(s, self.p):
            self._halt("arm_link_lost")
            return
        if s.arm is not None and s.arm.state in ("FAULT",):
            self._halt("arm_fault")
            return
        if s.arm is not None and s.arm.state == "ESTOP":
            self._halt("arm_fault")
            return
        # WP-WIT-05（§9 #1）: DEPLOY・STOW で腕が動いている間も向きが外れたら止まる
        if self._phase in ("DEPLOY", "STOW"):
            sy = self._make_ctx().side_yaw
            if sy is None or abs(core.angle_diff(s.th.yaw, sy)) > self.p.witness_turn_tol_rad:
                self._gate_reason = "yaw_mismatch"
                self._halt("yaw_mismatch")
                return
        dl = self._deadline_ms()
        # WAIVER(demo): W-4 押してからの締め切りは押した時刻から数える（入った時刻からでない）
        dl_from = (self._stow_confirm_sent_ms
                   if self._phase == "STOW_CONFIRM" and self._stow_confirm_sent
                   else self._phase_since)
        if dl is not None and now_ms - dl_from > dl:
            self._halt("timeout")
            return
        getattr(self, "_do_" + self._phase.lower())(s)

    # ------------------------------------------------------------------ 段の処理

    def _ask_clearance(self, sides: Sequence[str]) -> None:
        # PanelWorker と同じ直し（WP-PANEL-12。同じ形は 1 回だけ出して待つ形だった）:
        # th の状態の配信が ADJUST のあいだは出さず、答えが panel_clear_retry_ms のあいだ
        # 揃わなければ新しい id で出し直す。前の答えは捨て、古い id の遅れた答えは使わない。
        th = self._snap.th
        if th is not None and th.state == "ADJUST":
            return
        if self._clear_asked:
            if all(s in self._clear_results for s in self._clear_sides):
                return
            if self._now - self._clear_sent_ms < self.p.panel_clear_retry_ms:
                return
            self._clear_results = {}
        self._cmd_seq += 1
        self._clear_id = f"{self._cmd_prefix}-clr{self._cmd_seq}"
        self._clear_sent_ms = self._now
        self._clear_sides = tuple(sides)
        self._clear_asked = True
        if self._th is not None:
            self._th.check_clearance(self._clear_id, tuple(sides), self.p.witness_arm_region)

    def _clear_value(self, side: str) -> Optional[str]:
        return self._clear_results.get(side)

    def _do_clear_side(self, s):
        self._ask_clearance(("LEFT", "RIGHT"))
        left = self._clear_value("LEFT")
        right = self._clear_value("RIGHT")
        if left is None and right is None:
            return
        if left is None or right is None:
            return
        if left == "CLEAR":
            self._side = "LEFT"
        elif right == "CLEAR":
            self._side = "RIGHT"
        else:
            # 両方とも塞がり（UNKNOWN も）→ 何も動かさず IDLE、meas.done を出さない
            self._blocked_message = "腕を振る範囲が空いていません"
            self._enter("IDLE")
            return
        self._enter("TURN_OUT")

    def _turn_target_for(self, phase: str) -> float:
        if phase in ("TURN_OUT", "TURN_BACK"):
            return core.wrap_angle(self._yaw0 + (math.pi / 2.0 if self._side == "LEFT" else -math.pi / 2.0))
        return self._yaw0

    def _do_turn(self, s, phase: str) -> None:
        target = self._turn_target_for(phase)
        if self._turn_id is None:
            self._turn_target = target
            angle = core.angle_diff(target, s.th.yaw)
            if abs(angle) <= self.p.witness_turn_tol_rad:
                self._advance_after_turn(phase)
                return
            if not self._emit(core.CMD_WITNESS_TURN, angle_rad=angle):
                if self._th_adjust_lag():
                    return
                self._halt(self._gate_reason or "gate")
                return
            return
        if self._turn_rejected:
            self._halt(self._turn_rejected)
            return
        if self._turn_cancelled:
            self._halt("cancelled")
            return
        if not self._turn_done:
            return
        # DONE のあと残りが許容を越えたら出し直す
        residual = core.angle_diff(target, s.th.yaw)
        if abs(residual) > self.p.witness_turn_tol_rad:
            if self._turn_retries < self.p.witness_turn_retry_max:
                self._turn_retries += 1
                self._turn_id = None      # 次の step で残りを出す
                return
            self._halt("turn_not_aligned")
            return
        self._advance_after_turn(phase)

    def _advance_after_turn(self, phase: str) -> None:
        self._turn_id = None
        nxt = {"TURN_OUT": "LIFT_UP", "TURN_FRONT": "MEASURE", "TURN_BACK": "CHECK_STOW",
               "TURN_HOME": "LIFT_HOME"}[phase]
        if phase == "TURN_FRONT":
            arm = self._snap.arm
            self._skip_measure = bool(arm is not None and arm.meas_ready is not True)
            if self._skip_measure:
                nxt = "TURN_BACK"
        self._enter(nxt)

    def _do_gap_raise(self, s, cmd: str, target: float, nxt: str) -> None:
        if not self._emit(cmd, target_mm=target):
            if self._th_adjust_lag():
                return
            self._halt(self._gate_reason or "gate")
            return
        st = self._lift.goto_status() if self._lift is not None else None
        if st == "ARRIVED":
            if self._lift_sent:
                self._lift_sent = False
            self._enter(nxt)
        elif st in ("NOT_ARRIVED", "PREEMPTED"):
            self._lift_sent = False
            self._halt("lift_not_arrived" if st == "NOT_ARRIVED" else "lift_preempted")

    def _do_lift_up(self, s):
        self._do_gap_raise(s, core.CMD_LIFT_GOTO_UP, self._raise, "CHECK_DEPLOY")

    def _do_lift_home(self, s):
        if not self._emit(core.CMD_LIFT_GOTO_HOME, target_mm=self._h0):
            self._halt(self._gate_reason or "gate")
            return
        st = self._lift.goto_status() if self._lift is not None else None
        if st == "ARRIVED":
            self._lift_sent = False
            self._send_done()
            return
        if st in ("NOT_ARRIVED", "PREEMPTED"):
            # 戻せなくても meas.done を出し、戻せなかったことを画面に出す
            self._lift_home_failed = True
            self._lift_sent = False
            self._send_done()
            return

    def _send_done(self) -> None:
        if self._done_sent:
            return
        if not self._emit(core.CMD_WITNESS_DONE):
            if self._th_adjust_lag():
                return   # DONE は次の周期でもう一度出す（_do_lift_home が呼び直す）
            self._halt(self._gate_reason or "gate")
            return
        self._enter("DONE")

    def _do_done(self, s):
        pass    # 結果は step の先頭で IDLE へ

    def _do_check(self, s, nxt: str) -> None:
        self._ask_clearance(("CURRENT",))
        v = self._clear_value("CURRENT")
        if v is None:
            return
        if v == "CLEAR":
            self._enter(nxt)
        else:
            self._halt("clearance_not_clear")

    def _do_check_deploy(self, s):
        self._do_check(s, "DEPLOY")

    def _do_check_stow(self, s):
        self._do_check(s, "STOW")

    def _do_arm_move(self, s, pos: str, done_flag: str, nxt: str) -> None:
        # WP-WIT-05（§9 #3）: 段に入って 1 回だけ関門を通して goto を出す。あとは到着を待つ
        if not self._arm_sent:
            if not self._emit(core.CMD_ARM_GOTO_DEPLOY if pos == "deploy" else core.CMD_ARM_GOTO_STOW,
                              pos=pos):
                if self._th_adjust_lag():
                    return
                self._halt(self._gate_reason or "gate")
                return
        arm = s.arm
        if done_flag == "deployed" and arm is not None and arm.deployed is True:
            self._enter(nxt)
        elif done_flag == "stowed" and arm is not None and arm.stowed is True:
            self._enter(nxt)

    def _do_deploy(self, s):
        self._do_arm_move(s, "deploy", "deployed", "TURN_FRONT")

    def _do_stow(self, s):
        # WAIVER(demo): W-4 STOW のあと stow_sw オフなら stowed を待たず STOW_CONFIRM へ
        arm = s.arm
        if arm is not None and arm.stow_sw is False and arm.stowed is not True:
            if not self._arm_sent:
                if not self._emit(core.CMD_ARM_GOTO_STOW, pos="stow"):
                    if self._th_adjust_lag():
                        return
                    self._halt(self._gate_reason or "gate")
                    return
            # goto を出したあとは角度で格納位置まで来るのを待つ（fake は move 後に待つ）
            # stow_confirm_wait が立ったら STOW_CONFIRM へ。立っていなければ待つ。
            if arm.stow_confirm_wait is True:
                self._enter("STOW_CONFIRM")
            return
        self._do_arm_move(s, "stow", "stowed", "TURN_HOME")

    def _do_stow_confirm(self, s):
        # WAIVER(demo): W-4 人を待つ（締め切りなし）→ 押して stowed で TURN_HOME
        arm = s.arm
        if arm is not None and arm.stow_confirm_rejected is True:
            self._halt("stow_confirm_rejected")
            return
        if arm is not None and arm.stowed is True:
            self._enter("TURN_HOME")

    def _do_measure(self, s):
        arm = s.arm
        # meas.id が今の id のときだけ result を読む（前の結果を読まない）
        same = (arm is not None and self._current_meas_id is not None
                and arm.meas_id == self._current_meas_id)
        if same and arm.meas_result in ("done", "not_reached", "no_contact"):
            self._result = arm.meas_result
            self._enter("TURN_BACK")
            return
        if not self._measure_sent:
            if not self._emit(core.CMD_ARM_MEASURE):
                if self._th_adjust_lag():
                    return
                self._halt(self._gate_reason or "gate")
                return
            return
        if same and arm.meas_result in ("stopped", "fault", "rejected"):
            self._halt(arm.meas_reason or arm.meas_result)

    def _do_turn_out(self, s):
        self._do_turn(s, "TURN_OUT")

    def _do_turn_front(self, s):
        # WP-WIT-05（§9 #2）: 「続ける」で昇降機を上げてから旋回（TURN_BACK と同じ）
        if self._resume_lift_pending:
            if not self._emit(core.CMD_LIFT_GOTO_RESUME, target_mm=self._raise):
                self._halt(self._gate_reason or "gate")
                return
            st = self._lift.goto_status() if self._lift is not None else None
            if st == "ARRIVED":
                self._lift_sent = False
                self._resume_lift_pending = False
            elif st in ("NOT_ARRIVED", "PREEMPTED"):
                self._lift_sent = False
                self._halt("lift_not_arrived" if st == "NOT_ARRIVED" else "lift_preempted")
            return
        self._do_turn(s, "TURN_FRONT")

    def _do_turn_back(self, s):
        if self._resume_lift_pending:
            if not self._emit(core.CMD_LIFT_GOTO_RESUME, target_mm=self._raise):
                self._halt(self._gate_reason or "gate")
                return
            st = self._lift.goto_status() if self._lift is not None else None
            if st == "ARRIVED":
                self._lift_sent = False
                self._resume_lift_pending = False
            elif st in ("NOT_ARRIVED", "PREEMPTED"):
                self._lift_sent = False
                self._halt("lift_not_arrived" if st == "NOT_ARRIVED" else "lift_preempted")
            return
        self._do_turn(s, "TURN_BACK")

    def _do_turn_home(self, s):
        self._do_turn(s, "TURN_HOME")
