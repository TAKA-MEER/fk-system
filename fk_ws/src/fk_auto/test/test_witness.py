"""お立会試験の仮の流れ WitnessRunner のホストの試験（DetailedDesign-witness.md §6）。

どれも試験の中で合成した架空の値で作る。FakeTh / FakeLift / FakeArmCtl で回す。
"""
from __future__ import annotations

import math

import pytest

from fk_auto import core
from fk_auto.fakes import FakeArmCtl, FakeLift, FakeTh, ThModel
from fk_auto.runner import Runner
from fk_auto.witness import WitnessRunner


class Wit:
    """偽の口と WitnessRunner をまとめて時刻を進める。"""

    def __init__(self, params=None, turn_time_ms=0, height=100.0, status_lag_ms=0):
        self.p = params or core.Params()
        self.th = FakeTh(ThModel(turn_time_ms=turn_time_ms, status_lag_ms=status_lag_ms))
        self.lift = FakeLift(height_mm=height)
        self.arm = FakeArmCtl()
        self.auto = Runner(self.th, self.lift, None, None, self.p, command_id_prefix="t")
        self.wit = WitnessRunner(self.th, self.lift, self.arm, runner=self.auto, params=self.p,
                                 command_id_prefix="w")
        self.now = 0.0
        self._tick()

    def _tick(self, n=1, dt=100.0):
        for _ in range(n):
            self.now += dt
            self.th.advance(self.now)
            self.lift.advance(self.now)
            self.arm.advance(self.now)
            self.wit.step(self.now)

    def enter(self):
        assert self.th.model.human_enter_at_panel()
        self._tick(1)

    def start(self, h=1000.0, r=180.0, lo=400.0):
        return self.wit.start(h, r, lo)

    def run_until(self, pred, max_ticks=800):
        for _ in range(max_ticks):
            if self.wit.phase == "IDLE" and getattr(self, "_started", False):
                return True
            if pred():
                return True
            self._tick()
        return pred()

    def run_all(self, max_ticks=800):
        self._started = True
        return self.run_until(lambda: self.wit.phase == "IDLE", max_ticks)


def _snap(th=None, arm=None, lift=None, now=1000.0):
    return core.Snapshot(now_ms=now, th=th, lift=lift, arm=arm)


def _th(mode="AT_PANEL", state="WORKING", yaw=0.3, pose_valid=True):
    return core.ThStatus(read_ms=1000.0, interface_version="1", mode=mode, state=state,
                         pose_valid=pose_valid, x=0.0, y=0.0, yaw=yaw)


def _lift(height=100.0, now=1000.0):
    return core.LiftStatus(height_read_ms=now, at_bottom=height <= 0, height_mm=height,
                           height_above_bottom_mm=height, arm_read_ms=now, arm_stowed=True,
                           arm_link_ok=True, origin_ok=True, operator_is_human=False)


def _arm(stowed=True, deployed=False, phase="idle", ready=True, state="IDLE", tip=False):
    return core.ArmCtlStatus(read_ms=1000.0, state=state, stowed=stowed, deployed=deployed,
                             meas_phase=phase, meas_ready=ready, tip_moving=tip)


GOOD_CTX = core.WitnessCtx(yaw0=0.3, side_yaw=0.3 + math.pi / 2.0, raise_height_mm=1000.0,
                           range_target_mm=180.0, lower_max_mm=400.0, clearance_result="CLEAR",
                           clearance_age_ms=100.0, runner_idle=True)


def _gate(cmd, snap, ctx=GOOD_CTX):
    return core.gate(cmd, snap, core.Params(), ctx)


# ---------------------------------------------------------------------------
# 関門の各行（直接。呼び出し側で効くことは Runner を通す試験で別に）
# ---------------------------------------------------------------------------

def test_gate_start_ok():
    assert _gate(core.CMD_WITNESS_START, _snap(_th(), _arm(), _lift())).allowed


def test_gate_start_th_not_at_panel():
    g = _gate(core.CMD_WITNESS_START, _snap(_th(mode="AUTO_MEASURE", state="WAIT"), _arm(), _lift()))
    assert not g.allowed and g.reason == "th_not_at_panel"


def test_gate_start_pose_invalid():
    g = _gate(core.CMD_WITNESS_START, _snap(_th(pose_valid=False), _arm(), _lift()))
    assert not g.allowed and g.reason == "pose_invalid"


def test_gate_start_arm_not_stowed_and_fault():
    g = _gate(core.CMD_WITNESS_START, _snap(_th(), _arm(stowed=False), _lift()))
    assert not g.allowed and g.reason == "arm_not_stowed"
    g = _gate(core.CMD_WITNESS_START, _snap(_th(), _arm(state="FAULT"), _lift()))
    assert not g.allowed and g.reason == "arm_fault"


def test_gate_start_runner_and_values():
    ctx = core.WitnessCtx(yaw0=0.3, raise_height_mm=1000, range_target_mm=180, lower_max_mm=400,
                          runner_idle=False)
    g = _gate(core.CMD_WITNESS_START, _snap(_th(), _arm(), _lift()), ctx)
    assert not g.allowed and g.reason == "runner_not_idle"
    for bad in (core.WitnessCtx(yaw0=0.3, raise_height_mm=0, range_target_mm=180, lower_max_mm=400, runner_idle=True),
                core.WitnessCtx(yaw0=0.3, raise_height_mm=2501, range_target_mm=180, lower_max_mm=400, runner_idle=True),
                core.WitnessCtx(yaw0=0.3, raise_height_mm=1000, range_target_mm=59, lower_max_mm=400, runner_idle=True),
                core.WitnessCtx(yaw0=0.3, raise_height_mm=1000, range_target_mm=401, lower_max_mm=400, runner_idle=True),
                core.WitnessCtx(yaw0=0.3, raise_height_mm=1000, range_target_mm=180, lower_max_mm=0, runner_idle=True),
                core.WitnessCtx(yaw0=0.3, raise_height_mm=1000, range_target_mm=180, lower_max_mm=601, runner_idle=True)):
        assert not _gate(core.CMD_WITNESS_START, _snap(_th(), _arm(), _lift()), bad).allowed


def test_gate_done_requires_stowed():
    assert _gate(core.CMD_WITNESS_DONE, _snap(_th(), _arm(), _lift())).allowed
    g = _gate(core.CMD_WITNESS_DONE, _snap(_th(), _arm(stowed=False, deployed=True), _lift()))
    assert not g.allowed and g.reason == "arm_not_stowed"
    g = _gate(core.CMD_WITNESS_DONE, _snap(_th(), _arm(stowed=True), _lift()))
    assert g.allowed


def test_gate_turn():
    assert _gate(core.CMD_WITNESS_TURN, _snap(_th(), _arm(stowed=True), _lift())).allowed
    assert _gate(core.CMD_WITNESS_TURN, _snap(_th(), _arm(stowed=False, deployed=True), _lift(1000.0))).allowed
    g = _gate(core.CMD_WITNESS_TURN, _snap(_th(), _arm(stowed=False, deployed=True, tip=True), _lift()))
    assert not g.allowed and g.reason == "arm_not_stowed"
    ctx = core.WitnessCtx(yaw0=0.3, runner_idle=True, lift_moving=True)
    g = _gate(core.CMD_WITNESS_TURN, _snap(_th(), _arm(), _lift()), ctx)
    assert not g.allowed and g.reason == "lift_moving"


def test_gate_gotos():
    assert _gate(core.CMD_LIFT_GOTO_UP, _snap(_th(yaw=GOOD_CTX.side_yaw), _arm(), _lift())).allowed
    g = _gate(core.CMD_LIFT_GOTO_UP, _snap(_th(yaw=GOOD_CTX.side_yaw), _arm(stowed=False), _lift()))
    assert not g.allowed and g.reason == "arm_not_stowed"
    assert _gate(core.CMD_LIFT_GOTO_HOME, _snap(_th(), _arm(), _lift())).allowed
    assert _gate(core.CMD_LIFT_GOTO_RESUME,
                 _snap(_th(), _arm(stowed=False, deployed=True), _lift())).allowed
    g = _gate(core.CMD_LIFT_GOTO_RESUME, _snap(_th(), _arm(deployed=True, phase="lower"), _lift()))
    assert not g.allowed and g.reason == "arm_busy"


def test_gate_arm_moves():
    snap = _snap(_th(yaw=GOOD_CTX.side_yaw), _arm(), core.LiftStatus(height_read_ms=1000.0, at_bottom=False,
                                                height_mm=1000.0, height_above_bottom_mm=1000.0,
                                                arm_read_ms=1000.0, arm_stowed=True,
                                                arm_link_ok=True, origin_ok=True,
                                                operator_is_human=False))
    assert _gate(core.CMD_ARM_GOTO_DEPLOY, snap).allowed
    for bad_height in (900.0, 1100.0):
        bad_lift = core.LiftStatus(height_read_ms=1000.0, at_bottom=False, height_mm=bad_height,
                                   height_above_bottom_mm=bad_height, arm_read_ms=1000.0,
                                   arm_stowed=True, arm_link_ok=True, origin_ok=True,
                                   operator_is_human=False)
        g = _gate(core.CMD_ARM_GOTO_DEPLOY, _snap(_th(yaw=GOOD_CTX.side_yaw), _arm(), bad_lift))
        assert not g.allowed and g.reason == "lift_height_mismatch"
    ctx = core.WitnessCtx(yaw0=0.3, side_yaw=GOOD_CTX.side_yaw, raise_height_mm=1000,
                          clearance_result="BLOCKED", clearance_age_ms=100, runner_idle=True)
    g = _gate(core.CMD_ARM_GOTO_DEPLOY, snap, ctx)
    assert not g.allowed and g.reason == "clearance_not_clear"
    ctx = core.WitnessCtx(yaw0=0.3, side_yaw=GOOD_CTX.side_yaw, raise_height_mm=1000,
                          clearance_result="CLEAR", clearance_age_ms=2001, runner_idle=True)
    assert not _gate(core.CMD_ARM_GOTO_STOW, snap, ctx).allowed
    assert _gate(core.CMD_ARM_GOTO_STOW, snap, GOOD_CTX).allowed


def test_gate_measure():
    snap = _snap(_th(), _arm(stowed=False, deployed=True), _lift())
    assert _gate(core.CMD_ARM_MEASURE, snap).allowed
    g = _gate(core.CMD_ARM_MEASURE, _snap(_th(), _arm(stowed=False, deployed=False), _lift()))
    assert not g.allowed and g.reason == "arm_not_deployed"
    g = _gate(core.CMD_ARM_MEASURE, _snap(_th(), _arm(stowed=False, deployed=True, ready=False), _lift()))
    assert not g.allowed and g.reason == "arm_not_ready"
    g = _gate(core.CMD_ARM_MEASURE, _snap(_th(yaw=0.3 + 0.5), _arm(stowed=False, deployed=True), _lift()))
    assert not g.allowed and g.reason == "yaw_mismatch"


# WAIVER(demo): W-4 格納の確かめの関門（§8.2）。通る直前と通らない側。
def _arm_wait(wait=True, **kw):
    base = _arm(**kw)
    return core.ArmCtlStatus(**{**base.__dict__, "stow_confirm_wait": wait})


def test_gate_stow_confirm():
    ctx_idle = core.WitnessCtx(witness_phase="IDLE")
    ctx_sc = core.WitnessCtx(witness_phase="STOW_CONFIRM")
    assert _gate(core.CMD_ARM_STOW_CONFIRM, _snap(_th(), _arm_wait(True), _lift()), ctx_idle).allowed
    assert _gate(core.CMD_ARM_STOW_CONFIRM, _snap(_th(), _arm_wait(True), _lift()), ctx_sc).allowed
    # stow_confirm_wait が true でない
    g = _gate(core.CMD_ARM_STOW_CONFIRM, _snap(_th(), _arm_wait(False), _lift()), ctx_sc)
    assert not g.allowed and g.reason == "stow_confirm_not_waiting"
    # 段が IDLE／STOW_CONFIRM でない
    g = _gate(core.CMD_ARM_STOW_CONFIRM, _snap(_th(), _arm_wait(True), _lift()),
              core.WitnessCtx(witness_phase="TURN_HOME"))
    assert not g.allowed and g.reason == "phase_not_accepting"
    # 昇降機が動いている
    g = _gate(core.CMD_ARM_STOW_CONFIRM, _snap(_th(), _arm_wait(True), _lift()),
              core.WitnessCtx(witness_phase="STOW_CONFIRM", lift_moving=True))
    assert not g.allowed and g.reason == "lift_moving"
    # 腕の制御器と繋がっていない
    g = _gate(core.CMD_ARM_STOW_CONFIRM, _snap(_th(), None, _lift()), ctx_sc)
    assert not g.allowed and g.reason == "arm_link_lost"


def test_gate_stops_always():
    s = _snap(_th(mode="IDLE", state="NONE"), _arm(state="FAULT"), _lift())
    assert _gate(core.CMD_LIFT_STOP, s).allowed
    assert _gate(core.CMD_ARM_STOP, s).allowed
    assert _gate("meas.stop", s).allowed


# ---------------------------------------------------------------------------
# 一通り
# ---------------------------------------------------------------------------

def test_run_left_clear():
    w = Wit()
    w.th.model.yaw = 0.2
    w.enter()
    assert w.start().accepted
    assert w.run_all()
    assert w.wit.phase == "IDLE"
    assert "meas.done" in w.th.commands()
    assert "meas.turn" in w.th.commands()
    turns = [c for c in w.th.sent if c.command == "meas.turn"]
    assert len(turns) == 4
    assert turns[0].angle_rad > 1.4    # yaw0 + π/2 へ
    assert turns[1].angle_rad < -1.4   # yaw0 へ戻す
    assert w.arm.gotos == [("deploy", w.arm.gotos[0][1]), ("stow", w.arm.gotos[1][1])]
    assert [g[0] for g in w.arm.gotos] == ["deploy", "stow"]
    assert len(w.arm.measures) == 1 and w.arm.measures[0][:2] == (180.0, 400.0)
    assert w.lift.gotos[0][0] == 1000.0 and w.lift.gotos[-1][0] == 100.0
    assert w.lift.height_mm == 100.0
    assert abs(w.th.model.yaw - 0.2) < 1e-9
    v = w.wit.view()
    assert v.result == "done" and v.phase == "IDLE"
    assert w.th.model.state == "IDLE_P"


def test_run_with_status_lag():
    # th が旋回の DONE を返したあと状態が ADJUST のまま 300 ms 残る偽の th で、
    # お立会試験の一通りが通る（WP-PANEL-04。PanelWorker と同じ形）
    w = Wit(turn_time_ms=100.0, status_lag_ms=300.0)
    w.enter()
    assert w.start().accepted
    lag_ticks = 0
    sent_during_lag = 0
    for _ in range(800):
        before = len(w.th.sent)
        w._tick()
        if w.wit.phase == "IDLE":
            break
        if w.wit._turn_done and w.th.model.state == "ADJUST":
            lag_ticks += 1
            sent_during_lag += len(w.th.sent) - before
    assert w.wit.phase == "IDLE"
    assert "meas.done" in w.th.commands()
    assert w.wit.view().result == "done"
    assert lag_ticks > 0         # 本当に遅れの窓を踏んだ（偽の th の遅れが効いている）
    assert sent_during_lag == 0  # 遅れの間に旋回を出していない


def test_run_left_blocked_right_clear():
    w = Wit()
    w.th.clearance["LEFT"] = "BLOCKED"
    w.enter()
    assert w.start().accepted
    assert w.run_all()
    turns = [c for c in w.th.sent if c.command == "meas.turn"]
    assert turns[0].angle_rad < -1.4   # 右（yaw0 − π/2）
    assert w.wit.view().side == "RIGHT"


def test_both_blocked_goes_idle_without_moving():
    w = Wit()
    w.th.clearance["LEFT"] = "BLOCKED"
    w.th.clearance["RIGHT"] = "BLOCKED"
    w.enter()
    assert w.start().accepted
    assert w.run_all()
    assert w.wit.phase == "IDLE"
    assert w.th.sent == []             # 何も動かさない
    assert w.lift.gotos == [] and w.arm.gotos == []
    v = w.wit.view()
    assert v.message == "腕を振る範囲が空いていません"


def test_both_unknown_goes_idle_without_moving():
    w = Wit()
    w.th.clearance["LEFT"] = "UNKNOWN"
    w.th.clearance["RIGHT"] = "UNKNOWN"
    w.enter()
    assert w.start().accepted
    assert w.run_all()
    assert w.th.sent == [] and w.lift.gotos == []


def test_meas_ready_skip():
    w = Wit()
    w.arm.meas_ready = False
    w.enter()
    # 押す前から飛ばすことを画面に出す
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "TURN_BACK")
    assert w.wit.view().skip_measure
    assert "当てる手順を飛ばしました" in w.wit.view().message
    assert w.run_all()
    assert w.arm.measures == []
    assert "meas.done" in w.th.commands()
    v = w.wit.view()
    assert v.skip_measure and v.result == ""


@pytest.mark.parametrize("outcome", ["not_reached", "no_contact"])
def test_measure_not_reached_no_contact_proceed(outcome):
    w = Wit()
    w.arm.measure_outcome = outcome
    w.enter()
    assert w.start().accepted
    assert w.run_all()
    assert w.wit.view().result == outcome
    assert "meas.done" in w.th.commands()


@pytest.mark.parametrize("outcome,reason", [("stopped", "stopped"), ("fault", "fault"),
                                            ("rejected", "rejected")])
def test_measure_stop_fault_rejected_halt(outcome, reason):
    w = Wit()
    w.arm.measure_outcome = outcome
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "HALT")
    assert w.wit.phase == "HALT"
    assert any(c[0] == "stop" for c in w.lift.commands)   # 昇降機へ stop
    assert w.arm.stops >= 1                                # 腕へ stop
    assert "meas.done" not in w.th.commands()


# ---------------------------------------------------------------------------
# 旋回
# ---------------------------------------------------------------------------

def test_turn_retry_then_done():
    w = Wit(turn_time_ms=300)
    w.enter()
    assert w.start().accepted
    done_ids = set()
    for _ in range(300):
        pt = w.th.model._pending_turn
        if pt is not None and pt[1] not in done_ids:
            done_ids.add(pt[1])
            if len(done_ids) == 1:
                w.th.model._pending_turn = (pt[0], pt[1], pt[2], pt[3] + 0.5)  # 最初だけ残りを残す
        if len(done_ids) >= 2 and w.wit.phase == "IDLE":
            break
        w._tick()
    assert len(done_ids) >= 2   # 本当に出し直した
    assert w.wit.phase == "IDLE"
    assert "meas.done" in w.th.commands()


def test_turn_retry_max_halt():
    # お立会試験は witness_turn_retry_max を使う（盤の panel_turn_retry_max は効かない。WP-PANEL-11）
    p = core.Params(witness_turn_retry_max=1, panel_turn_retry_max=9)
    w = Wit(params=p, turn_time_ms=300)
    w.enter()
    assert w.start().accepted
    done_ids = set()
    for _ in range(300):
        pt = w.th.model._pending_turn
        if pt is not None and pt[1] not in done_ids:
            done_ids.add(pt[1])
            # 最初の残りは +0.5、それ以降は残りを保つ向きに −0.5
            w.th.model._pending_turn = (pt[0], pt[1], pt[2], pt[3] + (0.5 if len(done_ids) == 1 else -0.5))
        if w.wit.phase == "HALT":
            break
        w._tick()
    assert w.wit.phase == "HALT"
    assert w.wit.view().halt_reason == "turn_not_aligned"
    # 初回 + 出し直し retry_max(1) 回で止まる（境界の直後）
    assert len([c for c in w.th.sent if c.command == "meas.turn"]) == 2


def test_turn_timeout():
    p = core.Params(witness_turn_timeout_ms=250)
    w = Wit(params=p, turn_time_ms=5000)
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "HALT")
    assert w.wit.phase == "HALT"


def test_th_reject_halt():
    w = Wit()
    # th の版がこちらの版と違う（拒否 version_mismatch）。合う生存確認は一度も無い状態から始める
    w.enter()
    w.th.heartbeat_version = "2"
    w.th.model._ever_valid_hb = False
    w.th.model._last_valid_hb_ms = w.th.model._now
    w.th.model._last_hb_version = None
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "HALT")
    assert w.wit.view().halt_reason == "version_mismatch"


def test_turn_cancelled_halt():
    w = Wit(turn_time_ms=3000)
    w.enter()
    assert w.start().accepted
    # 旋回が ADJUST の間、th が止める（旋回は CANCELLED）
    for _ in range(300):
        if w.th.model.state == "ADJUST":
            break
        w._tick()
    assert w.th.model.state == "ADJUST"
    w.th.send("manual-stop", "meas.stop")
    assert w.run_until(lambda: w.wit.phase == "HALT")
    assert w.wit.view().halt_reason == "cancelled"


# ---------------------------------------------------------------------------
# その他の止まりと、止めるときの出し方
# ---------------------------------------------------------------------------

def test_stop_button_in_adjust_sends_meas_stop():
    w = Wit(turn_time_ms=3000)
    w.enter()
    assert w.start().accepted
    for _ in range(300):
        if w.th.model.state == "ADJUST":
            break
        w._tick()
    assert w.wit.stop().accepted
    assert w.wit.phase == "HALT"
    assert "meas.stop" in w.th.commands()
    assert any(c[0] == "stop" for c in w.lift.commands)
    assert w.arm.stops >= 1


def test_arm_fault_halt():
    w = Wit()
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase in ("DEPLOY", "TURN_FRONT"))
    w.arm.state = "FAULT"
    assert w.run_until(lambda: w.wit.phase == "HALT")
    assert w.wit.view().halt_reason == "arm_fault"


def test_arm_disconnect_while_deployed_no_lift_move():
    w = Wit()
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase in ("TURN_FRONT", "MEASURE"))
    before = len(w.lift.gotos)
    w.arm.connected = False
    assert w.run_until(lambda: w.wit.phase == "HALT")
    assert w.wit.view().halt_reason == "arm_link_lost"
    n = len(w.lift.gotos)
    w._tick(10)
    assert len(w.lift.gotos) == n        # 腕が stowed でない間に昇降機を動かさない
    assert before <= n
    assert not w.wit.continue_().accepted  # 繋がるまで続けるは押せない
    assert w.wit.phase == "HALT"


def test_th_leaves_halt():
    w = Wit()
    w.enter()
    assert w.start().accepted
    w.th.model.state = "PAUSE"
    assert w.run_until(lambda: w.wit.phase == "HALT")


def test_lift_refused_halt():
    w = Wit()
    w.lift.goto_refuse = True
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "HALT")
    assert w.wit.view().halt_reason == "lift_not_arrived"


def test_lift_home_failed_still_done():
    w = Wit()
    w.enter()
    assert w.start().accepted
    for _ in range(800):
        if w.wit.phase == "LIFT_HOME":
            w.lift.goto_refuse = True
            break
        w._tick()
    assert w.run_all()
    assert w.wit.view().lift_home_failed
    assert "meas.done" in w.th.commands()


def test_check_deploy_blocked_halt():
    w = Wit()
    w.th.clearance["CURRENT"] = "BLOCKED"
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "HALT")
    assert w.wit.view().halt_reason == "clearance_not_clear"
    assert w.arm.gotos == []             # 腕を起こさない


def test_measure_yaw_mismatch_halt():
    w = Wit()
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "MEASURE")
    w.th.model.yaw += 0.3
    assert w.run_until(lambda: w.wit.phase == "HALT")
    assert w.wit.view().gate_reason == "yaw_mismatch"
    assert w.arm.measures == []


# ---------------------------------------------------------------------------
# 始めるの各行（Runner を通す）
# ---------------------------------------------------------------------------

def test_start_th_not_at_panel():
    w = Wit()
    assert not w.start().accepted
    assert w.wit.view().gate_reason == "th_not_at_panel"


def test_start_values_out_of_range():
    w = Wit()
    w.enter()
    for args in [(0, 180, 400), (2501, 180, 400), (1000, 59, 400), (1000, 401, 400),
                 (1000, 180, 0), (1000, 180, 601)]:
        r = w.wit.start(*args)
        assert not r.accepted and r.reject_reason == "bad_argument"
    assert w.wit.phase == "IDLE"


def test_start_arm_not_stowed():
    w = Wit()
    w.enter()
    w.arm.stowed = False
    assert not w.start().accepted


def test_start_rejected_when_auto_running():
    w = Wit()
    w.enter()
    w.auto._phase = "GOAL"
    r = w.start()
    assert not r.accepted and r.reject_reason == "runner_not_idle"


def test_turn_blocked_when_lift_moving():
    w = Wit()
    w.enter()
    assert w.start().accepted
    w.lift.goto(9999.0)
    assert w.run_until(lambda: w.wit.phase == "HALT")
    assert w.wit.view().gate_reason == "lift_moving"


# ---------------------------------------------------------------------------
# 続ける・中止
# ---------------------------------------------------------------------------

def test_continue_after_stop_turns_from_current_yaw():
    w = Wit(turn_time_ms=3000)
    w.enter()
    assert w.start().accepted
    for _ in range(300):
        if w.th.model.state == "ADJUST":
            break
        w._tick()
    assert w.wit.stop().accepted
    w._tick(3)   # th が meas.stop を処理して WORKING に戻る
    assert w.wit.continue_().accepted
    assert w.wit.phase == "TURN_OUT"
    assert w.run_all()
    assert "meas.done" in w.th.commands()


def test_continue_after_measure_raises_lift_first():
    w = Wit()
    w.arm.measure_outcome = "fault"
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "HALT")
    n_measures = len(w.arm.measures)
    w.arm.tip_clear = True   # 人が腕の画面で先端を上げた
    assert w.wit.continue_().accepted
    assert w.run_all()
    assert len(w.arm.measures) == n_measures   # 測定を出し直さない
    assert w.lift.gotos[-1][0] == 1000.0 or any(g[0] == 1000.0 for g in w.lift.gotos)


def test_continue_after_measure_lift_lowered_raises_with_new_goto():
    # 測定の流れのあとの上げ戻し（CMD_LIFT_GOTO_RESUME）は、前の結果（ARRIVED）を
    # 使わず新しい goto を出す。昇降機が下がった場面で、続けてから先へ進める。
    w = Wit()
    w.arm.measure_outcome = "fault"
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "HALT")
    assert [g[0] for g in w.lift.gotos] == [1000.0]
    w.lift.height_mm = 985.0   # 測定の流れで下がった（raise 1000 に対して 15 下）
    w.arm.tip_clear = True     # 人が腕の画面で先端を上げた
    assert w.wit.continue_().accepted
    assert w.run_all()
    assert [g[0] for g in w.lift.gotos[:2]] == [1000.0, 1000.0]  # 上げ戻しの新しい goto
    assert w.lift.height_mm == 100.0   # 最後に LIFT_HOME で開始高さへ戻る
    assert w.wit.view().result == "fault" or w.wit.view().phase == "IDLE"


def test_lift_goto_resume_emit_is_new_intention():
    # _emit の CMD_LIFT_GOTO_RESUME（上げ戻し）は、その意図の最初の 1 回で新しい指示にする。
    # 前の goto が ARRIVED で残っている状態で出すと、新しい goto が記録され結果は None に戻る。
    w = Wit()
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "TURN_FRONT")
    assert w.lift.goto_status() == "ARRIVED" and w.wit._lift_sent is False
    before = list(w.lift.gotos)
    assert w.wit._emit(core.CMD_LIFT_GOTO_RESUME, target_mm=1000.0)
    assert w.lift.gotos == before + [(1000.0, w.lift._now)] or len(w.lift.gotos) == len(before) + 1
    assert w.lift.goto_status() is None


def test_continue_rechecks_gate():
    w = Wit()
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "DEPLOY")
    assert w.wit.stop().accepted
    w.lift.height_mm += 200.0    # 昇降機が上げた高さから外れた
    goto_before = list(w.arm.gotos)
    # WP-WIT-05: DEPLOY の「続ける」は CHECK_DEPLOY から問い合わせをやり直す。
    # そのあと DEPLOY の関門（高さ）で止まり、goto は出ない
    assert w.wit.continue_().accepted
    assert w.wit.phase == "CHECK_DEPLOY"
    assert w.run_until(lambda: w.wit.phase == "HALT")
    assert w.arm.gotos == goto_before


def test_gate_turn_tip_clear():
    # deployed で先端が下がったままでは旋回の関門で通らない（spec §1「先端を上げていれば」）
    arm = _arm(stowed=False, deployed=True, tip=False)
    arm = core.ArmCtlStatus(**{**arm.__dict__, "tip_clear": False})
    assert not _gate(core.CMD_WITNESS_TURN, _snap(_th(), arm, _lift(1000.0))).allowed
    arm = core.ArmCtlStatus(**{**arm.__dict__, "tip_clear": True})
    assert _gate(core.CMD_WITNESS_TURN, _snap(_th(), arm, _lift(1000.0))).allowed


def test_measure_twice_does_not_read_previous_result():
    w = Wit()
    w.enter()
    assert w.start().accepted
    assert w.run_all()
    assert w.arm.meas_id == 1 and w.arm.meas_result == "done"
    # 腕の制御器は前回の done を残したまま。th を WORKING に戻して 2 回目を始める
    w.th.model.state = "WORKING"
    w.th.model.yaw = 0.2
    w.arm.measure_outcome = "done"
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "MEASURE")
    n = len(w.arm.measures)
    w._tick(1)   # measure を送る
    assert len(w.arm.measures) == n + 1
    assert w.arm.measures[-1][:2] == (180.0, 400.0)
    # 送ったあと腕の制御器が受ける前に前の結果が見えていても、MEASURE に留まる
    w.arm.meas_id = 1   # まだ受けていない（前の id のまま）
    w.arm.meas_result = "done"
    w._tick(1)
    assert w.wit.phase == "MEASURE"
    w.arm.meas_id = 2   # 受けた（新しい id）。結果は新しいものが来るまで読まない
    assert w.run_until(lambda: w.wit.phase == "TURN_BACK")
    assert w.run_all()
    assert w.arm.meas_id == 2


def test_measure_halt_tip_not_clear_blocks_continue():
    w = Wit()
    w.arm.measure_outcome = "fault"
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "HALT")
    assert w.arm.tip_clear is False
    assert "腕の画面で先端を上げてから「続ける」" in w.wit.view().message
    r = w.wit.continue_()
    assert not r.accepted and w.wit.phase == "HALT"
    # 人が腕の画面で先端を上げたら通る。昇降機を上げてから TURN_BACK へ
    w.arm.tip_clear = True
    assert w.wit.continue_().accepted
    assert w.run_until(lambda: w.wit.phase == "TURN_BACK")   # 昇降機を上げてから旋回へ
    assert w.lift.height_mm == 1000.0
    assert w.run_all()


def test_abort_no_done():
    w = Wit()
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase in ("LIFT_UP", "CHECK_DEPLOY", "DEPLOY"))
    assert w.wit.abort().accepted
    assert w.wit.phase == "IDLE"
    assert "meas.done" not in w.th.commands()


def test_th_leaves_at_panel_halts_and_stops_everything():
    w = Wit()
    w.enter()
    assert w.start().accepted
    # MEASURE を送ったあとの待ちの段（送るものが無いので、途中の段の見張りだけで止まる）
    assert w.run_until(lambda: w.wit.phase == "MEASURE")
    w._tick(1)
    w.arm.never_measure = True   # 測定を終わらせず、待ちの段に留める
    stops_before = (len([c for c in w.lift.commands if c[0] == "stop"]), w.arm.stops)
    ngotos, nth = len(w.lift.gotos), len(w.th.sent)
    # 人が「停止を解く」を押した（AT_PANEL を抜けた）
    w.th.model.mode = "IDLE"
    w.th.model.state = "IDLE_P"
    assert w.run_until(lambda: w.wit.phase == "HALT")
    assert w.wit.view().halt_reason == "th_not_at_panel"
    assert (len([c for c in w.lift.commands if c[0] == "stop"]), w.arm.stops) > stops_before
    n = (len(w.lift.gotos), len(w.th.sent), w.arm.stops)
    w._tick(10)
    assert (len(w.lift.gotos), len(w.th.sent), w.arm.stops) == n   # 新しく何も出さない
    assert (ngotos, nth) <= n[:2]


def test_th_other_mode_halts_in_lift_up():
    w = Wit()
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "LIFT_UP")
    w.th.model.mode = "AUTO_MEASURE"
    assert w.run_until(lambda: w.wit.phase == "HALT")
    assert w.wit.view().halt_reason == "th_not_at_panel"


@pytest.mark.parametrize("v", ["BLOCKED", "UNKNOWN"])
def test_check_deploy_not_clear_halts_without_goto(v):
    w = Wit()
    w.th.clearance["CURRENT"] = v
    w.enter()
    assert w.start().accepted
    # DEPLOY 段に入らずに HALT する（_do_check の分岐で止まる。関門だけでは DEPLOY に入る）
    seen = []
    for _ in range(800):
        seen.append(w.wit.phase)
        if w.wit.phase == "HALT":
            break
        w._tick()
    assert w.wit.phase == "HALT"
    assert "DEPLOY" not in seen
    assert w.wit.view().halt_reason == "clearance_not_clear"
    assert w.arm.gotos == []   # 腕へ goto を出さない


@pytest.mark.parametrize("v", ["BLOCKED", "UNKNOWN"])
def test_check_stow_not_clear_halts_without_goto(v):
    w = Wit()
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "CHECK_STOW")
    gotos_before = len(w.arm.gotos)
    w.th.clearance["CURRENT"] = v   # 格納する側は塞がっている
    seen = []
    for _ in range(800):
        seen.append(w.wit.phase)
        if w.wit.phase == "HALT":
            break
        w._tick()
    assert w.wit.phase == "HALT"
    assert "STOW" not in seen
    assert w.wit.view().halt_reason == "clearance_not_clear"
    assert len(w.arm.gotos) == gotos_before   # stow の goto を出さない


def test_abort_from_halt_no_done():
    w = Wit()
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase in ("TURN_OUT", "LIFT_UP"))
    assert w.wit.stop().accepted
    assert w.wit.abort().accepted
    assert w.wit.phase == "IDLE"
    assert "meas.done" not in w.th.commands()


# ---------------------------------------------------------------------------
# WAIVER(demo): W-3 / W-4（§8。STOW_CONFIRM・meas_touch の表示）
# ---------------------------------------------------------------------------


def _stow_sw_off_ready(w):
    """stow_sw オフで起動した想定: IDLE で確かめてから始める（§8.2）。"""
    w.arm.stow_sw = False
    w.enter()
    w._tick(3)
    assert w.arm.stow_confirm_wait is True
    assert w.wit.stow_confirm().accepted
    assert w.start().accepted

def test_stow_sw_on_never_enters_stow_confirm():
    w = Wit()
    w.enter()
    assert w.start().accepted
    seen = []
    for _ in range(800):
        seen.append(w.wit.phase)
        if w.wit.phase == "IDLE" and getattr(w, "_started2", False):
            break
        if w.wit.phase == "IDLE":
            w._started2 = True
            break
        w._tick()
    assert "STOW_CONFIRM" not in seen
    assert "meas.done" in w.th.commands()


def test_stow_sw_off_waits_in_stow_confirm_without_turn():
    # 締め切り（arm_move 1000）を短くして、待つ間は締め切らないことも見る
    p = core.Params(witness_arm_move_timeout_ms=1000.0)
    w = Wit(params=p)
    _stow_sw_off_ready(w)
    assert w.run_until(lambda: w.wit.phase == "STOW_CONFIRM")
    turns_at_wait = len([c for c in w.th.sent if c.command == "meas.turn"])
    # 偽の th が受けた指示で見る: 押すまで TURN_HOME へ進まない（meas.turn が出ない）
    w._tick(50)   # 5000ms。arm_move の締め切り（1000）を超えても待つ
    assert w.wit.phase == "STOW_CONFIRM"
    assert len([c for c in w.th.sent if c.command == "meas.turn"]) == turns_at_wait
    assert w.wit.view().show_stow_confirm
    # 押せば stowed で TURN_HOME へ進む
    assert w.wit.stow_confirm().accepted
    assert w.arm.stow_confirms
    assert w.run_until(lambda: w.wit.phase in ("TURN_HOME", "LIFT_HOME", "DONE", "IDLE"))
    assert w.wit.phase != "STOW_CONFIRM"
    # 残りを回し切れる（2 回目の STOW ではもう確かめているので通る）
    assert w.run_all()
    assert "meas.done" in w.th.commands()


def test_stow_confirm_after_press_timeout_halts():
    p = core.Params(witness_arm_move_timeout_ms=1000.0)
    w = Wit(params=p)
    _stow_sw_off_ready(w)
    assert w.run_until(lambda: w.wit.phase == "STOW_CONFIRM")
    assert w.wit.stow_confirm().accepted   # fake は stowed を True にする
    w.arm.stowed = False                   # 押したのに stowed にならない想定
    assert w.run_until(lambda: w.wit.phase == "HALT")
    assert w.wit.view().halt_reason == "timeout"


def test_stow_confirm_rejected_halts():
    w = Wit()
    _stow_sw_off_ready(w)
    w.arm.stow_confirm_reject = True
    assert w.run_until(lambda: w.wit.phase == "STOW_CONFIRM")
    assert w.wit.stow_confirm().accepted
    assert w.run_until(lambda: w.wit.phase == "HALT")
    assert w.wit.view().halt_reason == "stow_confirm_rejected"
    assert "meas.done" not in w.th.commands()


def test_stow_confirm_idle_then_start():
    w = Wit()
    w.arm.stow_sw = False
    w.enter()
    w._tick(3)
    assert w.arm.stow_confirm_wait is True and w.arm.stowed is False
    assert w.wit.view().phase == "IDLE" and w.wit.view().show_stow_confirm
    assert not w.start().accepted   # stowed でないので始めるの関門で通らない
    assert w.wit.stow_confirm().accepted
    assert w.arm.stowed is True
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "STOW_CONFIRM")
    assert w.wit.stow_confirm().accepted
    assert w.run_all()
    assert "meas.done" in w.th.commands()


def test_stow_confirm_stop_and_continue_returns_to_wait():
    w = Wit()
    _stow_sw_off_ready(w)
    assert w.run_until(lambda: w.wit.phase == "STOW_CONFIRM")
    turns = len([c for c in w.th.sent if c.command == "meas.turn"])
    assert w.wit.stop().accepted and w.wit.phase == "HALT"
    assert w.wit.continue_().accepted
    assert w.wit.phase == "STOW_CONFIRM"
    w._tick(10)
    assert w.wit.phase == "STOW_CONFIRM"
    assert len([c for c in w.th.sent if c.command == "meas.turn"]) == turns
    assert w.wit.stow_confirm().accepted
    assert w.run_all()


def test_stow_confirm_wrong_phase_rejected():
    w = Wit()
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "LIFT_UP")
    r = w.wit.stow_confirm()
    assert not r.accepted
    assert w.arm.stow_confirms == []


def test_stow_confirm_not_waiting_rejected():
    """stow_confirm_wait が true でない（stow_sw オンなど）ときは関門が拒む。
    関門を通らずに腕へ stow_confirm を出してはいけない。"""
    w = Wit()
    w.enter()
    assert w.arm.stow_confirm_wait is False
    r = w.wit.stow_confirm()
    assert not r.accepted
    assert r.reject_reason == "stow_confirm_not_waiting"
    assert w.arm.stow_confirms == []


def test_meas_touch_false_display_and_untouched_result():
    w = Wit()
    w.arm.meas_touch = False
    w.enter()
    # 押す前から「当てずに天面から 180 mm で止めます」
    assert "当てずに天面から 180 mm で止めます" in w.wit.view().message
    assert w.wit.view().meas_touch is False
    assert w.start().accepted
    # done で meas.touched が false なら「値を保存しました（当てていません）」
    seen_msg = ""
    for _ in range(800):
        if w.wit.view().meas_touched is False and w.wit.view().result == "done":
            seen_msg = w.wit.view().message
            break
        w._tick()
    assert "値を保存しました（当てていません）" in seen_msg
    assert w.run_all()
    assert w.wit.view().meas_touched is False


def test_arm_warn_silent_shows_in_view_and_does_not_stop_flow():
    # 動く前の警告の音（DetailedDesign-arm.md §16.4）: on:true かつ audible:false のときだけ出す
    w = Wit()
    w.enter()
    assert w.wit.view().show_arm_warn_silent is False  # 不明（None）のときは出さない
    w.arm.warn_on = True
    w.arm.warn_audible = False
    w.arm.warn_reason = "no_reply"
    w._tick(1)
    v = w.wit.view()
    assert v.show_arm_warn_silent is True
    assert v.arm_warn_reason == "no_reply"
    assert w.start().accepted  # 鳴らなくても止めない（流れは始まる）
    w.arm.warn_audible = True
    w.arm.warn_reason = ""
    w._tick(1)
    assert w.wit.view().show_arm_warn_silent is False
    w.arm.warn_on = False
    w.arm.warn_audible = False
    w._tick(1)
    assert w.wit.view().show_arm_warn_silent is False  # 頼んでいなければ出さない


def test_meas_touch_true_result_is_not_untouched_display():
    w = Wit()
    w.enter()
    assert w.start().accepted
    assert w.run_all()
    assert w.wit.view().meas_touched is True
    assert "当てていません" not in w.wit.view().message


# ---------------------------------------------------------------------------
# WP-WIT-05（§9）: 腕まわりの守り
# ---------------------------------------------------------------------------

def _ctx_side(**kw):
    base = dict(yaw0=0.3, side_yaw=0.3 + math.pi / 2.0, raise_height_mm=1000.0,
                range_target_mm=180.0, lower_max_mm=400.0, clearance_result="CLEAR",
                clearance_age_ms=100.0, runner_idle=True)
    base.update(kw)
    return core.WitnessCtx(**base)


def test_gate_yaw_side_boundaries():
    tol = core.Params().witness_turn_tol_rad
    side = GOOD_CTX.side_yaw
    for cmd in (core.CMD_LIFT_GOTO_UP, core.CMD_ARM_GOTO_DEPLOY, core.CMD_ARM_GOTO_STOW):
        # 通る直前（境界ちょうど）
        assert _gate(cmd, _snap(_th(yaw=side + tol - 1e-9), _arm(), _lift(1000.0))).allowed, cmd
        assert _gate(cmd, _snap(_th(yaw=side - tol + 1e-9), _arm(), _lift(1000.0))).allowed, cmd
        # 通らない側
        g = _gate(cmd, _snap(_th(yaw=side + tol + 1e-6), _arm(), _lift(1000.0)))
        assert not g.allowed and g.reason == "yaw_mismatch", cmd
        g = _gate(cmd, _snap(_th(yaw=side - tol - 1e-6), _arm(), _lift(1000.0)))
        assert not g.allowed and g.reason == "yaw_mismatch", cmd
        # 側が決まる前は None で通らない
        ctx = core.WitnessCtx(yaw0=0.3, side_yaw=None, raise_height_mm=1000.0,
                              range_target_mm=180.0, lower_max_mm=400.0,
                              clearance_result="CLEAR", clearance_age_ms=100.0, runner_idle=True)
        g = _gate(cmd, _snap(_th(yaw=side), _arm(), _lift(1000.0)), ctx)
        assert not g.allowed and g.reason == "yaw_mismatch", cmd


def test_gate_turn_lift_height_boundaries():
    # stowed は高さを見ない
    assert _gate(core.CMD_WITNESS_TURN, _snap(_th(), _arm(stowed=True), _lift(0.0))).allowed
    # deployed: 境界ちょうどは通る
    assert _gate(core.CMD_WITNESS_TURN, _snap(_th(), _arm(stowed=False, deployed=True), _lift(980.0))).allowed
    # 通らない側
    g = _gate(core.CMD_WITNESS_TURN, _snap(_th(), _arm(stowed=False, deployed=True), _lift(979.0)))
    assert not g.allowed and g.reason == "lift_too_low"
    # 高さが読めない（None・古い）→ state_unreadable
    lift_none = core.LiftStatus(height_read_ms=1000.0, at_bottom=False, height_mm=None,
                                height_above_bottom_mm=None, arm_read_ms=1000.0, arm_stowed=True,
                                arm_link_ok=True, origin_ok=True, operator_is_human=False)
    g = _gate(core.CMD_WITNESS_TURN, _snap(_th(), _arm(stowed=False, deployed=True), lift_none))
    assert not g.allowed and g.reason == "state_unreadable"
    lift_stale = core.LiftStatus(height_read_ms=0.0, at_bottom=False, height_mm=1000.0,
                                 height_above_bottom_mm=1000.0, arm_read_ms=1000.0, arm_stowed=True,
                                 arm_link_ok=True, origin_ok=True, operator_is_human=False)
    g = _gate(core.CMD_WITNESS_TURN, _snap(_th(), _arm(stowed=False, deployed=True), lift_stale))
    assert not g.allowed and g.reason == "state_unreadable"


def test_wit05_lift_up_halt_yaw_back_continue_no_deploy():
    w = Wit()
    w.th.model.yaw = 0.2
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "LIFT_UP")
    assert w.wit.stop().accepted
    w.th.model.yaw = 0.2  # yaw0 へ戻す（側の向きから外れる）
    r = w.wit.continue_()
    assert not r.accepted
    assert w.wit.phase == "HALT"
    w._tick(20)
    assert [g[0] for g in w.arm.gotos if g[0] == "deploy"] == []


def test_wit05_deploy_yaw_drift_halts():
    w = Wit()
    w.arm.move_ms = 5000.0
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "DEPLOY")
    w._tick(1)  # goto deploy を出す step（腕はまだ動いている）
    assert [g[0] for g in w.arm.gotos] == ["deploy"]
    stops_before = w.arm.stops
    turns_before = len([c for c in w.th.sent if c.command == "meas.turn"])
    w.th.model.yaw += 0.5  # 腕が動いている間に向きがずれる
    halted = False
    for _ in range(5):  # 数 step のうちに DEPLOY の段で止まる
        w._tick(1)
        if w.wit.phase == "HALT":
            halted = True
            break
    assert halted
    assert w.wit._halted_phase == "DEPLOY"
    assert w.arm.stops > stops_before  # 腕の制御器へ stop が出る
    assert w.arm.deployed is False  # deployed になる前に止まる
    assert len([c for c in w.th.sent if c.command == "meas.turn"]) == turns_before  # meas.turn が出ない
    assert w.wit.view().gate_reason == "yaw_mismatch" or w.wit.view().halt_reason == "yaw_mismatch"


def test_wit05_stow_yaw_drift_halts_in_stow():
    w = Wit()
    w.arm.move_ms = 5000.0
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "STOW")
    w._tick(1)  # goto stow を出す step（腕はまだ動いている）
    assert [g[0] for g in w.arm.gotos] == ["deploy", "stow"]
    stops_before = w.arm.stops
    turns_before = len([c for c in w.th.sent if c.command == "meas.turn"])
    w.th.model.yaw += 0.5  # 腕が動いている間に向きがずれる
    halted = False
    for _ in range(5):  # 数 step のうちに STOW の段で止まる
        w._tick(1)
        if w.wit.phase == "HALT":
            halted = True
            break
    assert halted
    assert w.wit._halted_phase == "STOW"
    assert w.arm.stops > stops_before  # 腕の制御器へ stop が出る
    assert w.arm.stowed is False  # stowed になる前に止まる
    assert len([c for c in w.th.sent if c.command == "meas.turn"]) == turns_before  # meas.turn が出ない
    assert w.wit.view().gate_reason == "yaw_mismatch" or w.wit.view().halt_reason == "yaw_mismatch"


def test_wit05_measure_low_lift_halts_then_continue_raises():
    w = Wit()
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "MEASURE")
    w._tick(1)  # measure を送る
    w.lift.height_mm -= 400.0  # 人が下げた想定
    w.lift._goto_target = None; w.lift._goto_status = None  # 偽の口の前回の goto を消す
    turns_before = len([c for c in w.th.sent if c.command == "meas.turn"])
    assert w.run_until(lambda: w.wit.phase == "HALT")
    assert w.wit.view().gate_reason == "lift_too_low" or w.wit.view().halt_reason == "lift_too_low"
    assert len([c for c in w.th.sent if c.command == "meas.turn"]) == turns_before  # TURN_BACK の旋回が出ない
    assert w.wit.continue_().accepted
    assert w.run_until(lambda: w.lift.height_mm == 1000.0)  # 「続ける」で上げてから旋回
    assert w.wit.phase == "TURN_BACK"
    assert w.run_all()


def test_wit05_turn_front_low_lift_continue_raises():
    w = Wit()
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "TURN_FRONT")
    assert w.wit.stop().accepted
    w.lift.height_mm -= 400.0
    w.lift._goto_target = None; w.lift._goto_status = None
    assert w.wit.continue_().accepted
    assert w.run_until(lambda: w.wit.phase == "MEASURE")
    assert w.lift.height_mm == 1000.0


def test_wit05_slow_arm_completes_goto_once_each():
    w = Wit()
    w.arm.move_ms = 5000.0
    calls = []
    orig = w.arm.goto
    def spy(pos):
        calls.append(pos)
        return orig(pos)
    w.arm.goto = spy
    w.enter()
    assert w.start().accepted
    assert w.run_all(max_ticks=3000)
    assert calls.count("deploy") == 1 and calls.count("stow") == 1
    assert "meas.done" in w.th.commands()


def test_wit05_arm_region_default_params_and_passed_to_th():
    assert core.Params().witness_arm_region == (0.0, 2.0, -0.275, 0.275)
    import pathlib
    import re
    path = pathlib.Path(__file__).resolve().parents[3] / "src" / "fk_bringup" / "config" / "params.yaml"
    m = re.search(r"witness_arm_region:\s*\[([^\]]+)\]", path.read_text())
    assert m is not None
    assert [float(v) for v in m.group(1).split(",")] == [0.0, 2.0, -0.275, 0.275]
    # WitnessRunner を通して FakeTh の check_clearance に渡る範囲も 2.0
    w = Wit()
    w.enter()
    assert w.start().accepted
    w._tick(5)
    assert w.th.clearance_queries
    assert w.th.clearance_queries[0][2] == (0.0, 2.0, -0.275, 0.275)


def test_wit05_deploy_halt_wait_continue_via_check():
    w = Wit()
    w.enter()
    assert w.start().accepted
    assert w.run_until(lambda: w.wit.phase == "DEPLOY")
    assert w.wit.stop().accepted
    w._tick(35)  # 3500ms。clear_max_age（2000）を超える
    assert w.wit.continue_().accepted
    assert w.wit.phase == "CHECK_DEPLOY"
    assert w.run_until(lambda: w.wit.phase == "TURN_FRONT")


def test_clearance_drop_reasked_with_new_id():
    # WP-PANEL-12: お立会試験でも答えが無ければ panel_clear_retry_ms のあと新しい id で出し直す
    w = Wit(params=core.Params(panel_clear_retry_ms=1000.0))
    w.th.clearance_drop_count = 1
    w.enter()
    assert w.start().accepted
    assert w.run_all(max_ticks=2000)
    lr = [q for q in w.th.clearance_queries if tuple(q[1]) == ("LEFT", "RIGHT")]
    assert len(lr) == 2 and lr[0][0] != lr[1][0]
    assert lr[1][3] - lr[0][3] >= 1000.0
