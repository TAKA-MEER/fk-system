"""自律測定の盤前の作業 PanelWorker のホストの試験（DetailedDesign-panel.md §7）。

どれも試験の中で合成した架空の値で作る。FakeTh / FakeLift / FakeArmCtl で回す。
期待値は場面の値から手で書く（実装の関数で作らない）。
"""
from __future__ import annotations

import dataclasses
import math

import pytest

from fk_auto import core
from fk_auto.fakes import FakeArmCtl, FakeLift, FakeTh, SentCommand, ThModel
from fk_auto.panel_work import PanelWorker, make_arm_port
from fk_auto.ports import ArmResult, ClearanceResult, NoMechanism, ThReply, ThResult
from fk_auto.runner import Runner

R = 1.76
FMIN = 0.58
C_IN = 0.10


def _panel(x=0.0, y=0.0, fyaw=0.0, half=0.4, w=1.0, measured=True, top=2.35):
    return core.Panel("P001", x, y, fyaw, half, w, measured, 0, top)


class PW:
    """FakeTh / FakeLift / FakeArmCtl と PanelWorker をまとめて時刻を進める。"""

    def __init__(self, params=None, panel=None, x=1.76, y=0.0, yaw=math.pi,
                 turn_time_ms=0, lift_h=0.0, status_lag_ms=0):
        self.p = params or core.Params()
        self.panel = panel or _panel()
        self.th = FakeTh(ThModel(turn_time_ms=turn_time_ms, status_lag_ms=status_lag_ms))
        self.lift = FakeLift(height_mm=lift_h)
        self.arm = FakeArmCtl()
        self.worker = PanelWorker(self.th, self.lift, self.arm,
                                  lambda pid: self.panel if pid == "P001" else None,
                                  params=self.p, command_id_prefix="pw")
        self.th.model.x, self.th.model.y, self.th.model.yaw = x, y, yaw
        self.now = 0.0
        self._tick()

    def _tick(self, n=1, dt=100.0):
        for _ in range(n):
            self.now += dt
            # worker が持つ口を進める（途中で差し替えた口も進む）
            self.worker._th.advance(self.now)
            self.worker._lift.advance(self.now)
            self.worker._arm.advance(self.now)
            self.worker.step(self.now)

    def enter(self, mode="panel"):
        if mode == "auto":
            assert self.th.model.human_enter_auto()
        elif mode == "panel":
            assert self.th.model.human_enter_at_panel()
        else:
            raise ValueError(mode)
        self._tick(1)

    def start(self, side="front"):
        ok = self.worker.start_work("P001", side=side, depth_known=self.panel.depth_measured)
        assert ok
        return ok

    def run(self, pred, max_ticks=6000):
        for _ in range(max_ticks):
            if pred():
                return True
            self._tick()
        return pred()

    def done(self):
        out = self.worker.poll_results()
        return out

    def wait_done(self, max_ticks=6000):
        got = []
        self.run(lambda: got.extend(self.done()) or bool(got), max_ticks)
        return got

    def translates(self):
        return [c for c in self.th.sent if c.command == "meas.translate"]

    def turns(self):
        return [c for c in self.th.sent if c.command == "meas.turn"]


def _snap(th=None, arm=None, lift=None, now=1000.0):
    return core.Snapshot(now_ms=now, th=th, lift=lift, arm=arm)


def _th(yaw=0.4, mode="AT_PANEL", state="WORKING"):
    return core.ThStatus(read_ms=1000.0, interface_version="1", mode=mode, state=state,
                         pose_valid=True, x=0.0, y=0.0, yaw=yaw)


def _lift(h=1000.0, now=1000.0):
    return core.LiftStatus(height_read_ms=now, at_bottom=h <= 0, height_mm=h,
                           height_above_bottom_mm=h, arm_read_ms=now, arm_stowed=True,
                           arm_link_ok=True, origin_ok=True, operator_is_human=False)


def _arm(stowed=True, deployed=False, phase="idle", ready=True, state="IDLE", tip=False):
    return core.ArmCtlStatus(read_ms=1000.0, state=state, stowed=stowed, deployed=deployed,
                             meas_phase=phase, meas_ready=ready, tip_moving=tip)


GOOD_CTX = core.PanelCtx(raise_mm=1000.0, side_yaw=0.4 + math.pi / 2.0, target_yaw=0.4,
                         clearance_result="CLEAR", clearance_age_ms=100.0)


def _gate(cmd, snap, ctx=GOOD_CTX):
    return core.gate(cmd, snap, core.Params(), ctx)


# ---------------------------------------------------------------------------
# 1. panel_points（名前の並びと座標。§1.2）
# ---------------------------------------------------------------------------

def test_panel_points_rows():
    p = _panel()
    assert [n for n, _, _ in core.panel_points(p, "front", False, False)] == \
        ["center", "near_left", "near_right", "far_left", "far_right"]
    assert [n for n, _, _ in core.panel_points(p, "front", True, False)] == \
        ["center", "near_left", "near_right"]
    assert [n for n, _, _ in core.panel_points(p, "front", False, False)] == \
        ["center", "near_left", "near_right", "far_left", "far_right"]
    pu = _panel(measured=False)
    assert [n for n, _, _ in core.panel_points(pu, "front", False, False)] == \
        ["near_left", "near_right"]
    assert [n for n, _, _ in core.panel_points(p, "back", False, True)] == \
        ["near_left", "near_right"]
    assert [n for n, _, _ in core.panel_points(p, "back", False, False)] == \
        ["center", "near_left", "near_right"]


def test_panel_points_coords_hand():
    # D=0.8, W=1.0, c=0.15: center(-0.4,0), near(-0.15,±0.35), far(-0.65,±0.35)
    pts = dict((n, (s, t)) for n, s, t in core.panel_points(_panel(), "front", False, False))
    assert pts["center"] == pytest.approx((-0.4, 0.0))
    assert pts["near_left"] == pytest.approx((-0.15, -0.35))
    assert pts["near_right"] == pytest.approx((-0.15, 0.35))
    assert pts["far_left"] == pytest.approx((-0.65, -0.35))
    assert pts["far_right"] == pytest.approx((-0.65, 0.35))


def test_panel_points_default_corner_inset_is_150_mm_and_matches_params_yaml():
    # Default Params places all four points 0.15 m inside the front, back, and side edges.
    p = _panel()
    points = dict((name, (s, t)) for name, s, t in core.panel_points(p))
    assert core.Params().corner_inset_m == 0.15
    assert points["near_left"] == pytest.approx((-0.15, -0.35))
    assert points["near_right"] == pytest.approx((-0.15, 0.35))
    assert points["far_left"] == pytest.approx((-0.65, -0.35))
    assert points["far_right"] == pytest.approx((-0.65, 0.35))

    import os
    here = os.path.dirname(__file__)
    yml = os.path.join(here, "..", "..", "fk_bringup", "config", "params.yaml")
    with open(yml, encoding="utf-8") as f:
        text = f.read()
    assert "    corner_inset_m: 0.15\n" in text


def test_panel_points_map_coords_30deg():
    # 盤の向き 30°。地図の座標に直して手で書いた値と比べる（直す式は試験側で書く）。
    fy = math.pi / 6.0
    p = _panel(fyaw=fy)
    pts = dict((n, (s, t)) for n, s, t in core.panel_points(p, "front", False, False))
    n = (math.cos(fy), math.sin(fy))
    w = (-n[1], n[0])
    pn = (p.x + 0.4 * n[0], p.y + 0.4 * n[1])   # P_n
    def world(nm):
        s, t = pts[nm]
        return (pn[0] + s * n[0] + t * w[0], pn[1] + s * n[1] + t * w[1])
    # center = 盤の中心
    assert world("center") == pytest.approx((0.0, 0.0))
    # near_right = P_n - 0.15n + 0.35w
    assert world("near_right") == pytest.approx(
        (0.4 * math.cos(fy) - 0.15 * math.cos(fy) - 0.35 * math.sin(fy),
         0.4 * math.sin(fy) - 0.15 * math.sin(fy) + 0.35 * math.cos(fy)))


# ---------------------------------------------------------------------------
# 2. point_stand（§1.3）
# ---------------------------------------------------------------------------

def test_point_stand_hand():
    st = core.point_stand(-0.4, 0.0, R, FMIN)
    assert st is not None
    assert st[0] == pytest.approx(1.36)
    assert st[1] == pytest.approx(math.pi)
    st = core.point_stand(-0.1, -0.4, R, FMIN)
    assert st is not None
    assert st[0] == pytest.approx(1.61394, abs=1e-4)
    assert st[1] == pytest.approx(-2.91232, abs=1e-3)
    st = core.point_stand(-0.7, 0.4, R, FMIN)
    assert st is not None
    assert st[0] == pytest.approx(1.01394, abs=1e-4)
    assert st[1] == pytest.approx(2.91232, abs=1e-3)


def test_point_stand_unreachable():
    assert core.point_stand(-0.4, 1.76, R, FMIN) is None      # |t| >= R
    assert core.point_stand(-0.4, -1.8, R, FMIN) is None
    assert core.point_stand(-1.5, 0.0, R, FMIN) is None       # s_r=0.26 < 0.58
    st = core.point_stand(-1.18, 0.0, R, FMIN)                # s_r=0.58 ちょうど
    assert st is not None and st[0] == pytest.approx(0.58)


# ---------------------------------------------------------------------------
# 3. panel_raise_mm（§3）
# ---------------------------------------------------------------------------

def test_panel_raise_mm():
    # 2350 + 150 + 40 - 1700 = 840（余裕 40 mm。hve の昇降機の上端 845 mm に収める）
    assert core.panel_raise_mm(_panel(top=2.35)) == pytest.approx(840.0)
    assert core.panel_raise_mm(_panel(top=0.0)) == pytest.approx(840.0)   # 既定 2.35
    assert core.panel_raise_mm(_panel(top=0.5)) == pytest.approx(-1010.0)


def test_panel_raise_mm_top_zero_uses_custom_default():
    # top_height_m=0 のとき top_height_default_m を使う（2.2 → 2200+150+40-1700=690）
    p = core.Params(top_height_default_m=2.2)
    assert core.panel_raise_mm(_panel(top=0.0), params=p) == pytest.approx(690.0)


def test_panel_raise_margin_default_and_params_yaml():
    # 既定値と params.yaml が同じ 40.0（本番の設定の値を縛る）
    assert core.Params().panel_raise_margin_mm == 40.0
    import os
    here = os.path.dirname(__file__)
    yml = os.path.join(here, "..", "..", "fk_bringup", "config", "params.yaml")
    text = open(yml, encoding="utf-8").read()
    assert "    panel_raise_margin_mm: 40.0\n" in text


def test_raise_over_max_skips():
    p = core.Params(witness_raise_height_max_mm=800.0)   # raise 840 を超えない上限
    w = PW(params=p)
    w.enter()
    assert w.start()
    assert w.worker.poll_results() == [ArmResult("P001", "SKIPPED", "arm_space_blocked")]


# ---------------------------------------------------------------------------
# 4. 関門（§4 の各行）
# ---------------------------------------------------------------------------

def test_gate_turn_translate():
    assert _gate(core.CMD_PANEL_TURN, _snap(_th(), _arm(), _lift())).allowed
    assert _gate(core.CMD_PANEL_TRANSLATE, _snap(_th(), _arm(), _lift())).allowed
    # 本番の自律測定（AUTO_MEASURE/WAIT）でも通る
    auto_th = _th(mode="AUTO_MEASURE", state="WAIT")
    assert _gate(core.CMD_PANEL_TURN, _snap(auto_th, _arm(), _lift())).allowed
    assert _gate(core.CMD_PANEL_TRANSLATE, _snap(auto_th, _arm(), _lift())).allowed
    # 座っていない（ESTOP・IDLE）では通らない
    for mode, state in (("ESTOP", "NONE"), ("IDLE", "NONE"), ("AUTO_MEASURE", "NAV"), ("AT_PANEL", "ADJUST")):
        bad = _th(mode=mode, state=state)
        for cmd in (core.CMD_PANEL_TURN, core.CMD_PANEL_TRANSLATE):
            g = _gate(cmd, _snap(bad, _arm(), _lift()))
            assert not g.allowed and g.reason == "th_not_at_panel"
    assert _gate(core.CMD_PANEL_TURN,
                 _snap(_th(), _arm(stowed=False, deployed=True), _lift(1000.0))).allowed
    g = _gate(core.CMD_PANEL_TURN,
              _snap(_th(), _arm(stowed=False, deployed=True), _lift(979.0)))
    assert not g.allowed and g.reason == "lift_too_low"     # raise(1000)-tol(20)=980 の下
    assert _gate(core.CMD_PANEL_TURN,
                 _snap(_th(), _arm(stowed=False, deployed=True), _lift(980.0))).allowed
    g = _gate(core.CMD_PANEL_TURN, _snap(_th(), _arm(stowed=False, deployed=True, tip=True),
                                         _lift(1000.0)))
    assert not g.allowed and g.reason == "arm_not_stowed"


def test_gate_lift_deploy_stow():
    snap = _snap(_th(yaw=GOOD_CTX.side_yaw), _arm(), _lift(100.0))
    assert _gate(core.CMD_PANEL_LIFT_UP, snap).allowed
    g = _gate(core.CMD_PANEL_LIFT_UP, _snap(_th(yaw=0.0), _arm(), _lift(100.0)))
    assert not g.allowed and g.reason == "yaw_mismatch"
    snap = _snap(_th(yaw=GOOD_CTX.side_yaw), _arm(), _lift(1000.0))
    assert _gate(core.CMD_PANEL_DEPLOY, snap).allowed
    g = _gate(core.CMD_PANEL_DEPLOY, _snap(_th(yaw=GOOD_CTX.side_yaw), _arm(), _lift(979.0)))
    assert not g.allowed and g.reason == "lift_height_mismatch"
    ctx = core.PanelCtx(raise_mm=1000.0, side_yaw=GOOD_CTX.side_yaw, clearance_result="CLEAR",
                        clearance_age_ms=2500.0)
    g = _gate(core.CMD_PANEL_DEPLOY, snap, ctx)
    assert not g.allowed and g.reason == "clearance_not_clear"
    assert _gate(core.CMD_PANEL_STOW, snap).allowed


def test_gate_measure_and_stops():
    assert _gate(core.CMD_PANEL_MEASURE,
                 _snap(_th(), _arm(stowed=False, deployed=True), _lift())).allowed
    g = _gate(core.CMD_PANEL_MEASURE, _snap(_th(), _arm(stowed=False, deployed=True, ready=False),
                                            _lift()))
    assert not g.allowed and g.reason == "arm_not_ready"
    g = _gate(core.CMD_PANEL_MEASURE, _snap(_th(yaw=1.0), _arm(stowed=False, deployed=True),
                                            _lift()))
    assert not g.allowed and g.reason == "yaw_mismatch"
    g = core.gate("meas.stop", _snap(None, None, None), core.Params(), core.PanelCtx())
    assert g.allowed
    assert core.gate(core.CMD_LIFT_STOP, _snap(None, None, None), core.Params(),
                     core.PanelCtx()).allowed


def test_gate_uses_panel_ctx_not_witness():
    g = core.gate(core.CMD_PANEL_TURN, _snap(_th(), _arm(), _lift()), core.Params(),
                  core.PanelCtx(raise_mm=1000.0))
    assert g.allowed
    g = core.gate(core.CMD_WITNESS_TURN, _snap(_th(), _arm(), _lift()), core.Params())
    assert not g.allowed or g.reason != "not_listed"


# ---------------------------------------------------------------------------
# 5. 一通り（正面・5 点）
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("entry", ["panel", "auto"])
def test_five_points_flow(entry):
    w = PW()
    w.enter(entry)
    w.start()
    got = []
    def pred():
        got.extend(w.done())
        return bool(got)
    assert w.run(pred)
    assert got == [ArmResult("P001", "DONE", "",
                             (("center", "done"), ("near_left", "done"), ("near_right", "done"),
                              ("far_left", "done"), ("far_right", "done")))]
    # lift と arm の指示
    assert [g[0] for g in w.lift.gotos] == [840.0]
    assert [g[0] for g in w.arm.gotos] == ["deploy", "stow"]
    assert len(w.arm.measures) == 5
    # th の指示: 骨格の並び
    cmds = [(c.command) for c in w.th.sent]
    assert cmds[0] == "meas.turn"                       # TURN_OUT
    assert cmds[1] == "meas.turn"                       # TURN_FRONT
    assert set(cmds) == {"meas.turn", "meas.translate"}
    assert len(w.turns()) == 10
    tr = w.translates()
    # 中心は ALIGN 済みで並進なし。near への並進のみ（near 同士・far 同士は s_r が同じ）
    assert len(tr) == 2
    assert tr[0].side == "BACKWARD"
    assert tr[0].distance_m == pytest.approx(0.2148478193742196, abs=1e-4)   # 1.5748478-1.36
    assert tr[1].side == "FORWARD" and tr[1].distance_m == pytest.approx(0.5, abs=1e-6)
    # 範囲の問い合わせ: CLEAR_SIDE(LEFT/RIGHT) → CHECK_DEPLOY(CURRENT) → CHECK_STOW(CURRENT)
    q = w.th.clearance_queries
    assert [tuple(sides) for _, sides, _, _ in q][0] == ("LEFT", "RIGHT")
    assert ("CURRENT",) in [tuple(s) for _, s, _, _ in q]
    assert len(w.arm.measures) == 5
    # 旋回の角度（手で書く。場面: P001 は (0,0)、盤の向き 0、機体は x=1.76 y=0 yaw=pi から始まる）
    # TURN_OUT は側の向きへ +pi/2、TURN_FRONT は中央線へ戻る -pi/2。
    # center は既に盤の向き（pi）で目標 yaw=pi と同じなので meas.turn は送らない。
    # near_left の目標 yaw は rel=-2.941394 で、pi からの差は +0.200198（atan2(0.35, -1.72485)
    # を pi との wrap 差で手で計算した値）。以降各 AIM は y 座標の符号が逆になるため
    # 符号が逆、TURN_FRONT への戻りも逆の符号になる。TURN_STOW は -pi/2 - 2.941394 を
    # wrap した +1.770995。
    angles = [c.angle_rad for c in w.turns()]
    assert angles == pytest.approx([
        1.5707963267948966, -1.5707963267948966,      # TURN_OUT、TURN_FRONT
        0.2001982615047293,                            # near_left の AIM
        -0.2001982615047293,                           # TURN_FRONT（near_left のあと）
        -0.2001982615047293,                           # near_right の AIM
        0.2001982615047293,                            # TURN_FRONT（near_right のあと）
        0.2001982615047293,                            # far_left の AIM
        -0.2001982615047293,                           # TURN_FRONT（far_left のあと）
        -0.2001982615047293,                           # far_right の AIM
        1.7709945882996259,                           # TURN_STOW
    ])


@pytest.mark.parametrize("depth, names", [
    # 正面側で届く奥行きの限りは 1.76 - 0.58 + 0.15 = 1.33 m
    (1.30, ["center", "near_left", "near_right", "far_left", "far_right"]),
    (1.36, ["center", "near_left", "near_right"]),
])
def test_worker_front_points_follow_corner_inset(depth, names):
    # WP-PANEL-17: 盤前の作業が奥の 2 隅を正面側で測るかを、狙いの 150 mm で決める
    w = PW(panel=_panel(half=depth / 2.0), x=2.2)
    w.enter()
    w.start()
    out = w.wait_done()
    assert out[0].result == "DONE"
    assert [n for n, _ in out[0].points] == names


# ---------------------------------------------------------------------------
# 5b. th の結果と状態の配信のずれ（WP-PANEL-04）
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("entry", ["panel", "auto"])
def test_five_points_flow_with_status_lag(entry):
    # th が旋回・並進の DONE を返したあと状態が ADJUST のまま 300 ms 残る偽の th で、
    # 5 点の一通りが DONE まで通る。遅れの間に旋回・並進を出していないことも縛る。
    w = PW(turn_time_ms=100.0, status_lag_ms=300.0)
    w.enter(entry)
    w.start()
    got = []
    lag_ticks = 0          # DONE を受けたのに状態が ADJUST のまま残る周期の数
    sent_during_lag = 0    # その周期に出した旋回・並進の数
    for _ in range(6000):
        before = len(w.th.sent)
        w._tick()
        got.extend(w.done())
        if got:
            break
        if w.worker._act_done and w.th.model.state == "ADJUST":
            lag_ticks += 1
            sent_during_lag += len(w.th.sent) - before
    assert got == [ArmResult("P001", "DONE", "",
                             (("center", "done"), ("near_left", "done"), ("near_right", "done"),
                              ("far_left", "done"), ("far_right", "done")))]
    assert lag_ticks > 0        # 本当に遅れの窓を踏んだ（偽の th の遅れが効いている）
    assert sent_during_lag == 0  # 遅れの間に旋回・並進を出していない


@pytest.mark.parametrize("how", ["pause", "estop", "exit"])
def test_th_not_adjust_halts_during_lag(how):
    # ADJUST の遅れのあいだに th が PAUSE・ESTOP・IDLE へ変わったら待たずに止まる
    w = PW(turn_time_ms=100.0, status_lag_ms=300.0)
    w.enter("panel")
    w.start()
    # 最初の旋回の DONE のあと、状態が ADJUST のまま残る所まで進める
    assert w.run(lambda: w.worker._act_done and w.th.model.state == "ADJUST")
    if how == "pause":
        w.th.model.state = "PAUSE"       # th の配信が PAUSE へ変わった
    elif how == "estop":
        w.th.model.human_estop()
    else:
        w.th.model.human_exit()
    out = w.wait_done()
    assert out[0].result == "HALT" and out[0].reason == "arm_stuck"
    assert w.worker.last_halt_reason == "th_not_at_panel"


def test_adjust_lag_past_deadline_halts_timeout():
    # ADJUST のまま締め切りを越えたら止まる（理由 timeout）。遅れは十分に長くする。
    p = core.Params(witness_turn_timeout_ms=10_000.0, witness_lift_timeout_ms=1_000.0)
    w = PW(params=p, turn_time_ms=100.0, status_lag_ms=1_000_000.0)
    w.enter()
    w.start()
    out = w.wait_done()
    assert out[0].result == "HALT" and out[0].reason == "arm_stuck"
    assert w.worker.last_halt_reason == "timeout"


def _shorten_translate(w, factor, times=None):
    """偽の th の並進を factor 倍しか進めないようにする（並進の足りなさの場面）。
    times は短くする並進の数（None は毎回）。"""
    model = w.th.model
    orig = model._handle
    left = [times]

    def handle(cid, cmd, args):
        if cmd == "meas.translate" and (left[0] is None or left[0] > 0):
            if left[0] is not None:
                left[0] -= 1
            args = dict(args, distance_m=args["distance_m"] * factor)
        return orig(cid, cmd, args)
    model._handle = handle


def test_align_retry_not_counted_while_adjust_lag():
    # WP-PANEL-08: 旋回の済みのあと状態の配信が ADJUST のまま数周期残っても、
    # 並進を出せていない周期は出し直しの数に入らない。止まらずに並進を出し直して 5 点が済む。
    p = core.Params(panel_move_retry_max=2)
    w = PW(params=p, y=0.2, turn_time_ms=100.0, status_lag_ms=1000.0)
    _shorten_translate(w, 0.5, times=1)   # 1 回目の並進が足りず、出し直しが要る
    w.enter()
    w.start()
    out = w.wait_done()
    assert out and out[0].result == "DONE", out
    assert w.worker.last_halt_reason != "move_not_aligned"
    assert len(w.translates()) >= 3   # 1 回目のあと出し直している


def test_align_halts_after_retry_max_when_translate_always_short():
    # 並進がずっと足りない th では、出し直しが panel_move_retry_max 回のあと move_not_aligned で止まる
    p = core.Params(panel_move_retry_max=2)
    w = PW(params=p, y=0.2)
    _shorten_translate(w, 0.0001)
    w.enter()
    w.start()
    out = w.wait_done()
    assert out and out[0].result == "HALT" and out[0].reason == "arm_stuck"
    assert w.worker.last_halt_reason == "move_not_aligned"
    # 出した並進の数: 1 回目 + 出し直し 2 回 = 3
    assert len(w.translates()) == 3


# ---------------------------------------------------------------------------
# 6. ALIGN
# ---------------------------------------------------------------------------

def test_align_corrects_offset():
    w = PW(y=0.2)      # 中心線からのずれ 0.2 > tol 0.03
    w.enter()
    w.start()
    w.run(lambda: bool(w.worker.poll_results()))
    tr = w.translates()
    # ALIGN の最初の並進は向いて進む（FORWARD・距離は手で 0.2）
    assert tr[0].side == "FORWARD"
    assert tr[0].distance_m == pytest.approx(0.2, abs=1e-6)


def test_align_skips_small_offset():
    w = PW(y=0.01)     # ずれ 0.01 <= tol 0.03
    w.enter()
    w.start()
    # CLEAR_SIDE の問い合わせが出るまでに並進は出ない
    w.run(lambda: len(w.th.clearance_queries) >= 1)
    assert w.translates() == []


class DelayedTranslateTh(FakeTh):
    """meas.translate の完了を遅らせる（WP-PANEL-16 の締め切りの試験用）。

    完了時に factor 倍だけ進めて DONE を返す。完了までの時間は delay_ms。
    """

    def __init__(self, model=None, delay_ms=20000.0, factor=1.0):
        super().__init__(model)
        self._delay_ms = delay_ms
        self._factor = factor
        self._pending_tr = []

    def send(self, command_id, command, map_instance_id="", x=0.0, y=0.0, yaw=0.0,
             angle_rad=0.0, side="", distance_m=0.0):
        if command != "meas.translate":
            return super().send(command_id, command, map_instance_id, x, y, yaw,
                                angle_rad, side, distance_m)
        self.sent.append(SentCommand(command_id, command, map_instance_id, x, y, yaw,
                                     self._now, angle_rad, side, distance_m))
        self._replies.append(ThReply(command_id, True, ""))
        self._pending_tr.append((self._now + self._delay_ms, command_id, side,
                                 distance_m * self._factor, self.model.yaw))

    def advance(self, now_ms):
        super().advance(now_ms)
        due = [p for p in self._pending_tr if p[0] <= now_ms]
        self._pending_tr = [p for p in self._pending_tr if p[0] > now_ms]
        for _, cid, side, dist, yaw in due:
            sign = 1.0 if side == "FORWARD" else -1.0
            self.model.x += sign * math.cos(yaw) * dist
            self.model.y += sign * math.sin(yaw) * dist
            self._results.append(ThResult(cid, "meas.translate", "DONE", ""))


def _wrap_deg(deg):
    return (deg + 180.0) % 360.0 - 180.0


# ---------------------------------------------------------------------------
# 6c. ALIGN の後ろ向きの目標と締め切り（WP-PANEL-16）
# ---------------------------------------------------------------------------

def test_align_rear_target_goes_backward():
    # 盤の正面が -x（front_yaw=pi）。目標点は (-1.76, 0)、機体は目標より盤に 0.6 m 近く
    # 横に 0.3 m ずれた (-1.16, 0.3) で yaw=0（盤の方）。目標は後ろ側にある。
    w = PW(panel=_panel(fyaw=math.pi), x=-1.16, y=0.3, yaw=0.0)
    w.enter()
    w.start()
    w.run(lambda: len(w.translates()) >= 1)
    turns = w.turns()
    assert turns and abs(turns[0].angle_rad) <= math.pi / 2.0
    tr = w.translates()[0]
    assert tr.side == "BACKWARD"
    assert tr.distance_m == pytest.approx(math.hypot(0.6, 0.3), abs=0.01)


def test_align_front_target_goes_forward():
    # 目標点 (1.76, 0) に対して機体は (2.06, 0.2)・yaw=pi。目標への向きの差は前側。
    w = PW(x=2.06, y=0.2, yaw=math.pi)
    w.enter()
    w.start()
    w.run(lambda: len(w.translates()) >= 1)
    tr = w.translates()[0]
    assert tr.side == "FORWARD"
    assert tr.distance_m == pytest.approx(math.hypot(0.3, 0.2), abs=1e-6)
    turns = w.turns()
    assert turns
    expected = math.radians(_wrap_deg(math.degrees(math.atan2(-0.2, -0.3)) - 180.0))
    assert turns[0].angle_rad == pytest.approx(expected, abs=1e-6)


@pytest.mark.parametrize("deg,side,turn_deg", [(85.0, "FORWARD", 85.0),
                                              (95.0, "BACKWARD", 85.0)])
def test_align_boundary_near_90deg(deg, side, turn_deg):
    # 目標点 (1.76, 0)、今の向き pi。目標への向きと今の向きの差が deg の場面を作る。
    target_yaw = math.pi - math.radians(deg)
    dist = 0.4
    x = 1.76 - dist * math.cos(target_yaw)
    y = 0.0 - dist * math.sin(target_yaw)
    w = PW(x=x, y=y, yaw=math.pi)
    w.enter()
    w.start()
    w.run(lambda: len(w.translates()) >= 1)
    tr = w.translates()[0]
    assert tr.side == side
    assert tr.distance_m == pytest.approx(dist, abs=1e-6)
    turns = w.turns()
    assert turns and abs(turns[0].angle_rad) == pytest.approx(math.radians(turn_deg), abs=1e-6)
    assert abs(turns[0].angle_rad) <= math.pi / 2.0


def test_align_wrapped_diff_is_front():
    # 目標への向き -170°・今の向き 170°: 生の差は -340°だが折り返すと 20°（前側）。
    target_yaw = math.radians(-170.0)
    dist = 0.4
    x = 1.76 - dist * math.cos(target_yaw)
    y = 0.0 - dist * math.sin(target_yaw)
    w = PW(x=x, y=y, yaw=math.radians(170.0))
    w.enter()
    w.start()
    w.run(lambda: len(w.translates()) >= 1)
    tr = w.translates()[0]
    assert tr.side == "FORWARD"
    assert tr.distance_m == pytest.approx(dist, abs=1e-6)
    turns = w.turns()
    assert turns and turns[0].angle_rad == pytest.approx(math.radians(20.0), abs=1e-6)


def test_align_deadline_recounted_on_each_move():
    # ALIGN で 1 回目の旋回に 20 s、並進に 20 s かかっても timeout で止まらない
    # （締め切り 30 s は動きごとに数え直す）。ALIGN に居た時間自体は 30 s を越える。
    w = PW(y=0.2, turn_time_ms=20000.0)
    w.th = DelayedTranslateTh(w.th.model, delay_ms=20000.0, factor=1.0)
    w.worker._th = w.th
    w.enter()
    w.start()
    align_since = w.worker._phase_since
    align_left_at = None
    got = []
    for _ in range(12000):
        w._tick()
        if align_left_at is None and w.worker._phase != "ALIGN":
            align_left_at = w.now
        got.extend(w.done())
        if got:
            break
    assert got and got[0].result == "DONE", got
    assert align_left_at is not None and align_left_at - align_since > 30000.0
    assert w.worker.last_halt_reason != "timeout"


def test_align_single_turn_past_deadline_times_out():
    # 1 つの旋回が 31 s 返らなければ timeout で止まる（数え直しは出せたときだけ）。
    w = PW(y=0.2, turn_time_ms=31000.0)
    w.enter()
    w.start()
    out = w.wait_done()
    assert out[0].result == "HALT" and out[0].reason == "arm_stuck"
    assert w.worker.last_halt_reason == "timeout"


def test_align_deadline_not_recounted_while_adjust_lag():
    # ADJUST の遅れで並進を出せない状態が 31 s 続いたら timeout（起点は動かない）。
    w = PW(y=0.2, turn_time_ms=100.0, status_lag_ms=1000000.0)
    w.enter()
    w.start()
    w.run(lambda: len(w.turns()) >= 1)
    since = w.worker._phase_since
    out = w.wait_done()
    assert out[0].result == "HALT" and out[0].reason == "arm_stuck"
    assert w.worker.last_halt_reason == "timeout"
    assert w.worker._phase_since == since
    assert w.translates() == []


def test_move_deadline_not_recounted_on_retranslates():
    # ALIGN 以外の段（MOVE）では、並進を出し直しても締め切りは数え直さない。
    # 2 s かかる並進が半分ずつ進む場面で、締め切り 5 s を越えたら timeout で止まる。
    p = core.Params(witness_turn_timeout_ms=5000.0, panel_move_retry_max=10)
    w = PW(params=p)
    w.th = DelayedTranslateTh(w.th.model, delay_ms=2000.0, factor=0.5)
    w.worker._th = w.th
    w.enter()
    w.start()
    out = w.wait_done()
    assert out[0].result == "HALT" and out[0].reason == "arm_stuck"
    assert w.worker.last_halt_reason == "timeout"
    assert len(w.translates()) >= 2   # 出し直しまで進んでから切れた（最初の 1 回だけでは無い）


class RejectTranslateOnceTh(FakeTh):
    """最初の meas.translate だけ corner_obstacle で拒む。"""

    def __init__(self, model=None):
        super().__init__(model)
        self.rejected_once = False

    def send(self, command_id, command, map_instance_id="", x=0.0, y=0.0, yaw=0.0,
             angle_rad=0.0, side="", distance_m=0.0):
        if command == "meas.translate" and not self.rejected_once:
            self.rejected_once = True
            self.sent.append(SentCommand(command_id, command, map_instance_id, x, y, yaw,
                                         self._now, angle_rad, side, distance_m))
            self._replies.append(ThReply(command_id, False, "corner_obstacle"))
            return
        return super().send(command_id, command, map_instance_id, x, y, yaw, angle_rad,
                            side, distance_m)


def test_align_translate_rejected_skips():
    w = PW(y=0.2)
    w.enter()
    w.th = RejectTranslateOnceTh(w.th.model)
    w.worker._th = w.th
    w.start()
    out = w.wait_done()
    assert out == [ArmResult("P001", "SKIPPED", "arm_space_blocked", (),
                             "align_translate=corner_obstacle")]


class CancelledTranslateOnceTh(FakeTh):
    """最初の meas.translate だけ CANCELLED を返す（拒否ではない）。"""

    def __init__(self, model=None):
        super().__init__(model)
        self.cancelled_once = False

    def send(self, command_id, command, map_instance_id="", x=0.0, y=0.0, yaw=0.0,
             angle_rad=0.0, side="", distance_m=0.0):
        if command == "meas.translate" and not self.cancelled_once:
            self.cancelled_once = True
            self.sent.append(SentCommand(command_id, command, map_instance_id, x, y, yaw,
                                         self._now, angle_rad, side, distance_m))
            self._results.append(ThResult(command_id, command, "CANCELLED", ""))
            return
        return super().send(command_id, command, map_instance_id, x, y, yaw, angle_rad,
                            side, distance_m)


# ---------------------------------------------------------------------------
# 6b. ALIGN の向き直し（WP-PANEL-05。位置は許容差の内でも向き直す）
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("side,x,yaw", [
    ("front", 1.76, math.pi + 0.46),
    ("back", -1.76, 0.46),
])
def test_align_turns_when_arrival_yaw_off(side, x, yaw):
    # 着いた向きが 0.46 rad ずれ、位置は許容差の内。ALIGN が旋回を 1 回以上出し、
    # CLEAR_SIDE の問い合わせは旋回が DONE になったあと（向きが許容差の内）にだけ出る。
    # 偽の th は clearance_facing_yaw を置くと、ずれた向きのまま問うと BLOCKED を返す。
    w = PW(x=x, y=0.0, yaw=yaw)
    w.enter()
    w.start(side=side)
    w.th.clearance_facing_yaw = w.worker._facing
    out = w.wait_done()
    assert out[0].result == "DONE"
    assert all(v == "done" for _, v in out[0].points)
    turns = w.turns()
    assert turns and turns[0].angle_rad == pytest.approx(-0.46, abs=0.01)
    first_q = w.th.clearance_queries[0]
    assert first_q[1] == ("LEFT", "RIGHT")
    assert turns[0].at_ms < first_q[3]       # 問い合わせは旋回を出したあと
    # 向きが許容差の内になってから問う（ずれていれば偽の th が BLOCKED を返す）
    assert abs(core.angle_diff(yaw + turns[0].angle_rad, w.worker._facing)) <= 0.035 + 1e-9


def test_align_no_turn_when_yaw_within_tol():
    # ずれが witness_turn_tol_rad（0.035）以内なら旋回を出さない。
    w = PW(yaw=math.pi + 0.02)
    w.enter()
    w.start()
    w.th.clearance_facing_yaw = w.worker._facing
    w.run(lambda: len(w.th.clearance_queries) >= 1)
    assert w.turns() == []
    assert w.th.clearance_queries[0][1] == ("LEFT", "RIGHT")


def test_both_sides_blocked_detail():
    w = PW()
    w.th.clearance = {"LEFT": "BLOCKED", "RIGHT": "BLOCKED", "CURRENT": "CLEAR"}
    w.enter()
    w.start()
    out = w.wait_done()
    assert out == [ArmResult("P001", "SKIPPED", "arm_space_blocked", (),
                             "LEFT=BLOCKED RIGHT=BLOCKED yaw_err=0.000")]


def test_fake_th_arrive_yaw_err_and_misaligned_clearance_blocked():
    # meas.goal で着いた向きがずれる選びと、ずれた向きで問うと BLOCKED になる選び。
    t = FakeTh(ThModel(arrive_yaw_err_rad=0.46))
    t.model.x, t.model.y, t.model.yaw = 5.0, 0.0, 0.0
    t.advance(100.0)
    assert t.model.human_enter_auto()
    t.send("g1", "meas.goal", map_instance_id=t.model.map_instance_id,
           x=4.0, y=0.0, yaw=math.pi)
    t.advance(200.0)
    t.advance(5000.0)
    assert t.model.yaw == pytest.approx(core.wrap_angle(math.pi + 0.46), abs=1e-9)
    assert any(r.result == "ARRIVED" for r in t.poll_results())
    t.clearance_facing_yaw = math.pi
    t.check_clearance("q1", ("LEFT", "RIGHT"), (0, 0, 0, 0))
    got = t.poll_clearances()
    assert [(r.side, r.result) for r in got] == [("LEFT", "BLOCKED"), ("RIGHT", "BLOCKED")]
    # 向きを合わせれば今までどおり CLEAR
    t.model.yaw = math.pi
    t.check_clearance("q2", ("LEFT", "RIGHT"), (0, 0, 0, 0))
    got = t.poll_clearances()
    assert [(r.side, r.result) for r in got] == [("LEFT", "CLEAR"), ("RIGHT", "CLEAR")]


def test_align_translate_cancelled_halts():
    w = PW(y=0.2)
    w.enter()
    w.th = CancelledTranslateOnceTh(w.th.model)
    w.worker._th = w.th
    w.start()
    out = w.wait_done()
    assert out[0].result == "HALT" and out[0].reason == "arm_stuck"
    assert w.worker.last_halt_reason == "cancelled"


def test_align_translate_gate_halts():
    w = PW(y=0.2)
    w.enter()
    w.start()
    # 昇降機が動いている状態にする（関門の lift_moving で translate を通さない）
    w.worker._lift_sent = True
    w.lift._goto_target = 0.0
    w.lift._goto_status = None
    w.lift.goto_never_arrives = True
    out = w.wait_done()
    assert out[0].result == "HALT" and out[0].reason == "arm_stuck"
    assert w.worker.last_halt_reason == "lift_moving"


# ---------------------------------------------------------------------------
# 7. 両側塞がり
# ---------------------------------------------------------------------------

def test_both_sides_blocked_skips_without_moving_arm_or_lift():
    w = PW()
    w.th.clearance = {"LEFT": "BLOCKED", "RIGHT": "BLOCKED", "CURRENT": "CLEAR"}
    w.enter()
    w.start()
    out = w.wait_done()
    assert out == [ArmResult("P001", "SKIPPED", "arm_space_blocked", (),
                             "LEFT=BLOCKED RIGHT=BLOCKED yaw_err=0.000")]
    assert w.lift.gotos == [] and w.arm.gotos == [] and w.arm.measures == []


# ---------------------------------------------------------------------------
# 8. cover
# ---------------------------------------------------------------------------

class OutcomeTh(FakeArmCtl):
    """measure の結果を順に返す。"""

    def __init__(self, outcomes):
        super().__init__()
        self._out = list(outcomes)

    def measure(self, r, lo, mid):
        if self._out:
            self.measure_outcome = self._out.pop(0)
        return super().measure(r, lo, mid)


@pytest.mark.parametrize("entry", ["panel", "auto"])
def test_cover_back_and_retry_done(entry):
    w = PW()
    w.enter(entry)
    w.arm = OutcomeTh(["cover", "done"])
    w.worker._arm = w.arm
    w.start()
    out = w.wait_done()
    assert out[0].result == "DONE"
    assert out[0].points[0] == ("center", "done")
    tr = w.translates()
    assert any(c.side == "BACKWARD" and c.distance_m == pytest.approx(0.05) for c in tr)


def test_cover_until_limit():
    w = PW()
    w.enter()
    w.arm = FakeArmCtl()
    w.arm.measure_outcome = "cover"
    w.worker._arm = w.arm
    w.start()
    out = w.wait_done()
    assert out[0].result == "DONE"
    assert out[0].points[0] == ("center", "cover")
    back = [c for c in w.translates() if c.side == "BACKWARD" and
            c.distance_m == pytest.approx(0.05)]
    assert len(back) == 30    # 5 点それぞれ 0.30 / 0.05 = 6 まで下げて cover


def test_cover_th_reject_becomes_cover():
    w = PW()
    w.enter()
    w.th = RejectTranslateOnceTh(w.th.model)
    w.worker._th = w.th
    w.arm = OutcomeTh(["cover", "done"])
    w.worker._arm = w.arm
    w.start()
    out = w.wait_done()
    assert out[0].points[0] == ("center", "cover")


# ---------------------------------------------------------------------------
# 9. 飛ばし
# ---------------------------------------------------------------------------

def test_not_reached_no_contact_proceed():
    w = PW()
    w.enter()
    w.arm = OutcomeTh(["not_reached", "no_contact", "done", "done", "done"])
    w.worker._arm = w.arm
    w.start()
    out = w.wait_done()
    assert [v for _, v in out[0].points] == ["not_reached", "no_contact", "done", "done", "done"]


def test_not_ready_proceeds():
    w = PW()
    w.enter()
    w.arm.meas_ready = False
    w.start()
    out = w.wait_done()
    assert all(v == "not_ready" for _, v in out[0].points)
    assert w.arm.measures == []


# ---------------------------------------------------------------------------
# 10. 止まる条件
# ---------------------------------------------------------------------------

def test_halt_timeout():
    p = core.Params(witness_turn_timeout_ms=10.0)
    w = PW(params=p, turn_time_ms=500)
    w.enter()
    w.start()
    out = w.wait_done()
    assert out == [ArmResult("P001", "HALT", "arm_stuck")]
    assert w.worker.last_halt_reason == "timeout"
    assert ("stop", w.now) in [(c, t) for c, t in w.lift.commands] or \
        any(c == "stop" for c, _ in w.lift.commands)
    assert w.arm.stops > 0


def test_halt_arm_fault():
    w = PW()
    w.enter()
    w.start()
    w.run(lambda: w.worker._phase == "DEPLOY")
    w.arm.state = "FAULT"
    out = w.wait_done()
    assert out[0].result == "HALT" and out[0].reason == "arm_stuck"
    assert w.worker.last_halt_reason == "arm_fault"
    assert any(c == "stop" for c, _ in w.lift.commands) and w.arm.stops > 0


def test_halt_measure_fault():
    w = PW()
    w.enter()
    w.arm.measure_outcome = "fault"
    w.worker._arm = w.arm
    w.start()
    out = w.wait_done()
    assert out[0].result == "HALT"
    assert w.worker.last_halt_reason == "fault"
    assert any(c == "stop" for c, _ in w.lift.commands) and w.arm.stops > 0


def test_halt_arm_link_lost():
    w = PW()
    w.enter()
    w.start()
    w.run(lambda: w.worker._phase == "DEPLOY")
    w.arm.connected = False
    out = w.wait_done()
    assert out[0].result == "HALT"
    assert w.worker.last_halt_reason == "arm_link_lost"
    assert w.arm.stops == 1     # 切れていても止める側の指示は出す（口は記録する）


def test_halt_lift_not_arrived():
    w = PW()
    w.enter()
    w.lift.goto_refuse = True
    w.start()
    out = w.wait_done()
    assert out[0].result == "HALT"
    assert w.worker.last_halt_reason == "lift_not_arrived"
    assert w.now <= 2000.0       # 締め切り（60 秒）より十分早く止まる（旋回の落ち着き待ち 0.5 秒を含む）
    assert any(c == "stop" for c, _ in w.lift.commands)


def test_halt_th_leaves_waiting_mode():
    w = PW()
    w.enter()
    w.start()
    w.th.model.human_estop()      # AT_PANEL/WORKING から ESTOP へ
    out = w.wait_done()
    assert out[0].result == "HALT" and out[0].reason == "arm_stuck"
    assert w.worker.last_halt_reason == "th_not_at_panel"


def test_halt_yaw_mismatch_during_deploy():
    w = PW()
    w.enter()
    w.start()
    w.run(lambda: w.worker._phase == "DEPLOY")
    # 腕を動かしている間に、側の向きから tol を越えてずれた（関門を迂回する形で段の判定を縛る）
    w.worker._arm_sent = True
    w.th.model.yaw = w.worker._side_yaw + 1.0
    out = w.wait_done()
    assert out[0].result == "HALT" and out[0].reason == "arm_stuck"
    assert w.worker.last_halt_reason == "yaw_mismatch"
    assert any(c == "stop" for c, _ in w.lift.commands)
    assert w.arm.stops > 0


# ---------------------------------------------------------------------------
# 11. 一時停止・中止
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("entry", ["panel", "auto"])
def test_pause_resume_remeasures(entry):
    w = PW()
    w.enter(entry)
    w.start()
    w.run(lambda: len(w.arm.measures) >= 1)
    w.worker.set_paused(True)
    w._tick(3)
    assert any(c == "stop" for c, _ in w.lift.commands)
    # 一時停止の間に昇降機が下がった（raise 840 に対して 700）
    w.lift.height_mm = 700.0
    n_before = len(w.arm.measures)
    gotos_before = len(w.lift.gotos)
    w.worker.set_paused(False)
    out = w.wait_done()
    assert out[0].result == "DONE" and out[0].points[0] == ("center", "done")
    assert len(w.arm.measures) == n_before + 5     # 上げ戻してから同じ点を測り直して残り 4 点
    assert [g[0] for g in w.lift.gotos[gotos_before:]] == [840.0]  # 上げ戻しの goto が出た


def test_cancel_stows_and_cancelled():
    w = PW()
    w.enter()
    w.start()
    w.run(lambda: bool(w.arm.deployed))
    w.worker.cancel_work()
    out = w.wait_done()
    assert out[0].result == "CANCELLED"
    assert w.arm.gotos[-1][0] == "stow"
    assert w.arm.stops == 0
    assert [c for c, _ in w.lift.commands if c == "stop"] == []

def test_cancel_mid_measure_waits_for_result_without_stop():
    w = PW()
    w.enter()
    w.start()
    w.run(lambda: len(w.arm.measures) >= 1)
    w.lift.height_mm = 700.0           # raise 840 に対して 700
    w.worker.cancel_work()
    # 腕を止めず、その meas_id の結果を待つ（tip_clear・stowed は偽物の出たままで弄らない）
    out = w.wait_done()
    assert out[0].result == "CANCELLED"
    assert out[0].points == (("center", "done"),)
    assert w.arm.gotos[-1][0] == "stow"
    assert w.lift.height_mm >= 820.0   # raise_mm - witness_height_tol_mm 以上まで上がってから格納
    assert w.arm.stops == 0
    assert [c for c, _ in w.lift.commands if c == "stop"] == []

def test_cancel_mid_measure_cover_records_cover_without_remeasure():
    w = PW()
    w.enter()
    w.start()
    w.run(lambda: len(w.arm.measures) >= 1)
    w.arm.measure_outcome = "cover"      # 測っている最中に cover になる
    w.worker.cancel_work()
    out = w.wait_done()
    assert out[0].result == "CANCELLED"
    assert out[0].points == (("center", "cover"),)
    assert len(w.arm.measures) == 1     # 下げて測り直さない
    assert w.arm.stops == 0
    assert [c for c, _ in w.lift.commands if c == "stop"] == []

def test_cancel_mid_deploy_waits_for_deployed_then_stows():
    w = PW()
    w.enter()
    w.start()
    # 起き上がる途中（goto を出したあと deployed になる前）で中止する
    w.run(lambda: w.worker._phase == "DEPLOY" and w.arm.state == "MOVING")
    w.worker.cancel_work()
    out = w.wait_done()
    assert out[0].result == "CANCELLED"
    assert w.arm.state != "MOVING"      # 中止の結果が出る時点で腕は止まっている
    assert w.arm.gotos[-1][0] == "stow"
    assert w.arm.stops == 0
    assert any(p == "deploy" for p, _ in w.arm.gotos)

def test_cancel_right_after_deploy_goto_with_stale_status():
    w = PW()
    w.enter()
    w.start()
    # goto deploy を出した直後。この周期の status は配信遅れで stowed・IDLE のまま。
    w.run(lambda: w.worker._phase == "DEPLOY" and w.worker._arm_sent)
    w.arm.stowed = True
    w.arm.state = "IDLE"
    w.arm.deployed = False
    w.worker.cancel_work()
    out = w.wait_done()
    assert out[0].result == "CANCELLED"
    assert any(p == "deploy" for p, _ in w.arm.gotos)
    assert w.arm.gotos[-1][0] == "stow"      # 即 CANCELLED ではなく格納の流れを通った
    assert w.arm.stowed is True
    assert w.arm.state != "MOVING"            # 結果の時点で腕は格納して止まっている

def test_cancel_mid_measure_never_result_times_out():
    p = core.Params(witness_measure_timeout_ms=1000.0)
    w = PW(params=p)
    w.enter()
    w.start()
    w.run(lambda: len(w.arm.measures) >= 1)
    w.arm.never_measure = True
    w.worker.cancel_work()
    out = w.wait_done()
    assert out[0].result == "HALT" and out[0].reason == "arm_stuck"
    assert w.worker.last_halt_reason == "timeout"

def test_cancel_mid_measure_fault_halts():
    w = PW()
    w.enter()
    w.start()
    w.run(lambda: len(w.arm.measures) >= 1)
    w.arm.measure_outcome = "fault"
    w.worker.cancel_work()
    out = w.wait_done()
    assert out[0].result == "HALT" and out[0].reason == "arm_stuck"
    assert w.worker.last_halt_reason == "fault"


def test_cancel_stow_other_side():
    w = PW()
    w.enter()
    w.start()
    # CHECK_STOW で CURRENT=BLOCKED、反対の側で CLEAR にする
    state = {"blocked": False}
    def tick_patched():
        phase = w.worker._phase
        if phase == "CHECK_STOW" and not state["blocked"]:
            state["blocked"] = True
            w.th.clearance = {"LEFT": "CLEAR", "RIGHT": "CLEAR", "CURRENT": "BLOCKED"}
        if phase == "TURN_STOW" and state["blocked"]:
            w.th.clearance = {"LEFT": "CLEAR", "RIGHT": "CLEAR", "CURRENT": "CLEAR"}
        w._tick()
    # 観測を挟みながら進める（起き上がりきってから中止する）
    for _ in range(6000):
        if w.arm.deployed:
            break
        tick_patched()
    w.worker.cancel_work()
    got = []
    for _ in range(6000):
        got.extend(w.worker.poll_results())
        if got:
            break
        tick_patched()
    out = got
    assert out[0].result == "CANCELLED"
    assert out[0].points == ()          # 測定はまだ出していない


# ---------------------------------------------------------------------------
# 12. 背面側
# ---------------------------------------------------------------------------

def test_back_center_present_when_not_measured():
    p = core.Params(front_approach_min_m=1.5)   # center の s_r(1.36) だけ届かない
    w = PW(params=p)
    w.enter()
    w.start()
    out = w.wait_done()
    assert ("center", "unreachable") in out[0].points
    # 背面側: center を測っていないので center を足して 3 点
    w.th.model.x, w.th.model.y = w.th.model.x + 5.0, w.th.model.y
    assert w.worker.start_work("P001", side="back", depth_known=True)
    out2 = w.wait_done()
    assert [n for n, _ in out2[0].points] == ["center", "near_left", "near_right"]


def test_back_two_points_when_center_measured():
    w = PW()
    w.enter()
    w.start()
    out = w.wait_done()
    assert ("center", "done") in out[0].points
    w.th.model.x, w.th.model.y = w.th.model.x + 5.0, w.th.model.y
    assert w.worker.start_work("P001", side="back", depth_known=True)
    out2 = w.wait_done()
    assert [n for n, _ in out2[0].points] == ["near_left", "near_right"]


# ---------------------------------------------------------------------------
# 13. 配線（Runner + PanelWorker）
# ---------------------------------------------------------------------------

from test_runner_world import WPanel, World


def test_runner_runs_panel_worker_at_panel():
    w = World([WPanel(3.0, 0.0)], mechanism=True)
    armctl = FakeArmCtl()
    worker = PanelWorker(w.th, w.lift, armctl,
                         lambda pid: w.runner._core_panels.get(pid),
                         params=w.p, command_id_prefix="pw")
    w.runner._arm = worker
    # 時刻を進めながら Runner と PanelWorker の両方を回す
    def tick2(n=1):
        for _ in range(n):
            w.sim.now += 100.0
            now = w.sim.now
            w.th.advance(now)
            w.lift.advance(now)
            w.ss.advance(now)
            armctl.advance(now)
            worker.step(now)
            w.runner.step(now)
    w.tick = tick2
    w.to_select()
    w.start()
    # Sim.run_until は worker を回さないので、手で回す
    ok = False
    for _ in range(6000):
        tick2()
        if w.phase == "FINISH":
            ok = True
            break
    assert ok
    recs = w.results()
    assert recs[0][1] == "DONE"
    assert "center=done" in recs[0][2]
    assert worker.poll_results() == []      # 結果は Runner が受けた


def test_runner_diag_skip_detail_for_blocked():
    # 両側 BLOCKED の SKIPPED が Runner の diag の skip の detail に載る（WP-PANEL-05）。
    recs = []

    def sink(kind, data):
        recs.append((kind, dict(data)))

    w = World([WPanel(3.0, 0.0)], mechanism=True, diag=sink)
    armctl = FakeArmCtl()
    worker = PanelWorker(w.th, w.lift, armctl,
                         lambda pid: w.runner._core_panels.get(pid),
                         params=w.p, command_id_prefix="pw")
    w.runner._arm = worker
    w.th.clearance = {"LEFT": "BLOCKED", "RIGHT": "BLOCKED", "CURRENT": "CLEAR"}

    def tick2(n=1):
        for _ in range(n):
            w.sim.now += 100.0
            now = w.sim.now
            w.th.advance(now)
            w.lift.advance(now)
            w.ss.advance(now)
            armctl.advance(now)
            worker.step(now)
            w.runner.step(now)
    w.tick = tick2
    w.to_select()
    w.start()
    ok = False
    for _ in range(6000):
        tick2()
        if w.phase == "FINISH":
            ok = True
            break
    assert ok
    skips = [d for k, d in recs if k == "skip"]
    assert any("LEFT=BLOCKED RIGHT=BLOCKED yaw_err=" in (d.get("detail") or "") for d in skips)


def test_make_arm_port_true_is_no_mechanism():
    calls = []
    def factory():
        calls.append(1)
        return object()
    cp = dataclasses.replace(core.Params(), mechanism_bypass=True)
    arm = make_arm_port(cp, factory, None, None, lambda pid: None)
    assert isinstance(arm, NoMechanism)
    assert calls == []          # th の口は呼ばれたときだけ作る


def test_make_arm_port_false_is_panel_worker_with_its_own_th():
    th = FakeTh(ThModel())
    calls = []
    def factory():
        calls.append(1)
        return th
    cp = dataclasses.replace(core.Params(), mechanism_bypass=False)
    arm = make_arm_port(cp, factory, FakeLift(), FakeArmCtl(), lambda pid: None)
    assert isinstance(arm, PanelWorker)
    assert calls == [1]
    assert arm._th is th        # PanelWorker 専用の 1 本


def test_bypass_true_yields_no_mechanism_not_panel():
    w = World([WPanel(3.0, 0.0)], mechanism=False)
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results() == [("P001", "SKIPPED", "no_mechanism")]


# --- 偽の th の meas.translate（AT_PANEL で受ける） ---

def test_fake_th_translate_moves():
    t = FakeTh(ThModel())
    t.model.x, t.model.y, t.model.yaw = 2.0, 3.0, 0.0
    t.advance(100.0)
    assert t.model.human_enter_at_panel()
    t.advance(200.0)
    t.send("p1", "meas.translate", side="FORWARD", distance_m=0.5)
    t.advance(300.0)
    assert t.model.x == pytest.approx(2.5) and t.model.y == pytest.approx(3.0)
    assert t.poll_results() != []
    t.send("p2", "meas.translate", side="BACKWARD", distance_m=0.25)
    t.advance(400.0)
    assert t.model.x == pytest.approx(2.25)
    t.send("p3", "meas.translate", side="LEFT", distance_m=0.25)
    t.advance(500.0)
    assert t.poll_replies()[-1].reject_reason == "bad_argument"


# ---------------------------------------------------------------------------
# 14. 昇降機の口の goto の決まりと点ごとの上げ直し（WP-PANEL-03）
# ---------------------------------------------------------------------------

class LoweringArmCtl(FakeArmCtl):
    """measure のたびに昇降機を下げる偽の腕の制御器（測定の流れが昇降機を下げる再現）。"""

    def __init__(self, lift, drop_mm=10.0, absolute=None):
        super().__init__()
        self._lift = lift
        self._drop_mm = drop_mm
        self._absolute = absolute

    def measure(self, r, lo, mid):
        super().measure(r, lo, mid)
        if self._absolute is not None:
            self._lift.height_mm = self._absolute
        else:
            self._lift.height_mm -= self._drop_mm


def test_five_points_flow_lift_up_sees_arrived():
    # WsLiftPort と同じ振る舞いの FakeLift で、LIFT_UP が ARRIVED を見て先へ進む
    # （goto を毎周期呼んでも結果を消さない）。
    w = PW()
    w.enter()
    w.start()
    out = w.wait_done()
    assert out[0].result == "DONE"
    assert [g[0] for g in w.lift.gotos] == [840.0]   # 新しい指示は 1 回だけ


def test_point_raise_between_points_when_lift_drops_cumulatively():
    # 測るたびに 10 mm 下がり続ける（WP-PANEL-02 の結合試験の場面）。raise 840・tol 20 のとき
    # raise - tol/2 = 830 より下がったら点と点の間で raise へ上げ直す。5 点を DONE する。
    w = PW()
    w.enter()
    w.arm = LoweringArmCtl(w.lift, drop_mm=10.0)
    w.worker._arm = w.arm
    w.start()
    out = w.wait_done()
    assert out == [ArmResult("P001", "DONE", "",
                             (("center", "done"), ("near_left", "done"),
                              ("near_right", "done"), ("far_left", "done"),
                              ("far_right", "done")))]
    # 最初の LIFT_UP に加えて、点と点の間の上げ直し（new=True の新しい goto）が少なくとも 1 回
    assert len(w.lift.gotos) >= 2
    assert all(g[0] == 840.0 for g in w.lift.gotos)


class ShortLift(FakeLift):
    """goto が目標より 15 mm 手前で着いたとみなす昇降機（着き精度の端）。"""

    def advance(self, now_ms):
        self._now = now_ms
        if self.height_readable:
            self._height_ms = now_ms
        if self.arm_readable:
            self._arm_ms = now_ms
        if self._goto_target is not None and self._goto_status is None:
            if not self.human_operating and not self.goto_never_arrives:
                cap = self._goto_target - 15.0
                diff = cap - self.height_mm
                if abs(diff) <= self.goto_step_mm + 1e-9:
                    self.height_mm = cap
                    self._goto_status = "ARRIVED"
                else:
                    self.height_mm += self.goto_step_mm if diff > 0 else -self.goto_step_mm


def test_point_raise_once_per_point_when_lift_stops_short():
    # 昇降機が raise_mm - 15 mm で着く（tol/2=10 より下、tol=20 より上）。
    # 点ごとに上げ直しは 1 回だけ。ARRIVED のあと高さを再び見て繰り返さず、5 点を測り終える。
    w = PW()
    w.enter()
    w.lift = ShortLift(height_mm=0.0)
    w.worker._lift = w.lift
    w.arm = LoweringArmCtl(w.lift, absolute=825.0)   # 測るたび raise_mm - 15 mm へ下がる
    w.worker._arm = w.arm
    w.start()
    out = w.wait_done()
    assert out == [ArmResult("P001", "DONE", "",
                             (("center", "done"), ("near_left", "done"),
                              ("near_right", "done"), ("far_left", "done"),
                              ("far_right", "done")))]
    # LIFT_UP 1 回 + 点ごとの上げ直し 6 回（各点の TURN_FRONT で 1 回ずつと、
    # 最後の点のあとの TURN_STOW で 1 回。WP-PANEL-14）
    assert [g[0] for g in w.lift.gotos] == [840.0] * 7


def test_point_raise_not_sent_when_height_above_half_tol():
    # 高さが raise - tol/2 以上（835）なら上げ直さない（goto の数で縛る）。
    w = PW()
    w.enter()
    w.arm = LoweringArmCtl(w.lift, absolute=835.0)
    w.worker._arm = w.arm
    w.start()
    out = w.wait_done()
    assert out[0].result == "DONE"
    assert [g[0] for g in w.lift.gotos] == [840.0]


def test_point_raise_halts_when_height_unreadable():
    w = PW()
    w.enter()
    w.start()
    w.run(lambda: len(w.arm.measures) >= 1)
    w.lift.connected = False   # 高さが読めなくなる
    out = w.wait_done()
    assert out[0].result == "HALT" and out[0].reason == "arm_stuck"
    assert w.worker.last_halt_reason == "lift_height_unreadable"


class CoverLoweringArmCtl(OutcomeTh):
    """measure のたびに昇降機を少し下げ、結果は OutcomeTh の順序どおり返す。"""

    def __init__(self, lift, outcomes, drop_mm=3.0):
        super().__init__(outcomes)
        self._lift = lift
        self._drop_mm = drop_mm
        self.heights_after_measure = []

    def measure(self, r, lo, mid):
        super().measure(r, lo, mid)
        self._lift.height_mm -= self._drop_mm
        self.heights_after_measure.append(self._lift.height_mm)


def test_point_raise_before_turn_stow_when_last_point_low():
    # 最後の点の測定のあと高さが raise - tol/2（830）より下なら、TURN_STOW の
    # 旋回より先に raise への上げ直しを出してから旋回する（WP-PANEL-14）。
    w = PW()
    w.enter()
    w.arm = LoweringArmCtl(w.lift, absolute=825.0)
    w.worker._arm = w.arm
    w.start()
    out = w.wait_done()
    assert out[0].result == "DONE"
    assert [v for _, v in out[0].points] == ["done"] * 5
    # LIFT_UP 1 回 + 2 点目以降の TURN_FRONT の上げ直し 4 回 + TURN_STOW の上げ直し 1 回
    # （1 点目の TURN_FRONT ではまだ下がっていない）
    assert [g[0] for g in w.lift.gotos] == [840.0] * 6
    # 最後の上げ直しは最後の測定のあと・最後の旋回（TURN_STOW）より前に出る
    assert w.arm.measures[-1][2] < w.lift.gotos[-1][1] < w.turns()[-1].at_ms


def test_point_raise_before_turn_stow_after_cover_limit_on_last_point():
    # 最後の点で cover を重ねると上げ戻しのたびに少しずつ下がり、TURN_STOW の
    # 関門（raise - tol = 820）を割る。cover の上限で点を終えても、旋回の前に
    # 上げ直してから旋回し、lift_too_low で止まらない（WP-PANEL-14）。
    w = PW()
    w.enter()
    # 1 点目から 4 点目は done、5 点目は cover を上限まで重ねる
    w.arm = CoverLoweringArmCtl(w.lift, ["done"] * 4 + ["cover"] * 10, drop_mm=3.0)
    w.worker._arm = w.arm
    w.start()
    out = w.wait_done()
    assert out[0].result == "DONE" and w.worker.last_halt_reason == ""
    assert out[0].points[-1] == ("far_right", "cover")
    back = [c for c in w.translates() if c.side == "BACKWARD"
            and c.distance_m == pytest.approx(0.05)]
    assert len(back) == 6    # 最後の点だけ 0.30 / 0.05 = 6 まで下げて cover の上限
    # 最後の cover の測定の直後は raise - tol（820）より下まで下がっている
    assert w.arm.heights_after_measure[-1] < 820.0
    # LIFT_UP 1 回 + 5 点目の TURN_FRONT の上げ直し 1 回 + TURN_STOW の上げ直し 1 回
    assert [g[0] for g in w.lift.gotos] == [840.0] * 3
    assert w.arm.measures[-1][2] < w.lift.gotos[-1][1] < w.turns()[-1].at_ms


def test_no_point_raise_before_turn_stow_when_height_sufficient():
    # 高さが raise - tol/2 以上なら TURN_STOW の上げ直しは出さない（今までどおり旋回だけ）。
    w = PW()
    w.enter()
    w.arm = LoweringArmCtl(w.lift, absolute=835.0)
    w.worker._arm = w.arm
    w.start()
    out = w.wait_done()
    assert out[0].result == "DONE"
    assert [g[0] for g in w.lift.gotos] == [840.0]   # 出るのは最初の LIFT_UP だけ


def test_point_raise_before_turn_stow_once_when_lift_stops_short():
    # 上げ直しが着いたとみなす幅の端（raise - 15 mm）で止まっても、
    # TURN_STOW の上げ直しは 1 回だけ（繰り返さない）。
    w = PW()
    w.enter()
    w.lift = ShortLift(height_mm=0.0)
    w.worker._lift = w.lift
    w.arm = LoweringArmCtl(w.lift, absolute=825.0)
    w.worker._arm = w.arm
    w.start()
    out = w.wait_done()
    assert out[0].result == "DONE"
    assert [g[0] for g in w.lift.gotos] == [840.0] * 7
    # 最後の測定のあとに出る goto は TURN_STOW の上げ直しの 1 回だけ
    assert len([g for g in w.lift.gotos if g[1] > w.arm.measures[-1][2]]) == 1


def test_cancel_lift_resume_sends_new_goto_when_lift_lowered():
    # 中止の上げ戻しは、前の ARRIVED を使わず新しい goto を出す（昇降機を下げた場面）。
    w = PW()
    w.enter()
    w.start()
    w.run(lambda: len(w.arm.measures) >= 1)
    assert [g[0] for g in w.lift.gotos] == [840.0]
    w.lift.height_mm = 700.0   # raise 840 に対して下げた
    w.worker.cancel_work()
    out = w.wait_done()
    assert out[0].result == "CANCELLED"
    assert [g[0] for g in w.lift.gotos] == [840.0, 840.0]  # 上げ戻しの新しい goto
    assert w.lift.height_mm >= 820.0


def test_pause_resume_lift_sends_new_goto_when_lift_lowered():
    # 一時停止のあとの上げ戻しも、前の ARRIVED を使わず新しい goto を出す。
    w = PW()
    w.enter()
    w.start()
    w.run(lambda: len(w.arm.measures) >= 1)
    w.worker.set_paused(True)
    w._tick(3)
    assert any(c == "stop" for c, _ in w.lift.commands)
    w.lift.height_mm = 700.0
    gotos_before = len(w.lift.gotos)
    w.worker.set_paused(False)
    out = w.wait_done()
    assert out[0].result == "DONE"
    assert [g[0] for g in w.lift.gotos[gotos_before:]] == [840.0]


# ---------------------------------------------------------------------------
# 6c. CHECK_DEPLOY・CHECK_STOW の前の向き直し（WP-PANEL-06）
# ---------------------------------------------------------------------------

class YawRecordingTh(FakeTh):
    """CURRENT の問い合わせを受けた時点の向き・worker の段を記録する。"""

    def __init__(self, model=None):
        super().__init__(model)
        self.worker = None
        self.query_yaws = []     # (sides, yaw, at_ms, phase)

    def check_clearance(self, request_id, sides, region):
        phase = self.worker._phase if self.worker is not None else ""
        self.query_yaws.append((tuple(sides), self.model.yaw, self._now, phase))
        return super().check_clearance(request_id, sides, region)


def _pw_recording():
    w = PW()
    w.th = YawRecordingTh(w.th.model)
    w.th.worker = w.worker
    w.worker._th = w.th
    return w


def _run_drift(w, when, rate_rad_per_s, pred, once=False, max_ticks=6000):
    """when() が真の周期だけ向きの推定を流す（once なら最初の 1 周期だけ）。"""
    fired = False
    for _ in range(max_ticks):
        if pred():
            return True
        if when() and not (once and fired):
            w.th.model.idle_yaw_drift_rad_per_s = rate_rad_per_s
            fired = True
        else:
            w.th.model.idle_yaw_drift_rad_per_s = 0.0
        w._tick()
    return pred()


def _in_phase(w, phase):
    return lambda: w.worker._phase == phase


def _current_queries(w, phase=None):
    return [q for q in w.th.query_yaws
            if q[0] == ("CURRENT",) and (phase is None or q[3] == phase)]


def test_check_deploy_turns_back_when_yaw_drifts_after_lift_up():
    # LIFT_UP を終えて CHECK_DEPLOY に入る周期に、止まったまま向きが 0.05 rad 流れる
    #（LIFT_UP の最中は goto の再送の関門が向きを見るので、許容差の内で上がりきる）。
    # CHECK_DEPLOY が旋回を出し、CURRENT の問い合わせはその旋回が DONE になったあと
    # （向きが許容差の内）にだけ出て、DEPLOY に入り、5 点が done になる。
    w = _pw_recording()
    w.enter()
    w.start()
    got = []
    side_yaw = {}

    def pred():
        if w.worker._side_yaw is not None:
            side_yaw["v"] = w.worker._side_yaw
        return bool(got.extend(w.done()) or got)

    assert _run_drift(w, _in_phase(w, "CHECK_DEPLOY"), 0.5, pred, once=True)
    assert got[0].result == "DONE"
    assert len(got[0].points) == 5 and all(v == "done" for _, v in got[0].points)
    assert w.worker.last_halt_reason != "yaw_mismatch"
    lift_at = w.lift.gotos[0][1]
    turns = [t for t in w.turns() if t.at_ms > lift_at]
    assert turns, "LIFT_UP のあとに旋回が出ていない"
    assert turns[0].angle_rad == pytest.approx(-0.05, abs=0.005)   # 流れた分（正）を戻す
    cur = _current_queries(w, "CHECK_DEPLOY")
    assert len(cur) == 1
    # 向き直す前に CURRENT を問わない・問うときの向きは許容差の内
    assert cur[0][2] > turns[0].at_ms
    assert abs(core.angle_diff(cur[0][1], side_yaw["v"])) <= 0.035 + 1e-9


def test_check_deploy_no_turn_when_drift_within_tol():
    # 流れが許容差（0.035）の内（0.02 rad）なら旋回を出さない（今の流れを変えない）。
    w = _pw_recording()
    w.enter()
    w.start()
    got = []
    ok = _run_drift(w, _in_phase(w, "CHECK_DEPLOY"), 0.2,
                    lambda: bool(got.extend(w.done()) or got), once=True)
    assert ok
    assert got[0].result == "DONE"
    n = len(w.turns())
    drift_turns = [t for t in w.turns() if 0.0 < abs(t.angle_rad) < 0.05]
    assert drift_turns == []
    assert len(_current_queries(w, "CHECK_DEPLOY")) == 1
    assert n >= 1


def test_check_deploy_discards_result_obtained_before_turn():
    # 向き直す前に受けた問い合わせの結果（CURRENT=CLEAR）が残っていても使わず、
    # 向きが揃ってから問い直す。
    w = _pw_recording()
    w.enter()
    w.start()
    w.run(lambda: w.worker._phase == "CHECK_DEPLOY")
    w.worker._clear_asked = True
    w.worker._clear_id = "stale"
    w.worker._clear_results = {"CURRENT": "CLEAR"}
    w.th.model.yaw = core.wrap_angle(w.worker._side_yaw + 0.3)
    side_yaw = w.worker._side_yaw
    got = []
    w.run(lambda: bool(got.extend(w.done()) or got))
    assert got[0].result == "DONE"
    cur = _current_queries(w, "CHECK_DEPLOY")
    assert len(cur) == 1                      # 古い結果で DEPLOY に進まず、問い直した
    assert abs(core.angle_diff(cur[0][1], side_yaw)) <= 0.035 + 1e-9


def test_check_stow_turns_back_when_yaw_drifts():
    # STOW の前（腕は起きたまま）に向きが流れていれば、CHECK_STOW が向き直してから問い合わせる。
    w = _pw_recording()
    w.enter()
    w.start()
    got = []
    stow_yaw = {}

    def pred():
        if w.worker._stow_side_yaw is not None:
            stow_yaw["v"] = w.worker._stow_side_yaw
        return bool(got.extend(w.done()) or got)

    assert _run_drift(w, _in_phase(w, "CHECK_STOW"), 1.0, pred, once=True)
    assert got[0].result == "DONE"
    assert w.worker.last_halt_reason != "yaw_mismatch"
    assert w.arm.stowed
    cur = _current_queries(w, "CHECK_STOW")
    assert len(cur) == 1
    turns = [t for t in w.turns() if t.at_ms < cur[0][2]]
    assert turns and turns[-1].angle_rad == pytest.approx(-0.1, abs=0.01)
    assert turns[-1].at_ms < cur[0][2]
    assert abs(core.angle_diff(cur[0][1], stow_yaw["v"])) <= 0.035 + 1e-9


@pytest.mark.parametrize("phase", ["DEPLOY", "STOW"])
def test_yaw_drift_during_arm_move_still_halts(phase):
    # 腕が動いている間（DEPLOY・STOW）に向きが許容差を越えたら、向き直さず yaw_mismatch で止まる。
    w = _pw_recording()
    w.enter()
    w.start()
    n_turns = {}

    def pred():
        if w.worker._phase == phase and "n" not in n_turns:
            n_turns["n"] = len(w.turns())
        return bool(w.worker.last_halt_reason)

    assert _run_drift(w, _in_phase(w, phase), 1.0, pred, once=True)
    assert w.worker.last_halt_reason == "yaw_mismatch"
    assert len(w.turns()) == n_turns["n"]          # 向き直しの旋回は出していない
    assert w.arm.stops > 0


# ---------------------------------------------------------------------------
# 6d. LIFT_UP の出し直しは向きの推定の流れで止めない（WP-PANEL-06 追補）
# ---------------------------------------------------------------------------

def _lifting(w):
    return lambda: w.worker._phase == "LIFT_UP" and w.worker._lift_sent


def test_lift_up_waits_through_yaw_drift_then_check_deploy_turns_back():
    # LIFT_UP の間（最初の goto を出したあと）に向きが 0.05 rad ずつ流れ、許容差を越える。
    # LIFT_UP は止まらず、ARRIVED で CHECK_DEPLOY へ進み、向き直して 5 点が done になる。
    w = _pw_recording()
    w.lift.goto_step_mm = 250.0                # 数周期かけて上がる
    w.enter()
    w.start()
    got = []
    assert _run_drift(w, _lifting(w), 0.5, lambda: bool(got.extend(w.done()) or got))
    assert got[0].result == "DONE"
    assert len(got[0].points) == 5 and all(v == "done" for _, v in got[0].points)
    assert w.worker.last_halt_reason != "yaw_mismatch"
    lift_at = w.lift.gotos[0][1]
    turns = [t for t in w.turns() if t.at_ms > lift_at]
    assert turns and turns[0].angle_rad < -0.05      # 複数周期ぶん流れた分を戻す
    cur = _current_queries(w, "CHECK_DEPLOY")
    assert len(cur) == 1 and cur[0][2] > turns[0].at_ms


def test_lift_up_first_goto_still_halts_on_yaw_mismatch():
    # 最初の goto の前に向きが許容差を越えていれば、今のとおり止まる。
    w = _pw_recording()
    w.enter()
    w.start()
    for _ in range(6000):
        if w.worker.last_halt_reason:
            break
        if w.worker._phase == "LIFT_UP" and not w.worker._lift_sent:
            w.th.model.yaw = core.wrap_angle(w.th.model.yaw + 0.1)
        w._tick()
    assert w.worker.last_halt_reason == "yaw_mismatch"
    assert w.lift.gotos == []


def test_lift_up_reissue_other_gate_reason_still_halts():
    # 出し直しが向き以外の理由（arm_not_stowed）で通らなければ止まる。
    w = _pw_recording()
    w.lift.goto_step_mm = 250.0
    w.enter()
    w.start()
    for _ in range(6000):
        if w.worker.last_halt_reason:
            break
        if _lifting(w)():
            w.arm.stowed = False
            w.arm.deployed = False
        w._tick()
    assert w.worker.last_halt_reason == "arm_not_stowed"


def test_lift_up_drift_without_arrival_times_out():
    # 流れたまま ARRIVED が来ずに締め切りを越えたら timeout で止まる。
    w = _pw_recording()
    w.lift.goto_never_arrives = True
    w.enter()
    w.start()
    assert _run_drift(w, _lifting(w), 0.5, lambda: bool(w.worker.last_halt_reason))
    assert w.worker.last_halt_reason == "timeout"


# ---------------------------------------------------------------------------
# 向き直しへ戻る（WP-PANEL-07）
# ---------------------------------------------------------------------------

_NO_SETTLE = core.Params(panel_turn_settle_ms=0.0)   # WP-PANEL-07 の場面（済みの直後に進む）を保つ
_FIVE_DONE = (("center", "done"), ("near_left", "done"), ("near_right", "done"),
              ("far_left", "done"), ("far_right", "done"))


def _run_jolt(w, rad_fn, before=None, max_ticks=6000):
    """周期ごとに rad_fn(w) を偽の th の揺れの量に置く（旋回の DONE の時点の値が効く）。
    結果が出るまで回し、(結果, 段の遷移の並び) を返す。"""
    seen, got = [], []
    for _ in range(max_ticks):
        w.th.model.turn_done_jolt_rad = rad_fn(w)
        if before is not None:
            before(w)
        w._tick()
        ph = w.worker._phase
        if not seen or seen[-1] != ph:
            seen.append(ph)
        got.extend(w.done())
        if got:
            break
    return got, seen


def _has_seq(seen, seq):
    return any(seen[i:i + len(seq)] == seq for i in range(len(seen)))


def _in(phase):
    return lambda w: 0.05 if w.worker._phase == phase else 0.0


def test_reaim_from_measure_after_jolt():
    # AIM の旋回の DONE の 0.1 秒後に向きが 0.05 rad 動いても、止めずに AIM へ戻って 5 点が済む。
    w = PW(params=_NO_SETTLE)    # 揺れは 1 回だけ（既定の count=1）
    w.enter()
    w.start()
    got, seen = _run_jolt(w, _in("AIM"))
    assert got == [ArmResult("P001", "DONE", "", _FIVE_DONE)]
    assert w.worker.last_halt_reason == ""
    # 中央の点の AIM は旋回なし。near_left の AIM で揺れて、MEASURE から AIM へ 1 度だけ戻った
    assert _has_seq(seen, ["MOVE", "AIM", "MEASURE", "AIM", "MEASURE"])
    assert not _has_seq(seen, ["AIM", "MEASURE", "AIM", "MEASURE", "AIM"])
    assert len(w.arm.measures) == 5
    turns = [c.angle_rad for c in w.turns()]
    assert len(turns) == 11                                          # 一通りの 10 回 + 向き直し 1 回
    assert turns[2] == pytest.approx(0.2001982615047293)            # near_left の AIM
    assert turns[3] == pytest.approx(-0.05)                          # ずれを戻す向き直し


def test_reaim_from_move_after_jolt(monkeypatch):
    # TURN_FRONT の旋回の DONE のあと向きが動いて、並進の関門が yaw_mismatch で通らなければ、
    # 止めずに MOVE から TURN_FRONT へ戻る。今の並進の関門は向きを見ないので（関門の条件は
    # 変えない）、向きを見る関門に差し替えて、worker の分岐だけを確かめる。
    real_gate = core.gate

    def gate_with_yaw(command, snapshot, params=core.Params(), ctx=None):
        if (command == core.CMD_PANEL_TRANSLATE and ctx is not None
                and abs(core.angle_diff(snapshot.th.yaw, w.worker._facing))
                > params.witness_turn_tol_rad):
            return core.GateResult(False, "yaw_mismatch")
        return real_gate(command, snapshot, params, ctx)
    monkeypatch.setattr(core, "gate", gate_with_yaw)
    w = PW(params=_NO_SETTLE)
    w.enter()
    w.start()
    # 旋回のあとに並進がある所（near_right → far_left。点 index 3 の TURN_FRONT）だけ揺らす
    got, seen = _run_jolt(
        w, lambda w: 0.05 if (w.worker._phase == "TURN_FRONT" and w.worker._idx == 3) else 0.0)
    assert got == [ArmResult("P001", "DONE", "", _FIVE_DONE)]
    assert w.worker.last_halt_reason == ""
    assert _has_seq(seen, ["MEASURE", "TURN_FRONT", "MOVE", "TURN_FRONT", "MOVE", "AIM"])
    assert len(w.translates()) == 2
    assert len(w.turns()) == 11
    assert len(w.arm.measures) == 5


def test_reaim_from_move_gives_up_after_max(monkeypatch):
    # 並進の前の向きのずれが直らない（関門が毎回 yaw_mismatch）なら、panel_reaim_max 回戻って止まる。
    real_gate = core.gate

    def gate_yaw_bad(command, snapshot, params=core.Params(), ctx=None):
        if command == core.CMD_PANEL_TRANSLATE:
            return core.GateResult(False, "yaw_mismatch")
        return real_gate(command, snapshot, params, ctx)
    monkeypatch.setattr(core, "gate", gate_yaw_bad)
    w = PW()
    w.enter()
    w.start()
    got, seen = _run_jolt(w, lambda w: 0.0)
    assert got[0].result == "HALT"
    assert w.worker.last_halt_reason == "yaw_mismatch"
    assert w.worker._reaims == 3
    assert seen.count("MOVE") == 1 + 4         # 中央の点の MOVE + near_left の MOVE 1 回と戻り 3 回


def test_reaim_gives_up_after_panel_reaim_max():
    # 毎回ずれる th では panel_reaim_max 回戻ったあと yaw_mismatch で止まる。
    w = PW(params=_NO_SETTLE)
    w.th.model.turn_done_jolt_count = 0      # 毎回
    w.enter()
    w.start()
    got, seen = _run_jolt(w, _in("AIM"))
    assert got and got[0].result == "HALT" and got[0].reason == "arm_stuck"
    assert w.worker.last_halt_reason == "yaw_mismatch"
    assert w.worker._phase == "IDLE"
    assert seen.count("AIM") == 1 + 4         # 中央の点の AIM（旋回なし）+ near_left の AIM 1 回と向き直し 3 回
    assert len(w.turns()) == 2 + 4            # TURN_OUT・TURN_FRONT の後、AIM の旋回 4 回
    assert len(w.arm.measures) == 1           # 中央の点だけ測った（near_left は測っていない）


def test_reaim_max_zero_halts_at_once():
    w = PW(params=core.Params(panel_reaim_max=0, panel_turn_settle_ms=0.0))
    w.enter()
    w.start()
    got, seen = _run_jolt(w, _in("AIM"))
    assert got[0].result == "HALT"
    assert w.worker.last_halt_reason == "yaw_mismatch"
    assert seen.count("AIM") == 1 + 1
    assert len(w.turns()) == 3


def test_reaim_count_resets_per_point():
    # 4 点（near_left 〜 far_right）が 1 回ずつ揺れる。戻りの合計は 4 回で panel_reaim_max(3) を
    # 越えるが、数は点ごとに 0 へ戻るので止まらない。
    w = PW(params=_NO_SETTLE)
    w.th.model.turn_done_jolt_count = 0
    w.enter()
    w.start()
    jolted = set()

    def rad(w):
        k = w.worker._idx
        if w.th.model._jolt_due is not None:
            jolted.add(k)
        return 0.05 if (w.worker._phase == "AIM" and k not in jolted) else 0.0
    got, seen = _run_jolt(w, rad)
    assert got == [ArmResult("P001", "DONE", "", _FIVE_DONE)]
    assert w.worker.last_halt_reason == ""
    assert jolted == {1, 2, 3, 4}
    assert seen.count("AIM") == 1 + 4 * 2   # 中央 + 4 点それぞれ 初回と向き直し 1 回


def test_reaim_other_gate_reason_still_halts():
    # measure の関門が yaw_mismatch 以外の理由（腕が起きていない）で通らなければ、向き直さず止まる。
    # 向きもずれているが、関門で先に当たるのは arm_not_deployed。
    w = PW(params=_NO_SETTLE)
    w.th.model.turn_done_jolt_count = 0
    w.enter()
    w.start()

    def before(w):
        if w.worker._phase == "MEASURE" and w.worker._idx == 1 and not w.worker._measure_sent:
            w.arm.deployed = False
    got, seen = _run_jolt(w, _in("AIM"), before=before)
    assert got[0].result == "HALT"
    assert w.worker.last_halt_reason == "arm_not_deployed"
    assert w.worker._reaims == 0
    assert seen.count("AIM") == 1 + 1


# ---------------------------------------------------------------------------
# 旋回の済みのあとの落ち着き待ち（WP-PANEL-09）
# ---------------------------------------------------------------------------

def test_settle_catches_jolt_without_reaim():
    # 旋回の DONE の 0.1 秒後に向きが 0.05 rad ずれても、AIM の待つ間に見て残りを回す。
    # MEASURE の関門で AIM へ戻ること（WP-PANEL-07）は 0 回のまま 5 点が済む。
    w = PW()    # 揺れは 1 回だけ
    w.enter()
    w.start()
    reaims = []

    def rad(w):
        reaims.append(w.worker._reaims)
        return 0.05 if w.worker._phase == "AIM" else 0.0
    got, seen = _run_jolt(w, rad)
    assert got == [ArmResult("P001", "DONE", "", _FIVE_DONE)]
    assert w.worker.last_halt_reason == ""
    assert max(reaims) == 0
    assert not _has_seq(seen, ["AIM", "MEASURE", "AIM"])
    turns = [c.angle_rad for c in w.turns()]
    assert len(turns) == 11                      # 一通りの 10 回 + 待つ間に見た残りの 1 回
    assert turns[3] == pytest.approx(-0.05)


def test_settle_waits_exactly_settle_ms_before_next_phase():
    # DONE を受けた周期から panel_turn_settle_ms 経つまで AIM に留まり、経ったら進む。
    w = PW()
    w.enter()
    w.start()
    t_done = None
    t_left = None
    for _ in range(600):
        w._tick()
        wk = w.worker
        if wk._phase == "AIM" and wk._idx == 1:
            if wk._act_done and t_done is None:
                t_done = w.now
        elif t_done is not None and t_left is None:
            t_left = w.now
            break
    assert t_done is not None and t_left is not None
    assert t_left - t_done == pytest.approx(500.0)
    assert w.worker._phase == "MEASURE"


def test_settle_setting_is_used():
    w = PW(params=core.Params(panel_turn_settle_ms=1200.0))
    w.enter()
    w.start()
    t_done = t_left = None
    for _ in range(600):
        w._tick()
        wk = w.worker
        if wk._phase == "AIM" and wk._idx == 1:
            if wk._act_done and t_done is None:
                t_done = w.now
        elif t_done is not None and t_left is None:
            t_left = w.now
            break
    assert t_left - t_done == pytest.approx(1200.0)


def test_no_settle_wait_when_already_aligned():
    # 呼んだ時点で向きが許容差の内（中央の点の AIM。旋回を出さない）なら待たずに次の段へ。
    w = PW(params=core.Params(panel_turn_settle_ms=5000.0))
    w.enter()
    w.start()
    ticks_in_aim0 = 0
    turns_at_aim0 = None
    for _ in range(600):
        w._tick()
        wk = w.worker
        if wk._phase == "AIM" and wk._idx == 0:
            ticks_in_aim0 += 1
            turns_at_aim0 = len(w.turns())
        if wk._phase == "MEASURE":
            break
    assert wk._phase == "MEASURE" and wk._idx == 0
    assert ticks_in_aim0 == 1
    assert turns_at_aim0 == 2 and len(w.turns()) == 2     # TURN_OUT・TURN_FRONT のみ。AIM では旋回を出さない


def test_settle_jolt_every_time_halts_turn_not_aligned():
    # 毎回ずれる th では panel_turn_retry_max 回の残りのあと turn_not_aligned で止まる（WP-PANEL-11）。
    assert core.Params().panel_turn_retry_max == 5
    for n in (None, 2, 7):
        params = core.Params() if n is None else core.Params(panel_turn_retry_max=n)
        w = PW(params=params)
        w.th.model.turn_done_jolt_count = 0
        w.enter()
        w.start()
        got, seen = _run_jolt(w, _in("AIM"))
        assert got and got[0].result == "HALT" and got[0].reason == "arm_stuck"
        assert w.worker.last_halt_reason == "turn_not_aligned"
        assert len(w.turns()) == 2 + 1 + (5 if n is None else n)
        assert len(w.arm.measures) == 1


def test_turn_jolt_four_times_then_calm_still_done():
    # ずれが 4 回続いて止む場面は、witness_turn_retry_max=2 のままでも止まらず 5 点が済む
    # （盤は panel_turn_retry_max を使う）。
    p = core.Params(witness_turn_retry_max=2)
    w = PW(params=p)
    w.th.model.turn_done_jolt_count = 4
    w.enter()
    w.start()
    got, seen = _run_jolt(w, _in("AIM"))
    assert got == [ArmResult("P001", "DONE", "", _FIVE_DONE)]
    assert w.worker.last_halt_reason == ""
    assert len(w.turns()) == 10 + 4          # 一通りの 10 回 + 残りを回した 4 回（2 回を越えた）
    assert len(w.arm.measures) == 5


# ---------------------------------------------------------------------------
# LIFT_UP の CEILING_STALE（天井の距離計の一時の読み失敗）は待って出し直す（WP-PANEL-10）
# ---------------------------------------------------------------------------

def _stale_pw(stale_count, recover_ms=300.0, params=None):
    w = PW(params=params or _NO_SETTLE)
    w.lift.stale_goto_count = stale_count
    w.lift.ceiling_recover_ms = recover_ms
    w.enter()
    w.start()
    return w


def test_lift_up_waits_for_ceiling_then_reissues_goto():
    w = _stale_pw(1, recover_ms=700.0)
    got = w.wait_done()
    assert got == [ArmResult("P001", "DONE", "", _FIVE_DONE)]
    assert w.worker.last_halt_reason == ""
    raise_mm = w.worker._raise_mm
    ups = [g for g in w.lift.gotos if g[0] == raise_mm]
    # 1 回目は CEILING_STALE で終わり、天井が ok に戻る（700 ms 後）まで出し直さない
    assert len(ups) >= 2
    assert ups[1][1] - ups[0][1] >= 700.0 - 1e-9


def test_lift_up_stale_reissue_limited_to_retry_max():
    w = _stale_pw(1000)
    got = w.wait_done()
    assert got and got[0].result == "HALT"
    assert w.worker.last_halt_reason == "lift_not_arrived"
    n = core.Params().panel_lift_stale_retry_max
    assert len(w.lift.gotos) == 1 + n


def test_lift_up_stale_retry_max_param_is_used():
    w = _stale_pw(1000, params=core.Params(panel_turn_settle_ms=0.0, panel_lift_stale_retry_max=0))
    w.wait_done()
    assert w.worker.last_halt_reason == "lift_not_arrived"
    assert len(w.lift.gotos) == 1


def test_lift_up_other_reason_halts_immediately():
    w = PW(params=_NO_SETTLE)
    w.lift.goto_refuse = True
    w.lift.goto_refuse_reason = "MAX_RUN"
    w.enter()
    w.start()
    got = w.wait_done()
    assert got and got[0].result == "HALT"
    assert w.worker.last_halt_reason == "lift_not_arrived"
    assert len(w.lift.gotos) == 1


def test_lift_up_stale_wait_still_bound_by_deadline():
    # 天井がいつまでも ok に戻らない間は出し直さず待ち、段の締め切りで止まる
    w = _stale_pw(1, recover_ms=1e12)
    got = w.wait_done(max_ticks=20000)
    assert got and got[0].result == "HALT"
    assert w.worker.last_halt_reason == "timeout"
    assert len(w.lift.gotos) == 1


class _UnknownCeilingLift(FakeLift):
    """天井の ok が分からない（None）昇降部。"""

    def ceiling_ok(self):
        return None


def test_lift_up_stale_with_unknown_ceiling_halts_without_reissue():
    w = PW(params=_NO_SETTLE)
    w.lift = _UnknownCeilingLift(height_mm=0.0)
    w.worker._lift = w.lift
    w.lift.stale_goto_count = 1000
    w.enter()
    w.start()
    got = w.wait_done()
    assert got and got[0].result == "HALT"
    assert w.worker.last_halt_reason == "lift_not_arrived"
    assert len(w.lift.gotos) == 1


# ---------------------------------------------------------------------------
# 腕の範囲の問い合わせの出し直し（WP-PANEL-12）
# ---------------------------------------------------------------------------

def test_fake_th_reject_adjust_actually_rejects():
    # 偽の th の「ADJUST で断る」選び自体を縛る（選びを無効にするとこの試験が落ちる）
    t = FakeTh(ThModel())
    t.advance(100.0)
    assert t.model.human_enter_at_panel()
    t.model.state = "ADJUST"
    t.clearance_reject_adjust = True
    t.check_clearance("q-rejected", ("CURRENT",), (0.0, 2.0, -0.275, 0.275))
    assert t.poll_clearances() == []
    t.clearance_reject_adjust = False
    t.check_clearance("q-answered", ("CURRENT",), (0.0, 2.0, -0.275, 0.275))
    out = t.poll_clearances()
    assert [(r.request_id, r.side, r.result) for r in out] == [("q-answered", "CURRENT", "CLEAR")]


def test_clearance_not_asked_while_adjust_status_lag():
    # WP-PANEL-12 (1): 旋回の DONE のあと状態の配信が ADJUST のまま残るあいだは問い合わせを出さない。
    # 途中で th が断る選びも入れ、受けた問い合わせがすべて WORKING のときだったことを縛る。
    w = PW(y=0.2, turn_time_ms=100.0, status_lag_ms=1000.0)
    w.th.clearance_reject_adjust = True
    w.enter()
    w.start()
    got, lag_ticks, asked_during_lag = [], 0, 0
    for _ in range(6000):
        before = len(w.th.clearance_queries)
        w._tick()
        got.extend(w.done())
        if got:
            break
        if w.worker._act_done and w.th.model.state == "ADJUST":
            lag_ticks += 1
            asked_during_lag += len(w.th.clearance_queries) - before
    assert got == [ArmResult("P001", "DONE", "", _FIVE_DONE)]
    assert lag_ticks > 0                 # 本当に ADJUST の遅れの窓を踏んだ
    assert asked_during_lag == 0         # そのあいだ問い合わせを出していない
    assert len(w.th.clearance_queries) == 3   # CLEAR_SIDE・CHECK_DEPLOY・CHECK_STOW が各 1 回
    assert all(st == "WORKING" for _, st in w.th.clearance_query_states)


def test_clearance_reask_not_sent_while_adjust():
    # WP-PANEL-12 (1) の続き: 1 回目を出したあと答えが落ち、出し直しの時刻に th の配信が
    # ADJUST になっているとき、出し直しも ADJUST の間は出さない（設計 §2.2 の「出さない」は
    # 出し直しも含む）。答えを落とす選びと ADJUST で断る選びを入れ、出し直しの時刻が
    # ADJUST の窓のあとであること（th が受けた問い合わせの状態がすべて ADJUST でない）こと
    # と、窓のあとに出し直して一通りが DONE になることを縛る。
    w = PW(params=core.Params(panel_clear_retry_ms=1000.0), status_lag_ms=2500.0)
    w.th.clearance_drop_count = 1
    w.th.clearance_reject_adjust = True
    w.enter()
    w.start()
    assert w.run(lambda: len(w.th.clearance_queries) >= 1)
    first_at = w.th.clearance_queries[0][3]
    # 配信の遅れを仕込む: 出し直しの時刻（first_at + panel_clear_retry_ms）より長く ADJUST が残る
    w.th.model._enter_adjust_lag()
    adjust_until = w.th.model._adjust_until
    assert adjust_until is not None and adjust_until > first_at + 1000.0
    got = w.wait_done()
    assert got == [ArmResult("P001", "DONE", "", _FIVE_DONE)]
    # 出し直しは ADJUST の窓のあとに 1 回だけ（窓のあいだに何度も出していない）
    assert len(w.th.clearance_queries) == 4   # CLEAR_SIDE（1 回目＋出し直し）＋ CHECK_DEPLOY ＋ CHECK_STOW
    assert w.th.clearance_queries[1][3] >= adjust_until
    assert all(st == "WORKING" for _, st in w.th.clearance_query_states)


def test_clearance_reasked_with_new_id_after_retry_interval():
    # WP-PANEL-12 (2): 答えを 1 回落とす偽の th で、panel_clear_retry_ms を越えたあと新しい id で出し直す
    assert core.Params().panel_clear_retry_ms == 3000.0
    w = PW(params=core.Params(panel_clear_retry_ms=1000.0))
    w.th.clearance_drop_count = 1
    w.enter()
    w.start()
    got = w.wait_done()
    assert got == [ArmResult("P001", "DONE", "", _FIVE_DONE)]
    lr = [q for q in w.th.clearance_queries if tuple(q[1]) == ("LEFT", "RIGHT")]
    assert len(lr) == 2
    assert lr[0][0] != lr[1][0]                  # 出し直しは新しい id
    assert lr[1][3] - lr[0][3] >= 1000.0         # 早すぎる出し直しをしない
    # どの問い合わせも、前の同じ側への問い合わせから panel_clear_retry_ms より短く出し直していない
    by_sides = {}
    for rid, sides, _region, at in w.th.clearance_queries:
        key = tuple(sides)
        if key in by_sides:
            assert at - by_sides[key] >= 1000.0
        by_sides[key] = at


def test_clearance_dropped_forever_halts_at_deadline():
    # WP-PANEL-12 (3): 答えを落とし続ける偽の th では、今のとおり段の締め切りで止まる
    p = core.Params(panel_clear_retry_ms=1000.0, witness_arm_move_timeout_ms=5000.0)
    w = PW(params=p)
    w.th.clearance_drop_count = 10 ** 9
    w.enter()
    w.start()
    got = w.wait_done()
    assert got and got[0].result == "HALT" and got[0].reason == "arm_stuck"
    assert w.worker.last_halt_reason == "timeout"
    assert len(w.th.clearance_queries) >= 2      # 締め切りのあいだ出し直しはしていた


def test_clearance_late_old_answer_not_used():
    # WP-PANEL-12 (4): 古い id の BLOCKED の答えが遅れて届いても、新しい id の CLEAR で判定する。
    # CHECK_DEPLOY の問い合わせ（2 回目）だけ BLOCKED で 1200 ms 遅らせ、出し直し（1000 ms 後）の
    # CLEAR の答えで DEPLOY へ進んだあとに届かせる。古い答えを使うと DEPLOY の関門で止まる。
    w = PW(params=core.Params(panel_clear_retry_ms=1000.0))
    w.th.clearance_script = [None, {"results": {"CURRENT": "BLOCKED"}, "delay_ms": 1200.0}]
    w.enter()
    w.start()
    got = w.wait_done()
    assert got == [ArmResult("P001", "DONE", "", _FIVE_DONE)]
    current = [q for q in w.th.clearance_queries if tuple(q[1]) == ("CURRENT",)]
    assert len(current) >= 3                     # CHECK_DEPLOY（遅れた分含む）＋ CHECK_STOW
    assert current[0][0] != current[1][0]


@pytest.mark.parametrize("dropped_idx", [1, 2])
def test_clearance_retry_at_check_deploy_and_stow(dropped_idx):
    # WP-PANEL-12 (5): CHECK_DEPLOY（台本 idx=1）・CHECK_STOW（idx=2）でも出し直しが効く
    w = PW(params=core.Params(panel_clear_retry_ms=1000.0))
    script = [None, None, None]
    script[dropped_idx] = {"drop": True}
    w.th.clearance_script = script
    w.enter()
    w.start()
    got = w.wait_done()
    assert got == [ArmResult("P001", "DONE", "", _FIVE_DONE)]
    assert len(w.th.clearance_queries) == 4      # 落とした段だけ 2 回出している
