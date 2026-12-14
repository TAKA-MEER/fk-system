"""自律測定の盤前の作業（5 点測定）の状態機械 PanelWorker（DetailedDesign-panel.md §2。ROS なし）。

AT_PANEL に渡された盤前の作業。ArmPort を実装する（Runner から見ると NoMechanism の代わり）。
th・昇降機・腕の制御器の口を受け、Snapshot を core の純関数（関門）に渡して、返った判断だけを
口へ流す（WitnessRunner と同じ作り）。送るものはすべて関門を通す。
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from fk_auto import core
from fk_auto.ports import ArmCtlPort, ArmPort, ArmResult, LiftPort, NoMechanism, ThPort

_TURN_PHASES = ("TURN_OUT", "TURN_FRONT", "AIM", "TURN_STOW")
_TOL = math.pi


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
    return _base36(int.from_bytes(os.urandom(8), "big") % (36 ** 6))


@dataclass
class _Point:
    name: str
    s: float
    t: float
    s_r: float
    rel_yaw: float
    result: str = ""


class PanelWorker(ArmPort):
    """盤前の作業の状態機械。作るときに th・昇降機・腕の制御器の口と、盤の ID → 盤の引き方
    （関数）を受ける。step(now_ms) を Runner と同じ周期で回す。"""

    def __init__(self, th: Optional[ThPort], lift: Optional[LiftPort],
                 arm: Optional[ArmCtlPort], panel_lookup: Callable[[str], Optional[core.Panel]],
                 params: Optional[core.Params] = None,
                 command_id_prefix: Optional[str] = None):
        self.p = params or core.Params()
        self._cmd_prefix = command_id_prefix if command_id_prefix is not None else _default_prefix()
        self._th, self._lift, self._arm = th, lift, arm
        self._lookup = panel_lookup
        self._now = 0.0
        self._snap = core.Snapshot(now_ms=0.0)
        self._cmd_seq = 0
        self._phase = "IDLE"
        self._phase_since = 0.0
        self._panel_id = ""
        self._panel: Optional[core.Panel] = None
        self._visit_side = "front"
        self._n_yaw = 0.0
        self._points: List[_Point] = []
        self._idx = 0
        self._points_out: List[Tuple[str, str]] = []
        self._raise_mm: Optional[float] = None
        self._side = ""
        self._side_yaw: Optional[float] = None
        self._stow_side_yaw: Optional[float] = None
        self._stow_retried = False
        self._sent: Dict[str, str] = {}
        # 旋回・並進
        self._act_kind: Optional[str] = None
        self._act_id: Optional[str] = None
        self._act_done = False
        self._act_cancelled = False
        self._act_rejected = ""
        self._turn_retries = 0
        self._settle_since: Optional[float] = None   # 旋回の済みのあと向きが許容差の内に入った時刻
        self._tr_sends = 0
        self._tr_retries = 0
        self._align_iters = 0
        self._align_backward = False   # ALIGN で後ろの目標へ後ろ向きに進むか（WP-PANEL-16）
        self._align_target_yaw: Optional[float] = None  # 旋回を出す前に一度だけ決めた向き
        # 範囲の問い合わせ
        self._clear_id = ""
        self._clear_sent_ms = 0.0
        self._clear_results: Dict[str, str] = {}
        self._clear_asked = False
        self._clear_sides: Tuple[str, ...] = ()   # 今の問い合わせで聞いた側（出し直しの「揃った」判定用）
        # 昇降機・腕・測定
        self._lift_sent = False
        self._lift_stale_retries = 0   # 今の盤で CEILING_STALE のあと LIFT_UP を出し直した回数
        self._arm_sent = False
        self._measure_sent = False
        self._meas_id_seq = 0
        self._current_meas_id: Optional[int] = None
        self._cover_total = 0.0
        self._reaims = 0   # 今の点で向き直しへ戻った回数（panel_reaim_max まで）
        self._results: List[ArmResult] = []
        # 一時停止・中止（§2.3）
        self._paused = False
        self._paused_emitted = False
        self._resume_lift_pending = False
        # 点ごとの上げ直し（§3。TURN_FRONT の頭）
        self._point_raise_pending = False
        self._point_raise_done = False   # 今の点で上げ直しを出し終えた（1 回だけ）
        self._cancel_pending = False
        # 止まった理由を外から読める（ArmResult の reason は arm_stuck のまま）
        self._halt_reason = ""
        self.last_halt_reason = ""
        self.halt_seq = 0
        # 背面側の center の要否（§2.4）。Runner が配置図を作り直したら捨てるのが本当だが、
        # 盤の ID は auto_runner の起動中使い回さないので残しても混ざらない。
        self._center_measured: Dict[str, bool] = {}

    # ------------------------------------------------------------------ ArmPort

    def stand_pose(self, panel: core.Panel) -> core.Pose:
        return core.stand_pose(panel, self.p.stand_distance_min_m, self.p.stand_margin_m)

    def back_stand_pose(self, panel: core.Panel) -> core.Pose:
        return core.back_stand_pose(panel, self.p.panel_depth_max_m,
                                    self.p.stand_distance_min_m, self.p.stand_margin_m)

    def needs_back(self, panel: core.Panel) -> bool:
        return core.needs_back(panel, self.p.arm_reach_m, self.p.front_approach_min_m,
                               self.p.corner_inset_m)

    def arm_stowed(self) -> Optional[bool]:
        arm = self._arm.status() if self._arm is not None else None
        return arm.stowed if arm is not None else None

    def start_work(self, panel_id: str, side: str = "front", depth_known: bool = True) -> bool:
        self._snap = self._read(self._now)
        s = self._snap
        panel = self._lookup(panel_id)
        if panel is None:
            return False
        if s.arm is None or s.arm.stowed is not True or s.arm.state in ("FAULT", "ESTOP"):
            return False
        if s.lift is None or s.lift.height_mm is None:
            return False
        self._panel_id, self._panel = panel_id, panel
        self._halt_reason = ""
        self.last_halt_reason = ""
        self._visit_side = side or "front"
        depth_known = panel.depth_measured if depth_known is None else depth_known
        if not depth_known:
            panel = core.Panel(panel.panel_id, panel.x, panel.y, panel.front_yaw,
                               panel.front_half_m, panel.front_length_m, False, panel.lugs,
                               panel.top_height_m)
            self._panel = panel
        self._n_yaw = panel.front_yaw if self._visit_side == "front" else core.wrap_angle(
            panel.front_yaw + math.pi)
        self._raise_mm = core.panel_raise_mm(panel, self.p)
        if self._raise_mm > self.p.witness_raise_height_max_mm:
            self._queue_result("SKIPPED", "arm_space_blocked")
            return True
        nb = core.needs_back(panel, self.p.arm_reach_m, self.p.front_approach_min_m,
                             self.p.corner_inset_m)
        cm = self._center_measured.get(panel_id, False)
        raw = core.panel_points(panel, self._visit_side, nb, cm, self.p)
        self._points = []
        for name, ps, pt in raw:
            st = core.point_stand(ps, pt, self.p.arm_reach_m, self.p.front_approach_min_m)
            if st is None:
                self._points.append(_Point(name, ps, pt, 0.0, 0.0, "unreachable"))
            else:
                self._points.append(_Point(name, ps, pt, st[0], st[1]))
        self._points_out = [(pt.name, pt.result) for pt in self._points if pt.result]
        self._idx = 0
        self._side = ""
        self._side_yaw = None
        self._stow_side_yaw = None
        self._stow_retried = False
        self._cover_total = 0.0
        self._reaims = 0
        self._lift_stale_retries = 0
        self._cancel_pending = False
        self._paused = False
        self._paused_emitted = False
        self._resume_lift_pending = False
        self._point_raise_pending = False
        self._point_raise_done = False
        self._skip_unreachable()
        self._enter("ALIGN")
        return True

    def cancel_work(self) -> None:
        if self._phase != "IDLE":
            self._cancel_pending = True

    def set_paused(self, paused: bool) -> None:
        self._paused = bool(paused)
        if paused:
            self._paused_emitted = False
        else:
            if self._phase == "IDLE":
                return
            self._resume_lift_pending = (self._phase == "MEASURE")
            cur = self._phase
            if cur == "MEASURE":
                self._measure_sent = False
            self._enter(cur)

    def poll_results(self) -> List[ArmResult]:
        out, self._results = self._results, []
        return out

    # ------------------------------------------------------------------ 座標

    @property
    def _facing(self) -> float:
        return core.wrap_angle(self._n_yaw + math.pi)

    def _pn(self) -> Tuple[float, float]:
        pn = self._panel
        n = (math.cos(self._n_yaw), math.sin(self._n_yaw))
        if self._visit_side == "front":
            off = pn.front_half_m
        else:
            d = core._depth_m(pn) if pn.depth_measured else self.p.panel_depth_max_m
            off = d - pn.front_half_m
        return (pn.x + off * n[0], pn.y + off * n[1])

    def _st(self) -> Tuple[float, float]:
        th = self._snap.th
        px, py = self._pn()
        n = (math.cos(self._n_yaw), math.sin(self._n_yaw))
        w = (-n[1], n[0])
        dx, dy = th.x - px, th.y - py
        return (dx * n[0] + dy * n[1], dx * w[0] + dy * w[1])

    def _point_xy(self, s: float, t: float) -> Tuple[float, float]:
        px, py = self._pn()
        n = (math.cos(self._n_yaw), math.sin(self._n_yaw))
        w = (-n[1], n[0])
        return (px + s * n[0] + t * w[0], py + s * n[1] + t * w[1])

    def _side_yaw_for(self, choice: str) -> float:
        off = math.pi / 2.0 if choice == "LEFT" else -math.pi / 2.0
        return core.wrap_angle(self._facing + off)

    def _cur_point(self) -> Optional[_Point]:
        return self._points[self._idx] if self._idx < len(self._points) else None

    def _target_yaw(self) -> Optional[float]:
        pt = self._cur_point()
        if pt is None:
            return None
        return core.wrap_angle(self._n_yaw + pt.rel_yaw)

    def _record_point(self, result: str) -> None:
        pt = self._cur_point()
        if pt is None or pt.result:
            return
        pt.result = result
        if self._visit_side == "front" and pt.name == "center":
            self._center_measured[self._panel_id] = True

    def _skip_unreachable(self) -> None:
        while self._idx < len(self._points) and self._points[self._idx].result:
            self._idx += 1

    def _next_point(self) -> bool:
        self._idx += 1
        self._cover_total = 0.0
        self._reaims = 0
        self._point_raise_pending = False
        self._point_raise_done = False   # 次の点の TURN_FRONT では上げ直しを 1 回してよい
        self._skip_unreachable()
        if self._idx >= len(self._points):
            return False
        return True

    def _points_now(self) -> Tuple[Tuple[str, str], ...]:
        out = []
        for pt in self._points:
            if pt.result:
                out.append((pt.name, pt.result))
        return tuple(out)

    # ------------------------------------------------------------------ 読む

    def _read(self, now_ms: float) -> core.Snapshot:
        return core.Snapshot(now_ms=now_ms,
                             th=self._th.status() if self._th else None,
                             lift=self._lift.status() if self._lift else None,
                             arm=self._arm.status() if self._arm is not None else None)

    def _drain(self) -> None:
        if self._th is not None:
            for r in self._th.poll_replies():
                purpose = self._sent.get(r.command_id)
                if not r.accepted:
                    if purpose in ("turn", "translate") and r.command_id == self._act_id:
                        self._act_rejected = r.reject_reason or "rejected"
            for r in self._th.poll_results():
                purpose = self._sent.get(r.command_id)
                if purpose in ("turn", "translate") and r.command_id == self._act_id:
                    if r.result == "DONE":
                        self._act_done = True
                    elif r.result == "CANCELLED":
                        self._act_cancelled = True
            for r in self._th.poll_clearances():
                if r.request_id == self._clear_id:
                    self._clear_results[r.side] = r.result

    def _make_ctx(self) -> core.PanelCtx:
        snap_moving = bool(self._snap.lift is not None and self._snap.lift.moving)
        own_moving = bool(self._lift_sent and self._lift is not None
                          and self._lift.goto_status() is None)
        age = (self._now - self._clear_sent_ms) if self._clear_asked else None
        clear_result = None
        if self._phase in ("CHECK_DEPLOY", "CHECK_STOW", "DEPLOY", "STOW"):
            clear_result = self._clear_results.get("CURRENT")
        side_yaw = self._side_yaw
        if self._phase in ("TURN_STOW", "CHECK_STOW", "STOW") and self._stow_side_yaw is not None:
            side_yaw = self._stow_side_yaw
        return core.PanelCtx(raise_mm=self._raise_mm, side_yaw=side_yaw,
                             target_yaw=self._target_yaw(),
                             clearance_result=clear_result, clearance_age_ms=age,
                             lift_moving=snap_moving or own_moving)

    def _th_adjust_lag(self) -> bool:
        """関門が通らなかった理由が、th の結果と状態の配信のずれ（WP-PANEL-04）か。

        th は旋回・並進の DONE を返したあと、状態の配信が ADJUST から WAIT
        （WORKING）へ変わるまで少し遅れる。そのあいだは関門が th_not_at_panel で
        通らない。止まらずに待つ（出さずに次の周期でもう一度。段の締め切りは効く）。
        PAUSE・ESTOP・IDLE などそれ以外の理由では止まる。判定は関門の理由キーと
        th の state で行い、関門の通す条件自体は変えない。
        """
        th = self._snap.th
        return (self._gate_reason == "th_not_at_panel"
                and th is not None and th.state == "ADJUST")

    def _emit(self, command: str, **kw) -> bool:
        g = core.gate(command, self._snap, self.p, self._make_ctx())
        if not g.allowed:
            self._gate_reason = g.reason or ""
            return False
        self._gate_reason = ""
        if command == core.CMD_PANEL_TURN:
            if self._th is None:
                return False
            self._cmd_seq += 1
            cid = f"{self._cmd_prefix}-p{self._cmd_seq}"
            self._sent[cid] = "turn"
            self._act_kind, self._act_id, self._act_done, self._act_cancelled, self._act_rejected = \
                "turn", cid, False, False, ""
            self._th.send(cid, "meas.turn", "", 0.0, 0.0, 0.0, kw["angle_rad"])
            if self._phase == "ALIGN":
                self._phase_since = self._now   # ALIGN の締め切りは動きごとに数え直す（WP-PANEL-16）
            return True
        if command == core.CMD_PANEL_TRANSLATE:
            if self._th is None:
                return False
            self._cmd_seq += 1
            cid = f"{self._cmd_prefix}-p{self._cmd_seq}"
            self._sent[cid] = "translate"
            self._act_kind, self._act_id, self._act_done, self._act_cancelled, self._act_rejected = \
                "translate", cid, False, False, ""
            self._th.send(cid, "meas.translate", "", 0.0, 0.0, 0.0, 0.0, kw["side"],
                          kw["distance_m"])
            if self._phase == "ALIGN":
                self._phase_since = self._now   # ALIGN の締め切りは動きごとに数え直す（WP-PANEL-16）
            return True
        if command in (core.CMD_PANEL_LIFT_UP, core.CMD_PANEL_LIFT_RESUME):
            if self._lift is None:
                return False
            # 昇降機の口の goto の決まり（§2.2）: その意図の最初の 1 回だけ new=True。
            # _lift_sent が False の間が最初の 1 回（段に入ると False に戻る）。
            self._lift.goto(kw["target_mm"], new=not self._lift_sent)
            self._lift_sent = True
            return True
        if command in (core.CMD_PANEL_DEPLOY, core.CMD_PANEL_STOW):
            if self._arm is None:
                return False
            self._arm.goto(kw["pos"])
            self._arm_sent = True
            return True
        if command == core.CMD_PANEL_MEASURE:
            if self._arm is None:
                return False
            self._meas_id_seq += 1
            self._current_meas_id = self._meas_id_seq
            self._arm.measure(self.p.witness_range_target_mm, self.p.witness_lower_max_mm,
                              self._current_meas_id)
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
        if command == "meas.stop":
            if self._th is None:
                return False
            self._cmd_seq += 1
            cid = f"{self._cmd_prefix}-p{self._cmd_seq}"
            self._sent[cid] = "stop"
            self._th.send(cid, "meas.stop")
            return True
        return False

    # ------------------------------------------------------------------ 段の遷移

    def _enter(self, phase: str) -> None:
        self._phase = phase
        self._phase_since = self._now
        if phase in _TURN_PHASES or phase in ("MOVE", "ALIGN", "COVER_BACK"):
            self._act_kind, self._act_id, self._act_done, self._act_cancelled, self._act_rejected = \
                None, None, False, False, ""
            self._turn_retries = 0
            self._settle_since = None
            self._tr_sends = 0
            self._tr_retries = 0
            self._align_iters = 0
            self._align_backward = False
            self._align_target_yaw = None
        self._lift_sent = False
        self._arm_sent = False
        if phase in ("CLEAR_SIDE", "CHECK_DEPLOY", "CHECK_STOW"):
            self._clear_asked = False
            self._clear_results = {}
            self._clear_sides = ()
        if phase != "MEASURE":
            self._measure_sent = False
        if phase == "MEASURE":
            self._current_meas_id = None

    def _queue_result(self, result: str, reason: str = "", detail: str = "") -> None:
        self._results.append(ArmResult(self._panel_id, result, reason, self._points_now(), detail))
        self._phase = "IDLE"
        self._panel, self._panel_id = None, ""
        self._points, self._points_out = [], []
        self._idx = 0
        self._side, self._side_yaw = "", None
        self._stow_side_yaw = None
        self._cancel_pending = False
        self._resume_lift_pending = False
        self._point_raise_pending = False
        self._point_raise_done = False

    def _finish(self, result: str, reason: str = "", detail: str = "") -> None:
        self._queue_result(result, reason, detail)

    def _halt(self, reason: str) -> None:
        if self._phase == "IDLE":
            return
        s = self._snap
        self._emit(core.CMD_LIFT_STOP)
        self._emit(core.CMD_ARM_STOP)
        if s.th is not None and s.th.state == "ADJUST":
            self._emit("meas.stop")
        self._halt_reason = reason
        self.last_halt_reason = reason
        self.halt_seq += 1
        self._queue_result("HALT", "arm_stuck")

    def _deadline_ms(self) -> Optional[float]:
        p = self.p
        if self._phase in _TURN_PHASES or self._phase in ("ALIGN", "MOVE", "COVER_BACK"):
            return p.witness_turn_timeout_ms
        if self._phase == "LIFT_UP":
            return p.witness_lift_timeout_ms
        if self._phase in ("DEPLOY", "STOW", "CHECK_DEPLOY", "CHECK_STOW", "CLEAR_SIDE"):
            return p.witness_arm_move_timeout_ms
        if self._phase == "MEASURE":
            return p.witness_measure_timeout_ms
        return None

    def _ask_clearance(self, sides: Sequence[str]) -> None:
        # th の状態の配信が ADJUST のあいだは出さない（WP-PANEL-12。DetailedDesign-panel.md §2.2）。
        # th は ADJUST の間の問い合わせを state_not_accepting で断るので、出さずに次の周期でもう一度
        # （段の締め切りは step の先頭で効く）。
        th = self._snap.th
        if th is not None and th.state == "ADJUST":
            return
        if self._clear_asked:
            if all(s in self._clear_results for s in self._clear_sides):
                return
            if self._now - self._clear_sent_ms < self.p.panel_clear_retry_ms:
                return
            # 答えが揃わなかったので新しい id で出し直す。前の答え（部分的に届いたもの含む）は捨てる
            # （_drain は今の id の答えだけを見るので、古い id の遅れた答えは使われない）。
            self._clear_results = {}
        self._cmd_seq += 1
        self._clear_id = f"{self._cmd_prefix}-clr{self._cmd_seq}"
        self._clear_sent_ms = self._now
        self._clear_sides = tuple(sides)
        self._clear_asked = True
        if self._th is not None:
            self._th.check_clearance(self._clear_id, tuple(sides), self.p.witness_arm_region)

    # ------------------------------------------------------------------ 旋回・並進

    def _turn_logic(self, s, target: float) -> str:
        """向きを合わせる。「done」／「wait」／「halt:<reason>」。"""
        tol = self.p.witness_turn_tol_rad
        if self._act_kind != "turn":
            angle = core.angle_diff(target, s.th.yaw)
            if abs(angle) <= tol:
                return "done"
            if not self._emit(core.CMD_PANEL_TURN, angle_rad=angle):
                if self._th_adjust_lag():
                    return "wait"   # th の状態の配信がまだ ADJUST（WP-PANEL-04）
                return "halt:" + (self._gate_reason or "gate")
            return "wait"
        if self._act_rejected:
            return "halt:" + self._act_rejected
        if self._act_cancelled:
            return "halt:cancelled"
        if not self._act_done:
            return "wait"
        residual = core.angle_diff(target, s.th.yaw)
        if abs(residual) > tol:
            self._settle_since = None
            if self._turn_retries < self.p.panel_turn_retry_max:
                self._turn_retries += 1
                self._act_kind = None
                return "wait"
            return "halt:turn_not_aligned"
        # 済みのあと、向きが許容差の内に panel_turn_settle_ms 続くまで待つ（WP-PANEL-09）
        if self.p.panel_turn_settle_ms > 0:
            if self._settle_since is None:
                self._settle_since = self._now
            if self._now - self._settle_since < self.p.panel_turn_settle_ms:
                return "wait"
        self._settle_since = None
        self._act_kind = None
        self._turn_retries = 0
        return "done"

    def _translate_logic(self, s, side: str, dist: float) -> str:
        """"done"／"wait"／"halt:<reason>"。残りは呼ぶ側が s で見る。"""
        if self._act_kind != "translate":
            if dist <= 0.0:
                return "done"
            if self._tr_sends > 0 and self._tr_retries >= self.p.panel_move_retry_max:
                self._tr_sends = 0
                return "halt:move_not_aligned"
            if not self._emit(core.CMD_PANEL_TRANSLATE, side=side, distance_m=dist):
                if self._th_adjust_lag():
                    return "wait"   # th の状態の配信がまだ ADJUST（WP-PANEL-04）
                return "halt:" + (self._gate_reason or "gate")
            # 出し直しの数は並進を実際に出せたときだけ増やす（WP-PANEL-08）
            if self._tr_sends > 0:
                self._tr_retries += 1
            self._tr_sends += 1
            return "wait"
        if self._act_rejected:
            return "halt:" + self._act_rejected
        if self._act_cancelled:
            return "halt:cancelled"
        if not self._act_done:
            return "wait"
        self._act_kind = None
        return "done"

    def _advance_turn(self, s, target: float, nxt: str) -> None:
        st = self._turn_logic(s, target)
        if st == "done":
            self._enter(nxt)
        elif st.startswith("halt:"):
            self._halt(st.split(":", 1)[1])

    # ------------------------------------------------------------------ 1 回

    def step(self, now_ms: float) -> None:
        self._now = now_ms
        self._gate_reason = ""
        self._snap = self._read(now_ms)
        if self._phase == "IDLE":
            return
        self._drain()
        s = self._snap
        if self._paused:
            if not self._paused_emitted:
                self._emit(core.CMD_LIFT_STOP)
                self._emit(core.CMD_ARM_STOP)
                self._paused_emitted = True
            return
        th = s.th
        if th is None or not core._th_readable(s, self.p):
            self._halt("state_unreadable")
            return
        if not ((th.mode == "AT_PANEL" and th.state in ("WORKING", "ADJUST"))
                or (th.mode == "AUTO_MEASURE" and th.state in ("WAIT", "ADJUST"))):
            self._halt("th_not_at_panel")
            return
        if not core._witness_arm_ok(s, self.p):
            self._halt("arm_link_lost")
            return
        if s.arm is not None and s.arm.state in ("FAULT", "ESTOP"):
            self._halt("arm_fault")
            return
        if self._phase in ("DEPLOY", "STOW"):
            sy = self._make_ctx().side_yaw
            if sy is None or abs(core.angle_diff(s.th.yaw, sy)) > self.p.witness_turn_tol_rad:
                self._halt("yaw_mismatch")
                return
        dl = self._deadline_ms()
        if dl is not None and now_ms - self._phase_since > dl:
            # 中止の間も締め切りを効かせる（_cancel_step は締め切りより後）
            self._halt("timeout")
            return
        if self._cancel_pending:
            self._cancel_step(s)
            return
        getattr(self, "_do_" + self._phase.lower())(s)

    # ------------------------------------------------------------------ 段の処理

    def _do_align(self, s):
        pt = self._cur_point()
        if pt is None:
            self._finish("DONE")
            return
        tol_t = self.p.panel_align_tol_m
        tol_s = self.p.panel_move_tol_m
        cur_s, cur_t = self._st()
        if abs(cur_t) > tol_t:
            if self._align_iters >= 8:
                self._halt("align_not_done")
                return
            tx, ty = self._point_xy(pt.s_r, 0.0)
            if self._act_kind is None:
                # 向きと進む向きは旋回を出す前に一度だけ決める（WP-PANEL-16）。
                # 目標が後ろ側なら反対向きへ回って後ろへ進み、旋回を 90° 以内にする。
                raw_yaw = math.atan2(ty - s.th.y, tx - s.th.x)
                self._align_backward = abs(core.angle_diff(raw_yaw, s.th.yaw)) > math.pi / 2.0
                self._align_target_yaw = (core.wrap_angle(raw_yaw + math.pi)
                                          if self._align_backward else raw_yaw)
            st = self._turn_logic(s, self._align_target_yaw)
            if st == "done":
                dist = math.hypot(tx - s.th.x, ty - s.th.y)
                side = "BACKWARD" if self._align_backward else "FORWARD"
                st2 = self._translate_logic(s, side, dist)
                if st2 == "done":
                    self._align_iters += 1
                elif st2.startswith("halt:"):
                    if self._act_rejected:
                        self._finish("SKIPPED", "arm_space_blocked",
                                   detail=f"align_translate={self._act_rejected}")
                        return
                    self._halt(st2.split(":", 1)[1])
                    return
            elif st.startswith("halt:"):
                self._halt(st.split(":", 1)[1])
            return
        diff = cur_s - pt.s_r
        if abs(diff) > tol_s:
            st0 = self._turn_logic(s, self._facing)
            if st0.startswith("halt:"):
                self._halt(st0.split(":", 1)[1])
                return
            if st0 != "done":
                return
            side = "FORWARD" if diff > 0.0 else "BACKWARD"
            st = self._translate_logic(s, side, abs(diff))
            if st.startswith("halt:"):
                r = st.split(":", 1)[1]
                if self._act_rejected:
                    self._finish("SKIPPED", "arm_space_blocked",
                               detail=f"align_translate={self._act_rejected}")
                    return
                self._halt(r)
            elif st == "done" and abs(self._st()[0] - pt.s_r) <= tol_s:
                self._enter("CLEAR_SIDE")
            return
        # 位置が許容差の内でも、向きが −n から許容差を越えてずれていれば向き直す
        # （DetailedDesign-panel.md §2.1。th は着いた向きを細かく揃えず、sim で 26° ずれた。
        # CLEAR_SIDE の問い合わせは今の向きから ±90° 回した範囲で、ずれたまま問うと
        # 盤の面にかかって両側 BLOCKED になる）。
        if abs(core.angle_diff(s.th.yaw, self._facing)) > self.p.witness_turn_tol_rad:
            st = self._turn_logic(s, self._facing)
            if st.startswith("halt:"):
                self._halt(st.split(":", 1)[1])
                return
            if st != "done":
                return
        self._enter("CLEAR_SIDE")

    def _do_clear_side(self, s):
        self._ask_clearance(("LEFT", "RIGHT"))
        left = self._clear_results.get("LEFT")
        right = self._clear_results.get("RIGHT")
        if left is None and right is None:
            return
        if left is None or right is None:
            return
        if left == "CLEAR":
            self._side = "LEFT"
        elif right == "CLEAR":
            self._side = "RIGHT"
        else:
            yaw_err = core.angle_diff(s.th.yaw, self._facing)
            self._finish("SKIPPED", "arm_space_blocked",
                         detail=f"LEFT={left} RIGHT={right} yaw_err={yaw_err:.3f}")
            return
        self._side_yaw = self._side_yaw_for(self._side)
        self._stow_side_yaw = self._side_yaw
        self._enter("TURN_OUT")

    def _do_turn_out(self, s):
        self._advance_turn(s, self._side_yaw, "LIFT_UP")

    def _do_lift_up(self, s):
        if not self._emit(core.CMD_PANEL_LIFT_UP, target_mm=self._raise_mm):
            if self._th_adjust_lag():
                return
            # 向きの確かめは最初の goto を出すときだけ。出し直し（同じ目標）が向きの推定の
            # 流れで通らないときは止めず・出さずに待つ（CHECK_DEPLOY が向きを取り直す。
            # DetailedDesign-panel.md §2.3）。ほかの理由は今のとおり止まる。
            if not (self._lift_sent and self._gate_reason == "yaw_mismatch"):
                self._halt(self._gate_reason or "gate")
                return
        st = self._lift.goto_status() if self._lift is not None else None
        if st == "ARRIVED":
            self._lift_sent = False
            self._enter("CHECK_DEPLOY")
        elif st == "NOT_ARRIVED" and self._lift_stale_wait():
            return
        elif st in ("NOT_ARRIVED", "PREEMPTED"):
            self._lift_sent = False
            self._halt("lift_not_arrived" if st == "NOT_ARRIVED" else "lift_preempted")

    def _lift_stale_wait(self) -> bool:
        """LIFT_UP の goto が CEILING_STALE（天井の距離計の値が無い・古い）で終えたとき、
        止めずに待って出し直す（WP-PANEL-10。DetailedDesign-panel.md §2.3）。

        True なら待つ（または出し直した）ので止めない。理由が違う・出し直しが
        panel_lift_stale_retry_max 回に達した・天井の状態が読めないときは False（今のとおり止まる）。
        天井が ok に戻ったら、同じ目標を新しい指示（new=True）で出し直す。
        """
        if self._lift is None or self._lift.goto_reason() != "CEILING_STALE":
            return False
        if self._lift_stale_retries >= self.p.panel_lift_stale_retry_max:
            return False
        if self._lift.ceiling_ok() is not True:
            return self._lift.ceiling_ok() is False
        self._lift_sent = False   # 次の goto は新しい指示（new=True）
        if self._emit(core.CMD_PANEL_LIFT_UP, target_mm=self._raise_mm):
            self._lift_stale_retries += 1
        else:
            self._lift_sent = True   # 関門が通らなかった: 出さず・数えず、次の周期で見直す
        return True

    def _do_check(self, s, nxt: str) -> None:
        self._ask_clearance(("CURRENT",))
        v = self._clear_results.get("CURRENT")
        if v is None:
            return
        if v == "CLEAR":
            self._enter(nxt)

    def _realign_before_check(self, s) -> bool:
        """問い合わせの前に、向きが横向きから許容差を越えてずれていれば向き直す（WP-PANEL-06）。

        True なら向き直しの最中（または止まった）で、呼ぶ側は問い合わせずに返る。
        昇降機を上げる間などに自己位置の向きが止まったまま流れ、そのまま DEPLOY・STOW に
        入ると向きの確かめで止まるため（DetailedDesign-panel.md §2.3）。向き直す前に出した・
        受けた問い合わせの結果は捨て、向きが揃ってから問い直す。
        """
        sy = self._make_ctx().side_yaw
        if sy is None:
            return False
        if (self._act_kind != "turn"
                and abs(core.angle_diff(s.th.yaw, sy)) <= self.p.witness_turn_tol_rad):
            return False
        self._clear_asked = False
        self._clear_results = {}
        self._clear_sides = ()
        st = self._turn_logic(s, sy)
        if st.startswith("halt:"):
            self._halt(st.split(":", 1)[1])
            return True
        if st == "done":
            return False
        return True

    def _do_check_deploy(self, s):
        if self._realign_before_check(s):
            return
        self._ask_clearance(("CURRENT",))
        v = self._clear_results.get("CURRENT")
        if v is None:
            return
        if v == "CLEAR":
            self._enter("DEPLOY")
        else:
            self._halt("clearance_not_clear")

    def _do_check_stow(self, s):
        if self._realign_before_check(s):
            return
        self._ask_clearance(("CURRENT",))
        v = self._clear_results.get("CURRENT")
        if v is None:
            return
        if v == "CLEAR":
            self._enter("STOW")
            return
        if not self._stow_retried:
            # 反対の側へ旋回してもう一度（1 回だけ）
            self._stow_retried = True
            other = "RIGHT" if self._side == "LEFT" else "LEFT"
            self._stow_side_yaw = self._side_yaw_for(other)
            self._enter("TURN_STOW")
            return
        self._halt("clearance_not_clear")

    def _do_arm_move(self, s, pos: str, done_flag: str, nxt: str) -> None:
        if not self._arm_sent:
            cmd = core.CMD_PANEL_DEPLOY if pos == "deploy" else core.CMD_PANEL_STOW
            if not self._emit(cmd, pos=pos):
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
        arm = s.arm
        if (arm is not None and arm.stowed is True
                and arm.state != "MOVING"):
            if self._cancel_pending:
                self._finish("CANCELLED")
            else:
                self._finish("DONE")
            return
        if not self._arm_sent:
            if not self._emit(core.CMD_PANEL_STOW, pos="stow"):
                if self._th_adjust_lag():
                    return
                self._halt(self._gate_reason or "gate")

    def _point_raise(self, s) -> bool:
        """点ごとの上げ直し（§3）。True なら上げ直しの最中で旋回しない。

        1 点を測り終えて次の点へ向く前（TURN_FRONT の頭）に、昇降機の高さが
        ``raise_mm - witness_height_tol_mm / 2`` より下なら ``raise_mm`` へ上げ直す
        （関門は CMD_PANEL_LIFT_RESUME）。高さが読めなければ止まる。最後の点のあと
        格納へ向く前（TURN_STOW の頭）も同じ（WP-PANEL-14）。
        """
        if self._point_raise_done:
            # 今の点の上げ直しは 1 回だけ（ARRIVED が来たら高さを再び見ない）。
            # 着いたとみなす幅の端で止まっても繰り返さず、先へ進む。
            return False
        cur = s.lift.height_mm if s.lift is not None else None
        if cur is None:
            self._halt("lift_height_unreadable")
            return True
        if self._raise_mm is None:
            return False
        if not self._point_raise_pending:
            if cur >= self._raise_mm - self.p.witness_height_tol_mm / 2.0:
                return False
            self._point_raise_pending = True
        # 上げ直しを出し続けて ARRIVED を待つ（最初の 1 回は _emit が new=True を出す）
        if not self._emit(core.CMD_PANEL_LIFT_RESUME, target_mm=self._raise_mm):
            if self._th_adjust_lag():
                return True
            self._halt(self._gate_reason or "gate")
            return True
        st = self._lift.goto_status() if self._lift is not None else None
        if st == "ARRIVED":
            self._lift_sent = False
            self._point_raise_pending = False
            self._point_raise_done = True   # ARRIVED で終わり。高さの再確認はしない
            return True   # 次の step で旋回へ（この step は上げ直しで終わる）
        if st in ("NOT_ARRIVED", "PREEMPTED"):
            self._lift_sent = False
            self._halt("lift_not_arrived" if st == "NOT_ARRIVED" else "lift_preempted")
            return True
        return True

    def _do_turn_front(self, s):
        if self._resume_lift_pending:
            self._resume_lift(s)
            return
        if self._point_raise(s):
            return
        self._advance_turn(s, self._facing, "MOVE")

    def _reaim(self, phase: str) -> bool:
        """measure・並進を出す前の関門が向きのずれ（yaw_mismatch）だけで通らなかったとき、
        止めずに向き直しの段へ戻る（点ごとに panel_reaim_max 回まで）。戻ったら True。"""
        if self._gate_reason != "yaw_mismatch":
            return False
        if self._reaims >= self.p.panel_reaim_max:
            return False
        self._reaims += 1
        self._enter(phase)
        return True

    def _do_move(self, s):
        pt = self._cur_point()
        if pt is None:
            self._enter("TURN_STOW")
            return
        cur_s, _ = self._st()
        diff = cur_s - pt.s_r
        if abs(diff) <= self.p.panel_move_tol_m:
            self._enter("AIM")
            return
        side = "FORWARD" if diff > 0.0 else "BACKWARD"
        # WAIVER(demo): W-5 腕を起こしたまま前に進むとき、腕の先が何にも当たらないかは確かめない
        sending = self._act_kind != "translate"
        st = self._translate_logic(s, side, abs(diff))
        if st == "halt:yaw_mismatch" and sending and self._reaim("TURN_FRONT"):
            return
        if st.startswith("halt:"):
            self._halt(st.split(":", 1)[1])

    def _do_aim(self, s):
        self._advance_turn(s, self._target_yaw(), "MEASURE")

    def _do_measure(self, s):
        if self._resume_lift_pending:
            if self._resume_lift(s):
                return
        arm = s.arm
        same = (arm is not None and self._current_meas_id is not None
                and arm.meas_id == self._current_meas_id
                and arm.meas_phase == "idle")
        if same and arm.meas_result in ("done", "not_reached", "no_contact"):
            self._record_point(arm.meas_result)
            if self._next_point():
                self._enter("TURN_FRONT")
            else:
                self._enter("TURN_STOW")
            return
        if not self._measure_sent:
            if arm is None or arm.meas_ready is not True:
                self._record_point("not_ready")
                if self._next_point():
                    self._enter("TURN_FRONT")
                else:
                    self._enter("TURN_STOW")
                return
            if not self._emit(core.CMD_PANEL_MEASURE):
                if self._th_adjust_lag():
                    return
                if self._reaim("AIM"):
                    return
                self._halt(self._gate_reason or "gate")
                return
            return
        if same and arm.meas_result == "cover":
            self._enter("COVER_BACK")
            return
        if same and arm.meas_result in ("stopped", "fault", "rejected"):
            self._halt(arm.meas_reason or arm.meas_result)

    def _do_cover_back(self, s):
        max_back = self.p.panel_cover_back_max_m
        if self._cover_total >= max_back - 1e-12:
            self._record_point("cover")
            if self._next_point():
                self._enter("TURN_FRONT")
            else:
                self._enter("TURN_STOW")
            return
        st = self._translate_logic(s, "BACKWARD", self.p.panel_cover_step_m)
        if st == "done":
            self._cover_total += self.p.panel_cover_step_m
            self._enter("MEASURE")
        elif st.startswith("halt:"):
            r = st.split(":", 1)[1]
            if r == "move_not_aligned":
                self._halt(r)
                return
            # th の拒否（並進の拒否は「届かず」ではなくこの点は cover として次へ）
            self._record_point("cover")
            if self._next_point():
                self._enter("TURN_FRONT")
            else:
                self._enter("TURN_STOW")

    def _do_turn_stow(self, s):
        # 格納へ向く前（最後の点のあと）も点ごとの上げ直しを 1 回だけ入れる（§3、WP-PANEL-14）。
        # 最後の点の終わりでは _next_point が _point_raise_done を消しているので、
        # ここで新しい点の上げ直しとして 1 回出せる。ARRIVED のあとは印が立って
        # 再び出さない（幅の端で止まっても繰り返さない）。背面側へ回り直す
        # （_stow_side_yaw のとき）も同じ段の頭なのでそのまま効く。
        if self._point_raise(s):
            return
        tgt = self._stow_side_yaw if self._stow_side_yaw is not None else self._side_yaw
        self._advance_turn(s, tgt, "CHECK_STOW")

    def _resume_lift(self, s) -> bool:
        """昇降機を「十分に上げる」高さへ戻す。戻り終えたら True。
        上げ戻しは 1 回だけ: ARRIVED が来たらそこで終わりにし、高さを再び見ない
        （着いたとみなす幅の端で止まっても繰り返さない。足りなければ旋回・並進の
        関門が lift_too_low で止める）。
        """
        cur = s.lift.height_mm if s.lift is not None else None
        if (cur is not None and self._raise_mm is not None
                and cur >= self._raise_mm - self.p.witness_height_tol_mm):
            self._lift_sent = False
            self._resume_lift_pending = False
            return True
        if not self._emit(core.CMD_PANEL_LIFT_RESUME, target_mm=self._raise_mm):
            if self._th_adjust_lag():
                return True
            self._halt(self._gate_reason or "gate")
            return True
        st = self._lift.goto_status() if self._lift is not None else None
        if st == "ARRIVED":
            # 1 回だけ: ARRIVED で終わり。高さの再確認はしない（繰り返さない）
            self._lift_sent = False
            self._resume_lift_pending = False
            return True
        if st in ("NOT_ARRIVED", "PREEMPTED"):
            self._lift_sent = False
            self._halt("lift_not_arrived" if st == "NOT_ARRIVED" else "lift_preempted")
            return True
        return True

    # ------------------------------------------------------------------ 中止

    def _cancel_step(self, s):
        """中止（DetailedDesign-panel.md §2.3。2026-12-09 改）。
        動いている途中のものを止めずに終わらせてから格納する。
        通常の道では昇降機・腕への stop は出さない（HALT のときだけ出す）。
        """
        arm = s.arm
        # 腕が格納して止まっているときだけ即 CANCELLED（動いている途中の stowed は偽物に出る）
        # goto deploy を出した直後は、腕の配信が 100 ms ほど遅れて前の stowed・IDLE が残ることがある。
        # その場合は即 CANCELLED を取らず、deployed になるのを待つ（締め切りは歩く）。
        deploy_sent = self._phase == "DEPLOY" and self._arm_sent
        if (arm is not None and arm.stowed is True and arm.state != "MOVING"
                and not deploy_sent):
            self._finish("CANCELLED")
            return
        # TURN_STOW 以降は通常の段（_do_*）で格納する（_do_stow が CANCELLED を返す）
        if self._phase in ("TURN_STOW", "CHECK_STOW", "STOW"):
            getattr(self, "_do_" + self._phase.lower())(s)
            return
        # 腕が起き上がる途中なら、deployed になるまで待つ（stop は出さない）
        if self._phase == "DEPLOY":
            if arm is not None and arm.deployed is True:
                pass
            else:
                # まだ goto を出していなければ出し、送り済みなら動き終わりを待つ
                self._do_deploy(s)
                return
        # 旋回・並進が動いていれば、終わるのを待つ（meas.stop は出さない）
        if self._act_kind is not None:
            if self._act_cancelled:
                self._halt("cancelled")
                return
            if self._act_rejected:
                self._halt(self._act_rejected)
                return
            if not self._act_done:
                return
            self._act_kind = None
        # 測定を出していれば、その meas_id の結果を待つ（stop は出さない）
        if self._phase == "MEASURE" and self._measure_sent:
            same = (arm is not None and self._current_meas_id is not None
                    and arm.meas_id == self._current_meas_id
                    and arm.meas_phase == "idle")
            if same and arm.meas_result in ("done", "not_reached", "no_contact"):
                self._record_point(arm.meas_result)
            elif same and arm.meas_result == "cover":
                # cover もその点の結果にする（下げて測り直さない）
                self._record_point("cover")
            elif same and arm.meas_result in ("stopped", "fault", "rejected"):
                self._halt(arm.meas_reason or arm.meas_result)
                return
            else:
                return
        # 動いている腕は、止まってから格納へ進む
        if arm is not None and arm.state == "MOVING":
            return
        if arm is not None and arm.deployed is not True:
            # 起き上がりきっていない（止まったが展開していない）姿勢では格納へ進めない
            self._halt("arm_not_deployed")
            return
        # 昇降機が「十分に上げる」高さに無い間は上げ戻しを出しつづけて待つ（§2.3）。
        # 上げ戻しは 1 回だけ: ARRIVED が来たらそこで終わりにし、高さを再び見ない。
        if self._raise_mm is not None:
            cur = s.lift.height_mm if s.lift is not None else None
            if cur is None or cur < self._raise_mm - self.p.witness_height_tol_mm:
                if not self._emit(core.CMD_PANEL_LIFT_RESUME, target_mm=self._raise_mm):
                    if self._th_adjust_lag():
                        return
                    self._halt(self._gate_reason or "gate")
                    return
                st = self._lift.goto_status() if self._lift is not None else None
                if st in ("NOT_ARRIVED", "PREEMPTED"):
                    self._lift_sent = False
                    self._halt("lift_not_arrived" if st == "NOT_ARRIVED" else "lift_preempted")
                    return
                if st == "ARRIVED":
                    self._lift_sent = False   # 1 回だけ: ARRIVED で終わり
                else:
                    return
        if self._side_yaw is None:
            self._halt("yaw_mismatch")
            return
        self._stow_side_yaw = self._side_yaw
        self._enter("TURN_STOW")


def make_arm_port(cp, th_factory, lift, arm_ctl, lookup, command_id_prefix=None):
    """mechanism_bypass で NoMechanism か PanelWorker を作る。
    th の口は呼ばれたとき（false のとき）だけ作る。
    """
    if getattr(cp, "mechanism_bypass", False):
        return NoMechanism(cp)
    th = th_factory()
    return PanelWorker(th, lift, arm_ctl, lookup, params=cp,
                       command_id_prefix=command_id_prefix)
