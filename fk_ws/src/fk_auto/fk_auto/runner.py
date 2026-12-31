"""自律測定の移動の状態機械 Runner（DetailedDesign-auto.md §2。ROS なし）。

口（ports.py）から集めた「いまの様子」（core.Snapshot）を core の純関数に渡し、返った判断を口へ
流すだけ。判定は core にある。

安全の要（DetailedDesign-auto.md §0・§4。ブリーフ §4.1）:
- th への指示（meas.*）・昇降機への命令（下げる）・ss への依頼は、**_emit という 1 つのメソッドだけ**が
  口へ出す。_emit は送る直前に毎回 core.gate を通し、通らなければ送らず理由を gate_reason に出す。
  ほかの場所から口の送るメソッド（send・lower・request ほか）を呼んではいけない。
  gate の表に無い指示（meas.turn など）は gate が not_listed で止める。
- 昇降機を下げ続ける間も、step 1 回につき下降の命令を 1 つだけ出し、毎回 gate を通す。
- core.drive_watch を step のたびに見る（走っている間でなくても呼び、core が th の状態で絞る）。
- 時刻は step(now_ms) の引数だけ。time.monotonic() などは読まない。
- 口が None なら読めない扱い（何も送らない）。
"""
from __future__ import annotations

import logging
import math
import os
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from fk_auto import core
from fk_auto import diag as _diagmod
from fk_auto.core import HaltEvent, Pose, SkipEvent
from fk_auto.ports import ArmPort, LiftPort, SsCleanup, SsPort, SsResult, ThPort, ThReply, ThResult

logger = logging.getLogger(__name__)

# ---------------------------------------------------------------------------
# 外へ見せるもの（段階 B でメッセージ AutoState・Layout・Panel・PanelResults にする。names.md §4.1）
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class CommandReply:
    accepted: bool
    reject_reason: str = ""


@dataclass
class AutoStateView:
    """names.md §4.1 AutoState の欄（header は now_ms）。"""
    now_ms: float = 0.0
    phase: str = "IDLE"
    panel_id: str = ""
    queue: List[str] = field(default_factory=list)
    side: str = ""               # いまの訪問の側（front / back。訪問が無ければ空）
    queue_side: List[str] = field(default_factory=list)
    halt_reason: str = ""
    gate_reason: str = ""
    lift_at_bottom: bool = False
    lift_readable: bool = False
    arm_stowed: bool = False
    mechanism_attached: bool = False
    mechanism_bypass: bool = True   # 本システムの設定（DetailedDesign-auto.md §2.3）
    reentry_required: bool = False
    th_mode: str = ""
    th_state: str = ""
    th_reject_reason: str = ""
    goal_kind: str = ""        # GOAL の目的地の種類（stand / waypoint。GOAL 以外は空。§2.10）


@dataclass(frozen=True)
class PanelView:
    """names.md §4.1 Panel の欄。"""
    panel_id: str
    x: float
    y: float
    front_yaw: float
    width_m: float
    depth_m: float
    top_height_m: float
    pos_std_m: float
    yaw_std_deg: float
    lugs: int
    confident: bool
    ss_front_known: bool
    ss_front_yaw: float
    front_doubt: bool
    row_id: str = ""
    depth_measured: bool = True   # 奥行きを測れたか（2026-11-18。配置図では送信側の値をそのまま）


@dataclass
class LayoutView:
    """names.md §4.1 Layout の欄（header は now_ms）。"""
    now_ms: float = 0.0
    map_instance_id: str = ""
    panels: List[PanelView] = field(default_factory=list)
    unseen_from_rad: List[float] = field(default_factory=list)
    unseen_to_rad: List[float] = field(default_factory=list)
    survey_reason: str = ""      # 配置図が空・途中で終わった理由（completed は空。失敗は ss_failed）


@dataclass(frozen=True)
class PanelResultView:
    """names.md §4.1 PanelResult の欄。result は DONE / SKIPPED。"""
    panel_id: str
    result: str
    reason: str = ""
    side: str = "front"      # 訪問の側（front / back）。背面側が SKIPPED なら奥の 2 隅は「届かず」


# ---------------------------------------------------------------------------
# 内部
# ---------------------------------------------------------------------------

_STOP_SIDE_TH = ("meas.stop", "meas.abort", "meas.finish")
# gate の表の外（止める側・知らせる側）。HALTED でも通す
_INTERNAL_STOP = ("ss.cancel", "arm.cancel")
_INTERNAL = _INTERNAL_STOP + ("arm.start", "arm.pause")
_RUNNING = ("NAV", "ALIGN", "BLOCKED")
_LOWERING_PHASES = ("PREPARE", "LOWER", "FINISH")
_ACTIVE_PHASES = ("PREPARE", "SURVEY", "SELECT", "LOWER", "GOAL", "RECHECK", "AT_PANEL",
                  "FINISH")
_SS_UNUSABLE = (SkipEvent.SS_TIMEOUT, SkipEvent.SS_RESULT_UNUSABLE)
# th が測定の続きを持ったまま非常停止・手押しに入っているモード（DetailedDesign-auto.md §2.7）。
# この間は人が抜けたとはみなさず、PAUSED にする（解除すると AUTO_MEASURE/PAUSE に戻る）。
_TH_HOLD_MODES = ("ESTOP", "CARRY")


def _base36(n: int) -> str:
    digits = "0123456789abcdefghijklmnopqrstuvwxyz"
    if n == 0:
        return "0"
    out = ""
    while n:
        n, r = divmod(n, 36)
        out = digits[r] + out
    return out


def _startup_prefix() -> str:
    """command_id の接頭辞（names.md §4）。起動時刻のミリ秒を 36 進にしたもの。"""
    return _base36(int(time.time() * 1000))


def _default_prefix() -> str:
    """接頭辞を渡されなかったときの既定。起動ごとに変わる乱数（時計は読まない）。
    本番の起動（auto_runner）は names.md §4 の時刻の接頭辞を渡す。"""
    return _base36(int.from_bytes(os.urandom(8), "big"))


@dataclass
class _SsJob:
    kind: str                           # "survey" | "recheck"
    stage: str = "send"                 # send / await_result / await_cleanup
    request_id: Optional[str] = None
    sent_ms: float = 0.0
    cleanup_started_ms: float = 0.0
    result_ms: Optional[float] = None   # 結果を受けた時刻（後片付けの上限の起点。届き直したら数え直す）
    th_req: Optional[core.ThStatus] = None
    waited: bool = True                 # 依頼のあいだ状態がずっと WAIT（ss_result_valid へ渡す）
    attempt: int = 0
    timed_out: bool = False
    result: Optional[SsResult] = None
    cleanup: Optional[SsCleanup] = None


@dataclass
class _SsDone:
    result: Optional[SsResult] = None
    th_req: Optional[core.ThStatus] = None
    failure: Optional[SkipEvent] = None


@dataclass
class _Goal:
    stage: str = "plan"                 # plan / send / await_reply / running / explore
    stand: Optional[Pose] = None
    goal_id: Optional[str] = None
    arrived: bool = False
    blocked_since: Optional[float] = None
    reroutes: int = 0
    # 「止まっては進む」（§2.10。WP-AUTO-23）。目的地を出したときの位置（起点）と、
    # BLOCKED に入っているか。起点から累計で progress_min_m 以上進んだら再計算の回数を
    # 0 に戻し、起点を今の位置に動かす。
    progress_anchor_pos: Optional[Tuple[float, float]] = None
    blocked_active: bool = False
    # 地図の外の目的地への中継（§2.10。WP-AUTO-16）。kind は "stand" か "waypoint"。
    kind: str = ""
    stand_target: Optional[Pose] = None     # 最終の目的地（立ち位置）
    tried: List[Pose] = field(default_factory=list)   # 訪問ごとに覚える試した中継の候補
    explore_sent: int = 0                   # 中継の目的地を出した回数（explore_max_goals で打ち切る）
    # 列の端の裏側の点（§2.10。WP-AUTO-34）。row_end_reached は着いた列の端の
    # 見通しの点、row_back_arrived は裏側の点に着いたか、row_back_sent は裏側の点を
    # この訪問で出したか（出すのは訪問ごとに 1 回だけ）、relay_kind は今の
    # 中継の候補の出どころ（"row_end" / "row_back" / "explore"）。
    row_end_reached: Optional[Pose] = None
    row_back_arrived: bool = False
    row_back_sent: bool = False
    relay_kind: str = ""
    # 見回し（§2.10。WP-AUTO-20）。looks はこの目的地で使った回数。
    # look_from は旋回の出どころ（"" は無し・"path_unknown" は経路の先が分からないとき・
    # "no_candidate" は候補が無いとき・WP-AUTO-35）。旋回のあとの行き先を分ける。
    looks: int = 0
    look_from: str = ""
    look_since: Optional[float] = None
    look_entry_pos: Optional[Tuple[float, float]] = None
    look_angle: float = 0.0
    turn_id: Optional[str] = None


@dataclass
class _RecheckPending:
    """盤前の作り直しの推定を頼んだときの記録（WP-AUTO-28）。
    返ったときに訪問・地図・世代が頼んだときと違えば結果を捨てる。"""
    handle: object
    panel_id: str
    side: str
    map_id: str
    epoch: int
    submitted_ms: float
    prev: List[core.Panel] = field(default_factory=list)
    ledger: List[core.LedgerLug] = field(default_factory=list)   # 頼んだときの台帳（記録用）


@dataclass
class _Abort:
    kind: str                           # "human" | "no_path" | "explore_next"
    stage: str = "th"                   # th / ss / arm
    th_id: Optional[str] = None
    th_done: bool = False
    ss_cancel_sent: bool = False
    ss_cancel_ms: float = 0.0
    arm_cancel_sent: bool = False


class Runner:
    def __init__(self, th: Optional[ThPort], lift: Optional[LiftPort], ss: Optional[SsPort],
                 arm: Optional[ArmPort], params: Optional[core.Params] = None,
                 command_id_prefix: Optional[str] = None, estimate_proxy=None, diag=None):
        self.p = params or core.Params()
        # th は終わった command_id も覚えていて重複を bad_argument で拒否するので、
        # 起動ごとに変わる接頭辞を付ける（既定は起動時刻。試験では固定できる）。
        self._cmd_prefix = command_id_prefix if command_id_prefix is not None else _default_prefix()
        self._th, self._lift, self._ss, self._arm = th, lift, ss, arm
        # WP-AUTO-28: 盤前の推定を頼む口。None のときは今までどおりその場で呼ぶ。
        self._estimate_proxy = estimate_proxy
        # WP-AUTO-29: 調べ物の記録の口 diag(kind, dict)。None なら何も書かない
        self._diag_fn = diag
        self._recheck_pending: Optional[_RecheckPending] = None
        self._recheck_epoch = 0
        self._now = 0.0
        self._snap = core.Snapshot(now_ms=0.0)
        self._cmd_seq = 0
        self._panel_seq = 0                         # panel_id の通し番号。Runner が生きている間は戻さない
        self._sent: Dict[str, str] = {}             # command_id → 目的（goal・reroute・start ほか）

        self._phase = "IDLE"
        self._cur = ""
        self._cur_side = ""                       # いまの訪問の側（front / back）
        self._queue: List[str] = []
        self._queue_side: List[str] = []          # _queue と同じ並びの側
        self._back_wait: List[str] = []           # 背面側の待ち（正面側をすべて終えたら並べ替える）
        self._halt_reason = ""
        self._gate_reason = ""
        self._th_reject_reason = ""
        self._survey_reason = ""                    # Layout.survey_reason

        self._results: List[PanelResultView] = []   # 測り終えた盤の結果。入り直しでも消さない
        # 指定理由で飛ばした訪問の試し直し（DetailedDesign-auto.md §2.11）。
        # 各項目は (panel_id, side, reason, 飛ばした時点の Panel 写し)。
        # 人が選び直して「開始」したら一覧と印を消す（新しい回）。
        self._retry_skipped: List[Tuple[str, str, str, Optional[core.Panel]]] = []
        self._retry_retried: set = set()
        self._layout_map_id = ""
        self._layout_panels: List[PanelView] = []
        self._core_panels: Dict[str, core.Panel] = {}
        self._rows: List[List[str]] = []
        self._unseen: List[Tuple[float, float]] = []
        self._lug_ledger: List[core.LedgerLug] = []       # 金具の台帳（§2.9。地図の座標）
        self._lug_map_id = ""                              # 台帳を持っている地図の世代

        self._reentry_seen = False
        self._stop_id: Optional[str] = None
        self._finishing: Optional[str] = None
        self._run_req = False
        self._paused_from = ""
        self._paused_cause = ""
        self._abort: Optional[_Abort] = None
        self._enter("IDLE")
        self._arm_results: List = []

    # ------------------------------------------------------------------ 公開

    @property
    def phase(self) -> str:
        return self._phase

    def get_state(self) -> AutoStateView:
        s, th, lift = self._snap, self._snap.th, self._snap.lift
        return AutoStateView(
            now_ms=self._now, phase=self._phase, panel_id=self._cur, queue=list(self._queue),
            side=self._cur_side if self._cur else "", queue_side=list(self._queue_side),
            halt_reason=self._halt_reason, gate_reason=self._gate_reason,
            lift_at_bottom=bool(lift and lift.at_bottom), lift_readable=self._height_readable(s),
            arm_stowed=bool(lift and lift.arm_stowed), mechanism_attached=bool(
                lift and lift.mechanism_attached), mechanism_bypass=bool(self.p.mechanism_bypass),
            reentry_required=bool(th and th.reentry_required),
            th_mode=(th.mode or "") if th else "", th_state=(th.state or "") if th else "",
            th_reject_reason=self._th_reject_reason,
            goal_kind=self._goal.kind if self._phase == "GOAL" else "")

    def get_layout(self) -> LayoutView:
        return LayoutView(
            now_ms=self._now, map_instance_id=self._layout_map_id,
            panels=list(self._layout_panels),
            unseen_from_rad=[a for a, _ in self._unseen], unseen_to_rad=[b for _, b in self._unseen],
            survey_reason=self._survey_reason)

    def get_results(self) -> List[PanelResultView]:
        return list(self._results)

    def step(self, now_ms: float) -> None:
        """状態機械を 1 回回す。時刻はこの引数だけ。"""
        self._now = now_ms
        self._gate_reason = ""
        snap = self._read(now_ms)
        self._snap = snap
        self._drain(snap)
        self._watch(snap)
        if self._interrupts(snap):
            return
        if self._abort is not None:
            self._abort_step(snap)
            return
        getattr(self, "_do_" + self._phase.lower())(snap)

    # ------------------------------------------------------------------ 画面からの指示

    def command(self, name: str, panel_ids: Sequence[str] = (),
                arm_confirmed: bool = False) -> CommandReply:
        """names.md §4.2 の auto.*。受けるか、拒否と理由（reject_reason）を返す。"""
        fn = {"auto.begin": self._c_begin, "auto.start": self._c_start, "auto.stop": self._c_stop,
              "auto.run": self._c_run, "auto.abort": self._c_abort, "auto.rescan": self._c_rescan,
              "auto.finish": self._c_finish}.get(name)
        if fn is None:
            return CommandReply(False, "bad_argument")
        return fn(panel_ids=panel_ids, arm_confirmed=arm_confirmed)

    def _no(self, reason: str) -> CommandReply:
        return CommandReply(False, reason)

    def _th_fresh(self, snap: core.Snapshot) -> Optional[core.ThStatus]:
        th = snap.th
        if th is not None and core._fresh(th.read_ms, snap.now_ms, self.p.th_status_stale_ms):
            return th
        return None

    def _c_begin(self, **_):
        th = self._th_fresh(self._snap)
        if self._phase != "IDLE" or th is None or th.mode != "AUTO_MEASURE":
            return self._no("phase_not_accepting")
        self._th_reject_reason = ""
        self._reentry_seen = False
        self._back_wait = []          # 入り直しで作り直したら背面側の待ちも捨てる（§2.6）
        self._enter("PREPARE")
        return CommandReply(True)

    def _c_start(self, panel_ids=(), **_):
        if self._phase not in ("SELECT", "FINISH"):
            return self._no("phase_not_accepting")
        ids = list(dict.fromkeys(panel_ids))
        if not ids or any(i not in self._core_panels for i in ids):
            return self._no("bad_argument")
        th = self._th_fresh(self._snap)
        if th is None:
            return self._no("state_unreadable")
        if th.interface_version != self.p.th_interface_version:
            return self._no("version_mismatch")
        if th.reentry_required:
            return self._no("reentry_required")
        order = core.order_panels(ids, self._rows, list(self._core_panels.values()),
                                  (th.x, th.y))
        self._th_reject_reason = ""
        self._retry_skipped, self._retry_retried = [], set()   # 選び直して開始: 印と写しを消す（§2.11）
        self._cur, self._queue = order[0], order[1:]
        self._cur_side = "front"          # 開始時は正面側の訪問だけを並べる（§2.6）
        self._queue_side = ["front"] * len(self._queue)
        self._back_wait = []
        self._enter("LOWER")
        return CommandReply(True)

    def _c_stop(self, **_):
        th = self._th_fresh(self._snap)
        if th is None or th.state not in _RUNNING:
            return self._no("phase_not_accepting")
        if self._emit("meas.stop") is None:
            return self._no("state_unreadable")
        return CommandReply(True)

    def _c_run(self, **_):
        if self._phase != "PAUSED" or self._run_req:
            return self._no("phase_not_accepting")
        snap = self._snap
        th = self._th_fresh(snap)
        if th is not None and th.mode in _TH_HOLD_MODES:
            return self._no("phase_not_accepting")   # 非常停止・手押しが解けるまで受けない
        if self._paused_cause == "th":
            if th is not None and th.state != "PAUSE":
                return self._no("phase_not_accepting")
            d = core.can_run(snap, self.p)
            if d.kind == "reject":
                return self._no(d.reason)
        else:   # 人が昇降機を操作した割り込み。操作が続いている間は受けない
            if snap.lift is None or snap.lift.operator_is_human is not False:
                return self._no("phase_not_accepting")
        self._th_reject_reason = ""
        self._run_req = True
        self._lower_started = None
        return CommandReply(True)

    def _c_abort(self, **_):
        if self._phase not in ("GOAL", "RECHECK", "AT_PANEL", "PAUSED"):
            return self._no("phase_not_accepting")
        if self._abort is None:
            self._abort = _Abort("human")
            self._invalidate_recheck()
        self._run_req = False
        return CommandReply(True)

    def _c_rescan(self, **_):
        if self._phase not in ("SELECT", "FINISH"):
            return self._no("phase_not_accepting")
        g = core.gate(core.CMD_SS_REQUEST, self._snap, self.p)
        if not g.allowed:
            return self._no(g.reason)
        self._cur, self._queue, self._queue_side, self._cur_side, self._back_wait = "", [], [], "", []
        self._enter("SURVEY")
        return CommandReply(True)

    def _c_finish(self, arm_confirmed=False, **_):
        snap = self._snap
        absent = core._mechanism_absent(snap, self.p)
        stowed = core._arm_readable(snap, self.p) and bool(snap.lift.arm_stowed)
        if not absent and not stowed and not arm_confirmed:
            return self._no("arm_not_confirmed")
        cid = self._emit("meas.finish")
        if cid is None:
            return self._no("state_unreadable")
        self._finishing = cid
        return CommandReply(True)

    # ------------------------------------------------------------------ 送り口

    def _emit(self, command: str, snap: Optional[core.Snapshot] = None, **kw):
        """th・昇降機・ss・測定機構へ出す、**唯一の送り口**。通ったら口へ出して、th なら command_id・
        ss なら依頼の ID・それ以外は "ok" を返す。通らない・口が無いときは None。

        - gate の表にある指示（meas.*・昇降機を下げる・ss への依頼）は、毎回 core.gate を通す。
          通らなければ送らず、理由を gate_reason に出す。表に無い指示は gate が not_listed で止める。
        - ss の取り消し・測定機構への指示は gate の表の外（止める側・知らせる側）。
        - 全体を止めている間（HALTED）は、止める側のほかは出さない。
        """
        snap = snap or self._snap
        if self._phase == "HALTED" and command not in _STOP_SIDE_TH + _INTERNAL_STOP:
            return None
        if command not in _INTERNAL:
            g = core.gate(command, snap, self.p)
            if not g.allowed:
                self._gate_reason = g.reason
                return None
            if command == core.CMD_SS_REQUEST:
                r = core._ss_reason(snap, self.p)    # ss が IDLE で読めること（口が無ければ読めない）
                if r:
                    self._gate_reason = r
                    return None
        if command.startswith("meas."):
            if self._th is None:
                return None
            self._cmd_seq += 1
            cid = f"{self._cmd_prefix}-c{self._cmd_seq}"
            self._sent[cid] = command[len("meas."):]
            self._th.send(cid, command, kw.get("map_instance_id", ""), kw.get("x", 0.0),
                          kw.get("y", 0.0), kw.get("yaw", 0.0),
                          kw.get("angle_rad", 0.0))
            return cid
        if command == core.CMD_LIFT_LOWER:
            if self._lift is None:
                return None
            self._lift.lower()
            return "ok"
        if command == core.CMD_SS_REQUEST:
            if self._ss is None:
                return None
            rid = self._ss.request(kw["azimuth_from_rad"], kw["azimuth_span_rad"],
                                   self.p.ss_max_distance_m, self.p.ss_result_timeout_s,
                                   top_height_m=self.p.top_height_default_m,
                                   lug_front_inset_m=self.p.lug_front_inset_m,
                                   lug_side_inset_m=self.p.lug_side_inset_m)
            if rid is None:
                self._gate_reason = "ss_busy"       # ss が受けなかった
            return rid
        if command == "ss.cancel":
            if self._ss is None:
                return None
            self._ss.cancel(kw["request_id"])
            return "ok"
        if self._arm is None:
            return None
        if command == "arm.start":
            return "ok" if self._arm.start_work(kw["panel_id"], kw.get("side", "front"),
                                               kw.get("depth_known", True)) else None
        if command == "arm.cancel":
            self._arm.cancel_work()
            return "ok"
        if command == "arm.pause":
            self._arm.set_paused(kw["paused"])
            return "ok"
        return None

    # ------------------------------------------------------------------ 読む

    def _read(self, now_ms: float) -> core.Snapshot:
        return core.Snapshot(
            now_ms=now_ms, th=self._th.status() if self._th else None,
            lift=self._lift.status() if self._lift else None,
            ss=self._ss.status() if self._ss else None)

    def _height_readable(self, s: core.Snapshot) -> bool:
        return core._lift_height_readable(s, self.p)

    def _drain(self, snap: core.Snapshot) -> None:
        if self._th is not None:
            for r in self._th.poll_replies():
                self._on_reply(r)
            for r in self._th.poll_results():
                self._on_result(r)
        if self._ss is not None:
            job = self._job
            for r in self._ss.poll_results():
                if job is not None and job.request_id == r.request_id:
                    job.result, job.result_ms = r, snap.now_ms
            for c in self._ss.poll_cleanups():
                if job is not None and job.request_id == c.request_id:
                    job.cleanup = c
        if self._arm is not None:
            self._arm_results.extend(self._arm.poll_results())

    # ------------------------------------------------------------------ th の返事と結果

    def _on_reply(self, r: ThReply) -> None:
        purpose = self._sent.get(r.command_id)
        if purpose is None:
            return
        if purpose == "stop":
            self._stop_id = None
        g = self._goal
        if r.accepted:
            if purpose == "goal" and self._phase == "GOAL" and g.goal_id == r.command_id \
                    and g.stage == "await_reply":
                g.stage = "running"
            elif purpose == "finish" and self._finishing == r.command_id:
                self._to_idle()
            return
        self._th_reject_reason = r.reject_reason
        if purpose == "finish" and self._finishing == r.command_id:
            self._finishing = None
        elif purpose == "abort" and self._abort is not None and self._abort.th_id == r.command_id:
            self._abort.th_done = True        # th の状態で止まっていると分かれば待たずに進む
        elif purpose == "goal" and self._phase == "GOAL" and g.goal_id == r.command_id:
            if r.reject_reason in ("localization_lost", "map_mismatch"):
                self._to_reentry()            # 地図か配置図が古い
            elif g.kind == "waypoint":
                # 中継の候補を th が断った: その候補を「試した」にして次を試す（§2.10）
                if g.stand is not None:
                    g.tried.append(g.stand)
                g.stage, g.arrived, g.reroutes, g.blocked_since = "explore", False, 0, None
            else:
                self._back_to_select()        # 動く指示を拒否: 出し直さず選び直しへ（th は WAIT のまま）
        elif purpose == "turn" and g.stage == "look_turn_wait" and g.turn_id == r.command_id:
            # 旋回が断られたら、同じ目的地を meas.goal で出し直す（見回しは使い切ったものとして数える）
            g.turn_id = None
            if g.look_from == "no_candidate":
                # 候補が無いときの旋回を断られたら、その場で no_path（WP-AUTO-35）
                g.look_from = ""
                g.stage = "look_failed"
            else:
                g.look_from = ""
                g.stage = "send"
            g.blocked_since, g.blocked_active = None, False
        elif purpose == "start":
            self._run_req = False             # PAUSED のまま（もう一度「走行」）
            if r.reject_reason in ("localization_lost", "map_mismatch"):
                self._to_reentry()
        # reroute: 再計算 1 回の失敗として数える（送ったときに数え済み）

    def _on_result(self, r: ThResult) -> None:
        if r.reason == "localization_lost":
            self._reentry_seen = True
        purpose = self._sent.get(r.command_id)
        g = self._goal
        if purpose == "goal" and r.result == "ARRIVED" and g.goal_id == r.command_id:
            g.arrived = True
        elif purpose == "abort" and r.result == "DONE" and self._abort is not None \
                and self._abort.th_id == r.command_id:
            self._abort.th_done = True
        elif purpose == "turn" and r.result in ("DONE", "CANCELLED") and g.turn_id == r.command_id \
                and g.stage == "look_turn_wait":
            # 見回しの旋回が終わったら、同じ目的地を meas.goal で出し直す（§2.10）
            no_candidate = g.look_from == "no_candidate"
            g.turn_id = None
            g.look_from = ""
            if no_candidate and r.result == "CANCELLED":
                g.stage = "look_failed"       # 候補が無いときの旋回が取り消されたら no_path
            elif no_candidate:
                g.stage = "explore_after_look"   # 地図を見直して候補を作り直す（出し直さない）
            else:
                g.stage = "send"
            g.blocked_since, g.blocked_active = None, False
            g.look_since, g.look_entry_pos = None, None

    # ------------------------------------------------------------------ 割り込み・見張り

    def _watch(self, snap: core.Snapshot) -> None:
        """走っている間は毎回 core.drive_watch。止めるなら送り口から meas.stop。"""
        w = core.drive_watch(snap, self.p)
        if not w.stop:
            return
        if w.reason == "lift_drift":
            self._gate_reason = "lift_drift"
        if self._stop_id is None:
            self._stop_id = self._emit("meas.stop", snap)
        if w.reason == "state_unreadable" and self._phase not in ("HALTED", "IDLE"):
            # 決め: 昇降機の高さか腕の状態が読めなくなったら、止めたうえで全体を止める（設計書 §2.1）
            self._halt(core.classify_halt(HaltEvent.LIFT_OR_ARM_UNREADABLE))

    def _interrupts(self, snap: core.Snapshot) -> bool:
        """どの段からでも効く割り込み。True なら、この step で段の処理はしない。

        判定の順（DetailedDesign-auto.md §2.7）: th が IDLE などへ抜けた → IDLE、
        HALTED・REENTRY はそのまま、入り直しが要る → REENTRY、
        th が ESTOP・CARRY・PAUSE → PAUSED。"""
        if self._phase == "IDLE":
            return True
        th = self._th_fresh(snap)
        if th is not None and th.mode not in ("AUTO_MEASURE",) + _TH_HOLD_MODES:
            self._to_idle()                   # 人が抜けた
            return True
        if self._phase in ("HALTED", "REENTRY"):
            return True
        if self._reentry_seen or (th is not None and th.reentry_required):
            self._to_reentry()
            return True
        if (self._phase in _LOWERING_PHASES and not self._lower_done and snap.lift is not None
                and snap.lift.operator_is_human):
            self._pause("human")              # 人が昇降機を操作した（人が優先）
            return True
        if th is not None and self._phase in _ACTIVE_PHASES and (
                th.mode in _TH_HOLD_MODES or th.state == "PAUSE"):
            self._pause("th")                 # th が ESTOP・CARRY・PAUSE の間は PAUSED（原因は th）
        return False

    # ------------------------------------------------------------------ 段の遷移

    def _enter(self, phase: str) -> None:
        self._phase = phase
        self._lower_started: Optional[float] = None
        self._lower_done = False
        self._job: Optional[_SsJob] = None
        self._work_started = False
        self._run_req = False
        self._goal = _Goal()

    def _invalidate_recheck(self) -> None:
        """頼んだ推定の結果が使えなくなる（WP-AUTO-28）。世代を上げるだけ。
        返ってきた結果は _do_recheck で捨てる（スレッドの仕事は止めない）。"""
        self._recheck_epoch += 1

    def _pause(self, cause: str) -> None:
        if self._phase == "PAUSED":
            return
        self._invalidate_recheck()
        self._paused_from, self._paused_cause = self._phase, cause
        job = self._job
        if job is not None and job.request_id and job.cleanup is None:
            self._emit("ss.cancel", request_id=job.request_id)
        self._job = None
        if self._phase == "AT_PANEL" and self._work_started:
            self._emit("arm.pause", paused=True)
        self._phase = "PAUSED"
        self._run_req = False
        if self._goal is not None:      # 一時停止では見回しの数も捨てる（GOAL と同じ）
            self._goal.looks, self._goal.look_since = 0, None
            self._goal.look_from = ""
            self._goal.look_entry_pos = None

    def _resume(self) -> None:
        frm = self._paused_from
        self._run_req = False
        if frm == "AT_PANEL" and self._work_started:
            self._emit("arm.pause", paused=False)
        if frm == "GOAL":
            self._phase = "GOAL"              # 目的地はそのまま続く
        elif frm == "AT_PANEL":
            self._phase = "AT_PANEL"
        else:
            self._enter(frm)                  # 段の頭からやり直す（RECHECK は機体が動いたかもしれない）

    def _halt(self, reason: str) -> None:
        self._invalidate_recheck()
        self._phase = "HALTED"
        self._halt_reason = reason
        self._abort = None
        self._job = None

    def _to_reentry(self) -> None:
        self._invalidate_recheck()
        job = self._job
        if job is not None and job.request_id and job.cleanup is None:
            self._emit("ss.cancel", request_id=job.request_id)
        self._job = None
        self._abort = None
        self._back_wait = []          # 入り直しで配置図を作り直したら背面側の待ちも捨てる
        self._lug_ledger, self._lug_map_id = [], ""   # 地図を作り直したら台帳も捨てる（§2.9）
        self._phase = "REENTRY"

    def _to_idle(self) -> None:
        self._invalidate_recheck()
        job = self._job
        if job is not None and job.request_id and job.cleanup is None:
            self._emit("ss.cancel", request_id=job.request_id)
        if self._phase == "AT_PANEL" and self._work_started:
            self._emit("arm.cancel")
        self._enter("IDLE")
        self._cur, self._queue, self._queue_side, self._cur_side, self._back_wait = "", [], [], "", []
        self._layout_map_id, self._layout_panels, self._core_panels = "", [], {}
        self._lug_ledger, self._lug_map_id = [], ""
        self._rows, self._unseen = [], []
        self._survey_reason = ""
        self._abort = None
        self._halt_reason = ""
        self._th_reject_reason = ""
        self._reentry_seen = False
        self._finishing = None
        self._stop_id = None

    def _back_to_select(self) -> None:
        self._invalidate_recheck()
        self._cur, self._queue, self._queue_side, self._cur_side, self._back_wait = "", [], [], "", []
        self._abort = None
        self._enter("SELECT")

    def _record(self, panel_id: str, result: str, reason: str = "", side: str = "front") -> None:
        rec = PanelResultView(panel_id, result, reason, side)
        for i, r in enumerate(self._results):
            if r.panel_id == panel_id and r.side == side:
                self._results[i] = rec
                return
        self._results.append(rec)

    # --- 調べ物の記録（WP-AUTO-29） ---

    def _diag(self, kind: str, **data) -> None:
        if self._diag_fn is None:
            return
        try:
            data["now_ms"] = self._now
            self._diag_fn(kind, data)
        except Exception:      # noqa: BLE001 記録の失敗で状態機械を止めない
            pass

    def _diag_ss_result(self, job_kind: str, req: Pose, res: SsResult) -> None:
        if self._diag_fn is None:
            return
        self._diag("ss_result", job=job_kind, panel_id=self._cur, side=self._cur_side,
                   reason=res.reason,
                   req_pose={"x": req.x, "y": req.y, "yaw": req.yaw},
                   lugs=[{"x_m": l.x_m, "y_m": l.y_m, "height_m": l.height_m, "conf": l.conf,
                            "ring_yaw_rad": l.ring_yaw_rad,
                            "ring_yaw_std_deg": l.ring_yaw_std_deg}
                         for l in res.lugs])

    def _diag_estimate(self, phase: str, ledger, prev, panels, grid, error: str = "") -> None:
        if self._diag_fn is None:
            return
        if self.p.diag_map:
            self._diag("map", map_id=self._layout_map_id, **_diagmod.grid_to_record(grid))
        self._diag("estimate", phase=phase, panel_id=self._cur, side=self._cur_side,
                   map_id=self._layout_map_id, error=error,
                   ledger=_diagmod.ledger_to_record(ledger),
                   prev=[_diagmod.panel_to_record(p) for p in prev],
                   panels=[_diagmod.panel_to_record(p) for p in (panels or [])])

    def _skip(self, event: SkipEvent, detail: str = "", error: str = "", fresh=()) -> None:
        if self._diag_fn is not None:
            near = []
            before = self._core_panels.get(self._cur)
            if before is not None:
                lim = 2.0 * self.p.recheck_match_max_m
                near = [_diagmod.panel_to_record(pn) for pn in fresh
                        if math.hypot(pn.x - before.x, pn.y - before.y) <= lim]
            self._diag("skip", panel_id=self._cur, side=self._cur_side or "front",
                       event=event.name, reason=core.classify_skip(event), detail=detail,
                       error=error, near_panels=near)
        self._record(self._cur, "SKIPPED", core.classify_skip(event), self._cur_side or "front")
        reason = core.classify_skip(event)
        if reason in ("no_path", "stand_blocked", "top_not_found"):
            # 対象理由で飛ばした訪問を、最初の理由・推定の写しとともに記録する（§2.11）。
            key = (self._cur, self._cur_side or "front")
            if key not in self._retry_retried and not any(
                    (pid, side) == key for pid, side, _, _ in self._retry_skipped):
                self._retry_skipped.append((key[0], key[1], reason,
                                            self._core_panels.get(key[0])))
        self._next_panel()

    def _maybe_queue_back(self) -> None:
        """正面側の AT_PANEL が終わったときに呼ぶ。needs_back が真なら背面側の待ちに足す。
        正面側の AT_PANEL に届かなかった盤には呼ばない（§2.6）。"""
        if self._cur_side != "front" or not self._cur:
            return
        if self._cur in self._back_wait:
            return
        if any(pid == self._cur and side == "back"
               for pid, side in zip(self._queue, self._queue_side)):
            return   # 背面側の試し直しとして待ちに既に入っている（§2.11）。二重に回さない
        panel = self._core_panels.get(self._cur)
        if panel is None:
            return
        need = self._arm.needs_back(panel) if self._arm is not None else core.needs_back(
            panel, self.p.arm_reach_m, self.p.front_approach_min_m, self.p.corner_inset_m)
        if need:
            self._back_wait.append(self._cur)

    def _retry_panel_changed(self, skipped: core.Panel, current: core.Panel) -> bool:
        """top_not_found の飛ばし時と今の盤推定に、再訪するほどの差があるか（§2.11）。"""
        moved = math.hypot(current.x - skipped.x, current.y - skipped.y) >= self.p.skip_retry_moved_m
        yaw_changed = abs(core.angle_diff(current.front_yaw, skipped.front_yaw)) \
            >= math.radians(self.p.skip_retry_yaw_deg)
        return moved or yaw_changed or current.depth_measured != skipped.depth_measured

    def _next_panel(self) -> None:
        self._abort = None
        if self._queue:
            self._cur = self._queue.pop(0)
            self._cur_side = self._queue_side.pop(0) if self._queue_side else "front"
            self._enter("LOWER")
            return
        if self._back_wait:
            # 正面側の訪問をすべて終えた。今の位置から order_back で並べ、背面側へ回り込む
            waiting = [self._core_panels[i] for i in self._back_wait if i in self._core_panels]
            self._back_wait = []
            th = self._snap.th
            cur_xy = (th.x, th.y) if th is not None else (0.0, 0.0)
            order = core.order_back(waiting, cur_xy, self._rows, self.p.panel_depth_max_m,
                                    self.p.stand_distance_min_m, self.p.stand_margin_m)
            if order:
                self._cur, self._queue = order[0], order[1:]
                self._cur_side = "back"
                self._queue_side = ["back"] * len(self._queue)
                self._enter("LOWER")
                return
        # 指定理由で飛ばした訪問を、飛ばした順で必要なものだけ 1 回試し直す（§2.11）。
        targets = []
        for pid, side, reason, skipped_panel in self._retry_skipped:
            key = (pid, side)
            panel = self._core_panels.get(pid)
            if key in self._retry_retried or panel is None:
                continue
            if reason == "top_not_found":
                if skipped_panel is None or not self._retry_panel_changed(skipped_panel, panel):
                    continue
            targets.append((pid, side, reason))
        if targets:
            for pid, side, _ in targets:
                self._retry_retried.add((pid, side))
            names = ", ".join(f"{pid}/{side}({reason})" for pid, side, reason in targets)
            logger.info("飛ばした盤を試し直す: %s", names)
            self._diag("retry_skipped", targets=[{"panel_id": pid, "side": side,
                                                  "reason": reason}
                                                 for pid, side, reason in targets])
            self._cur, self._cur_side = targets[0][:2]
            self._queue = [pid for pid, _, _ in targets[1:]]
            self._queue_side = [side for _, side, _ in targets[1:]]
            self._enter("LOWER")
            return
        self._cur, self._cur_side = "", ""
        self._queue_side = []
        self._enter("FINISH")

    # ------------------------------------------------------------------ 昇降機を下げる

    def _lower_step(self, snap: core.Snapshot, need_origin: bool = False) -> str:
        """下降の命令を 1 つ出す（毎回 gate を通る）。'done' / 'wait' / 'halt' を返す。"""
        if self._lower_started is None:
            self._lower_started = snap.now_ms
        lift = snap.lift
        readable = self._height_readable(snap)
        if readable and lift.at_bottom and (not need_origin or lift.origin_ok is True):
            return "done"
        if snap.now_ms - self._lower_started > self.p.lift_lower_timeout_s * 1000.0:
            self._halt(core.classify_halt(HaltEvent.LIFT_CANNOT_LOWER))
            return "halt"
        if not readable:
            self._gate_reason = "state_unreadable"    # 高さが読めないまま下げない
            return "wait"
        if lift.operator_is_human:
            return "wait"                             # 人が操作している間は自分の命令を出さない
        self._emit(core.CMD_LIFT_LOWER, snap)         # 通らなければ出さない（次の step でまた見る）
        return "wait"

    # ------------------------------------------------------------------ 段の処理

    def _do_idle(self, snap):
        pass

    def _do_halted(self, snap):
        pass

    def _do_reentry(self, snap):
        pass

    def _do_prepare(self, snap):
        """腕と原点: 原点が取れていなければ下端まで下げる（腕・ss の条件は下降と依頼の関門が見る）。"""
        if snap.lift is None:
            self._gate_reason = "state_unreadable"
            return
        if snap.lift.origin_ok is True and self._height_readable(snap):
            self._enter("SURVEY")
            return
        self._lower_step(snap, need_origin=True)

    def _do_select(self, snap):
        pass

    def _do_lower(self, snap):
        if self._lower_step(snap) == "done":
            self._enter("GOAL")

    def _do_finish(self, snap):
        if not self._lower_done and self._lower_step(snap) == "done":
            self._lower_done = True

    def _do_paused(self, snap):
        th = self._th_fresh(snap)
        if th is not None and th.mode in _TH_HOLD_MODES:
            return                          # 非常停止・手押しが解けるまで PAUSED のまま
        if self._paused_cause == "ss_pose":
            self._gate_reason = "camera_pose_unknown"     # 止まっている間ずっと出す
        if self._paused_cause == "th":
            if th is not None and th.state != "PAUSE":
                self._resume()                # th が走り出した（人の「走行」の meas.start が通った）
                return
            if not self._run_req:
                return
            d = core.can_run(snap, self.p)
            if d.kind == "run":
                if self._emit("meas.start", snap) is not None:
                    self._run_req = False
            elif d.kind == "lower_first":
                if snap.lift is not None and snap.lift.operator_is_human:
                    self._run_req = False         # 人が操作した: 自分の命令をやめ、押し直さない（新しい「走行」を待つ）
                    return
                self._lower_step(snap)
            else:
                self._run_req = False
                self._gate_reason = d.reason
        elif self._run_req and snap.lift is not None and snap.lift.operator_is_human is False:
            self._resume()                    # 今の段をやり直す

    # --- ss ---

    def _ss_step(self, snap: core.Snapshot, job: _SsJob) -> Optional[_SsDone]:
        """依頼・結果・後片付けの完了を見て、終わったら _SsDone。途中は None。"""
        p, now = self.p, snap.now_ms
        if job.stage == "send":
            if job.kind == "survey":
                frm, span = -math.pi, 2.0 * math.pi
            else:
                frm, span = -math.pi / 2.0, p.recheck_span_rad
            rid = self._emit(core.CMD_SS_REQUEST, snap, azimuth_from_rad=frm,
                             azimuth_span_rad=span)
            if rid is None:
                return None                   # 出せなかった（関門）。出せるまで待つ
            job.request_id, job.sent_ms, job.th_req = rid, now, snap.th
            job.waited, job.stage = True, "await_result"
            job.result = job.cleanup = job.result_ms = None
            return None
        # 出したあと: 状態の通り道・th の状態を見張る
        if not core._ss_readable(snap, p):
            self._halt(core.classify_halt(HaltEvent.SS_LINK_LOST))
            return None
        th = self._th_fresh(snap)
        if th is not None and th.state != "WAIT":
            job.waited = False
        if job.stage == "await_result":
            if job.result is not None or job.cleanup is not None:
                job.stage, job.cleanup_started_ms = "await_cleanup", now
            elif now - job.sent_ms > p.ss_result_timeout_s * 1000.0 + p.ss_status_stale_ms:
                # ss 自身の時間切れ（部分の結果つき）が先に来るよう、ss の状態の途絶の許容分だけ待つ
                self._emit("ss.cancel", request_id=job.request_id)
                job.timed_out = True
                job.stage, job.cleanup_started_ms = "await_cleanup", now
            else:
                return None
        if job.cleanup is None:
            if now > core.ss_cleanup_deadline_ms(
                    job.result_ms, job.result.cleanup_limit_s if job.result is not None else None,
                    job.cleanup_started_ms, p.ss_cleanup_margin_s, p.ss_cleanup_timeout_s):
                self._halt(core.classify_halt(HaltEvent.SS_CLEANUP_NOT_DONE))
            return None
        if job.cleanup.reason == "human_override" or (
                job.result is not None and job.result.reason == "human_override"):
            self._pause("human")              # 人の操作で中断: PAUSED。人の「走行」で段の頭から
            return None
        if job.timed_out:
            return _SsDone(failure=SkipEvent.SS_TIMEOUT)
        if job.result is not None and core.ss_result_valid(
                job.th_req, th, job.waited, p.ss_pose_tol_m, p.ss_pose_tol_rad):
            return _SsDone(result=job.result, th_req=job.th_req)
        job.attempt += 1                      # 結果を捨てて依頼し直す
        if job.attempt > p.ss_retry_max:
            return _SsDone(failure=SkipEvent.SS_RESULT_UNUSABLE)
        job.stage, job.request_id = "send", None
        return None

    def _do_survey(self, snap):
        if self._job is None:
            self._job = _SsJob("survey")
        done = self._ss_step(snap, self._job)
        if done is None or self._phase != "SURVEY":
            return
        if done.failure is not None:          # 結果が来ない・使えない: 空の配置図（もう一度探せる）
            self._survey_reason = "ss_failed"
            self._set_layout(snap, None, None)
        else:
            rs = done.result.reason
            self._diag_ss_result("survey", Pose(done.th_req.x, done.th_req.y, done.th_req.yaw),
                                 done.result)
            self._survey_reason = "" if rs == "completed" else rs
            self._set_layout(snap, done.result, done.th_req)
        self._enter("SELECT")

    # --- 配置図（金具の道。§2.9） ---

    def _lug_grid(self) -> core.Grid:
        grid = self._th.grid() if self._th else None
        if grid is not None:
            return grid
        # 地図が無いときは分からないマスだけの地図（盤を捨てない。奥行きの見当はつかない）
        return core.Grid(0.5, -25.0, -25.0, 100, 100, [-1] * (100 * 100))

    def _lug_view(self, panel: core.Panel, row_id: str) -> PanelView:
        return PanelView(
            panel_id=panel.panel_id, x=panel.x, y=panel.y, front_yaw=panel.front_yaw,
            width_m=panel.front_length_m, depth_m=2.0 * panel.front_half_m,
            top_height_m=panel.top_height_m, pos_std_m=0.0, yaw_std_deg=0.0, lugs=panel.lugs,
            confident=True, ss_front_known=False, ss_front_yaw=0.0, front_doubt=False,
            row_id=row_id, depth_measured=panel.depth_measured)

    def _set_layout(self, snap, result: Optional[SsResult],
                        th_req: Optional[core.ThStatus]) -> None:
        prev_panels = list(self._core_panels.values())
        prev_by_id = {pn.panel_id: pn for pn in prev_panels}
        self._layout_panels, self._core_panels, self._rows, self._unseen = [], {}, [], []
        self._layout_map_id = th_req.map_instance_id if th_req is not None else (
            snap.th.map_instance_id if snap.th is not None else "")
        if result is None:
            return
        req = Pose(th_req.x, th_req.y, th_req.yaw)
        self._unseen = list(core.unseen_ranges(result.seen_from_rad, result.seen_span_rad,
                                                req.yaw))
        # ID の引き継ぎは estimate_panels が行う（前の盤で渡す。_lug_panels は現在の
        # _core_panels を使うので、ここでは prev を渡し直す）
        map_id = self._layout_map_id
        if map_id != self._lug_map_id:
            self._lug_ledger, self._lug_map_id = [], map_id
        new_lugs = [core.lug_to_map(l, req) for l in result.lugs
                    if l.conf >= self.p.lug_conf_min]
        self._lug_ledger = core.merge_lugs(self._lug_ledger, new_lugs, self.p, first_pose=req)
        grid = self._lug_grid()
        panels = core.estimate_panels(self._lug_ledger, grid, prev_panels, self.p)
        self._diag_estimate("SURVEY", self._lug_ledger, prev_panels, panels, grid)
        cps = []
        for pn in panels:
            if pn.panel_id:
                pid = pn.panel_id
            else:
                self._panel_seq += 1
                pid = f"P{self._panel_seq:03d}"
            cps.append(core.Panel(pid, pn.x, pn.y, pn.front_yaw, pn.front_half_m,
                                  pn.front_length_m, pn.depth_measured, pn.lugs,
                                  pn.top_height_m))
        cps = self._keep_measured(prev_by_id, cps)
        self._rows = core.group_rows(cps, self.p.row_yaw_tol_rad, self.p.row_gap_max_m)
        row_of = {pid: f"R{i + 1}" for i, r in enumerate(self._rows) for pid in r}
        for cp in cps:
            self._layout_panels.append(self._lug_view(cp, row_of.get(cp.panel_id, "")))
            self._core_panels[cp.panel_id] = cp

    # --- GOAL ---

    @staticmethod
    def _outside_map(grid: core.Grid, pose: Pose) -> bool:
        """目的地のマスが地図の外か分からないマスか（§2.10 の中継に入る条件）。"""
        v = core._grid_cell(grid, pose.x, pose.y)
        return v is None or v < 0

    def _needs_explore(self, grid: core.Grid, pose: Pose) -> bool:
        """中継に入るか（§2.10。地図の外か分からない所で、まわりにも空きが無いときだけ）。"""
        return core.needs_explore(grid, pose, self.p)

    def _explore_next(self, snap) -> None:
        """中継の候補を 1 つ選んで出す準備をする（§2.10）。候補が無い・打ち切りは no_path。"""
        g = self._goal
        if g.explore_sent >= self.p.explore_max_goals:
            self._skip(SkipEvent.PATH_NOT_FOUND)    # 打ち切り: 訪問を飛ばす（no_path）
            return
        grid = self._th.grid() if self._th else None
        th = snap.th
        if grid is None or th is None or g.stand_target is None:
            self._skip(SkipEvent.PATH_NOT_FOUND)
            return
        cands = []
        relay_kind = "explore"
        if self._cur_side == "back" and not g.row_back_arrived:
            row_ids = next((r for r in self._rows if self._cur in r), [])
            row_panels = [self._core_panels[i] for i in row_ids
                          if i in self._core_panels]
            if g.row_end_reached is not None and not g.row_back_sent:
                # 列の端の見通しの点に着いてもまだ中継が要る: 次に列の端の裏側の点を試す（§2.10・WP-AUTO-34）。
                # 裏側の点は訪問ごとに 1 回だけ出す（分からないマスでも、地図の範囲の中なら出す。
                # th は走りながら地図を広げて着く）。
                back_pt = core.row_end_back_waypoint(grid, row_panels, g.row_end_reached,
                                                     g.stand_target, g.tried, self.p)
                g.row_end_reached = None    # この見通しの点への裏側の点は試した（出なければ残りの見通しの点へ）
                if back_pt is not None:
                    cands, relay_kind = [back_pt], "row_back"
                    g.row_back_sent = True
            if not cands:
                # 背面側の訪問の中継では、まず列の端の見通しの点を試す（§2.10・WP-AUTO-33）
                cands = core.row_end_waypoints(grid, row_panels, (th.x, th.y),
                                               g.stand_target, g.tried, self.p)
                if cands:
                    relay_kind = "row_end"
        if not cands:
            cands = core.frontier_waypoints(grid, (th.x, th.y), g.stand_target, g.tried, self.p)
        if not cands:
            # 境の候補を出し尽くしたら見通しの候補を試す（§2.10。同じ数え方で数える）
            cands = core.view_waypoints(grid, (th.x, th.y), g.stand_target, g.tried, self.p)
        if not cands:
            # 候補が無いときの見回し（§2.10。WP-AUTO-35）: すぐ no_path にせず、見回しと同じ
            # 回し方で回る（数は path_unknown の見回しと共有する）。使い切ったら no_path。
            if g.looks < self.p.look_max:
                g.looks += 1
                deg = self.p.look_turn_deg if g.looks == 1 else -2.0 * self.p.look_turn_deg
                g.look_angle = math.radians(deg)
                g.look_from = "no_candidate"
                g.stage = "look_turn"
                return
            self._skip(SkipEvent.PATH_NOT_FOUND)    # 試せる候補が無い: 訪問を飛ばす（no_path）
            return
        g.stand, g.kind, g.stage = cands[0], "waypoint", "send"
        g.relay_kind = relay_kind

    def _do_goal(self, snap):
        g = self._goal
        if g.arrived:
            g.arrived = False
            if g.kind == "waypoint":
                # 中継に着いた: RECHECK（ss への依頼）はしない。地図を見直す（§2.10）
                if g.stand is not None:
                    g.tried.append(g.stand)
                # どの列の端の点に着いたか・裏側の点に着いたかを訪問の状態に残す（WP-AUTO-34）
                if g.relay_kind == "row_end":
                    g.row_end_reached = g.stand
                elif g.relay_kind == "row_back":
                    g.row_back_arrived = True
                grid = self._th.grid() if self._th else None
                if grid is not None and g.stand_target is not None \
                        and not self._needs_explore(grid, g.stand_target):
                    if core.stand_blocked(grid, g.stand_target, self.p.footprint_half_m,
                                          self.p.map_occupied_min):
                        self._skip(SkipEvent.STAND_AREA_OCCUPIED)    # 出さずに飛ばす
                        return
                    g.stand, g.kind, g.stage = g.stand_target, "stand", "send"
                else:
                    self._explore_next(snap)
                return
            self._enter("RECHECK")
            return
        if g.stage == "look_failed":
            # 候補が無いときの見回しの旋回を th が断った・取り消した（WP-AUTO-35）
            g.look_from = ""
            self._skip(SkipEvent.PATH_NOT_FOUND)    # その場で no_path
            return
        if g.stage == "explore_after_look":
            # 候補が無いときの見回しのあと（WP-AUTO-35）: 同じ目的地を出し直さず、地図を
            # 見直して中継に入り直す（今の explore の段の入り口と同じ判定。立ち位置が
            # 地図の中の空きになっていれば立ち位置を出す、まだなら候補を作り直す）。
            grid = self._th.grid() if self._th else None
            if grid is not None and g.stand_target is not None \
                    and not self._needs_explore(grid, g.stand_target):
                if core.stand_blocked(grid, g.stand_target, self.p.footprint_half_m,
                                      self.p.map_occupied_min):
                    self._skip(SkipEvent.STAND_AREA_OCCUPIED)    # 出さずに飛ばす
                    return
                g.stand, g.kind, g.stage = g.stand_target, "stand", "send"
            else:
                self._explore_next(snap)
            return
        if g.stage == "explore":
            self._explore_next(snap)
            return
        if g.stage == "plan":
            panel = self._core_panels[self._cur]
            if self._cur_side == "back":
                stand = self._arm.back_stand_pose(panel) if self._arm else core.back_stand_pose(
                    panel, self.p.panel_depth_max_m, self.p.stand_distance_min_m,
                    self.p.stand_margin_m)
            else:
                stand = (self._arm.stand_pose if self._arm else lambda c: core.stand_pose(
                    c, self.p.stand_distance_min_m, self.p.stand_margin_m))(panel)
            grid = self._th.grid() if self._th else None
            if grid is not None and core.stand_blocked(grid, stand, self.p.footprint_half_m,
                                                       self.p.map_occupied_min):
                self._skip(SkipEvent.STAND_AREA_OCCUPIED)    # 出さずに飛ばす
                return
            g.stand_target = stand
            if grid is not None and self._needs_explore(grid, stand):
                # 立ち位置が地図の外か分からない所でまわりにも空きが無い: 中継に入る（§2.10）
                self._explore_next(snap)
            else:
                g.stand, g.kind, g.stage = stand, "stand", "send"
        if g.stage == "send":
            cid = self._emit("meas.goal", snap, map_instance_id=self._layout_map_id,
                             x=g.stand.x, y=g.stand.y, yaw=g.stand.yaw)
            if cid is not None:
                if g.kind == "waypoint":
                    g.explore_sent += 1
                g.goal_id, g.stage = cid, "await_reply"
                # 目的地を出したときの位置が起点になる（§2.10「止まっては進む」。WP-AUTO-23）
                if snap.th is not None:
                    g.progress_anchor_pos = (snap.th.x, snap.th.y)
            return
        if g.stage == "look_turn":
            cid = self._emit("meas.turn", snap, angle_rad=g.look_angle)
            if cid is not None:
                g.turn_id, g.stage = cid, "look_turn_wait"
            return
        if g.stage != "running":
            return
        th = self._th_fresh(snap)
        if th is None or th.state != "BLOCKED":
            g.blocked_since = None
            g.blocked_active = False
            return
        if not g.blocked_active:
            # BLOCKED に入った。起点（目的地を出した所）から累計で progress_min_m 以上
            # 進んでいれば、経路の再計算の回数を 0 に戻し、起点を今の位置にする（§2.10。
            # WP-AUTO-23。BLOCKED の間ごとに見ると 2〜3 cm ずつの進みを「進んでいない」
            # と数えてしまうため、累計で見る）。
            pos = (th.x, th.y)
            if g.progress_anchor_pos is not None and math.hypot(
                    pos[0] - g.progress_anchor_pos[0], pos[1] - g.progress_anchor_pos[1]) \
                    >= self.p.progress_min_m - 1e-9:
                g.reroutes = 0
                g.progress_anchor_pos = pos
            g.blocked_active = True
            # th の BLOCKED の理由で分ける（§2.10「th の BLOCKED の理由」。WP-AUTO-19）
            reason = th.blocked_reason or ""
            if reason == "goal_obstacle":
                if g.kind == "waypoint":
                    self._abort = _Abort("explore_next")   # 止めて次の候補を試す
                else:
                    self._abort = _Abort("stand_blocked")  # 止めて stand_blocked で飛ばす
                return
            if reason == "corner_obstacle" and g.kind == "waypoint":
                self._abort = _Abort("explore_next")
                return
            # corner_obstacle（立ち位置）は経路の再計算として数える（下の数え方に落とす）。
            # path_unknown は「止まっては進む」の数え方（progress_min_m）のまま、
            # path_blocked・空（古い th）は今までどおり。
        # 見回し（§2.10。WP-AUTO-20）: path_unknown が look_wait_s 続き、進んでいなければ
        # meas.abort -> meas.turn -> DONE で同じ目的地を出し直す。look_max 回まで。
        if (th.blocked_reason or "") == "path_unknown":
            pos = (th.x, th.y)
            if g.look_since is None:
                g.look_since, g.look_entry_pos = snap.now_ms, pos
            elif g.look_entry_pos is not None and math.hypot(
                    pos[0] - g.look_entry_pos[0], pos[1] - g.look_entry_pos[1]) \
                    >= self.p.progress_min_m - 1e-9:
                g.look_since, g.look_entry_pos = snap.now_ms, pos   # 進んでいれば計り直す
            if g.look_since is not None and g.looks < self.p.look_max \
                    and snap.now_ms - g.look_since >= self.p.look_wait_s * 1000.0:
                g.looks += 1
                deg = self.p.look_turn_deg if g.looks == 1 else -2.0 * self.p.look_turn_deg
                g.look_angle = math.radians(deg)
                g.look_from = "path_unknown"
                g.look_since, g.look_entry_pos = None, None
                g.blocked_since = None
                self._abort = _Abort("look")
                return
        else:
            g.look_since, g.look_entry_pos = None, None
        if g.blocked_since is None:
            g.blocked_since = snap.now_ms
        elif snap.now_ms - g.blocked_since >= self.p.blocked_wait_s * 1000.0:
            if g.reroutes < self.p.reroute_max:
                if self._emit("meas.reroute", snap) is not None:
                    g.reroutes += 1
                    g.blocked_since = snap.now_ms
            elif g.kind == "waypoint":
                # 中継の経路が解けない: 止めてから次の候補を試す（§2.10）
                self._abort = _Abort("explore_next")
            else:
                self._abort = _Abort("no_path")       # 解けない: 止めて（meas.abort）飛ばす

    # --- RECHECK ---

    def _do_recheck(self, snap):
        pend = self._recheck_pending
        if pend is not None:
            # WP-AUTO-28: 推定を頼んだあとの待ち。状態機械は回り続ける（RECHECK のまま）。
            if pend.epoch != self._recheck_epoch or pend.panel_id != self._cur \
                    or pend.side != (self._cur_side or "front") or pend.map_id != self._layout_map_id:
                self._recheck_pending = None   # 頼んだときと違う: 結果を捨てる
            else:
                if snap.now_ms - pend.submitted_ms > self.p.estimate_timeout_s * 1000.0:
                    self._recheck_pending = None   # 遅れて返った結果は捨てる
                    self._diag_estimate("RECHECK", pend.ledger, pend.prev, None,
                                        self._lug_grid(), error="timeout")
                    self._skip(SkipEvent.TOP_NOT_FOUND, detail="estimate_timeout")
                    return
                done, result = self._estimate_proxy.poll(pend.handle)
                if not done:
                    return                       # RECHECK のまま待つ（関門の見張りは step の先で続く）
                self._recheck_pending = None
                if isinstance(result, Exception):
                    err = f"{type(result).__name__}: {result}"
                    self._diag_estimate("RECHECK", pend.ledger, pend.prev, None,
                                        self._lug_grid(), error=err)
                    self._skip(SkipEvent.TOP_NOT_FOUND, detail="estimate_exception", error=err)
                    return
                self._apply_recheck_panels(result, pend.prev, pend.ledger)
                return
        if self._job is None:
            self._job = _SsJob("recheck")
        done = self._ss_step(snap, self._job)
        if done is None or self._phase != "RECHECK":
            return
        if done.failure is not None:
            self._skip(done.failure)                  # ss_failed
            return
        res = done.result
        if res.reason == "ss_rejected":
            self._skip(SkipEvent.SS_TIMEOUT)          # ss が依頼を断った: 飛ばす（ss_failed）
            return
        if res.reason == "camera_too_low":
            self._skip(SkipEvent.CAMERA_TOO_LOW)
            return
        if res.reason == "ceiling_unknown":
            self._skip(SkipEvent.CEILING_UNKNOWN)
            return
        if res.reason == "camera_pose_unknown":
            self._pause("ss_pose")                    # 後片付けは済んでいる。飛ばさず、人の「走行」で頭から
            self._gate_reason = "camera_pose_unknown"
            return
        req = Pose(done.th_req.x, done.th_req.y, done.th_req.yaw)
        self._diag_ss_result("recheck", req, res)
        # §2.9。台帳に足して作り直す（正面側・背面側とも同じ）。ss の矩形は使わない。
        self._recheck_lug(req, res)

    def _recheck_lug(self, req: Pose, res: SsResult) -> None:
        """背面側・正面側とも同じ（§2.9）。台帳に足して作り直し、引き継いだ ID の盤が
        あればその盤（無ければ top_not_found）。背面側で奥の金具が見えて
        depth_measured が真になれば奥の点を測る。偽のままなら top_not_found
        （背面側の点は「届かず」）。
        着いたあとの位置合わせは盤前の作業の側が直接制御の動きで行う（Spec-auto.md §1）。
        立ち位置を求め直しても目的地は出し直さず、そのまま盤前の作業へ進む。"""
        map_id = self._layout_map_id
        if map_id != self._lug_map_id:
            self._lug_ledger, self._lug_map_id = [], map_id
        new_lugs = [core.lug_to_map(l, req) for l in res.lugs
                    if l.conf >= self.p.lug_conf_min]
        self._lug_ledger = core.merge_lugs(self._lug_ledger, new_lugs, self.p, first_pose=req)
        prev = list(self._core_panels.values())
        if self._estimate_proxy is not None:
            # WP-AUTO-28: 推定を頼むだけ。RECHECK のまま待つ（結果は _apply_recheck_panels）。
            ledger_copy = list(self._lug_ledger)
            grid = self._lug_grid()
            params = self.p
            handle = self._estimate_proxy.submit(
                lambda: core.estimate_panels(ledger_copy, grid, prev, params))
            self._recheck_pending = _RecheckPending(
                handle=handle, panel_id=self._cur, side=self._cur_side or "front",
                map_id=self._layout_map_id, epoch=self._recheck_epoch,
                submitted_ms=self._now, prev=prev, ledger=ledger_copy)
            return
        panels = core.estimate_panels(self._lug_ledger, self._lug_grid(), prev, self.p)
        self._apply_recheck_panels(panels, prev, self._lug_ledger)

    def _apply_recheck_panels(self, panels, prev, ledger=()) -> None:
        """推定の結果を受けて配置図を作り直す（今まで _recheck_lug の後半）。"""
        self._diag_estimate("RECHECK", ledger, prev, panels, self._lug_grid())
        prev_by_id = {pn.panel_id: pn for pn in prev}
        # 作り直した盤のうち、ID を引き継いだ盤は新しい値で置き換え、新しく出た盤は
        # 新しい ID を付けて足す（SURVEY と同じ）。作り直しで出なくなった盤は、
        # 選択と回る順・結果がその ID を持っているので前の値のまま残す。
        # 列（group_rows）も作り直して配信し直す。回る順（待ちの並び）は変えない。
        # 奥行きが測れた盤を、奥行きの測れていない推定で置き換えない（WP-AUTO-27）。
        fresh = []
        for pn in panels:
            if pn.panel_id:
                fresh.append(core.Panel(pn.panel_id, pn.x, pn.y, pn.front_yaw, pn.front_half_m,
                                        pn.front_length_m, pn.depth_measured, pn.lugs,
                                        pn.top_height_m))
            else:
                self._panel_seq += 1
                fresh.append(core.Panel(f"P{self._panel_seq:03d}", pn.x, pn.y, pn.front_yaw,
                                        pn.front_half_m, pn.front_length_m, pn.depth_measured,
                                        pn.lugs, pn.top_height_m))
        fresh = self._keep_measured(prev_by_id, fresh)
        # 今の盤の判定は残した前の値で見る（WP-AUTO-27）
        cur = next((pn for pn in fresh if pn.panel_id == self._cur), None)
        if cur is None:
            self._skip(SkipEvent.TOP_NOT_FOUND, detail="no_inherited_id", fresh=fresh)
            return
        if self._cur_side == "back" and not cur.depth_measured:
            self._skip(SkipEvent.TOP_NOT_FOUND, detail="back_depth_not_measured", fresh=fresh)
            return
        fresh_ids = {pn.panel_id for pn in fresh}
        for pn in fresh:
            self._core_panels[pn.panel_id] = pn
        # 作り直しで出なくなった盤は _core_panels に残る（前の値のまま消さない）
        all_panels = [self._core_panels[pid] for pid in self._ordered_pids(fresh)]
        self._rows = core.group_rows(all_panels, self.p.row_yaw_tol_rad, self.p.row_gap_max_m)
        row_of = {pid: f"R{i + 1}" for i, r in enumerate(self._rows) for pid in r}
        views = []
        for pn in all_panels:
            views.append(self._lug_view(pn, row_of.get(pn.panel_id, "")))
        self._layout_panels = views
        self._enter("AT_PANEL")

    @staticmethod
    def _keep_measured(prev_by_id: Dict[str, core.Panel],
                         fresh: List[core.Panel]) -> List[core.Panel]:
        """奥行きが測れた前の盤を、測れていない推定で置き換えない（WP-AUTO-27）。

        前の盤（ID を引き継いだ盤）が depth_measured 真で新しい盤が偽なら、前の値
        （中心・向き・幅・奥行き・lugs・高さすべて）のまま残す。前が偽で新しいのが真、
        どちらも真、どちらも偽は今までどおり新しい値で置き換える。"""
        out = []
        for pn in fresh:
            old = prev_by_id.get(pn.panel_id)
            out.append(old if (old is not None and old.depth_measured
                               and not pn.depth_measured) else pn)
        return out

    def _ordered_pids(self, fresh: List[core.Panel]) -> List[str]:
        """配置図の盤の並び（今あった順に、新しい盤を末尾に足す）。"""
        ids = [v.panel_id for v in self._layout_panels]
        for pn in fresh:
            if pn.panel_id not in ids:
                ids.append(pn.panel_id)
        return ids

    # --- AT_PANEL ---

    def _do_at_panel(self, snap):
        if not self._work_started:
            cur_panel = self._core_panels.get(self._cur)
            depth_known = cur_panel.depth_measured if cur_panel is not None else True
            if core._mechanism_absent(snap, self.p) or self._emit(
                    "arm.start", snap, panel_id=self._cur, side=self._cur_side or "front",
                    depth_known=depth_known) is None:
                self._maybe_queue_back()       # 正面側の AT_PANEL が終わった（測定機構なしの道）
                self._skip(SkipEvent.MECHANISM_ABSENT)   # 測定機構なしの道（設計書 §2.3）
                return
            self._work_started = True
            return
        lift = snap.lift
        if lift is None or lift.arm_link_ok is not True:
            self._halt(core.classify_halt(HaltEvent.ARM_LINK_LOST))   # 腕が出ている間に通信できない
            return
        for r in list(self._arm_results):
            if r.panel_id != self._cur:
                continue
            self._arm_results.remove(r)
            if r.result == "DONE":
                self._maybe_queue_back()       # 正面側の AT_PANEL が終わった
                # 点ごとの結果を短く書く（DetailedDesign-panel.md §2.4。ArmResult.points）
                reason = " ".join(f"{n}={v}" for n, v in r.points) if r.points else ""
                self._record(self._cur, "DONE", reason, self._cur_side or "front")
                if self._diag_fn is not None:
                    self._diag("panel_points", panel_id=self._cur,
                               side=self._cur_side or "front", points=list(r.points))
                self._next_panel()
            elif r.result == "SKIPPED":
                self._maybe_queue_back()
                self._skip(SkipEvent.ARM_SPACE_BLOCKED, detail=getattr(r, "detail", ""))
            elif r.result == "HALT":
                self._halt(core.classify_halt(HaltEvent.ARM_STUCK))
            return

    # --- 中止 ---

    def _abort_step(self, snap: core.Snapshot) -> None:
        """人の「中止」・経路が解けない（no_path）の流れ。meas.abort の結果を待ってから次へ進む。"""
        a = self._abort
        if a.stage == "th":
            if a.th_id is None and not a.th_done:
                th = self._th_fresh(snap)
                if th is not None and th.state in _RUNNING + ("PAUSE",):
                    a.th_id = self._emit("meas.abort", snap)
                    if a.th_id is None:
                        return
                else:
                    a.th_done = True          # すでに止まっている（目的地を持っていない）
            if not a.th_done:
                return
            if a.kind == "look":
                # 見回し: abort で止まった（th は WAIT）。次に meas.turn を出す（§2.10）
                self._abort = None
                g = self._goal
                g.stage = "look_turn"
                g.blocked_since, g.blocked_active = None, False
                return
            if a.kind == "explore_next":
                # 行けなかった中継の候補を「試した」にして、GOAL のまま次を試す（§2.10）
                g = self._goal
                if g.stand is not None:
                    g.tried.append(g.stand)
                self._abort = None
                g.stage, g.arrived, g.reroutes, g.blocked_since = "explore", False, 0, None
                return
            if a.kind == "stand_blocked":
                # 着く所に物がある立ち位置は飛ばす（WP-AUTO-19。abort のあと）
                self._skip(SkipEvent.STAND_AREA_OCCUPIED)   # stand_blocked
                return
            if a.kind == "no_path":
                self._skip(SkipEvent.PATH_NOT_FOUND)
                return
            a.stage = "ss"
        if a.stage == "ss":
            job = self._job
            if job is not None and job.request_id and job.cleanup is None:
                if not a.ss_cancel_sent:
                    self._emit("ss.cancel", request_id=job.request_id)
                    a.ss_cancel_sent, a.ss_cancel_ms = True, snap.now_ms
                if snap.now_ms - a.ss_cancel_ms > self.p.ss_cleanup_timeout_s * 1000.0:
                    self._halt(core.classify_halt(HaltEvent.SS_CLEANUP_NOT_DONE))
                return
            a.stage = "arm"
        if a.stage == "arm":
            if self._work_started:
                if not a.arm_cancel_sent:
                    self._emit("arm.cancel")
                    a.arm_cancel_sent = True
                if not any(r.result == "CANCELLED" for r in self._arm_results):
                    return                    # 腕の格納を待つ
                self._arm_results = [r for r in self._arm_results if r.result != "CANCELLED"]
            self._back_to_select()
