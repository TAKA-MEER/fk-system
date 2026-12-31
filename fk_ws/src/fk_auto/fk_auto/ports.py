"""口（DetailedDesign-auto.md §1.3）の抽象と NoMechanism。

ROS 2 にも通信にも触れない（rclpy・ROS のメッセージ型を import しない）。
本物（RosThPort ほか）と偽物（fakes.py）は同じ形で差し替える。時刻はどの口も読まない
（Runner が step(now_ms) で受けた時刻だけが動く。偽物は advance(now_ms) で進める）。

口とのやり取りの形（WP-AUTO-03 段階 A で決めた）:
- 読むもの: status() など。分からないものは None（Runner は「読めない」として扱う）。
- 出すもの: send()・lower()・request() など。**Runner の送り口（_emit）だけが呼ぶ**。
- 出来事（th の返事と結果・ss の結果と後片付けの完了・測定機構の結果）は、口に溜めておき、
  Runner が step のたびに poll_*() で取り出す（取り出したら口からは消える）。
"""
from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import List, Optional, Tuple

from fk_auto import core


# ---------------------------------------------------------------------------
# 出来事の型
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class ThReply:
    """/measure/command の応答（受けたか・拒否の理由キー）。"""
    command_id: str
    accepted: bool
    reject_reason: str = ""
    mode: str = ""
    state: str = ""


@dataclass(frozen=True)
class ThResult:
    """/measure/result（受けた指示の終わり。result は ARRIVED / DONE / CANCELLED）。"""
    command_id: str
    command: str
    result: str
    reason: str = ""


@dataclass(frozen=True)
class SsResult:
    """ss の結果（依頼した時点の機体基準）。reason は ss の名前のまま（completed・timeout など）。"""
    request_id: str
    reason: str
    panels: Tuple[core.SsRect, ...] = ()
    seen_from_rad: Tuple[float, ...] = ()
    seen_span_rad: Tuple[float, ...] = ()
    cleanup_limit_s: Optional[float] = None   # 後片付けの完了を待ってよい上限（s）。None は知らされていない
    lugs: Tuple[core.SsLug, ...] = ()         # 拾った吊り金具（§2.9。依頼した時点の機体基準）


@dataclass(frozen=True)
class SsCleanup:
    """ss の後片付けの完了。reason は結果の reason と同じ。"""
    request_id: str
    reason: str
    lift_restored: bool = True


@dataclass(frozen=True)
class ClearanceResult:
    """腕が振れる範囲の問い合わせの結果（th CheckArmClearance。DetailedDesign-witness.md §1.1）。

    side は LEFT / RIGHT / CURRENT。result は CLEAR / BLOCKED / UNKNOWN（UNKNOWN は
    塞がっているのと同じに扱う）。
    """
    request_id: str
    side: str
    result: str
    unknown_reason: str = ""


@dataclass(frozen=True)
class ArmResult:
    """盤前の作業の結果。result は DONE / SKIPPED（reason は arm_space_blocked）/ HALT（reason は
    arm_stuck）/ CANCELLED（Runner が中止を渡し、腕を格納し終えた）。points は (名前, 結果) の並び
    (DetailedDesign-panel.md §2.4)。"""
    panel_id: str
    result: str
    reason: str = ""
    points: Tuple[Tuple[str, str], ...] = ()
    detail: str = ""   # 何で塞がったか（WP-PANEL-05。Runner の diag の skip の detail へ渡す）


# ---------------------------------------------------------------------------
# 口
# ---------------------------------------------------------------------------

class ThPort(ABC):
    """th の口。指示は非同期（返事は後で poll_replies に来る）。"""

    @abstractmethod
    def status(self) -> Optional[core.ThStatus]:
        """/measure/status の最後の値（read_ms は受けた時刻）。まだ読めていなければ None。"""

    @abstractmethod
    def grid(self) -> Optional[core.Grid]:
        """/map の最後の値。無ければ None。"""

    @abstractmethod
    def send(self, command_id: str, command: str, map_instance_id: str = "",
             x: float = 0.0, y: float = 0.0, yaw: float = 0.0,
             angle_rad: float = 0.0, side: str = "", distance_m: float = 0.0) -> None:
        """meas.* を出す。Runner の送り口だけが呼ぶ。angle_rad は meas.turn の旋回量、
        side・distance_m は meas.translate の並進量（FORWARD / BACKWARD・正）。"""

    @abstractmethod
    def poll_replies(self) -> List[ThReply]: ...

    @abstractmethod
    def poll_results(self) -> List[ThResult]: ...

    def check_clearance(self, request_id: str, sides: Tuple[str, ...],
                        region: Tuple[float, float, float, float]) -> None:
        """腕が振れる範囲の問い合わせを出す（WP-WIT-02 の本物。既定は何もしない）。

        sides は LEFT / RIGHT / CURRENT のいくつか。region は (x0, x1, y0, y1)。
        結果は poll_clearances() で取り出す。
        """
        pass

    def poll_clearances(self) -> List[ClearanceResult]:
        """問い合わせの結果。既定は何も返さない（WP-WIT-02 の本物が置く）。"""
        return []


class LiftPort(ABC):
    @abstractmethod
    def status(self) -> Optional[core.LiftStatus]:
        """昇降機・腕の状態（DetailedDesign-auto.md §1.3）。口が無い・読めないなら None。"""

    @abstractmethod
    def lower(self) -> None:
        """下降の命令を 1 つ出す（下端に着くまで 1 step ごとに送り続ける）。"""

    @abstractmethod
    def stop(self) -> None:
        """昇降機を止める（Runner は今のところ使わない。口の抽象として持つ）。"""

    def goto(self, target_mm: float, new: bool = False) -> None:
        """昇降機を目標の高さへ動かす指示を出す（WP-WIT-02 の本物。既定は何もしない）。

        昇降機の口の ``goto`` の決まり（DetailedDesign-panel.md §2.2）:
        ``goto(target)`` は同じ行き先なら、結果（着いた・着かなかった）が出たあとも
        新しい指示にしない（結果をそのまま返す。呼び続けてよい）。行き先が変わったとき・
        ``stop()`` のあと・明示的に ``goto(target, new=True)`` で呼ばれたときだけ
        新しい指示（新しい ``press``）にする。上げ戻し・上げ直しは、その意図の
        最初の 1 回だけ ``new=True`` で出す。
        """
        pass

    def goto_status(self) -> Optional[str]:
        """goto の状態（ARRIVED / NOT_ARRIVED / PREEMPTED / None）。既定は None。"""
        return None

    def goto_reason(self) -> Optional[str]:
        """自分の goto が NOT_ARRIVED で終わったときの昇降部の理由（CEILING_STALE など）。
        終わっていない・読めないときは None。既定は None（今の振る舞いを変えない）。"""
        return None

    def ceiling_ok(self) -> Optional[bool]:
        """昇降部の状態で天井の距離計の値が読めるか（``ceiling.ok``）。
        読めない・分からないときは None。既定は None。"""
        return None


class SsPort(ABC):
    @abstractmethod
    def status(self) -> Optional[core.SsStatus]:
        """ss の状態（state は IDLE / RUNNING / CLEANING。read_ms は受けた時刻）。"""

    @abstractmethod
    def request(self, azimuth_from_rad: float, azimuth_span_rad: float, max_distance_m: float,
                time_limit_s: float, top_height_m: float, lug_front_inset_m: float,
                lug_side_inset_m: float) -> Optional[str]:
        """依頼を出す。受け付けられなければ None（ss が拒否した）。受けたら依頼の ID。"""

    @abstractmethod
    def cancel(self, request_id: str) -> None: ...

    @abstractmethod
    def poll_results(self) -> List[SsResult]: ...

    @abstractmethod
    def poll_cleanups(self) -> List[SsCleanup]: ...


class ArmPort(ABC):
    """測定機構の口。"""

    @abstractmethod
    def stand_pose(self, panel: core.Panel) -> core.Pose:
        """盤ごとの立ち位置（最初の版は core.stand_pose を呼ぶ）。"""

    @abstractmethod
    def back_stand_pose(self, panel: core.Panel) -> core.Pose:
        """背面側の立ち位置（最初の版は core.back_stand_pose を呼ぶ）。"""

    @abstractmethod
    def needs_back(self, panel: core.Panel) -> bool:
        """背面側の訪問が要るか（最初の版は core.needs_back を呼ぶ）。"""

    @abstractmethod
    def arm_stowed(self) -> Optional[bool]:
        """腕が格納位置か（None は読めない）。Runner は昇降機の状態（LiftStatus）から読むので、
        今のところ使わない。"""

    @abstractmethod
    def start_work(self, panel_id: str, side: str = "front", depth_known: bool = True) -> bool:
        """盤前の作業を始める。side は訪問の側（front / back）。depth_known は奥行きが
        分かっているか（§2.9。正面側で奥行きが分からなければ手前の 2 隅だけ測る）。
        受けなければ False。"""

    @abstractmethod
    def cancel_work(self) -> None:
        """中止（腕を格納してから止める）。格納し終えたら ArmResult(CANCELLED) を返す。"""

    @abstractmethod
    def set_paused(self, paused: bool) -> None:
        """一時停止・再開を知らせるだけ。どうするかは測定機構の側（DetailedDesign-auto.md §2.2）。"""

    @abstractmethod
    def poll_results(self) -> List[ArmResult]: ...


class ArmCtlPort(ABC):
    """腕の制御器の口（DetailedDesign-witness.md §1.1。新しい）。"""

    @abstractmethod
    def status(self) -> Optional[core.ArmCtlStatus]:
        """繋がっているか・状態の最後の値（読めた時刻付き）。繋がっていなければ None。"""

    @abstractmethod
    def goto(self, pos: str) -> None:
        """腕を起こす（deploy）か格納する（stow）。"""

    @abstractmethod
    def measure(self, range_target_mm: float, lower_max_mm: float, measure_id: int) -> None:
        """測定の流れを始める（大まかに下げる → 当てる → 保存 → 先端を上げる → 上げ戻す）。

        measure_id は指示ごとに増やす正の整数（{"t":"measure","id":…} で渡る）。
        状態の meas_id がこの id のときだけ result を読む（前の結果と取り違えないため）。
        """

    @abstractmethod
    def stop(self) -> None:
        """腕と先端を止める。"""

    # WAIVER(demo): W-4 格納の確かめ（DetailedDesign-witness.md §8.2）。
    @abstractmethod
    def stow_confirm(self) -> None:
        """人が腕が格納位置にあることを目で確かめたことを伝える（IDLE でも可）。"""


class NoMechanism(ArmPort):
    """最初の版の測定機構の口（測定機構なし）。作業を受けない。"""

    def __init__(self, params: Optional[core.Params] = None):
        self._p = params or core.Params()

    def stand_pose(self, panel: core.Panel) -> core.Pose:
        return core.stand_pose(panel, self._p.stand_distance_min_m, self._p.stand_margin_m)

    def back_stand_pose(self, panel: core.Panel) -> core.Pose:
        return core.back_stand_pose(panel, self._p.panel_depth_max_m,
                                    self._p.stand_distance_min_m, self._p.stand_margin_m)

    def needs_back(self, panel: core.Panel) -> bool:
        return core.needs_back(panel, self._p.arm_reach_m, self._p.front_approach_min_m,
                               self._p.corner_inset_m)

    def arm_stowed(self) -> Optional[bool]:
        return True   # 腕は無い（腕の条件は満たしているとみなす。Spec-auto.md §7）

    def start_work(self, panel_id: str, side: str = "front", depth_known: bool = True) -> bool:
        return False

    def cancel_work(self) -> None:
        pass

    def set_paused(self, paused: bool) -> None:
        pass

    def poll_results(self) -> List[ArmResult]:
        return []
