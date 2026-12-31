"""偽の口と th のモデル（ROS 2 なし。DetailedDesign-auto.md §6）。

どれも時刻を読まない。時刻は advance(now_ms) の引数だけで進む（ID はカウンタ。乱数・uuid・
time は使わない）。ThModel は段階 B で fake_th ノード（FakeThNode）も使うので、ROS にも時計にも
触れない。
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Callable, Deque, Dict, List, Optional, Tuple

from fk_auto import core
from fk_auto.ports import (ArmCtlPort, ArmPort, ArmResult, ClearanceResult, LiftPort, SsCleanup,
                           SsPort, SsResult, ThPort, ThReply, ThResult)

# ---------------------------------------------------------------------------
# ThModel（th の振る舞いの ROS なしのモデル）
# ---------------------------------------------------------------------------
# 正: th Spec-modes.md SM-3.1.2-120〜-142・th DetailedDesign-measure.md §3.1〜§3.3。
#
# 簡略化（段階 A。モデルが持たないもの）:
# - 状態は WAIT・NAV・ALIGN・BLOCKED・PAUSE が基本。ADJUST は turn_time_ms・status_lag_ms を付けたときだけ出る。AT_PANEL はある。
#   meas.translate・set_limits・done は state_not_accepting で拒否する。meas.turn は
#   AUTO_MEASURE/WAIT で受けて向きを変え DONE を返す（WP-AUTO-20 の見回し用）。
# - 非常停止・手押し（th §6・Spec-modes §6）は、モードごと ESTOP・CARRY（状態 NONE）で表す。
#   目的地は持ったまま結果を出さず、解除すると AUTO_MEASURE/PAUSE に戻る。
# - 自己位置を見失ったとき（-142）は ESTOP に落とし、目的地を CANCELLED + localization_lost
#   で取り消して reentry_required を立てる。
# - 手前の経路の確かめ・角の円の障害物は、試験用の旗（blocked・corner_obstacle）で作る。
#
# 指示の拒否の順（th §3.4 の /measure/command の判定の順）:
#   1. meas. 以外・command_id が空・未知の meas.* -> bad_argument（重複の id もここ）
#   2. 版の合う生存確認が一度も無い（かつ版違いの受信がある）-> version_mismatch
#   3. 生存確認が途絶えている -> link_lost
#   4. 状態に応じた拒否（このファイルの _reject_by_state）

KNOWN_UNSUPPORTED = ("meas.set_limits", "meas.done")
RUNNING_STATES = ("NAV", "ALIGN", "BLOCKED")


class ThModel:
    def __init__(self, interface_version: str = "1", measure_link_timeout_ms: float = 1000,
                 status_period_ms: float = 100, nav_time_ms: float = 1000,
                 command_latency_ms: float = 0, grid: Optional[core.Grid] = None,
                 departure_check_m: float = 0.689, departure_inner_check_m: float = 0.589,
                 stop_and_go_ms: float = 0.0,
                 stop_and_go_count: int = 0,
                 yaw_blocked_yaw: Optional[float] = None,
                 yaw_blocked_tol_rad: float = 0.1,
                 turn_time_ms: float = 0,
                 status_lag_ms: float = 0,
                 arrive_yaw_err_rad: float = 0,
                 idle_yaw_drift_rad_per_s: float = 0.0,
                 turn_done_jolt_rad: float = 0.0,
                 turn_done_jolt_count: int = 1,
                 turn_done_jolt_delay_ms: float = 100.0,
                 grid_after_turn: Optional[core.Grid] = None):
        # 旋回のあと地図を広げる選び（WP-AUTO-35）。meas.turn が DONE で終わったら、
        # 与えた「広がったあとの地図」に差し替える。既定 None は差し替えない（今のまま）。
        # 試験が途中で書き換えてよい（いつ広げるかを場面ごとに選ぶ）。
        self.grid_after_turn = grid_after_turn
        # 旋回の DONE のあとの向きの揺れ（WP-PANEL-07）。既定 0 は揺れない。
        # 旋回の DONE を返した時点で turn_done_jolt_rad が 0 でなければ、その
        # turn_done_jolt_delay_ms 後に向きがこの量（rad）だけずれる。本物の th は旋回の
        # 「済み」を返した 0.1 秒後に 0.024 rad 動いた（sim。止まりぎわの揺れ・自己位置の跳び）。
        # 揺れる回数は turn_done_jolt_count（0 は毎回）。rad は試験が途中で書き換えてよい。
        self.turn_done_jolt_rad = turn_done_jolt_rad
        self.turn_done_jolt_count = turn_done_jolt_count
        self.turn_done_jolt_delay_ms = turn_done_jolt_delay_ms
        self._jolts_armed = 0
        self._jolt_due: Optional[Tuple[float, float]] = None   # (時刻, 量)
        # 止まっている間の向きの推定の流れ（WP-PANEL-06）。既定 0 は今までどおり流れない。
        # 盤前（AT_PANEL の WORKING・AUTO_MEASURE の WAIT）で止まっているあいだだけ、
        # 自己位置の向きがこの速さ（rad/s）で流れる。旋回・並進の最中（ADJUST）は流さない。
        # 本物の th は昇降機を上げる約 24 秒の間に 0.025 rad 流れた（sim）。
        self.idle_yaw_drift_rad_per_s = idle_yaw_drift_rad_per_s
        # 旋回の所要時間（WP-WIT-01）。既定 0 は今までどおり次にすぐ終わる。
        # AT_PANEL の ADJUST を見える場面ではこれを長くする。
        self.turn_time_ms = turn_time_ms
        # meas.goal で着いたときの向きのずれ（WP-PANEL-05）。既定 0 は今までどおり
        # 目的地の向きにぴったり着く。本物の th は着いた向きを細かく揃えず、sim で
        # 26°（約 0.46 rad）ずれて着いた。その場面を作る選び。
        self.arrive_yaw_err_rad = arrive_yaw_err_rad
        # 状態の配信の遅れ（WP-PANEL-04）。旋回・並進の DONE を返したあと、state が
        # ADJUST のまま残る時間。既定 0 は今までどおり結果と状態が同時に変わる。
        # 本物の th は結果を先に返し、状態（/measure/status）は少し遅れて変わる。
        self.status_lag_ms = status_lag_ms
        self._adjust_until: Optional[float] = None   # ADJUST のまま残る期限（status_lag）
        self._pending_turn = None   # (due_ms, command_id, command, angle_rad)
        self.interface_version = interface_version
        self.measure_link_timeout_ms = measure_link_timeout_ms
        self.status_period_ms = status_period_ms
        self.nav_time_ms = nav_time_ms
        self.command_latency_ms = command_latency_ms
        # 「止まっては進む」（WP-AUTO-18）。stop_and_go_ms > 0 のとき、目的地への走行の途中で
        # stop_and_go_count 回（0 は回数無制限）、経路を等分した位置ごとに数秒 BLOCKED に入り、
        # その時間のあと NAV に戻って走行を続ける。機体の位置は走行中に少しずつ進む
        # （着いた瞬間に跳ねるのではなく、nav_time_ms で線形に近づく）。既定（0）は止まらない。
        self.stop_and_go_ms = stop_and_go_ms
        self.stop_and_go_count = stop_and_go_count
        # 向き依存の死角（WP-AUTO-20 の見回しの場面）。yaw_blocked_yaw に機体の向きが
        # yaw_blocked_tol_rad 以内にある間だけ、目的地へは経路が引かれず BLOCKED
        #（path_unknown）になる。meas.turn で向きが変わると解ける場面を作る。
        self.yaw_blocked_yaw = yaw_blocked_yaw
        self.yaw_blocked_tol_rad = yaw_blocked_tol_rad
        # 発進前の確認（WP-AUTO-17・WP-AUTO-19）。機体の中心からこの距離（外側の円。
        # 本物の th の corner_clear_radius_m 0.689 m）以内に地図の致死マスがあれば、
        # 走り出す向きに物がある。内側の円（departure_inner_check_m。本物の th の
        # corner_inner_radius_m 0.589 m）以内なら meas.goal・meas.start を
        # corner_obstacle で断る。内側は空きで外側に物が走り出す向きにある場合は
        # 受けてから BLOCKED（corner_obstacle）になる（th §6.9）。着く所の
        # 外側の円にも同じ距離で致死マスを見て BLOCKED（goal_obstacle）になる。
        # departure_check_m が 0 なら地図の確認はしない（既存の場面の既定）。
        self.departure_check_m = departure_check_m
        self.departure_inner_check_m = departure_inner_check_m
        self.grid = grid or core.Grid(0.1, -10.0, -10.0, 200, 200, [0] * (200 * 200))

        self.mode = "IDLE"
        self.state = "NONE"
        self.x = self.y = self.yaw = 0.0
        self.pose_valid = True
        self.map_instance_id = ""
        self.reentry_required = False
        self.blocked = False             # 試験用: 手前の経路が塞がっている
        self.corner_obstacle = False     # 試験用: 内側の円の中に障害物がある（goal・start を拒否）
        self.corner_direction_obstacle = False  # 試験用: 走り出す向きに物がある（受けて BLOCKED）
        self._blocked_reason = ""        # BLOCKED の理由（th §6.9。BLOCKED でない間は空）
        self._goal_dir = 0.0             # 走り出す向き（目的地への方位）
        self._departure_pending = False  # 走り出す向きの確認を次に済ませるか（止まった状態からのみ）
        self.pending: Optional[Tuple[str, str]] = None   # (command_id, command) 目的地を持っている間
        self.pending_command_id = ""
        self._seen_ids: set = set()        # 受理した command_id（th が動いている間は覚える）
        self._prev_mode = ""               # ESTOP・CARRY に入る前のモード
        self._prev_mode_state = ""         # ESTOP・CARRY に入る前の状態（AUTO_MEASURE 以外のときの戻り先）
        self._ever_valid_hb = False        # 版の合う生存確認を一度でも受けたか
        self._goal: Optional[Tuple[float, float, float]] = None
        self._goal_start: Optional[Tuple[float, float, float]] = None
        self._remaining_ms = 0.0
        self._nav_total_ms = 0.0
        self._stops_left = 0
        self._stop_step = 0.5
        self._next_stop_fwd = 0.0
        self._blocked_until: Optional[float] = None
        self._prev_state: Optional[str] = None           # PAUSE に落ちる前の状態
        self._map_seq = 0
        self._now = 0.0
        self._last_adv: Optional[float] = None
        self._queue: Deque[Tuple[float, str, str, dict]] = deque()
        self._last_hb_version: Optional[str] = None
        self._last_valid_hb_ms: Optional[float] = None
        self.status_ms: Optional[float] = None
        self.status_frozen = False       # 試験用: 状態の配信を止める（th が落ちた想定）
        # 地図の外の目的地（WP-AUTO-16）。目的地のマスが地図の外か分からないマスなら、
        # th は経路を引かず BLOCKED に移り、meas.reroute でも解けない（th Spec-measure §5）。
        self._goal_unplannable = False
        # 試験用: advance のたびに呼ばれる（地図を広げる場面を与える。grid を書き換える）。
        self.expand_fn = None
        self.out_replies: List[ThReply] = []
        self.out_results: List[ThResult] = []

    # --- 生存確認 ---
    def on_heartbeat(self, version: str, now_ms: float) -> None:
        self._last_hb_version = version
        if version == self.interface_version:     # 版が違うものは受信に数えない（th §3.4）
            self._last_valid_hb_ms = now_ms
            self._ever_valid_hb = True

    def link_ok(self) -> bool:
        return (self._last_valid_hb_ms is not None
                and self._now - self._last_valid_hb_ms <= self.measure_link_timeout_ms)

    def _arm_jolt(self, now_ms: float) -> None:
        """旋回の DONE を返したとき、向きの揺れを仕込む（WP-PANEL-07）。"""
        if self.turn_done_jolt_rad != 0.0 and (
                self.turn_done_jolt_count == 0
                or self._jolts_armed < self.turn_done_jolt_count):
            self._jolts_armed += 1
            self._jolt_due = (now_ms + self.turn_done_jolt_delay_ms, self.turn_done_jolt_rad)

    def _yaw_blocked(self) -> bool:
        if self.yaw_blocked_yaw is None:
            return False
        return abs(core.angle_diff(self.yaw, self.yaw_blocked_yaw)) <= self.yaw_blocked_tol_rad + 1e-9

    def _apply_grid_after_turn(self) -> None:
        """旋回が DONE で終わったあと、広がったあとの地図があれば差し替える（WP-AUTO-35）。"""
        if self.grid_after_turn is not None:
            self.grid = self.grid_after_turn

    # --- 指示 ---
    def submit(self, command_id: str, command: str, now_ms: float, **args) -> None:
        """指示を受け取る。応答は次の advance（command_latency_ms 後）に out_replies へ出る。"""
        self._queue.append((now_ms + self.command_latency_ms, command_id, command, args))

    def advance(self, now_ms: float) -> None:
        dt = 0.0 if self._last_adv is None else max(0.0, now_ms - self._last_adv)
        self._last_adv = now_ms
        self._now = now_ms
        if (self.idle_yaw_drift_rad_per_s != 0.0 and dt > 0.0 and self._pending_turn is None
                and ((self.mode == "AT_PANEL" and self.state == "WORKING")
                     or (self.mode == "AUTO_MEASURE" and self.state == "WAIT"))):
            self.yaw = core.wrap_angle(self.yaw + self.idle_yaw_drift_rad_per_s * dt / 1000.0)
        if self.expand_fn is not None:
            self.expand_fn(self)               # 機体がある所まで来たら地図が広がる（試験用）
        if self._jolt_due is not None and now_ms >= self._jolt_due[0]:
            self.yaw = core.wrap_angle(self.yaw + self._jolt_due[1])
            self._jolt_due = None
        while self._queue and self._queue[0][0] <= now_ms:
            _, cid, cmd, args = self._queue.popleft()
            self._handle(cid, cmd, args)
        # 旋回の終わり（ADJUST の簡略化。th §6.4）。 due になったら向きを変えて DONE。
        pt = self._pending_turn
        if pt is not None and now_ms >= pt[0]:
            self._pending_turn = None
            _, cid, cmd, angle = pt
            self.yaw = core.wrap_angle(self.yaw + float(angle))
            self._goal_unplannable = False
            if self.mode == "AT_PANEL" or self.mode == "AUTO_MEASURE":
                if self.status_lag_ms > 0:
                    # 結果は先に返し、状態は ADJUST のまま遅れて配信する（WP-PANEL-04）
                    self.state = "ADJUST"
                    self._adjust_until = now_ms + self.status_lag_ms
                elif self.mode == "AT_PANEL":
                    self.state = "WORKING"
            self.out_results.append(ThResult(cid, cmd, "DONE", ""))
            self._apply_grid_after_turn()
            self._arm_jolt(now_ms)
        # 状態の配信の遅れが尽きたら、ADJUST から座っている状態へ戻す（WP-PANEL-04）
        if self._adjust_until is not None and now_ms >= self._adjust_until:
            self._adjust_until = None
            if self.state == "ADJUST":
                if self.mode == "AT_PANEL":
                    self.state = "WORKING"
                elif self.mode == "AUTO_MEASURE":
                    self.state = "WAIT"
        # 通信途絶: 走っている間は PAUSE（-133）。目的地は持ったまま。結果は出さない
        if self.mode == "AUTO_MEASURE" and self.state in RUNNING_STATES and not self.link_ok():
            self._pause()
        if self.mode == "AUTO_MEASURE" and self.state == "BLOCKED" \
                and self._blocked_until is not None and now_ms >= self._blocked_until:
            # 止まっては進む: 止まった時間のあと NAV に戻って走行を続ける
            # （塞がっている・地図の外のときは戻らない）
            self._blocked_until = None
            if not self.blocked and not self._goal_unplannable and not self._goal_blocked():
                self.state = "NAV"
                self._blocked_reason = ""
                self._departure_pending = True   # BLOCKED から走り直す前にも向きを確認する
        if self.mode == "AUTO_MEASURE" and self.state in ("NAV", "ALIGN"):
            if self.state == "NAV":
                # 着く所の確認（走行中も見る）・走り出す向きの確認（止まった状態からのみ。th §6.9）
                if self._goal_blocked():
                    self._enter_blocked("goal_obstacle")
                    self._departure_pending = False
                elif self._departure_pending and self._direction_blocked():
                    self._enter_blocked("corner_obstacle")
                    self._departure_pending = False
                elif self._departure_pending:
                    self._departure_pending = False   # 向きの確認は出発のとき一度だけ
                if self.state == "NAV" and (self.blocked or self._goal_unplannable):
                    self._enter_blocked("path_unknown" if self._goal_unplannable
                                        else "path_blocked")
            if not self._goal_unplannable and self.state in ("NAV", "ALIGN"):
                # 地図の外へは経路が引けない（止まって BLOCKED）。塞がっている間は進まない。
                self._remaining_ms -= dt
                # 走行は線形に進む（止まっては進む場面で「進んだ距離」を測れるように）
                if self._goal is not None and self._goal_start is not None \
                        and self._nav_total_ms > 0:
                    fwd = 1.0 - max(0.0, self._remaining_ms) / self._nav_total_ms
                    sx, sy, syaw = self._goal_start
                    gx, gy, gyaw = self._goal
                    self.x = sx + (gx - sx) * fwd
                    self.y = sy + (gy - sy) * fwd
                    self.yaw = core.wrap_angle(
                        syaw + core.angle_diff(gyaw, syaw) * fwd)
                if self._remaining_ms <= 0.0:
                    self.x, self.y, gyaw = self._goal
                    self.yaw = core.wrap_angle(gyaw + self.arrive_yaw_err_rad)
                    self.state = "WAIT"
                    self._finish_pending("ARRIVED")
                elif self._remaining_ms <= 0.2 * self.nav_time_ms:
                    self.state = "ALIGN"
                elif self.stop_and_go_ms > 0 and self._stops_left > 0 \
                        and fwd >= self._next_stop_fwd:
                    # 止まっては進む: 進んだ位置で BLOCKED に入り、数秒止まってから戻る
                    self._stops_left -= 1
                    self._next_stop_fwd += self._stop_step
                    self._enter_blocked("path_unknown")   # 手前の地図が無い止まり方
                    self._blocked_until = now_ms + self.stop_and_go_ms
        if not self.status_frozen:
            self.status_ms = now_ms

    def status(self) -> core.ThStatus:
        return core.ThStatus(
            read_ms=self.status_ms, interface_version=self.interface_version, mode=self.mode,
            state=self.state, pose_valid=self.pose_valid, map_instance_id=self.map_instance_id,
            x=self.x, y=self.y, yaw=self.yaw,
            blocked_reason=self._blocked_reason if self.state == "BLOCKED" else "",
            reentry_required=self.reentry_required)

    def drain_replies(self) -> List[ThReply]:
        out, self.out_replies = self.out_replies, []
        return out

    def drain_results(self) -> List[ThResult]:
        out, self.out_results = self.out_results, []
        return out

    # --- 試験用の操作（人・環境） ---
    def human_enter_auto(self) -> bool:
        """人が「自律測定」→「許可する」（-120）。測定機能と通信できなければ拒否（False）。
        入るたびに地図を作り直す（世代が変わる）。IDLE からだけ入れる。"""
        if self.mode != "IDLE" or not self.link_ok():
            return False
        self.mode = "AUTO_MEASURE"
        self.state = "WAIT"
        self._map_seq += 1
        self.map_instance_id = f"map-{self._map_seq}"
        self.reentry_required = False
        self.pending = None
        self.pending_command_id = ""
        self._prev_state = None
        return True

    def human_enter_at_panel(self) -> bool:
        """人が th の「測定機能へ」（停止命令。th §6.3）。IDLE からだけ入れる。"""
        if self.mode != "IDLE" or not self.link_ok():
            return False
        self.mode = "AT_PANEL"
        self.state = "WORKING"
        self.reentry_required = False
        self.pending = None
        self.pending_command_id = ""
        self._prev_state = None
        return True

    def human_exit(self) -> None:
        """人が自律測定を抜ける（SM-3.1.1-18）。目的地は CANCELLED + mode_exit。"""
        self._finish_pending("CANCELLED", "mode_exit")
        self.mode = "IDLE"
        self.state = "NONE"
        self.reentry_required = False     # モードを抜けたら入り直しの要否は下りる（th §6.2）
        self._prev_state = None
        self._prev_mode = ""

    def _hold(self, mode: str) -> None:
        """非常停止・手押しでモードごと ESTOP・CARRY へ。目的地は持ったまま結果を出さない。"""
        if self.mode in ("ESTOP", "CARRY"):
            return
        self._prev_mode, self._prev_mode_state = self.mode, self.state
        if self.mode == "AUTO_MEASURE":
            self._prev_state = self.state   # 戻ったあとの meas.start の行き先
        self.mode, self.state = mode, "NONE"

    def human_estop(self) -> None:
        self._hold("ESTOP")

    def human_carry(self) -> None:
        self._hold("CARRY")

    def _release_hold(self) -> None:
        if self.mode not in ("ESTOP", "CARRY"):
            return
        self.mode = self._prev_mode or "IDLE"
        if self.mode == "AUTO_MEASURE":
            self.state = "PAUSE"            # 非常停止・手押しからの戻り先は PAUSE（走り出さない）
        else:
            self.state = self._prev_mode_state or "NONE"
        self._prev_mode = ""

    def human_estop_release(self) -> None:
        """非常停止を解く。目的地は持ったまま AUTO_MEASURE/PAUSE へ戻る。"""
        self._release_hold()

    def human_carry_release(self) -> None:
        """手押しを終わる（「停止を解く」）。ほかは非常停止と同じ。"""
        self._release_hold()

    def human_jog(self) -> None:
        """人のジョグ（PAUSE へ。目的地は持ったまま。結果は出さない）。"""
        if self.mode == "AUTO_MEASURE" and self.state in RUNNING_STATES + ("WAIT",):
            self._pause()

    def set_blocked(self, blocked: bool) -> None:
        """手前の経路が塞がる／空く（-125・-126）。"""
        self.blocked = blocked
        if self.mode == "AUTO_MEASURE":
            if blocked and self.state == "NAV":
                self._enter_blocked("path_blocked")
            elif not blocked and self.state == "BLOCKED" and self._blocked_reason == "path_blocked":
                self.state = "NAV"
                self._blocked_reason = ""

    def lose_localization(self) -> None:
        """自己位置を見失う（-142）。ESTOP に落とし、目的地は CANCELLED + localization_lost。"""
        was_auto = self.mode == "AUTO_MEASURE"
        self._finish_pending("CANCELLED", "localization_lost")
        self.reentry_required = True
        self._prev_state = None
        if was_auto:
            self._prev_mode, self._prev_mode_state = "AUTO_MEASURE", "PAUSE"
        self.mode, self.state = "ESTOP", "NONE"

    # --- 内部 ---
    def _pause(self) -> None:
        self._prev_state = self.state
        self.state = "PAUSE"

    def _finish_pending(self, result: str, reason: str = "") -> None:
        if self.pending is not None:
            cid, cmd = self.pending
            self.out_results.append(ThResult(cid, cmd, result, reason))
        self.pending = None
        self.pending_command_id = ""
        self._goal = None
        self._goal_unplannable = False
        self._blocked_reason = ""

    def _reply(self, cid: str, accepted: bool, reason: str = "") -> None:
        self.out_replies.append(ThReply(cid, accepted, reason, self.mode, self.state))

    def _enter_adjust_lag(self) -> None:
        """DONE を出したあと状態の配信だけ ADJUST のまま残す（WP-PANEL-04）。"""
        self.state = "ADJUST"
        self._adjust_until = self._now + self.status_lag_ms

    _KNOWN_COMMANDS = ("meas.goal", "meas.reroute", "meas.start", "meas.stop", "meas.abort",
                       "meas.finish", "meas.turn", "meas.translate", "meas.set_limits",
                       "meas.done")

    def _reject_reason(self, cid: str, cmd: str, args: dict) -> Optional[str]:
        # ① bad_argument（版・途絶より先）
        if cid == "" or not cmd.startswith("meas.") or cmd not in self._KNOWN_COMMANDS:
            return "bad_argument"
        if cid in self._seen_ids:           # 進行中・完了済みの id の重複は bad_argument
            return "bad_argument"
        if cmd == "meas.turn":
            a = args.get("angle_rad", 0.0)
            if not (isinstance(a, (int, float)) and math.isfinite(float(a)) and float(a) != 0.0):
                return "bad_argument"
        if cmd == "meas.translate":
            if args.get("side", "") not in ("FORWARD", "BACKWARD"):
                return "bad_argument"
            d = args.get("distance_m", 0.0)
            if not (isinstance(d, (int, float)) and math.isfinite(float(d)) and float(d) > 0.0):
                return "bad_argument"
        # ② 版（版の合う受信が一度も無いときだけ。一度受けたあとは途絶の判定）
        if (not self._ever_valid_hb and self._last_hb_version is not None
                and self._last_hb_version != self.interface_version):
            return "version_mismatch"
        # ③ 途絶
        if not self.link_ok():
            return "link_lost"
        return self._reject_by_state(cmd, args)

    def _occupied_cells_within(self, wx: float, wy: float, r: float):
        """地図の点 (wx, wy) から r 以内の致死マスの中心（地図座標）の一覧（th §6.9）。"""
        grid = self.grid
        res = grid.resolution
        if res <= 0 or r <= 0:
            return []
        gc, gs = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)
        dx, dy = wx - grid.origin_x, wy - grid.origin_y
        lx, ly = gc * dx + gs * dy, -gs * dx + gc * dy
        rad = int(math.ceil(r / res)) + 1
        c0, r0 = int(math.floor(lx / res)), int(math.floor(ly / res))
        out = []
        for row in range(max(0, r0 - rad), min(grid.height, r0 + rad + 1)):
            for col in range(max(0, c0 - rad), min(grid.width, c0 + rad + 1)):
                if grid.data[row * grid.width + col] < 100:   # 致死（100）だけ数える
                    continue
                cx, cy = (col + 0.5) * res, (row + 0.5) * res
                if math.hypot(cx - lx, cy - ly) <= r + 1e-9:
                    # マスの中心を地図座標に戻す
                    out.append((grid.origin_x + gc * cx - gs * cy,
                                grid.origin_y + gs * cx + gc * cy))
        return out

    def _departure_blocked(self) -> bool:
        """発進前の確認（内側の円）: 機体の中心から内側の円以内に致死マスがあるか。
        corner_obstacle の旗（内側の円の物）もここで見る。"""
        if self.corner_obstacle:
            return True
        if self.departure_check_m is None or self.departure_check_m <= 0:
            return False
        inner = self.departure_inner_check_m
        if inner is None or inner <= 0:
            return False
        return bool(self._occupied_cells_within(self.x, self.y, inner))

    def _goal_blocked(self) -> bool:
        """着く所の確認（th F-63）: 目的地の外側の円の中に致死マスがあるか。"""
        if self.departure_check_m is None or self.departure_check_m <= 0:
            return False
        if self._goal is None:
            return False
        return bool(self._occupied_cells_within(self._goal[0], self._goal[1],
                                                self.departure_check_m))

    def _direction_blocked(self) -> bool:
        """走り出す向きの確認（th F-61）: 外側の円のうち走り出す向き（90° 以内）に物があるか。"""
        if self.corner_direction_obstacle:
            return True
        if self.departure_check_m is None or self.departure_check_m <= 0:
            return False
        for (cx, cy) in self._occupied_cells_within(self.x, self.y, self.departure_check_m):
            bearing = math.atan2(cy - self.y, cx - self.x)
            if abs(core.wrap_angle(bearing - self._goal_dir)) <= math.pi / 2 + 1e-9:
                return True
        return False

    def _enter_blocked(self, reason: str) -> None:
        self.state = "BLOCKED"
        self._blocked_reason = reason

    def _reject_by_state(self, cmd: str, args: dict) -> Optional[str]:
        # meas.translate は AT_PANEL/WORKING と AUTO_MEASURE/WAIT で受ける（th §3.1）
        if cmd in KNOWN_UNSUPPORTED and self.mode != "AT_PANEL":
            return "state_not_accepting"  # ADJUST が無い簡略化（meas.* の未知は bad_argument で済む）
        # reentry_required を見る行は goal（WAIT）・start（PAUSE）だけ。ESTOP の間も
        # localization_lost で拒否する（自律測定を抜けて入り直すまで）。
        if cmd in ("meas.goal", "meas.start") and self.reentry_required:
            return "localization_lost"
        if self.mode == "AT_PANEL":
            # 停止命令の間（th §3.1・§6.3）。受けるのは旋回・並進・停止・測定を終えただけ。
            if cmd in ("meas.turn", "meas.translate"):
                if self.state != "WORKING":
                    return "state_not_accepting"
            elif cmd == "meas.done":
                if self.state != "WORKING":
                    return "state_not_accepting"
            elif cmd == "meas.stop":
                if self.state != "ADJUST":
                    return "state_not_accepting"
            else:
                return "state_not_accepting"
            return None
        if self.mode != "AUTO_MEASURE":
            return "state_not_accepting"
        st = self.state
        if cmd == "meas.goal":
            if st != "WAIT":
                return "state_not_accepting"
            if args.get("map_instance_id", "") != self.map_instance_id:
                return "map_mismatch"
            # 目的地・発進は受けるときは内側の円だけを確かめる（th §6.9）
            if self._departure_blocked():
                return "corner_obstacle"
        elif cmd == "meas.reroute":
            if st not in ("NAV", "BLOCKED"):
                return "state_not_accepting"
        elif cmd == "meas.turn":
            if st != "WAIT":
                return "state_not_accepting"
        elif cmd == "meas.translate":
            if st != "WAIT":
                return "state_not_accepting"
        elif cmd == "meas.start":
            if st != "PAUSE":
                return "state_not_accepting"
            if self._departure_blocked() and self._prev_state in ("NAV", "BLOCKED", "ALIGN"):
                return "corner_obstacle"
        elif cmd == "meas.stop":
            if st not in RUNNING_STATES:
                return "state_not_accepting"
        elif cmd == "meas.abort":
            if st not in RUNNING_STATES + ("PAUSE",):
                return "state_not_accepting"
        return None   # meas.finish は AUTO_MEASURE の任意の状態

    def _handle(self, cid: str, cmd: str, args: dict) -> None:
        reason = self._reject_reason(cid, cmd, args)
        if reason:
            self._reply(cid, False, reason)
            return
        self._reply(cid, True)
        self._seen_ids.add(cid)
        if cmd == "meas.goal":
            self.pending = (cid, cmd)
            self.pending_command_id = cid
            self._goal = (args["x"], args["y"], args["yaw"])
            self._goal_start = (self.x, self.y, self.yaw)
            if math.hypot(args["x"] - self.x, args["y"] - self.y) > 1e-9:
                self._goal_dir = math.atan2(args["y"] - self.y, args["x"] - self.x)
            self._blocked_reason = ""
            self._remaining_ms = self._nav_total_ms = self.nav_time_ms
            n = self.stop_and_go_count if self.stop_and_go_count > 0 else 2
            self._stops_left = n if self.stop_and_go_ms > 0 else 0
            self._stop_step = 1.0 / (n + 1)
            self._next_stop_fwd = self._stop_step
            self._blocked_until = None
            v = core._grid_cell(self.grid, args["x"], args["y"])
            self._goal_unplannable = v is None or v < 0 or self._yaw_blocked()
            self.state = "NAV"              # 塞がっていれば次の周期で BLOCKED
            self._departure_pending = True
            return
        if cmd == "meas.reroute":
            self.state = "NAV"              # 目的地はもとの指示のまま。塞がっていれば次で BLOCKED
            self._departure_pending = True
        elif cmd == "meas.start":
            # 止める前が NAV・BLOCKED なら NAV、ALIGN なら ALIGN、ほかは WAIT（th §6.2）
            prev = self._prev_state
            self.state = "NAV" if prev in ("NAV", "BLOCKED") else "ALIGN" if prev == "ALIGN" else "WAIT"
            self._departure_pending = self.state == "NAV"
            self._prev_state = None
        elif cmd == "meas.turn":
            # 旋回（ADJUST の簡略化。th §6.4）。turn_time_ms があれば ADJUST で待つ。
            angle = float(args.get("angle_rad", 0.0))
            if self.turn_time_ms > 0:
                self._pending_turn = (self._now + self.turn_time_ms, cid, cmd, angle)
                if self.mode == "AT_PANEL":
                    self.state = "ADJUST"
                return      # 終わりの結果は advance で出す
            self.yaw = core.wrap_angle(self.yaw + angle)
            self._apply_grid_after_turn()
            self._arm_jolt(self._now)
            self._goal_unplannable = False
            if self.status_lag_ms > 0 and self.mode in ("AT_PANEL", "AUTO_MEASURE"):
                self._enter_adjust_lag()
        elif cmd == "meas.translate":
            # 並進（前後）。向きを変えずにまっすぐ進む（FakeTh.SentCommand で確かめる）。
            dist = float(args.get("distance_m", 0.0))
            sign = 1.0 if args.get("side", "") == "FORWARD" else -1.0
            self.x += sign * math.cos(self.yaw) * dist
            self.y += sign * math.sin(self.yaw) * dist
            self._goal_unplannable = False
            if self.status_lag_ms > 0 and self.mode in ("AT_PANEL", "AUTO_MEASURE"):
                self._enter_adjust_lag()
        elif cmd == "meas.stop":
            if self.mode == "AT_PANEL" and self.state == "ADJUST":
                # 旋回を打ち切って WORKING へ戻す（進行中の旋回は CANCELLED）。
                pt = self._pending_turn
                self._pending_turn = None
                if pt is not None:
                    self.out_results.append(ThResult(pt[1], pt[2], "CANCELLED", "stopped"))
                self.state = "WORKING"
            else:
                self._pause()
        elif cmd == "meas.done":
            # 停止命令を解く（th §6.3）。AT_PANEL のまま IDLE_P へ。
            self.state = "IDLE_P"
        elif cmd == "meas.abort":
            self._finish_pending("CANCELLED", "aborted")
            self.state = "WAIT"
            self._prev_state = None
        elif cmd == "meas.finish":
            self._finish_pending("CANCELLED", "finished")
            self.mode = "IDLE"
            self.state = "NONE"
            self.reentry_required = False   # モードを抜けたら下りる
            self._prev_state = None
        self.out_results.append(ThResult(cid, cmd, "DONE", ""))   # すぐ DONE（§3.1 の表）


# ---------------------------------------------------------------------------
# FakeTh（ThModel を使う th の口。同じプロセスの中）
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class SentCommand:
    command_id: str
    command: str
    map_instance_id: str
    x: float
    y: float
    yaw: float
    at_ms: float
    angle_rad: float = 0.0
    side: str = ""
    distance_m: float = 0.0


class FakeTh(ThPort):
    def __init__(self, model: Optional[ThModel] = None, heartbeat_version: Optional[str] = None):
        self.model = model or ThModel()
        self.sent: List[SentCommand] = []            # Runner が出した指示をすべて記録する
        self.link_alive = True                       # 試験用: False にすると生存確認が止まる
        self.heartbeat_version = heartbeat_version or self.model.interface_version
        self.unreadable = False                      # 試験用: True なら status() は None
        self._now = 0.0
        self._replies: List[ThReply] = []
        self._results: List[ThResult] = []
        # 腕が振れる範囲の問い合わせ（WP-WIT-01）。試験が側ごとの答えを置く。
        self.clearance = {"LEFT": "CLEAR", "RIGHT": "CLEAR", "CURRENT": "CLEAR"}
        self.clearance_reject = False      # True なら結果が来ない（拒否の想定）
        # 向きのずれで盤の面にかかる場面（WP-PANEL-05）。clearance_facing_yaw を置くと、
        # LEFT / RIGHT の問い合わせは今の向きが「-n の向き」から
        # clearance_facing_tol_rad を越えてずれていれば BLOCKED になる
        # （本物の th は今の向きから ±90° 回した範囲を確かめ、ずれたまま問うと
        # 盤の面で塞がれる。CURRENT の問い合わせには効かない）。既定 None は今までどおり。
        self.clearance_facing_yaw: Optional[float] = None
        self.clearance_facing_tol_rad = 0.035
        self.clearance_queries = []        # (request_id, sides, region, at_ms)
        self.clearance_query_states = []   # 問い合わせを受けたときの th の (mode, state)（WP-PANEL-12 の試験用）
        self._clearances: List[ClearanceResult] = []
        # WP-PANEL-12: 本物の th のように ADJUST の間の問い合わせを断る選び（既定は今のまま即答）
        self.clearance_reject_adjust = False
        # 答えを落とす選び（既定 0 は落とさない）。正のあいだ、問い合わせ 1 回分の答えを出さない
        self.clearance_drop_count = 0
        # 答えを遅らせる選び（既定 0 は即答）。指定の ms のあとに届く
        self.clearance_delay_ms = 0.0
        # 問い合わせごとの台本（WP-PANEL-12）。並びの n 番目が n 回目の問い合わせへの答えで、
        # 辞書なら "results"（側ごとの答え）・"drop"（True なら落とす）・"delay_ms" を選べる。
        # 台本が無い回は上の既定の選びで答える。
        self.clearance_script: List[Optional[dict]] = []
        self._pending_clearances: List[Tuple[float, ClearanceResult]] = []   # (届く時刻, 答え)

    def advance(self, now_ms: float) -> None:
        self._now = now_ms
        if self.link_alive:       # Runner は生存確認を出さない（ノードの仕事）ので、ここで模す
            self.model.on_heartbeat(self.heartbeat_version, now_ms)
        self.model.advance(now_ms)
        self._replies.extend(self.model.drain_replies())
        self._results.extend(self.model.drain_results())

    # --- ThPort ---
    def status(self) -> Optional[core.ThStatus]:
        if self.unreadable or self.model.status_ms is None:
            return None
        return self.model.status()

    def grid(self) -> Optional[core.Grid]:
        return self.model.grid

    def send(self, command_id, command, map_instance_id="", x=0.0, y=0.0, yaw=0.0,
             angle_rad=0.0, side="", distance_m=0.0) -> None:
        self.sent.append(SentCommand(command_id, command, map_instance_id, x, y, yaw, self._now,
                                   angle_rad, side, distance_m))
        self.model.submit(command_id, command, self._now, map_instance_id=map_instance_id,
                          x=x, y=y, yaw=yaw, angle_rad=angle_rad, side=side,
                          distance_m=distance_m)

    def poll_replies(self) -> List[ThReply]:
        out, self._replies = self._replies, []
        return out

    def poll_results(self) -> List[ThResult]:
        out, self._results = self._results, []
        return out

    def check_clearance(self, request_id: str, sides, region) -> None:
        ordinal = len(self.clearance_queries)
        self.clearance_queries.append((request_id, tuple(sides), tuple(region), self._now))
        self.clearance_query_states.append((self.model.mode, self.model.state))
        if self.clearance_reject:
            return
        # 本物の th と同じ: ADJUST の間の問い合わせは state_not_accepting で断り、答えを出さない
        if self.clearance_reject_adjust and self.model.state == "ADJUST":
            return
        entry = self.clearance_script[ordinal] if ordinal < len(self.clearance_script) else None
        if entry is not None and entry.get("drop"):
            return
        if entry is None and self.clearance_drop_count > 0:
            self.clearance_drop_count -= 1
            return
        delay_ms = float(entry.get("delay_ms", self.clearance_delay_ms)) if entry is not None \
            else self.clearance_delay_ms
        override = entry.get("results") if entry is not None else None
        for side in sides:
            result = self.clearance.get(side, "CLEAR")
            if (side in ("LEFT", "RIGHT") and self.clearance_facing_yaw is not None
                    and abs(core.angle_diff(self.model.yaw, self.clearance_facing_yaw))
                    > self.clearance_facing_tol_rad):
                result = "BLOCKED"   # ずれた向きのまま問うと、範囲が盤の面にかかる
            if override is not None and side in override:
                result = override[side]
            answer = ClearanceResult(request_id, side, result)
            if delay_ms > 0:
                self._pending_clearances.append((self._now + delay_ms, answer))
            else:
                self._clearances.append(answer)

    def _release_clearances(self) -> None:
        due = [c for c in self._pending_clearances if c[0] <= self._now]
        if due:
            self._pending_clearances = [c for c in self._pending_clearances if c[0] > self._now]
            self._clearances.extend(a for _, a in due)

    def poll_clearances(self) -> List[ClearanceResult]:
        self._release_clearances()
        out, self._clearances = self._clearances, []
        return out

    # --- 試験用 ---
    def commands(self) -> List[str]:
        return [c.command for c in self.sent]


# ---------------------------------------------------------------------------
# FakeLift
# ---------------------------------------------------------------------------

class FakeLift(LiftPort):
    """昇降機。下降の命令を受けるたびに lower_step_mm だけ下がり、下端で止まる（原点が取れる）。"""

    def __init__(self, height_mm: float = 0.0, lower_step_mm: float = 100.0,
                 mechanism_attached: Optional[bool] = True, arm_stowed: Optional[bool] = True,
                 arm_link_ok: Optional[bool] = True, origin_ok: Optional[bool] = True):
        self.height_mm = height_mm
        self.lower_step_mm = lower_step_mm
        self.mechanism_attached = mechanism_attached
        self.arm_stowed = arm_stowed
        self.arm_link_ok = arm_link_ok
        self.origin_ok = origin_ok
        self.human_operating = False        # いま操作している元が人
        self.connected = True               # False なら status() は None（口が無いのと同じ）
        self.height_readable = True         # False なら高さの読めた時刻が止まる
        self.arm_readable = True            # False なら腕の読めた時刻が止まる
        self.commands: List[Tuple[str, float]] = []   # 受けた命令すべて（("lower"|"stop", 時刻）)
        self._now = 0.0
        self._height_ms = 0.0
        self._arm_ms = 0.0
        # goto（WP-WIT-01）。1 回の advance で goto_step_mm だけ目標へ近づく。
        self.goto_step_mm = 500.0
        self.gotos: List[Tuple[float, float]] = []    # (target_mm, at_ms)
        self.goto_refuse = False            # True なら goto を NOT_ARRIVED で拒む
        self.goto_never_arrives = False     # True なら goto が着かない
        self.goto_refuse_reason = ""        # goto_refuse のときの NOT_ARRIVED の理由
        # 天井の距離計の一時の読み失敗（WP-PANEL-10）。次の goto のうち stale_goto_count 回は
        # NOT_ARRIVED / CEILING_STALE で終え、その後 ceiling_recover_ms のあいだ天井は ok でない。
        self.stale_goto_count = 0
        self.ceiling_recover_ms = 300.0
        self._ceiling_ok_at = 0.0
        self._goto_target: Optional[float] = None
        self._goto_status: Optional[str] = None
        self._goto_reason = ""

    def advance(self, now_ms: float) -> None:
        self._now = now_ms
        if self.height_readable:
            self._height_ms = now_ms
        if self.arm_readable:
            self._arm_ms = now_ms
        if self._goto_target is not None and self._goto_status is None:
            if not self.human_operating and not self.goto_never_arrives:
                diff = self._goto_target - self.height_mm
                if abs(diff) <= self.goto_step_mm + 1e-9:
                    self.height_mm = self._goto_target
                    self._goto_status = "ARRIVED"
                else:
                    self.height_mm += self.goto_step_mm if diff > 0 else -self.goto_step_mm

    def status(self) -> Optional[core.LiftStatus]:
        if not self.connected:
            return None
        return core.LiftStatus(
            height_read_ms=self._height_ms, at_bottom=self.height_mm <= 1e-9,
            height_above_bottom_mm=self.height_mm, height_mm=self.height_mm,
            moving=(self._goto_target is not None and self._goto_status is None),
            arm_read_ms=self._arm_ms,
            arm_stowed=self.arm_stowed, mechanism_attached=self.mechanism_attached,
            arm_link_ok=self.arm_link_ok, origin_ok=self.origin_ok,
            operator_is_human=self.human_operating)

    def lower(self) -> None:
        self.commands.append(("lower", self._now))
        if not self.human_operating:   # 人が操作している間は動かない（命令は記録する）
            self.height_mm = max(0.0, self.height_mm - self.lower_step_mm)
            if self.height_mm <= 1e-9:
                self.origin_ok = True

    def stop(self) -> None:
        self.commands.append(("stop", self._now))
        # stop は今の goto を打ち切る。次の同じ行き先の goto は新しい押し始めになる
        # （本物の WsLiftPort: stop で target を消す。受領したままの成功表示を残さない）。
        if self._goto_target is not None:
            self._goto_target = None
            self._goto_status = None

    def goto(self, target_mm: float, new: bool = False) -> None:
        # 昇降機の口の goto の決まり（DetailedDesign-panel.md §2.2）と揃える:
        # 同じ行き先は結果が出たあとも保つ。行き先の変更・new=True・stop() のあとだけ新しい指示。
        target = float(target_mm)
        if not new and self._goto_target == target and self._goto_status is not None:
            # 着いた・着かなかったの結果が出たあとの同じ行き先: 結果を保つ
            return
        if not new and self._goto_target == target and self._goto_status is None:
            # 同じ行き先の出し直し（本物が送り続ける）
            return
        self.gotos.append((target, self._now))
        self._goto_target = target
        self._goto_status = None
        self._goto_reason = ""
        if self.goto_refuse:
            self._goto_status = "NOT_ARRIVED"
            self._goto_reason = self.goto_refuse_reason or "refused"
        elif self.stale_goto_count > 0:
            self.stale_goto_count -= 1
            self._goto_status = "NOT_ARRIVED"
            self._goto_reason = "CEILING_STALE"
            self._ceiling_ok_at = self._now + self.ceiling_recover_ms

    def goto_status(self) -> Optional[str]:
        return self._goto_status

    def goto_reason(self) -> Optional[str]:
        return self._goto_reason if self._goto_status == "NOT_ARRIVED" else None

    def ceiling_ok(self) -> Optional[bool]:
        return self._now >= self._ceiling_ok_at

    def lowers(self) -> int:
        return sum(1 for c, _ in self.commands if c == "lower")


# ---------------------------------------------------------------------------
# FakeArmCtl（腕の制御器の偽物。WP-WIT-01）
# ---------------------------------------------------------------------------

class FakeArmCtl(ArmCtlPort):
    """腕の制御器。goto / measure は move_ms / measure_ms 後に終わる。

    試験は公開の欄（state・stowed・deployed・meas_phase・meas_result・meas_ready）を直接いじって
    FAULT・切れる（connected=False）・測定の結果を操れる。
    """

    def __init__(self, move_ms: float = 200, measure_ms: float = 200):
        self.move_ms = move_ms
        self.measure_ms = measure_ms
        self.state = "IDLE"          # IDLE / MOVING / HOLD / FAULT / ESTOP
        self.stowed: Optional[bool] = True
        self.deployed: Optional[bool] = False
        self.meas_phase = "idle"     # idle / lower / contact / saved / tip_up / raise_back
        self.meas_result = ""        # "" / done / not_reached / no_contact / stopped / fault / rejected
        self.meas_reason = ""
        self.meas_ready: Optional[bool] = True
        self.tip_moving = False
        self.meas_id: Optional[int] = None   # 最後に受けた measure の id
        self.tip_clear = True                # 先端が上がっているか
        # WAIVER(demo): W-3 / W-4（DetailedDesign-arm.md §14）。stow_sw オフの振る舞いは advance・stow_confirm
        self.meas_touch: Optional[bool] = True
        self.meas_touched: Optional[bool] = None
        self.stow_sw: Optional[bool] = True
        self.stow_confirm_wait = False
        self.stow_confirmed = False
        self.stow_confirm_rejected = False
        # 動く前の警告の音（§16.4 の warn。不明は None）
        self.warn_on: Optional[bool] = None
        self.warn_preroll: Optional[bool] = None
        self.warn_audible: Optional[bool] = None
        self.warn_reason: Optional[str] = None
        self.stow_confirm_reject = False     # 試験用: True なら stow_confirm を拒む
        self.stow_confirms = []              # (at_ms)
        self._stow_confirm_reject_until: Optional[float] = None
        self.connected = True        # False なら status() は None（切れた）
        self.frozen = False          # True なら状態の読めた時刻が止まる
        self.never_move = False      # True なら goto が終わらない
        self.never_measure = False   # True なら measure が終わらない
        self.measure_outcome = "done"   # measure の終わりの結果（試験が置く）
        self.gotos = []              # (pos, at_ms)
        self.measures = []           # (range_target_mm, lower_max_mm, at_ms)
        self.stops = 0
        self._now = 0.0
        self._status_ms = 0.0
        self._move_due: Optional[float] = None
        self._move_pos = ""
        self._meas_due: Optional[float] = None

    def advance(self, now_ms: float) -> None:
        self._now = now_ms
        if not self.frozen:
            self._status_ms = now_ms
        if self._move_due is not None and not self.never_move and now_ms >= self._move_due:
            pos, self._move_due = self._move_pos, None
            if pos == "deploy":
                self.deployed, self.stowed, self.state = True, False, "HOLD"
            elif self.stow_sw is False:
                # WAIVER(demo): W-4 stow_sw オフなら角度で格納しても stowed は False のまま待つ
                self.deployed, self.stowed, self.state = False, False, "IDLE"
                self.stow_confirm_wait = True
            else:
                self.deployed, self.stowed, self.state = False, True, "IDLE"
        if (self._stow_confirm_reject_until is not None
                and now_ms >= self._stow_confirm_reject_until):
            self.stow_confirm_rejected = False
            self._stow_confirm_reject_until = None
        # WAIVER(demo): W-4 stow_sw オフで未確かめなら、IDLE でも stowed は False・待つ
        if self.stow_sw is False and not self.stow_confirmed and self.state == "IDLE":
            self.stowed = False
            self.stow_confirm_wait = True
        if self._meas_due is not None and not self.never_measure and now_ms >= self._meas_due:
            self._meas_due = None
            self.meas_phase = "idle"
            self.meas_result = self.measure_outcome
            self.meas_reason = "" if self.measure_outcome in ("done", "not_reached", "no_contact") else self.measure_outcome
            # 終わった流れは先端を上げ戻している。stopped・fault は下がったまま（tip_clear false）
            self.tip_clear = self.measure_outcome not in ("stopped", "fault")
            if self.measure_outcome in ("done", "not_reached", "no_contact"):
                # WAIVER(demo): W-3 meas_touch が false なら当てずに止める（touched false）
                self.meas_touched = bool(self.measure_outcome == "done" and self.meas_touch is True)

    def status(self) -> Optional[core.ArmCtlStatus]:
        if not self.connected:
            return None
        return core.ArmCtlStatus(
            read_ms=self._status_ms, state=self.state, stowed=self.stowed,
            deployed=self.deployed, meas_phase=self.meas_phase,
            meas_result=self.meas_result, meas_reason=self.meas_reason,
            meas_ready=self.meas_ready, tip_moving=self.tip_moving,
            meas_id=self.meas_id, tip_clear=self.tip_clear,
            meas_touch=self.meas_touch, meas_touched=self.meas_touched,
            stow_sw=self.stow_sw, stow_confirm_wait=self.stow_confirm_wait,
            stow_confirmed=self.stow_confirmed,
            stow_confirm_rejected=self.stow_confirm_rejected,
            warn_on=self.warn_on, warn_preroll=self.warn_preroll,
            warn_audible=self.warn_audible, warn_reason=self.warn_reason)

    def goto(self, pos: str) -> None:
        # 同じ行き先の出し直し（呼ばれている間送り続ける）は動きを始め直さない。
        if pos == "deploy" and self.deployed is True:
            return
        if pos == "stow" and self.stowed is True:
            return
        if self._move_due is not None and self._move_pos == pos:
            return
        self.gotos.append((pos, self._now))
        self._move_pos = pos
        self._move_due = self._now + self.move_ms
        self.state = "MOVING"
        # WAIVER(demo): W-4 ドラムが動いたら stow_confirmed は消える（§14.2 の消す条件）
        self.stow_confirmed = False

    def measure(self, range_target_mm: float, lower_max_mm: float, measure_id: int) -> None:
        self.measures.append((float(range_target_mm), float(lower_max_mm), self._now))
        self.meas_id = measure_id
        # 前回の meas_result は残す（腕の制御器は「最後の結果」を残し続ける）。
        # 読む側は meas_id で見分ける。
        self.meas_touched = None
        self.meas_phase = "lower"
        # 前の結果は残す（腕の制御器は「最後の結果」を残し続ける）。id が新しいときだけ読む側が見る
        self._meas_due = self._now + self.measure_ms

    def stow_confirm(self) -> None:
        # WAIVER(demo): W-4 人が目で確かめたら stowed が True（出してから stowed を待つ）
        self.stow_confirms.append(self._now)
        if self.stow_confirm_reject:
            self.stow_confirm_rejected = True
            self._stow_confirm_reject_until = self._now + 1000.0
            return
        self.stow_confirm_rejected = False
        self.stow_confirmed = True
        self.stowed = True
        self.stow_confirm_wait = False

    def stop(self) -> None:
        self.stops += 1
        self._move_due = None
        if self._meas_due is not None:
            self.meas_result = "stopped"
            self.meas_reason = "stopped"
            self.tip_clear = False   # 先端は下がったまま（自分からは上げ戻さない）
        self._meas_due = None
        self.meas_phase = "idle"
        if self.state == "MOVING":
            self.state = "HOLD" if self.deployed else "IDLE"


# ---------------------------------------------------------------------------
# FakeSs
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class SsRequestRecord:
    request_id: str
    azimuth_from_rad: float
    azimuth_span_rad: float
    max_distance_m: float
    time_limit_s: float
    at_ms: float
    top_height_m: float = 0.0
    lug_front_inset_m: float = 0.0
    lug_side_inset_m: float = 0.0


@dataclass(frozen=True)
class SsResponse:
    """依頼ごとに返す中身（依頼した時点の機体基準）。"""
    reason: str = "completed"
    panels: Tuple[core.SsRect, ...] = ()
    seen_from_rad: Tuple[float, ...] = ()
    seen_span_rad: Tuple[float, ...] = ()
    # None なら cleanup_delay_ms / 1000 を結果に入れる。human_override のときは 0
    cleanup_limit_s: Optional[float] = None
    lugs: Tuple[core.SsLug, ...] = ()


class FakeSs(SsPort):
    """ss の偽物。依頼 → RUNNING → result_delay_ms 後に結果 → CLEANING → cleanup_delay_ms 後に
    後片付けの完了 → IDLE（ss DetailedDesign-locate.md §0・§2・§3・§4）。

    返す中身: responses（依頼の順に 1 つずつ使う）→ なくなったら responder(依頼)→ なければ default。
    """

    def __init__(self, result_delay_ms: float = 200, cleanup_delay_ms: float = 200,
                 default: Optional[SsResponse] = None,
                 responder: Optional[Callable[[SsRequestRecord], SsResponse]] = None):
        self.result_delay_ms = result_delay_ms
        self.cleanup_delay_ms = cleanup_delay_ms
        self.default = default or SsResponse(reason="no_lugs")
        self.responder = responder
        self.responses: Deque[SsResponse] = deque()
        self.never_result = False        # True なら結果が来ない（取り消されるまで）
        self.never_cleanup = False       # True なら後片付けの完了が来ない
        self.reject_requests = False     # True なら依頼を拒否する
        self.frozen = False              # True なら状態が更新されない（通信できない）
        self.connected = True            # False なら status() は None
        self.requests: List[SsRequestRecord] = []
        self.cancels: List[Tuple[str, float]] = []
        self._state = "IDLE"
        self._status_ms = 0.0
        self._now = 0.0
        self._seq = 0
        self._active: Optional[dict] = None
        self._results: List[SsResult] = []
        self._cleanups: List[SsCleanup] = []
        self.external_busy = False       # 本システム以外の依頼が動いている

    def advance(self, now_ms: float) -> None:
        self._now = now_ms
        a = self._active
        if a is not None and a["stage"] == "running":
            if a["cancel"] or (not self.never_result and now_ms >= a["result_at"]):
                resp: SsResponse = SsResponse(reason="canceled") if a["cancel"] else a["resp"]
                limit = a["resp"].cleanup_limit_s if resp.cleanup_limit_s is None else                     resp.cleanup_limit_s
                if resp.reason == "human_override":
                    limit = 0.0
                elif limit is None:
                    limit = self.cleanup_delay_ms / 1000.0
                self._results.append(SsResult(a["id"], resp.reason, resp.panels,
                                              resp.seen_from_rad, resp.seen_span_rad, limit,
                                              resp.lugs))
                a["stage"] = "cleaning"
                a["reason"] = resp.reason
                a["cleanup_at"] = now_ms + self.cleanup_delay_ms
                self._state = "CLEANING"
        if a is not None and a["stage"] == "cleaning":
            if not self.never_cleanup and now_ms >= a["cleanup_at"]:
                self._cleanups.append(SsCleanup(a["id"], a["reason"],
                                                lift_restored=a["reason"] != "human_override"))
                self._active = None
                self._state = "IDLE"
        if not self.frozen:
            self._status_ms = now_ms

    def status(self) -> Optional[core.SsStatus]:
        if not self.connected:
            return None
        state = "RUNNING" if (self.external_busy and self._state == "IDLE") else self._state
        return core.SsStatus(read_ms=self._status_ms, state=state)

    def request(self, azimuth_from_rad, azimuth_span_rad, max_distance_m, time_limit_s,
                top_height_m, lug_front_inset_m, lug_side_inset_m):
        if self.reject_requests or self._state != "IDLE" or self.external_busy:
            return None
        self._seq += 1
        rid = f"s{self._seq}"
        rec = SsRequestRecord(rid, azimuth_from_rad, azimuth_span_rad, max_distance_m,
                              time_limit_s, self._now, top_height_m, lug_front_inset_m,
                              lug_side_inset_m)
        self.requests.append(rec)
        if self.responses:
            resp = self.responses.popleft()
        elif self.responder is not None:
            resp = self.responder(rec)
        else:
            resp = self.default
        self._active = {"id": rid, "stage": "running", "cancel": False, "resp": resp,
                        "result_at": self._now + self.result_delay_ms}
        self._state = "RUNNING"
        return rid

    def cancel(self, request_id: str) -> None:
        self.cancels.append((request_id, self._now))
        if self._active is not None and self._active["id"] == request_id:
            self._active["cancel"] = True

    def poll_results(self) -> List[SsResult]:
        out, self._results = self._results, []
        return out

    def poll_cleanups(self) -> List[SsCleanup]:
        out, self._cleanups = self._cleanups, []
        return out


# ---------------------------------------------------------------------------
# 推定を頼む口の偽物（WP-AUTO-28）
# ---------------------------------------------------------------------------

class FakeEstimateProxy:
    """盤前の推定の偽物。submit(fn) -> handle・poll(handle) -> (done, result)。

    delay_polls: poll をその回数呼ぶまで (False, None) を返し、その次から fn を呼んで
    (True, 結果) を返す。None なら手動で complete() を呼ぶまで返らない（時刻は読まない）。"""

    def __init__(self, delay_polls=None):
        self.delay_polls = delay_polls
        self.submitted = []          # 頼まれた仕事(fn)すべて
        self._jobs = {}              # handle -> [fn, polls, result, done]
        self._seq = 0

    def submit(self, fn):
        self._seq += 1
        handle = self._seq
        self.submitted.append(fn)
        self._jobs[handle] = [fn, 0, None, False]
        return handle

    def complete(self, handle=None):
        """頼まれた仕事を今呼ぶ（手動の偽物用）。"""
        for h, job in list(self._jobs.items()):
            if handle is None or h == handle:
                if not job[3]:
                    job[2], job[3] = job[0](), True

    def poll(self, handle):
        job = self._jobs.get(handle)
        if job is None:
            return (True, None)
        if job[3]:
            return (True, job[2])
        job[1] += 1
        if self.delay_polls is not None and job[1] > self.delay_polls:
            job[2], job[3] = job[0](), True
            return (True, job[2])
        return (False, None)


class NeverEstimateProxy(FakeEstimateProxy):
    """いつまでも返らない推定（estimate_timeout_s の試験用）。"""

    def __init__(self):
        super().__init__(delay_polls=None)


# ---------------------------------------------------------------------------
# ss の偽物の盤の置き方（WP-AUTO-10）
# ---------------------------------------------------------------------------

def facing_ss_rect(world_x: float, world_y: float, front_yaw: float, width_m: float,
                   depth_true_m: float, pose, assumed_depth_m: Optional[float] = None,
                   depth_measured: bool = True, pos_std_m: float = 0.02,
                   yaw_std_deg: float = 1.0) -> core.SsRect:
    """世界の盤を、依頼した時点の機体基準の ss 矩形にする（偽物の置き方）。

    ss は機体に向いていた辺を基準に矩形を返す（背面側から見れば背面が基準の辺）。
    奥行きが測れていない盤（assumed_depth_m が与えられたとき）は、基準の辺に
    基準を置いて中心をずらして 0.86 m の奥行きを返す（背面側から見れば測れる盤は
    assumed_depth_m を与えず、真の奥行きを測れたものとして返す）。
    """
    fx, fy = math.cos(front_yaw), math.sin(front_yaw)
    rel_x, rel_y = pose.x - world_x, pose.y - world_y
    if rel_x * fx + rel_y * fy > 0:
        facing_yaw = front_yaw                 # 正面側から見ている
    else:
        facing_yaw = core.wrap_angle(front_yaw + math.pi)   # 背面側から見ている
    ux, uy = math.cos(facing_yaw), math.sin(facing_yaw)
    assumed = depth_true_m if assumed_depth_m is None else assumed_depth_m
    cx = world_x + ((depth_true_m - assumed) / 2.0) * ux
    cy = world_y + ((depth_true_m - assumed) / 2.0) * uy
    dx, dy = cx - pose.x, cy - pose.y
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return core.SsRect(x_m=c * dx + s * dy, y_m=-s * dx + c * dy,
                       yaw_rad=core.wrap_angle(facing_yaw - pose.yaw),
                       width_m=width_m, depth_m=assumed, pos_std_m=pos_std_m,
                       yaw_std_deg=yaw_std_deg, lugs=4, top_height_m=2.35,
                       depth_measured=depth_measured)


# ---------------------------------------------------------------------------
# 場面の金具を返す偽の ss（§2.9。WP-AUTO-12）
# ---------------------------------------------------------------------------

def scene_lug_responder(pose_provider, panels, hide_back=False, max_distance_m=None,
                        bias_k=0.0, bias_dir=(1.0, 0.0), false_lugs=(), with_height=True,
                        conf=0.9, front_inset_m=0.135, side_inset_m=0.025, height_m=2.39, pos_std_m=0.02,
                        yaw_std_deg=1.0, reason="completed", ring_yaw=True, ring_yaw_std_deg=1.0):
    """場面の盤の四隅の金具から、依頼した時点の機体から見えるものを機体基準で返す responder。

    pose_provider は依頼のたびに呼ばれる、依頼した時点の機体の位置（core.Pose）。
    panels は (cx, cy, front_yaw, width_m, depth_m) の一覧。金具は各盤の天面の四隅から
    横は side_inset_m・奥行き方向は front_inset_m 内側
    （対の間隔 = width_m - 2 * side_inset_m、線の距離 = depth_m - 2 * front_inset_m）。
    盤の矩形も facing_ss_rect で返す。
    - hide_back: 機体から見て盤の中心より向こう側の金具（奥の 2 個）を返さない。
    - max_distance_m: この距離より遠い金具を返さない（None なら依頼の max_distance_m）。
    - bias_k/bias_dir: 金具の位置を、決まった向きに bias_k × d² だけずらす（d は機体の
      中心からの水平の距離。距離に比例して大きくなるずれ。重みの試験に使う）。
    - false_lugs: (x, y) の一覧。盤でない物の上の偽の金具（高さなし）。
    - with_height: 高さの欄を返さない場面は False（None で返す）。
    - ring_yaw: リング面の向きを返すか。実物の取付規則でリング面は盤の中心を通るので、
      金具から盤の中心への向きを [0, π) で返し、依頼した時点の機体の座標に直す。
      返さない場面は False（None で返す）。ring_yaw_std_deg はそのばらつき（度）。
    """
    def _to_body(pose, wx, wy):
        dx, dy = wx - pose.x, wy - pose.y
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        return (c * dx + s * dy, -s * dx + c * dy)

    def responder(rec):
        pose = pose_provider()
        lugs = []
        rects = []
        for (cx, cy, fyaw, w, d) in panels:
            fx, fy = math.cos(fyaw), math.sin(fyaw)
            rx, ry = -fy, fx
            half_along = max(0.0, w / 2.0 - side_inset_m)
            half_depth = max(0.0, d / 2.0 - front_inset_m)
            corners = []
            for sa, sd in ((1, 1), (-1, 1), (1, -1), (-1, -1)):
                corners.append((cx + sa * half_along * rx - sd * half_depth * fx,
                                cy + sa * half_along * ry - sd * half_depth * fy))
            for (wx, wy) in corners:
                # 盤の中心より向こう側か（機体から見て）
                past_center = ((wx - cx) * (pose.x - cx) + (wy - cy) * (pose.y - cy)) < 0.0
                if hide_back and past_center:
                    continue
                dist = math.hypot(wx - pose.x, wy - pose.y)
                limit = max_distance_m if max_distance_m is not None else (rec.max_distance_m or 5.0)
                if dist > limit:
                    continue
                bx, by = _to_body(pose, wx, wy)
                rel = (math.atan2(by, bx) - rec.azimuth_from_rad) % (2.0 * math.pi)
                if rec.azimuth_span_rad < 2.0 * math.pi - 1e-6 and rel > rec.azimuth_span_rad:
                    continue
                # 距離に比例して大きくなるずれ（決まった向きに d² に比例）
                if bias_k:
                    bx += bias_dir[0] * bias_k * dist * dist
                    by += bias_dir[1] * bias_k * dist * dist
                yaw = None
                if ring_yaw:
                    world_yaw = math.atan2(cy - wy, cx - wx)
                    yaw = (world_yaw - pose.yaw) % math.pi
                lugs.append(core.SsLug(bx, by, height_m if with_height else None, conf,
                                       yaw, ring_yaw_std_deg if ring_yaw else None))
            # 矩形は今までどおり返す
            rect = facing_ss_rect(cx, cy, fyaw, w, d, pose, pos_std_m=pos_std_m,
                                  yaw_std_deg=yaw_std_deg)
            if math.hypot(rect.x_m, rect.y_m) <= (rec.max_distance_m or 5.0):
                rects.append(rect)
        for (wx, wy) in false_lugs:
            bx, by = _to_body(pose, wx, wy)
            lugs.append(core.SsLug(bx, by, None, conf))
        return SsResponse(reason if (lugs or rects) else "no_lugs", tuple(rects),
                          (rec.azimuth_from_rad,), (rec.azimuth_span_rad,), lugs=tuple(lugs))
    return responder


# ---------------------------------------------------------------------------
# FakeArm（AT_PANEL の行を試験するための小さな測定機構。Python の中だけの名前）
# ---------------------------------------------------------------------------

class FakeArm(ArmPort):
    """作業を受け、work_ms 後に outcome を返す。中止を渡されると cancel_ms 後に CANCELLED。"""

    def __init__(self, params: Optional[core.Params] = None, work_ms: float = 500,
                 cancel_ms: float = 300, outcome: Tuple[str, str] = ("DONE", "")):
        self._p = params or core.Params()
        self.work_ms = work_ms
        self.cancel_ms = cancel_ms
        self.outcome = outcome
        self.stowed: Optional[bool] = True
        self.starts: List[str] = []
        self.start_sides: List[str] = []
        self.start_depth_known: List[bool] = []
        self.cancels = 0
        self.pauses: List[bool] = []
        self._now = 0.0
        self._work: Optional[dict] = None
        self._results: List[ArmResult] = []

    def advance(self, now_ms: float) -> None:
        self._now = now_ms
        w = self._work
        if w is not None and now_ms >= w["due"]:
            self._results.append(w["result"])
            self._work = None

    def stand_pose(self, panel: core.Panel) -> core.Pose:
        return core.stand_pose(panel, self._p.stand_distance_min_m, self._p.stand_margin_m)

    def back_stand_pose(self, panel: core.Panel) -> core.Pose:
        return core.back_stand_pose(panel, self._p.panel_depth_max_m,
                                    self._p.stand_distance_min_m, self._p.stand_margin_m)

    def needs_back(self, panel: core.Panel) -> bool:
        return core.needs_back(panel, self._p.arm_reach_m, self._p.front_approach_min_m,
                               self._p.corner_inset_m)

    def arm_stowed(self) -> Optional[bool]:
        return self.stowed

    def start_work(self, panel_id: str, side: str = "front", depth_known: bool = True) -> bool:
        self.starts.append(panel_id)
        self.start_sides.append(side)
        self.start_depth_known.append(depth_known)
        self._work = {"due": self._now + self.work_ms,
                      "result": ArmResult(panel_id, self.outcome[0], self.outcome[1])}
        return True

    def cancel_work(self) -> None:
        self.cancels += 1
        if self._work is not None:
            pid = self._work["result"].panel_id
            self._work = {"due": self._now + self.cancel_ms, "result": ArmResult(pid, "CANCELLED")}

    def set_paused(self, paused: bool) -> None:
        self.pauses.append(paused)

    def poll_results(self) -> List[ArmResult]:
        out, self._results = self._results, []
        return out


# ---------------------------------------------------------------------------
# Sim（時刻を進めて口を動かし、Runner を回す。試験・段階 B の結合で使う）
# ---------------------------------------------------------------------------

class Sim:
    """口の偽物と Runner をまとめて、時刻を引数だけで進める。None の口は動かさない。"""

    def __init__(self, runner, th=None, lift=None, ss=None, arm=None, dt_ms: float = 100):
        self.runner = runner
        self.th, self.lift, self.ss, self.arm = th, lift, ss, arm
        self.dt_ms = dt_ms
        self.now = 0.0

    def tick(self, n: int = 1) -> None:
        for _ in range(n):
            self.now += self.dt_ms
            for p in (self.th, self.lift, self.ss, self.arm):
                if p is not None and hasattr(p, "advance"):
                    p.advance(self.now)
            self.runner.step(self.now)

    def run_until(self, pred: Callable[[], bool], max_ms: float = 600_000) -> bool:
        limit = self.now + max_ms
        while self.now < limit:
            if pred():
                return True
            self.tick()
        return pred()
