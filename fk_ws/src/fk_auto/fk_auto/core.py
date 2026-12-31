"""自律測定の移動の純関数（DetailedDesign-auto.md §3・§4）。

標準ライブラリだけ。ROS 2・通信・ss や th の型には触れない。
入力はこのファイルの dataclass で受ける。分からないものは None（「読めない」として扱う）。
外に出る文字列（段・理由キー・指示）は DetailedDesign-names.md §4 のものだけ。
"""
from __future__ import annotations

import bisect
import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, List, Optional, Sequence, Tuple

TWO_PI = 2.0 * math.pi


def wrap_angle(a: float) -> float:
    """角度を −π〜π に折り返す（π は π のまま、−π は π になる）。"""
    r = math.fmod(a + math.pi, TWO_PI)
    if r <= 0.0:
        r += TWO_PI
    return r - math.pi


def angle_diff(a: float, b: float) -> float:
    """a − b を −π〜π に折り返した値。"""
    return wrap_angle(a - b)


# ---------------------------------------------------------------------------
# 値（DetailedDesign-names.md §5。欄の名前は §5 に揃える）
# ---------------------------------------------------------------------------

TH_INTERFACE_VERSION = "1"


@dataclass(frozen=True)
class Params:
    th_status_stale_ms: float = 500
    lift_state_stale_ms: float = 500
    ss_status_stale_ms: float = 1000
    lift_drift_stop_mm: float = 50
    stand_distance_min_m: float = 0.389
    stand_margin_m: float = 0.0
    ss_pos_std_max_m: float = 0.15
    ss_yaw_std_max_deg: float = 5
    ss_pose_tol_m: float = 0.02
    ss_pose_tol_rad: float = 0.02
    row_yaw_tol_rad: float = 0.17
    row_gap_max_m: float = 0.3
    footprint_half_m: float = 0.275
    map_occupied_min: int = 1
    th_interface_version: str = TH_INTERFACE_VERSION
    # WAIVER(demo): W-1 測定機構なしの道への入り口（DetailedDesign-auto.md §2.3）。既定はバイパス。
    mechanism_bypass: bool = True
    # 状態機械（runner.py）が使う値（names.md §5。WP-AUTO-03 で足した）
    reroute_max: int = 3
    blocked_wait_s: float = 5
    # 目的地を出した所から累計でこれだけ進んでいれば経路の再計算の回数を 0 に戻す（§2.10）。WP-AUTO-23
    progress_min_m: float = 0.3
    # 見回し（names.md §5。WP-AUTO-20 で足した。§2.10「見回し」）
    look_wait_s: float = 8
    look_turn_deg: float = 30
    look_max: int = 2
    lift_lower_timeout_s: float = 60
    ss_result_timeout_s: float = 300
    ss_cleanup_timeout_s: float = 210
    ss_cleanup_margin_s: float = 10
    ss_max_distance_m: float = 0
    recheck_span_rad: float = 3.1416
    ss_retry_max: int = 2
    recheck_match_max_m: float = 0.3
    skip_retry_moved_m: float = 0.1
    skip_retry_yaw_deg: float = 10.0
    # 盤前の作り直しの計算を待つ上限（names.md §5。WP-AUTO-28）。過ぎたらその訪問を top_not_found
    estimate_timeout_s: float = 10.0
    # 調べ物の記録（names.md §5。WP-AUTO-29。sim の調べ物用。空なら書かない）
    diag_dir: str = ""
    diag_map: bool = False
    # 背面側への回り込み（names.md §5。WP-AUTO-10 で足した）
    arm_reach_m: float = 1.76
    front_approach_min_m: float = 0.58
    corner_inset_m: float = 0.15
    panel_depth_max_m: float = 2.04
    # 吊り金具から盤を推定する（names.md §5。WP-AUTO-12 で足した。§2.9。
    # 既定で金具の道のみ。自律測定は ss の矩形を使わない）
    lug_conf_min: float = 0.5
    lug_merge_m: float = 0.5
    lug_merge_yaw_k: float = 2.0
    lug_merge_always_m: float = 0.02
    lug_merge_chi2: float = 9.0
    lug_cov_floor_m: float = 0.015
    lug_sigma0_m: float = 0.01
    lug_sigma_k: float = 0.012
    lug_sigma_bearing0_m: float = 0.005
    lug_sigma_bearing_k: float = 0.006
    lug_line_tol_m: float = 0.05
    lug_line_gap_max_m: float = 2.0
    lug_face_support_min: float = 0.6
    lug_face_max_m: float = 0.3
    lug_pair_min_m: float = 0.3
    lug_pair_max_m: float = 1.4
    lug_between_max_m: float = 0.4
    lug_match_along_m: float = 0.1
    lug_match_width_m: float = 0.1
    lug_front_inset_m: float = 0.135
    lug_side_inset_m: float = 0.025
    top_height_default_m: float = 2.35
    lug_inside_check_m: float = 0.2
    lug_ring_above_top_m: float = 0.04
    panel_depth_min_m: float = 0.5
    # 地図の外の目的地へ中継を総当たり（names.md §5。WP-AUTO-16 で足した）
    explore_cluster_m: float = 0.5
    explore_clear_m: float = 0.95
    explore_min_move_m: float = 0.5
    explore_tried_m: float = 0.5
    explore_max_goals: int = 12
    # 中継に入る判定と見通しの候補（names.md §5。WP-AUTO-17 で足した。§2.10）
    explore_known_m: float = 0.5
    explore_view_step_m: float = 0.5
    explore_view_range_m: float = 6.0
    explore_view_rays: int = 72
    explore_view_min_cells: int = 40
    explore_view_sep_m: float = 1.5
    # 列の端の見通しの点（names.md §5。WP-AUTO-33 で足した。§2.10）
    explore_row_front_m: float = 1.0
    explore_row_end_m: float = 0.6
    explore_row_step_m: float = 0.5
    explore_row_range_m: float = 3.0
    # お立会試験の仮の流れ（DetailedDesign-witness.md §5。WP-WIT-01 で足した）
    witness_arm_region: Tuple[float, float, float, float] = (0.0, 2.0, -0.275, 0.275)
    witness_turn_tol_rad: float = 0.035
    witness_turn_retry_max: int = 2
    witness_raise_height_max_mm: float = 2500.0
    witness_range_target_mm: float = 180.0
    witness_lower_max_mm: float = 400.0
    witness_height_tol_mm: float = 20.0
    witness_clear_max_age_ms: float = 2000.0
    witness_arm_stale_ms: float = 1000.0
    witness_turn_timeout_ms: float = 30000.0
    witness_lift_timeout_ms: float = 60000.0
    witness_arm_move_timeout_ms: float = 30000.0
    witness_measure_timeout_ms: float = 120000.0
    # 自律測定の盤前の作業（DetailedDesign-panel.md §5。WP-PANEL-01 で足した）
    panel_raise_margin_mm: float = 40.0
    panel_cover_height_mm: float = 150.0
    arm_bottom_at_lift_bottom_mm: float = 1700.0
    panel_align_tol_m: float = 0.03
    panel_move_tol_m: float = 0.02
    panel_move_retry_max: int = 2
    panel_cover_step_m: float = 0.05
    panel_cover_back_max_m: float = 0.30
    panel_reaim_max: int = 3
    panel_turn_settle_ms: float = 500.0
    panel_turn_retry_max: int = 5         # 盤の作業の旋回で残りを回す回数（お立会試験は witness_turn_retry_max）
    panel_lift_stale_retry_max: int = 2   # 天井の値の一時の読み失敗（CEILING_STALE）で LIFT_UP を出し直す回数（1 盤）
    panel_clear_retry_ms: float = 3000.0  # 腕の範囲の問い合わせの答えを待つ間。越えたら新しい id で出し直す（WP-PANEL-12）

    def __post_init__(self):
        # 低いと盤前で腕を上げる高さが足りなくなる。2.9 超は ss が依頼を拒否する
        v = self.top_height_default_m
        if not math.isfinite(v) or v <= 0.0 or v > 2.9:
            raise ValueError(f"top_height_default_m={v}: 有限・0 より大きい・2.9 以下でなければならない")


# ---------------------------------------------------------------------------
# 入力の型
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class SsRect:
    """ss の盤 1 面（PanelTop）。依頼した時点の機体基準（前が x・左が y・角度は反時計回り）。

    yaw_rad は基準の辺（機体側に最も向いていた辺）の外向きの法線。width_m はその辺の長さ、
    depth_m はそれと直交する辺の長さ。
    """
    x_m: float
    y_m: float
    yaw_rad: float
    width_m: float
    depth_m: float
    pos_std_m: float = 0.0
    yaw_std_deg: float = 0.0
    lugs: int = 0
    front_known: bool = False
    front_yaw_rad: float = 0.0
    top_height_m: float = 0.0   # 天面の高さ（自律測定は矩形を使わない。運ぶだけ）
    depth_measured: bool = True   # 奥行きを測れたか（ss の口の版 3。測れていなければ奥行きは既定値）


@dataclass(frozen=True)
class Panel:
    """配置図の盤（回る順・立ち位置の入力）。"""
    panel_id: str
    x: float
    y: float
    front_yaw: float
    front_half_m: float = 0.0    # 中心から正面の辺まで
    front_length_m: float = 0.0  # 正面の辺の長さ
    depth_measured: bool = True   # 奥行きを測れたか（配置図の盤前の作業が読む。DetailedDesign-auto.md §2.5）
    lugs: int = 0                # 結べた吊り金具の数（§2.9 の道では台帳の金具。ss の矩形の道では ss が使った数）
    top_height_m: float = 0.0    # 天面の高さ（§2.9 の道では金具の高さから。ss の矩形の道では runner が置く）


@dataclass(frozen=True)
class SsLug:
    """ss の吊り金具（拾った吊り金具ごと。依頼した時点の機体基準。前が x・左が y）。

    height_m はリングの高さ（無ければ None）。conf は確からしさ。
    ring_yaw_rad はリング面の向き（機体基準・[0, π)・180° 周期。読めなければ None）
    とそのばらつきの見積もり（度。読めなければ None）。
    """
    x_m: float
    y_m: float
    height_m: Optional[float] = None
    conf: float = 0.0
    ring_yaw_rad: Optional[float] = None
    ring_yaw_std_deg: Optional[float] = None


@dataclass(frozen=True)
class MapLug:
    """地図の座標に直した吊り金具（lug_to_map の出力）。"""
    x: float
    y: float
    height_m: Optional[float] = None
    conf: float = 0.0
    distance_m: float = 0.0      # 依頼した時点の機体の中心からの水平の距離
    ring_yaw_rad: Optional[float] = None       # リング面の向き（地図の座標・[0, π)）
    ring_yaw_std_deg: Optional[float] = None   # そのばらつきの見積もり（度）


@dataclass
class LedgerLug:
    """金具の台帳の 1 件（§2.9）。位置は地図の座標。weight_sum は重みの合計。

    first_pose は最初に見たときの機体の位置（地図の座標。線の外向きを決める）。
    """
    x: float
    y: float
    height_m: Optional[float] = None
    weight_sum: float = 0.0
    count: int = 0
    first_pose: Optional[Pose] = None
    ring_yaw_rad: Optional[float] = None       # リング面の向き（地図の座標・[0, π)）
    ring_yaw_std_deg: Optional[float] = None   # まとめた向きのばらつきの見積もり（度）
    info_xx: Optional[float] = None
    info_xy: Optional[float] = None
    info_yy: Optional[float] = None
    info_bx: Optional[float] = None
    info_by: Optional[float] = None


@dataclass(frozen=True)
class Grid:
    """nav_msgs/OccupancyGrid と同じ意味。data は行優先（index = row * width + col）。−1 は分からない。"""
    resolution: float
    origin_x: float
    origin_y: float
    width: int
    height: int
    data: Sequence[int]
    origin_yaw: float = 0.0
    # 原点の向きの cos・sin を前もって計算したもの（_grid_cell の毎回の cos・sin を省く。WP-AUTO-25）。
    _cos_yaw: float = field(default=1.0, init=False, repr=False, compare=False)
    _sin_yaw: float = field(default=0.0, init=False, repr=False, compare=False)

    def __post_init__(self):
        object.__setattr__(self, "_cos_yaw", math.cos(self.origin_yaw))
        object.__setattr__(self, "_sin_yaw", math.sin(self.origin_yaw))


@dataclass(frozen=True)
class ThStatus:
    """/measure/status から読んだもの。read_ms は読めた時刻。"""
    read_ms: Optional[float] = None
    interface_version: Optional[str] = None
    mode: Optional[str] = None
    state: Optional[str] = None
    pose_valid: bool = False
    map_instance_id: str = ""
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    blocked_reason: str = ""  # th の BLOCKED の理由（blocked が偽なら空。WP-AUTO-19）
    reentry_required: bool = False


@dataclass(frozen=True)
class LiftStatus:
    """昇降機の口が読むもの。None は読めない。"""
    height_read_ms: Optional[float] = None   # 高さを読めた時刻
    at_bottom: Optional[bool] = None
    height_above_bottom_mm: Optional[float] = None
    height_mm: Optional[float] = None   # 下端を 0 とした高さ（DetailedDesign-witness.md §1.1）
    moving: Optional[bool] = None       # goto の途中で動いているか（witness の関門が見る）
    arm_read_ms: Optional[float] = None      # 腕の状態を読めた時刻
    arm_stowed: Optional[bool] = None
    # 測定機構が付いているか。False のときだけ腕の条件を外す。None（分からない）は付いているとみなす
    mechanism_attached: Optional[bool] = None
    arm_link_ok: Optional[bool] = None       # 腕の制御器と通信できるか（None は読めない = できない扱い）
    # 以下は WP-AUTO-03 で足した（None は読めない）
    origin_ok: Optional[bool] = None         # 昇降機の原点が取れているか（PREPARE）
    operator_is_human: Optional[bool] = None  # いま昇降機を操作している元が人か（割り込み）


@dataclass(frozen=True)
class ArmCtlStatus:
    """腕の制御器の口が読むもの（DetailedDesign-witness.md §1.1）。None は読めない。

    stowed / deployed は腕の格納位置・展開位置。meas_phase は測定の流れの段
    (idle / lower / contact / saved / tip_up / raise_back)。meas_result は最後の結果
    ("" はまだ無い / done / not_reached / no_contact / stopped / fault / rejected)。
    meas_reason は fault・rejected の理由。state は IDLE / MOVING / HOLD / FAULT / ESTOP。
    """
    read_ms: Optional[float] = None
    state: Optional[str] = None
    stowed: Optional[bool] = None
    deployed: Optional[bool] = None
    meas_phase: str = "idle"
    meas_result: str = ""
    meas_reason: str = ""
    meas_ready: Optional[bool] = None
    tip_moving: bool = False
    meas_id: Optional[int] = None   # 最後に受けた・拒んだ measure の id（まだ無ければ None）
    tip_clear: bool = True          # 先端が上がっているか（一度も流していなければ True）
    # WAIVER(demo): W-3 当てずに止める（DetailedDesign-witness.md §8.1）。meas_touch は
    # tip_drive && tip_contact、meas_touched は meas.touched（当てたか。流していなければ None）。
    meas_touch: Optional[bool] = None
    meas_touched: Optional[bool] = None
    # WAIVER(demo): W-4 格納の確かめ（§8.2）。stow_sw は equip.stow_sw、ほかは状態の配信の欄。
    stow_sw: Optional[bool] = None
    stow_confirm_wait: bool = False
    stow_confirmed: bool = False
    stow_confirm_rejected: bool = False
    # 動く前の警告の音（DetailedDesign-arm.md §16.4 の state.warn）。None は読めない（不明）
    warn_on: Optional[bool] = None
    warn_preroll: Optional[bool] = None
    warn_audible: Optional[bool] = None
    warn_reason: Optional[str] = None


@dataclass(frozen=True)
class SsStatus:
    read_ms: Optional[float] = None
    state: Optional[str] = None


@dataclass(frozen=True)
class Snapshot:
    """状態機械が集めた「いまの様子」。None は口が無い・読めない。"""
    now_ms: float
    th: Optional[ThStatus] = None
    lift: Optional[LiftStatus] = None
    ss: Optional[SsStatus] = None
    arm: Optional[ArmCtlStatus] = None   # 腕の制御器の様子（witness のみ使う）
    runner_phase: str = ""               # 自律測定の Runner の段（witness の始めるの関門が見る）


@dataclass(frozen=True)
class GateResult:
    allowed: bool
    reason: Optional[str] = None


@dataclass(frozen=True)
class WatchResult:
    stop: bool
    reason: Optional[str] = None


# ---------------------------------------------------------------------------
# unseen_ranges（見ていない方向）
# ---------------------------------------------------------------------------

def _seen_arcs(seen_from: Sequence[float], seen_span: Sequence[float], yaw0: float):
    """見た範囲を [0, 2π) の弧（開始, 終了）に直す。全周なら None。"""
    arcs: List[Tuple[float, float]] = []
    for f, s in zip(seen_from, seen_span):
        if s <= 0.0:
            continue
        if s >= TWO_PI - 1e-9:
            return None
        start = math.fmod(f + yaw0, TWO_PI)
        if start < 0.0:
            start += TWO_PI
        end = start + s
        if end > TWO_PI:
            arcs.append((start, TWO_PI))
            arcs.append((0.0, end - TWO_PI))
        else:
            arcs.append((start, end))
    return arcs


def unseen_ranges(seen_from: Sequence[float], seen_span: Sequence[float],
                  yaw0: float) -> Tuple[Tuple[float, float], ...]:
    """機体基準で見た範囲（開始・幅）から、地図の座標での見ていない方向（from, to）を求める。

    yaw0 は依頼した時点の機体の向き。重なる範囲・±π をまたぐ範囲・全周に対応する。
    """
    arcs = _seen_arcs(seen_from, seen_span, yaw0)
    if arcs is None:
        return ()
    arcs.sort()
    merged: List[List[float]] = []
    for a, b in arcs:
        if merged and a <= merged[-1][1] + 1e-9:
            merged[-1][1] = max(merged[-1][1], b)
        else:
            merged.append([a, b])
    if not merged:
        return ((-math.pi, math.pi),)
    gaps: List[Tuple[float, float]] = []
    for i in range(len(merged) - 1):
        gaps.append((merged[i][1], merged[i + 1][0]))
    # 末尾と先頭の隙間は 0 をまたいで 1 つになる
    wrap_start, wrap_end = merged[-1][1], merged[0][0] + TWO_PI
    gaps.append((wrap_start, wrap_end))
    out = []
    for g0, g1 in gaps:
        if g1 - g0 > 1e-9:
            out.append((wrap_angle(g0), wrap_angle(g1)))
    return tuple(out)


# ---------------------------------------------------------------------------
# group_rows・order_panels・stand_pose
# ---------------------------------------------------------------------------

def _right_axis(front_yaw: float) -> Tuple[float, float]:
    """正面に向かって右（盤の正面に立って盤を見たときの右手）の単位ベクトル。正面の向き + 90°。"""
    a = front_yaw + math.pi / 2.0
    return math.cos(a), math.sin(a)


def _circ_mean(angles: Sequence[float]) -> float:
    return math.atan2(sum(math.sin(a) for a in angles), sum(math.cos(a) for a in angles))


def group_rows(panels: Sequence[Panel], row_yaw_tol_rad: float,
               row_gap_max_m: float) -> List[List[str]]:
    """盤の一覧 → 列（盤 id の一覧の一覧）。

    正面の向きの差が row_yaw_tol_rad 以内で、横方向の隙間（中心間の横距離から両方の正面の辺の
    半分ずつを引いた値）が row_gap_max_m 以内、かつ正面の面の前後のずれも row_gap_max_m 以内の
    盤どうしを 1 列にする（つながりで推移的に束ねる。前後のずれの条件は設計書に無く、前後に並んだ
    盤を同じ列にしないために足した）。
    列の中は正面に向かって右から。列は先頭の盤の入力順。
    """
    n = len(panels)
    parent = list(range(n))

    def find(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for i in range(n):
        for j in range(i + 1, n):
            a, b = panels[i], panels[j]
            if abs(angle_diff(a.front_yaw, b.front_yaw)) > row_yaw_tol_rad:
                continue
            rx, ry = _right_axis(_circ_mean([a.front_yaw, b.front_yaw]))
            lateral = abs((b.x - a.x) * rx + (b.y - a.y) * ry)
            gap = lateral - a.front_length_m / 2.0 - b.front_length_m / 2.0
            # 前後に離れた盤（正面の面の位置が row_gap_max_m を超えてずれる）は別の列
            fyaw = _circ_mean([a.front_yaw, b.front_yaw])
            fa = a.x * math.cos(fyaw) + a.y * math.sin(fyaw) + a.front_half_m
            fb = b.x * math.cos(fyaw) + b.y * math.sin(fyaw) + b.front_half_m
            if gap <= row_gap_max_m + 1e-9 and abs(fa - fb) <= row_gap_max_m + 1e-9:
                parent[find(i)] = find(j)
    groups: Dict[int, List[int]] = {}
    for i in range(n):
        groups.setdefault(find(i), []).append(i)
    rows = []
    for idxs in sorted(groups.values(), key=lambda g: g[0]):
        rows.append(_sort_right_to_left([panels[i] for i in idxs]))
    return [[p.panel_id for p in r] for r in rows]


def _sort_right_to_left(ps: Sequence[Panel]) -> List[Panel]:
    rx, ry = _right_axis(_circ_mean([p.front_yaw for p in ps]))
    return sorted(ps, key=lambda p: -(p.x * rx + p.y * ry))


def order_panels(selected_ids: Sequence[str], rows: Sequence[Sequence[str]],
                 panels: Sequence[Panel], current_xy: Tuple[float, float]) -> List[str]:
    """選ばれた盤 → 回る順。近い列から（列までの距離は選ばれた盤のうち最も近いもの）。

    列の中は正面に向かって右から。列に入っていない盤は 1 枚だけの列として扱う。
    距離が同じ列は入力の順。
    """
    by_id = {p.panel_id: p for p in panels}
    sel = [i for i in selected_ids if i in by_id]
    sel_set = set(sel)
    row_lists: List[List[Panel]] = []
    used = set()
    for r in rows:
        members = [by_id[i] for i in r if i in sel_set and i not in used]
        used.update(i for i in r if i in sel_set)
        if members:
            row_lists.append(members)
    for i in sel:
        if i not in used:
            row_lists.append([by_id[i]])
            used.add(i)

    def dist(ps: Sequence[Panel]) -> float:
        return min(math.hypot(p.x - current_xy[0], p.y - current_xy[1]) for p in ps)

    order = sorted(range(len(row_lists)), key=lambda k: (dist(row_lists[k]), k))
    result: List[str] = []
    for k in order:
        result.extend(p.panel_id for p in _sort_right_to_left(row_lists[k]))
    return result


def stand_pose(panel: Panel, stand_distance_min_m: float, stand_margin_m: float) -> Pose:
    """立ち位置。正面の辺の中央から外へ stand_distance_min_m + stand_margin_m、向きは盤に向く。"""
    d = panel.front_half_m + stand_distance_min_m + stand_margin_m
    return Pose(panel.x + d * math.cos(panel.front_yaw),
                panel.y + d * math.sin(panel.front_yaw),
                wrap_angle(panel.front_yaw + math.pi))


# ---------------------------------------------------------------------------
# needs_back・order_back・back_stand_pose（§2.6・§3）
# ---------------------------------------------------------------------------

def _depth_m(panel: Panel) -> float:
    """盤の奥行き。中心から正面の辺までは対称なので 2 * front_half_m。"""
    return 2.0 * panel.front_half_m


def needs_back(panel: Panel, arm_reach_m: float, front_approach_min_m: float,
               corner_inset_m: float) -> bool:
    """背面側の訪問が要るか。奥行きが測れていないか、奥の隅の狙い（正面の面から
    depth_m − corner_inset_m）が正面側から届く距離（arm_reach_m − front_approach_min_m）
    を超えれば真。"""
    if not panel.depth_measured:
        return True
    return (_depth_m(panel) - corner_inset_m) > (arm_reach_m - front_approach_min_m)


def back_stand_pose(panel: Panel, panel_depth_max_m: float, stand_distance_min_m: float,
                    stand_margin_m: float) -> Pose:
    """背面側の立ち位置。背面の面は正面の辺の中央から内向きに depth_m（測れていなければ
    panel_depth_max_m）。そこから外（正面の向きと逆）へ stand_distance_min_m +
    stand_margin_m、向きは盤に向く（正面の向き）。"""
    depth = _depth_m(panel) if panel.depth_measured else panel_depth_max_m
    # 中心から背面の面までの距離（正面の向きの符号付き）: 正面の面は +front_half、
    # 背面の面は +front_half − depth。そこから外へさらに stand 距離だけ進む。
    offset = panel.front_half_m - depth - (stand_distance_min_m + stand_margin_m)
    return Pose(panel.x + offset * math.cos(panel.front_yaw),
                panel.y + offset * math.sin(panel.front_yaw),
                wrap_angle(panel.front_yaw))


def order_back(panels: Sequence[Panel], current_xy: Tuple[float, float],
               rows: Sequence[Sequence[str]], panel_depth_max_m: float,
               stand_distance_min_m: float, stand_margin_m: float) -> List[str]:
    """背面側の待ち → 回る順（§3 order_back）。

    列（rows）ごとにまとめ、立ち位置がいまの位置に最も近い列から。列の中は、
    いまの位置に近い端から列に沿って順に。列を終えたら、最後の立ち位置から
    次に近い列へ。rows に入っていない盤は 1 枚だけの列として扱う。
    """
    if not panels:
        return []
    by_id = {p.panel_id: p for p in panels}
    groups: List[List[Panel]] = []
    used = set()
    for r in rows:
        members = [by_id[i] for i in r if i in by_id and i not in used]
        used.update(p.panel_id for p in members)
        if members:
            groups.append(members)
    for p in panels:
        if p.panel_id not in used:
            groups.append([p])
            used.add(p.panel_id)
    stands = {p.panel_id: back_stand_pose(p, panel_depth_max_m, stand_distance_min_m,
                                           stand_margin_m) for p in panels}

    def _along(ps: Sequence[Panel]) -> List[Panel]:
        """列に沿って並べる（幅の向きへの射影が小さい順）。"""
        fyaw = _circ_mean([p.front_yaw for p in ps])
        rx, ry = _right_axis(fyaw)
        return sorted(ps, key=lambda p: p.x * rx + p.y * ry)

    remaining = list(range(len(groups)))
    cur = current_xy
    result: List[str] = []
    while remaining:
        best_k, best_d = None, None
        for k in remaining:
            d = min(math.hypot(stands[p.panel_id].x - cur[0], stands[p.panel_id].y - cur[1])
                    for p in groups[k])
            if best_d is None or d < best_d - 1e-12:
                best_k, best_d = k, d
        members = _along(groups[best_k])
        first, last = stands[members[0].panel_id], stands[members[-1].panel_id]
        if math.hypot(last.x - cur[0], last.y - cur[1]) < math.hypot(first.x - cur[0], first.y - cur[1]):
            members = list(reversed(members))
        result.extend(p.panel_id for p in members)
        cur = (stands[members[-1].panel_id].x, stands[members[-1].panel_id].y)
        remaining.remove(best_k)
    return result


# ---------------------------------------------------------------------------
# panel_points・point_stand・panel_raise_mm（DetailedDesign-panel.md §1・§3）
# ---------------------------------------------------------------------------

def panel_points(panel: Panel, side: str = "front", needs_back_flag: bool = False,
                 center_measured: bool = False,
                 params: Optional[Params] = None) -> List[Tuple[str, float, float]]:
    """測る点（§1.2）。訪問ごとの座標 (s, t) の並び（Spec-arm §2 順 7: 中央→手前→奥）。
    side は front / back。needs_back_flag は needs_back() の結果（正面側で奥の 2 隅を足すか）。
    center_measured は背面側で、正規側で center を測ったか（測っていなければ先頭に center）。
    """
    p = params or Params()
    d = _depth_m(panel) if panel.depth_measured else p.panel_depth_max_m
    w_m = panel.front_length_m
    c = p.corner_inset_m
    half_t = w_m / 2.0 - c
    pts = {
        "center": (-d / 2.0, 0.0),
        "near_left": (-c, -half_t),
        "near_right": (-c, half_t),
        "far_left": (-(d - c), -half_t),
        "far_right": (-(d - c), half_t),
    }
    if side == "back":
        names = [] if center_measured else ["center"]
        names += ["near_left", "near_right"]
    elif not panel.depth_measured:
        names = ["near_left", "near_right"]
    elif needs_back_flag:
        names = ["center", "near_left", "near_right"]
    else:
        names = ["center", "near_left", "near_right", "far_left", "far_right"]
    return [(n, pts[n][0], pts[n][1]) for n in names]


def point_stand(s_p: float, t_p: float, arm_reach_m: float,
                front_approach_min_m: float) -> Optional[Tuple[float, float]]:
    """点ごとの機体の位置（§1.3）。(s_r, rel_yaw) を返す。届かない点は None。
    rel_yaw は点への向きを、盤の近い面の外向き n に対する角度で表す。
    """
    if abs(t_p) >= arm_reach_m:
        return None
    s_r = s_p + math.sqrt(arm_reach_m * arm_reach_m - t_p * t_p)
    if s_r < front_approach_min_m:
        return None
    return (s_r, math.atan2(t_p, s_p - s_r))


def panel_raise_mm(panel: Panel, params: Optional[Params] = None) -> float:
    """「十分に上げる」高さ（§3。昇降機の下端からの位置）。"""
    p = params or Params()
    top_m = panel.top_height_m if panel.top_height_m else p.top_height_default_m
    return (top_m * 1000.0 + p.panel_cover_height_mm + p.panel_raise_margin_mm
            - p.arm_bottom_at_lift_bottom_mm)


# ---------------------------------------------------------------------------
# lug_to_map・merge_lugs・estimate_panels（§2.9・§3）
# ---------------------------------------------------------------------------

def _fold_pi(a: float) -> float:
    """角度を 180° 周期で [0, π) に畳む（リング面の向き用）。"""
    return a % math.pi


def _yaw_diff_pi(a: float, b: float) -> float:
    """180° 周期の向きどうしの最小の差（絶対値。0〜π/2）。"""
    d = (a - b) % math.pi
    return min(d, math.pi - d)


def _yaw_mean_pi(a: float, wa: float, b: float, wb: float) -> float:
    """180° 周期の向きの重みつき平均（角度を 2 倍して平均し、半分にして [0, π) に戻す）。"""
    x = wa * math.cos(2.0 * a) + wb * math.cos(2.0 * b)
    y = wa * math.sin(2.0 * a) + wb * math.sin(2.0 * b)
    return _fold_pi(0.5 * math.atan2(y, x))


def lug_to_map(lug: SsLug, request_pose: Pose) -> MapLug:
    """ss の金具（依頼した時点の機体基準）を、依頼した時点の自己位置で地図の座標に直す。

    あわせて機体の中心からの水平の距離を添える（重みの分母になる）。
    リング面の向きにも機体の向きを足し、π で畳んで [0, π) にする。
    """
    c, s = math.cos(request_pose.yaw), math.sin(request_pose.yaw)
    yaw = None if lug.ring_yaw_rad is None else _fold_pi(lug.ring_yaw_rad + request_pose.yaw)
    return MapLug(x=request_pose.x + c * lug.x_m - s * lug.y_m,
                  y=request_pose.y + s * lug.x_m + c * lug.y_m,
                  height_m=lug.height_m, conf=lug.conf,
                  distance_m=math.hypot(lug.x_m, lug.y_m),
                  ring_yaw_rad=yaw, ring_yaw_std_deg=lug.ring_yaw_std_deg)


def _lug_information(distance_m: float, x: float, y: float,
                     first_pose: Optional[Pose], p: Params) -> Tuple[float, float, float]:
    """1 回の見え方の対称情報行列 (xx, xy, yy)。"""
    sigma_r = p.lug_sigma0_m + p.lug_sigma_k * distance_m * distance_m
    radial_info = 1.0 / (sigma_r * sigma_r)
    if first_pose is None:
        return radial_info, 0.0, radial_info
    dx, dy = x - first_pose.x, y - first_pose.y
    origin_distance = math.hypot(dx, dy)
    if origin_distance <= 0.001:
        return radial_info, 0.0, radial_info
    ux, uy = dx / origin_distance, dy / origin_distance
    sigma_b = p.lug_sigma_bearing0_m + p.lug_sigma_bearing_k * distance_m
    bearing_info = 1.0 / (sigma_b * sigma_b)
    return (radial_info * ux * ux + bearing_info * uy * uy,
            (radial_info - bearing_info) * ux * uy,
            radial_info * uy * uy + bearing_info * ux * ux)


def _inverse_sym2(xx: float, xy: float, yy: float) -> Tuple[float, float, float]:
    det = xx * yy - xy * xy
    return yy / det, -xy / det, xx / det


def _ledger_information(lug: LedgerLug) -> Tuple[float, float, float, float, float]:
    """現行の情報行列、または旧台帳の等方近似と情報ベクトルを返す。"""
    if (lug.info_xx is not None and lug.info_xy is not None and lug.info_yy is not None
            and lug.info_bx is not None and lug.info_by is not None):
        return lug.info_xx, lug.info_xy, lug.info_yy, lug.info_bx, lug.info_by
    diag = lug.weight_sum / 2.0
    return diag, 0.0, diag, diag * lug.x, diag * lug.y


def merge_lugs(ledger: Sequence[LedgerLug], new_lugs: Sequence[MapLug], params: Params,
               first_pose: Optional[Pose] = None) -> List[LedgerLug]:
    """見え方を異方性情報行列で台帳へまとめ、位置と同じ金具かを推定する（§2.9）。

    距離方向の σr = lug_sigma0_m + lug_sigma_k × d²、方位方向の σb =
    lug_sigma_bearing0_m + lug_sigma_bearing_k × d とする。距離方向は依頼時の
    first_pose から金具へ向かう方向で、first_pose が無い・金具まで 1 mm 以内なら両方向とも σr。
    見え方の情報を台帳の情報行列・情報ベクトルへ加え、位置は逆行列と情報ベクトルの積で求める。
    古い台帳の情報行列が無い場合は diag(weight_sum/2, weight_sum/2) として扱う。
    weight_sum は情報行列の trace。高さ・リング向き・ばらつきの平均には見え方の trace を重みに使う。

    同じ金具の候補は lug_merge_m 以内に限る。lug_merge_always_m 以内はリング向きを
    見ずに同じとし、それ以外は既存のリング向き条件を適用してから、台帳と観測の共分散
    （台帳各軸には lug_cov_floor_m² を加算）の合計によるマハラノビス距離の 2 乗が lug_merge_chi2
    以下なら同じとする。always 候補があればユークリッド距離最小、それ以外は d² 最小を選ぶ。
    向きの差は 180° 周期、ばらつきは度単位で比較する。高さとリング面の向きの扱いは従来どおり。
    """
    out = [LedgerLug(l.x, l.y, l.height_m, l.weight_sum, l.count, l.first_pose,
                     l.ring_yaw_rad, l.ring_yaw_std_deg,
                     l.info_xx, l.info_xy, l.info_yy, l.info_bx, l.info_by) for l in ledger]
    for nl in new_lugs:
        ixx, ixy, iyy = _lug_information(nl.distance_m, nl.x, nl.y, first_pose, params)
        obs_w = ixx + iyy
        obs_bx, obs_by = ixx * nl.x + ixy * nl.y, ixy * nl.x + iyy * nl.y
        obs_cxx, obs_cxy, obs_cyy = _inverse_sym2(ixx, ixy, iyy)
        hit = None
        hit_chi2 = math.inf
        always_hit = None
        always_dist_m = math.inf
        for l in out:
            dx, dy = l.x - nl.x, l.y - nl.y
            dist_m = math.hypot(dx, dy)
            if dist_m > params.lug_merge_m:
                continue
            if (dist_m > params.lug_merge_always_m
                    and l.ring_yaw_rad is not None and nl.ring_yaw_rad is not None
                    and l.ring_yaw_std_deg is not None and nl.ring_yaw_std_deg is not None
                    and math.degrees(_yaw_diff_pi(l.ring_yaw_rad, nl.ring_yaw_rad))
                    > params.lug_merge_yaw_k * math.hypot(l.ring_yaw_std_deg, nl.ring_yaw_std_deg)):
                continue    # 近いが向きが違う金具（継ぎ目をはさむ隣の金具）とはまとめない
            if dist_m <= params.lug_merge_always_m:
                if dist_m < always_dist_m:
                    always_hit, always_dist_m = l, dist_m
                continue
            lixx, lixy, liyy, _, _ = _ledger_information(l)
            lcxx, lcxy, lcyy = _inverse_sym2(lixx, lixy, liyy)
            sxx = lcxx + params.lug_cov_floor_m ** 2 + obs_cxx
            sxy = lcxy + obs_cxy
            syy = lcyy + params.lug_cov_floor_m ** 2 + obs_cyy
            qxx, qxy, qyy = _inverse_sym2(sxx, sxy, syy)
            chi2 = qxx * dx * dx + 2.0 * qxy * dx * dy + qyy * dy * dy
            if chi2 <= params.lug_merge_chi2 and chi2 < hit_chi2:
                hit, hit_chi2 = l, chi2
        if always_hit is not None:
            hit = always_hit
        if hit is None:
            out.append(LedgerLug(nl.x, nl.y, nl.height_m, obs_w, 1, first_pose,
                                 nl.ring_yaw_rad, nl.ring_yaw_std_deg,
                                 ixx, ixy, iyy, obs_bx, obs_by))
        else:
            lixx, lixy, liyy, libx, liby = _ledger_information(hit)
            old_w = lixx + liyy
            total = old_w + obs_w
            if hit.ring_yaw_rad is not None and nl.ring_yaw_rad is not None:
                hit.ring_yaw_rad = _yaw_mean_pi(hit.ring_yaw_rad, old_w, nl.ring_yaw_rad, obs_w)
            elif hit.ring_yaw_rad is None:
                hit.ring_yaw_rad = nl.ring_yaw_rad
            if hit.ring_yaw_std_deg is not None and nl.ring_yaw_std_deg is not None:
                hit.ring_yaw_std_deg = math.sqrt(
                    (old_w * hit.ring_yaw_std_deg ** 2 + obs_w * nl.ring_yaw_std_deg ** 2) / total)
            elif hit.ring_yaw_std_deg is None:
                hit.ring_yaw_std_deg = nl.ring_yaw_std_deg
            if hit.height_m is not None and nl.height_m is not None:
                hit.height_m = (hit.height_m * old_w + nl.height_m * obs_w) / total
            elif hit.height_m is None:
                hit.height_m = nl.height_m
            hit.info_xx, hit.info_xy, hit.info_yy = lixx + ixx, lixy + ixy, liyy + iyy
            hit.info_bx, hit.info_by = libx + obs_bx, liby + obs_by
            cov_xx, cov_xy, cov_yy = _inverse_sym2(hit.info_xx, hit.info_xy, hit.info_yy)
            hit.x = cov_xx * hit.info_bx + cov_xy * hit.info_by
            hit.y = cov_xy * hit.info_bx + cov_yy * hit.info_by
            hit.weight_sum = hit.info_xx + hit.info_yy
            hit.count += 1
    return out


def _grid_cell(grid: Grid, x: float, y: float) -> Optional[int]:
    """地図の座標の点が入るマスの値（地図の外は None）。"""
    gc, gs = grid._cos_yaw, grid._sin_yaw
    wx, wy = x - grid.origin_x, y - grid.origin_y
    lx, ly = gc * wx + gs * wy, -gs * wx + gc * wy
    col = int(math.floor(lx / grid.resolution))
    row = int(math.floor(ly / grid.resolution))
    if col < 0 or row < 0 or col >= grid.width or row >= grid.height:
        return None
    return grid.data[row * grid.width + col]


def _cell_free(grid: Grid, x: float, y: float, p: Params) -> bool:
    """空きのマスか（分からないマス・地図の外は空きでない。§2.9 の外向きの確かめ）。"""
    v = _grid_cell(grid, x, y)
    return v is not None and 0 <= v < p.map_occupied_min


def _cell_occupied(grid: Grid, x: float, y: float, p: Params) -> bool:
    v = _grid_cell(grid, x, y)
    return v is not None and v >= p.map_occupied_min


def _between_free(grid: Grid, ax: float, ay: float, bx: float, by: float, p: Params,
                  _cache=None) -> bool:
    """2 つの線（または対と 1 個の金具）の間に空きのマスがあるか（§2.9 の段 5 の先頭の文）。

    点 (ax, ay) から (bx, by) への線分を地図の解像度ほどの刻みでたどり、両端から
    lug_front_inset_m を除いた区間に空き（分からないマスは空きでない）のマスが
    1 つでもあれば真。盤の中は塞がっているか分からない。通路は空き。
    _cache が渡されたら、端点の組（順序はどちらでも同じ）で結果を覚える（WP-AUTO-25）。
    """
    key = None
    if _cache is not None:
        key = (ax, ay, bx, by) if (ax, ay) <= (bx, by) else (bx, by, ax, ay)
        if key in _cache:
            return _cache[key]
    result = _between_free_uncached(grid, ax, ay, bx, by, p)
    if _cache is not None:
        _cache[key] = result
    return result


def _between_free_uncached(grid: Grid, ax: float, ay: float, bx: float, by: float,
                           p: Params) -> bool:
    dx, dy = bx - ax, by - ay
    length = math.hypot(dx, dy)
    inset = p.lug_front_inset_m
    if length <= 2.0 * inset:
        return False
    step = grid.resolution if grid.resolution > 0 else 0.05
    ux, uy = dx / length, dy / length
    dist = inset
    while dist <= length - inset + 1e-9:
        if _cell_free(grid, ax + dist * ux, ay + dist * uy, p):
            return True
        dist += step
    # 区間の末端（length - inset）も確かめる
    if not (dist - step > length - inset + 1e-9):
        return _cell_free(grid, ax + (length - inset) * ux, ay + (length - inset) * uy, p)
    return False


@dataclass
class _LugLine:
    """金具の線（§2.9 の推定の段 1）。members は台帳の金具。dir_rad は線の方向。"""
    members: List[LedgerLug]
    dir_rad: float
    outward_rad: float = 0.0   # 線の外向き（段 2 で決める）


def _line_dir(members: Sequence[LedgerLug]) -> float:
    """金具の並びの方向（主成分。1 個だけなら不明なので 0）。"""
    if len(members) < 2:
        return 0.0
    mx = sum(l.x for l in members) / len(members)
    my = sum(l.y for l in members) / len(members)
    sxx = sum((l.x - mx) ** 2 for l in members)
    sxy = sum((l.x - mx) * (l.y - my) for l in members)
    syy = sum((l.y - my) ** 2 for l in members)
    return 0.5 * math.atan2(2.0 * sxy, sxx - syy)


def _seen_side(members: Sequence[LedgerLug], d: float) -> int:
    """線の法線（d + 90° / d - 90° の番号）で、最初に見たときの機体の側。"""
    normals = [wrap_angle(d + math.pi / 2.0), wrap_angle(d - math.pi / 2.0)]
    mx = sum(l.x for l in members) / len(members)
    my = sum(l.y for l in members) / len(members)
    votes = [0, 0]
    for l in members:
        if l.first_pose is None:
            continue
        vx, vy = l.first_pose.x - mx, l.first_pose.y - my
        for k, n in enumerate(normals):
            if vx * math.cos(n) + vy * math.sin(n) > 0.0:
                votes[k] += 1
    return 0 if votes[0] >= votes[1] else 1


def _has_free_toward(grid: Grid, members: Sequence[LedgerLug], outward: float, p: Params) -> bool:
    mx = sum(l.x for l in members) / len(members)
    my = sum(l.y for l in members) / len(members)
    ox, oy = math.cos(outward), math.sin(outward)
    steps = max(1, int(p.lug_face_max_m / 0.05))
    for s in range(1, steps + 1):
        dist = s * 0.05
        if _cell_free(grid, mx + dist * ox, my + dist * oy, p):
            return True
    return False


def _split_line_segments(members: Sequence[LedgerLug], d: float, p: Params) -> List[List[LedgerLug]]:
    """線に沿って並べ、隣り合う金具の間が lug_line_gap_max_m を超える所で切る（段 1）。"""
    ax, ay = math.cos(d), math.sin(d)
    ordered = sorted(members, key=lambda l: l.x * ax + l.y * ay)
    segments: List[List[LedgerLug]] = []
    cur: List[LedgerLug] = []
    prev_t: Optional[float] = None
    for lug in ordered:
        t = lug.x * ax + lug.y * ay
        if prev_t is not None and t - prev_t > p.lug_line_gap_max_m + 1e-9:
            segments.append(cur)
            cur = []
        cur.append(lug)
        prev_t = t
    if cur:
        segments.append(cur)
    return segments


def _face_support_ratio(members: Sequence[LedgerLug], outward: float, grid: Grid,
                        p: Params) -> float:
    """線の金具のうち、外向きに lug_face_max_m 以内に塞がったマスがあるものの割合（段 1）。

    金具ごとに外向きの範囲を 3 つに分ける: (a) 塞がったマスがある = 支えあり
    (b) 塞がったマスは無く空きのマスがある = 支えなし (c) 分からないマス（と地図の
    外）だけ = 数えない。割合は (a) / ((a) + (b))。手で書いた期待値の試験は
    test_lug_core.py の WP-AUTO-22 の場面を見よ。
    """
    if not members:
        return 0.0
    ox, oy = math.cos(outward), math.sin(outward)
    steps = max(1, int(p.lug_face_max_m / 0.05))
    supported = 0    # (a)
    unsupported = 0  # (b)
    for lug in members:
        has_occupied = False
        has_free = False
        for s in range(1, steps + 1):
            dist = s * 0.05
            v = _grid_cell(grid, lug.x + dist * ox, lug.y + dist * oy)
            if v is None or v < 0:
                continue    # (c) 分からないマスと地図の外は数えない
            if v >= p.map_occupied_min:
                has_occupied = True
            else:
                has_free = True
        if has_occupied:
            supported += 1
        elif has_free:
            unsupported += 1
    denom = supported + unsupported
    if denom == 0:
        # 分からないマスだけの金具しか無い線は面の線とみなす（§2.9 の段 1）。
        return 1.0
    return supported / denom


def _lug_lines(lugs: Sequence[LedgerLug], grid: Grid, p: Params,
               _between_cache=None, _b2b_cache=None) -> List[_LugLine]:
    """金具をまっすぐ並ぶ組（金具の線）に分ける（段 1）。

    線からの外れが lug_line_tol_m 以内の金具を同じ線にする。線は線に沿って
    隣り合う金具の間が lug_line_gap_max_m を超える所で切り、区間ごとに 1 本とする
    （候補の比べ方は切ったあとの線で比べる）。**線は、地図で盤の面に支えられている
    ものだけを使う**: 線の金具ごとに外向きに lug_face_max_m 以内に塞がったマスが
    あるかを見て、その割合が lug_face_support_min 以上の線（面の線）か、面の線と
    背中合わせ（段 2 の条件。間に空きが無い）の線（盤越しの奥の線）だけを残す。
    残した線どうしで「いちばん多くの金具が並ぶ線から取る」を行う。残った 1 個は
    「L 字の 3 個（奥が 1 個）」の段 5 のため、1 個だけの線として残す
    （その線の向きは段 5 で手前の線の向きと平行なものとして扱う）。
    """
    # WP-AUTO-25: 1 回の線分けの中で使い回す覚え（金具の組を鍵にする。
    # estimate_panels の呼び出しをまたいで使わないので、地図・値が変わっても古い結果は出ない）。
    all_lugs = list(lugs)
    all_xs = [l.x for l in all_lugs]
    all_ys = [l.y for l in all_lugs]
    all_ids = [id(l) for l in all_lugs]
    tol = p.lug_line_tol_m
    atan2, sin, cos = math.atan2, math.sin, math.cos
    band_cache: Dict[tuple, List[int]] = {}   # 金具の対 -> その 2 点の線の帯に入る金具の番号（最初の台帳）
    # 帯の前計算（WP-AUTO-25）: 金具 i から見た他の金具の向き（π で割った値）を並べ、
    # 向きの近い窓だけを正確に確かめる。窓の外の金具は帯に入れない（向きの差が
    # asin(tol / i からの距離）を超えるので、線からの外れが tol を超える）。
    _n_all = len(all_lugs)
    for _i in range(_n_all):
        _rx, _ry = all_xs[_i], all_ys[_i]
        _others = []
        _d_min = math.inf
        for _k in range(_n_all):
            if _k == _i:
                continue
            _dxk, _dyk = all_xs[_k] - _rx, all_ys[_k] - _ry
            _dk = math.hypot(_dxk, _dyk)
            if _dk < _d_min:
                _d_min = _dk
            _others.append((atan2(_dyk, _dxk) % math.pi, _k))
        _others.sort()
        _angs = [_a for _a, _ in _others]
        _ks = [_k for _, _k in _others]
        _ext_angs = _angs + [_a + math.pi for _a in _angs]
        _ext_ks = _ks + _ks
        _w = math.pi / 2.0 if _d_min <= tol else math.asin(tol / _d_min)
        _w += 1e-12
        for _pos in range(len(_others)):
            _a, _k = _others[_pos]
            if _k < _i:
                continue
            _dx, _dy = all_xs[_k] - _rx, all_ys[_k] - _ry
            if _dx * _dx + _dy * _dy < 1e-18:
                continue
            _d = atan2(_dy, _dx)
            _nx, _ny = -sin(_d), cos(_d)
            _center = _a + math.pi
            _lo = bisect.bisect_left(_ext_angs, _center - _w)
            _hi = bisect.bisect_right(_ext_angs, _center + _w)
            _band = [_i]
            for _t in range(_lo, _hi):
                _kk = _ext_ks[_t]
                if _kk == _k or abs((all_xs[_kk] - _rx) * _nx
                                   + (all_ys[_kk] - _ry) * _ny) <= tol:
                    _band.append(_kk)
            _band.sort()
            _ida, _idb = all_ids[_i], all_ids[_k]
            band_cache[(_ida, _idb) if _ida < _idb else (_idb, _ida)] = _band
    pairs_cache: Dict[frozenset, list] = {}          # 金具の組 -> 線の上の対
    dir_cache: Dict[frozenset, float] = {}           # 金具の組 -> 線の向き（_line_dir）
    segs_cache: Dict[tuple, tuple] = {}              # 金具の対 -> （帯の金具の番号, 切り分け）
    if _between_cache is None:
        _between_cache = {}
    if _b2b_cache is None:
        _b2b_cache = {}
    remaining = list(lugs)
    lines: List[_LugLine] = []
    while len(remaining) >= 2:
        remaining_ids = {id(l) for l in remaining}
        # 候補の線をすべて作る（切った区間ごと）。同じ金具の組は 1 本にまとめる。
        # 同じ金具の組の対の数えを繰り返さない（組を鍵に覚える。WP-AUTO-25）。
        cand_by_key: Dict[frozenset, _LugLine] = {}
        cand_seen = set()
        for i in range(len(remaining)):
            ri = remaining[i]
            rx, ry = ri.x, ri.y
            for j in range(i + 1, len(remaining)):
                rj = remaining[j]
                dx, dy = rj.x - rx, rj.y - ry
                if dx * dx + dy * dy < 1e-18:
                    continue
                d = atan2(dy, dx)
                pair_key = (id(ri), id(rj)) if id(ri) < id(rj) else (id(rj), id(ri))
                full = band_cache.get(pair_key)
                if full is None:
                    nx, ny = -sin(d), cos(d)
                    full = [k for k, (x, y) in enumerate(zip(all_xs, all_ys))
                            if abs((x - rx) * nx + (y - ry) * ny) <= tol]
                    band_cache[pair_key] = full   # 前計算に無い対（念のため）
                filt = tuple(full) if len(remaining) == len(all_lugs) else \
                    tuple(k for k in full if all_ids[k] in remaining_ids)
                if len(filt) < 2:
                    continue
                cached = segs_cache.get(pair_key)
                if cached is not None and cached[0] == filt:
                    contribs = cached[1]
                else:
                    members = [all_lugs[k] for k in filt]
                    if len(members) == 2:
                        # 2 個だけのときの切り分け（_split_line_segments と同じ。対の距離が
                        # lug_line_gap_max_m を超えたら 2 本の 1 個になるので候補にしない）
                        ax, ay = math.cos(d), math.sin(d)
                        ts = [l.x * ax + l.y * ay for l in members]
                        if abs(ts[1] - ts[0]) > p.lug_line_gap_max_m + 1e-9:
                            segs_cache[pair_key] = (filt, [])
                            continue
                        segs = [sorted(members, key=lambda l: l.x * ax + l.y * ay)]
                    else:
                        segs = _split_line_segments(members, d, p)
                    contribs = []
                    for seg in segs:
                        if len(seg) < 2:
                            continue
                        key = frozenset(id(l) for l in seg)
                        cand_dir = dir_cache.get(key)
                        if cand_dir is None:
                            cand_dir = _line_dir(seg)
                            dir_cache[key] = cand_dir
                        pairs = pairs_cache.get(key)
                        if pairs is None:
                            pairs = _pairs_on_line(_LugLine(seg, cand_dir), p)
                            pairs_cache[key] = pairs
                        if pairs:
                            contribs.append((key, seg, cand_dir))
                    segs_cache[pair_key] = (filt, contribs)
                for key, seg, cand_dir in contribs:
                    if key in cand_seen:
                        continue
                    cand_seen.add(key)
                    cand_by_key[key] = _LugLine(seg, cand_dir)
        cand_list = list(cand_by_key.values())
        if not cand_list:
            break
        # 候補の点（見た側に空き, 金具の数, 見えた回数, 対の数, 対にならない金具の少なさ）。
        # 面の支え・背中合わせ（外向きを決める）は、点の高い順に調べ、最初に通った線を取る
        # （点は外向き・面に依らないので、結果は全部を調べたときと同じ。WP-AUTO-25）。
        scored = []
        for line in cand_list:
            pairs = pairs_cache.get(frozenset(id(l) for l in line.members))
            if pairs is None:
                pairs = _pairs_on_line(line, p)
            seen = _seen_side(line.members, line.dir_rad)
            seen_normal = wrap_angle(line.dir_rad + math.pi / 2.0) if seen == 0 else \
                wrap_angle(line.dir_rad - math.pi / 2.0)
            good = _has_free_toward(grid, line.members, seen_normal, p)
            mean_count = sum(l.count for l in line.members) / len(line.members)
            score = (1 if good else 0, len(line.members), mean_count, len(pairs),
                     -(len(line.members) - 2 * len(pairs)))
            scored.append((score, line))
        scored.sort(key=lambda e: e[0], reverse=True)
        b2b_ctx = _b2b_context(cand_list, _b2b_cache)
        b2b_memo: Dict[int, object] = {}
        face_memo: Dict[int, bool] = {}

        def _b2b_entry(line):
            if id(line) not in b2b_memo:
                b2b_memo[id(line)] = _b2b_one(line, cand_list, b2b_ctx, grid, p,
                                             _b2b_cache, _between_cache)
            return b2b_memo[id(line)]

        def _face_ok(line):
            if id(line) not in face_memo:
                entry = _b2b_entry(line)
                line.outward_rad = entry[0] if entry is not None else _line_outward(grid, line, p)
                face_memo[id(line)] = _face_support_ratio(
                    line.members, line.outward_rad, grid, p) >= p.lug_face_support_min - 1e-9
            return face_memo[id(line)]

        def _eligible(line):
            if _face_ok(line):
                return True
            entry = _b2b_entry(line)
            if entry is None:
                return False
            counterparts = {id(l) for l in entry[1]}
            return any(other is not line
                       and any(id(l) in counterparts for l in other.members)
                       and _face_ok(other)
                       for other in cand_list)

        best = None
        for score, line in scored:
            if _eligible(line):
                best = (score, line.members, line.dir_rad)
                break
        if best is None:
            break
        _, members, d = best
        # WP-AUTO-31: 選んだ線の金具を 1 個を除いてすべて含み、金具がより多い別の
        # 使える候補の線があれば、そちらを取る（複数あれば金具の最も多いもの、
        # 同じなら今の点の順＝scored の順）。含む関係は金具の id の集合で見る。
        best_ids = {id(l) for l in members}
        replacement = None
        for score, line in scored:
            if len(line.members) <= len(members):
                continue
            # ほぼ平行な線だけを比べる（直行する線への取り替えは、列の線を壊す）。
            _ad = abs(angle_diff(line.dir_rad, d))
            if _ad > p.row_yaw_tol_rad and abs(math.pi - _ad) > p.row_yaw_tol_rad:
                continue
            if len(best_ids - {id(l) for l in line.members}) > 1:
                continue
            if not _eligible(line):
                continue
            if replacement is None or len(line.members) > len(replacement.members):
                replacement = line
        if replacement is not None:
            members, d = replacement.members, replacement.dir_rad
        lines.append(_LugLine(members, d))
        remaining = [l for l in remaining if l not in members]
    for l in remaining:
        lines.append(_LugLine([l], 0.0))
    return lines


def _back_to_back(lines: Sequence[_LugLine], grid: Grid, p: Params,
                  _cache=None, _between_cache=None):
    """背中合わせの線の組（段 2）を返す。

    {id(line): (outward, [counterpart lugs])}。平行な別の線が
    panel_depth_min_m〜panel_depth_max_m の距離にあれば背中合わせとし、外向きは
    相手の線と逆の側（相手の線からこの線への法線）にする。候補が複数あれば
    対の揃う数が最も多い線（同点は距離の最も近い線）で外向きを決める。
    対の内側の確かめ（段 3）には、対の揃う数が 1 以上の候補と選んだ相手の
    金具だけを使う（WP-AUTO-30）。2 つの線の間の地図に空きのマスがあれば
    背中合わせにしない（§2.9 の段 5 の先頭の文。線の中点どうしの線分で見る）。
    """
    ctx = _b2b_context(lines, _cache)
    result = {}
    for line in lines:
        entry = _b2b_one(line, lines, ctx, grid, p, _cache, _between_cache)
        if entry is not None:
            result[id(line)] = entry
    return result


def _b2b_context(lines, _cache):
    """_b2b_one のための線の情報（中点・覚えの鍵・向きの順）。WP-AUTO-25。"""
    cents = {}
    for line in lines:
        cents[id(line)] = (sum(l.x for l in line.members) / len(line.members),
                           sum(l.y for l in line.members) / len(line.members))
    line_keys = {}
    # 線の覚えの鍵（金具の組と向き。金具が変われば鍵が変わる。WP-AUTO-25）。
    # 鍵を小さい整数に直す対応表は、覚え（_cache）の中に持ち、呼び出しをまたいで同じ整数にする。
    key_ids: Dict[tuple, int] = _cache.setdefault("__line_id_map__", {}) \
        if _cache is not None else {}
    for line in lines:
        raw = (frozenset(id(l) for l in line.members), line.dir_rad)
        line_keys[id(line)] = key_ids.setdefault(raw, len(key_ids))
    # 平行な線だけを比べる（向きを π で割った値で並べ、許容差の窓だけを見る。
    # 窓の外の線は向きの条件で必ず外れるので、結果は変わらない。WP-AUTO-25）
    order = sorted(range(len(lines)), key=lambda k: lines[k].dir_rad % math.pi)
    sorted_a = [lines[k].dir_rad % math.pi for k in order]
    ext_a = sorted_a + [a + math.pi for a in sorted_a]
    return cents, line_keys, order, ext_a


def _pairs_mid_spacing(line, p, _cache, line_keys):
    """線の対（_pairs_on_line）の（中点・間隔）一覧。WP-AUTO-30。

    _cache があるときは線ごとに 1 回だけ数える（鍵は線の覚えの鍵）。
    覚えの鍵は ("pairs", 線の鍵) で、_b2b_one の距離の覚え（線の鍵の組）と
    混ざらない。p は 1 回の推定の中で変わらない前提で覚える。
    """
    key = None
    if _cache is not None and line_keys is not None:
        key = ("pairs", line_keys[id(line)])
        if key in _cache:
            return _cache[key]
    out = [(_pair_mid(pair), _pair_spacing(pair)) for pair in _pairs_on_line(line, p)]
    if key is not None:
        _cache[key] = out
    return out


def _match_pair_count(line, other, p, _cache, line_keys):
    """line の対と other の対のうち揃う組の数（WP-AUTO-30）。

    列に沿った中心の差が lug_match_along_m 以内・間隔の差が
    lug_match_width_m 以内の組の数。線ごとの対は _pairs_on_line でよい
    （相手で絞る前のもの）。覚えは _cache に ("match", 線の鍵, 相手の鍵) で持つ。
    """
    key = None
    if _cache is not None and line_keys is not None:
        key = ("match", line_keys[id(line)], line_keys[id(other)])
        if key in _cache:
            return _cache[key]
    d = line.dir_rad
    ax, ay = math.cos(d), math.sin(d)
    mine = _pairs_mid_spacing(line, p, _cache, line_keys)
    theirs = _pairs_mid_spacing(other, p, _cache, line_keys)
    count = 0
    for (mx, my), spacing in mine:
        for (omx, omy), ospacing in theirs:
            if abs((omx - mx) * ax + (omy - my) * ay) > p.lug_match_along_m:
                continue
            if abs(ospacing - spacing) > p.lug_match_width_m:
                continue
            count += 1
    if key is not None:
        _cache[key] = count
    return count


def _b2b_one(line, lines, ctx, grid, p, _cache, _between_cache):
    """1 本の線の背中合わせの入口（_back_to_back の 1 本分）。無ければ None。"""
    cents, line_keys, order, ext_a = ctx
    tol = p.row_yaw_tol_rad
    d = line.dir_rad
    nx, ny = math.cos(wrap_angle(d + math.pi / 2.0)), math.sin(wrap_angle(d + math.pi / 2.0))
    cx, cy = cents[id(line)]
    a = d % math.pi + math.pi
    lo = bisect.bisect_left(ext_a, a - tol - 1e-12)
    hi = bisect.bisect_right(ext_a, a + tol + 1e-12)
    found = []
    for k in range(lo, hi):
        oidx = order[k % len(lines)]
        other = lines[oidx]
        if other is line:
            continue
        pair_key = None
        if _cache is not None:
            pair_key = (line_keys[id(line)], line_keys[id(other)])
            if pair_key in _cache:
                cached = _cache[pair_key]
                if cached is not None:
                    found.append((cached[0], oidx, other))
                continue
        diff = abs(angle_diff(other.dir_rad, d))
        if diff > p.row_yaw_tol_rad and abs(math.pi - diff) > p.row_yaw_tol_rad:
            if _cache is not None:
                _cache[pair_key] = None
            continue
        ox, oy = cents[id(other)]
        dist = abs((cx - ox) * nx + (cy - oy) * ny)
        if not (p.panel_depth_min_m - 1e-9 <= dist <= p.panel_depth_max_m + 1e-9):
            if _cache is not None:
                _cache[pair_key] = None
            continue
        # 列に沿った金具の範囲が重なる線だけを同じ盤の背中合わせとする
        # （隣の盤の線は距離が範囲内でも、列に沿って離れている）
        ax, ay = math.cos(d), math.sin(d)
        ts = [l.x * ax + l.y * ay for l in line.members]
        to = [l.x * ax + l.y * ay for l in other.members]
        if max(min(ts), min(to)) > min(max(ts), max(to)) + 1e-9:
            if _cache is not None:
                _cache[pair_key] = None
            continue
        if _between_free(grid, cx, cy, ox, oy, p, _cache=_between_cache):
            if _cache is not None:
                _cache[pair_key] = None
            continue    # 線の間に空き（通路）があれば背中合わせにしない
        if _cache is not None:
            _cache[pair_key] = (dist,)
        found.append((dist, oidx, other))
    if not found:
        return None
    # 距離の順。同じ距離は元の線の順（窓の順で走査したので、順でそろえる）
    found.sort(key=lambda e: (e[0], e[1]))
    match_counts = {}
    if len(found) >= 2:
        # 候補が 2 本以上なら、対の揃う数が最も多い線を相手にする（WP-AUTO-30）。
        # 揃う数が同じなら近い線（さらに同じなら元の線の順）。
        for dist, oidx, other in found:
            match_counts[id(other)] = _match_pair_count(line, other, p, _cache, line_keys)
        scored = [(-match_counts[id(other)], dist, oidx, other)
                  for dist, oidx, other in found]
        scored.sort(key=lambda e: (e[0], e[1], e[2]))
        nearest = scored[0][3]
    else:
        _, _, nearest = found[0]
    ox, oy = cents[id(nearest)]
    sign = 1.0 if (cx - ox) * nx + (cy - oy) * ny >= 0.0 else -1.0
    outward = math.atan2(sign * ny, sign * nx)
    # 段 3 の「2 面を混ぜた対を捨てる」で数える相手の金具は、対の揃う数が 1 以上の
    # 候補の線と、選んだ相手の線の金具だけにする（WP-AUTO-30 差し戻し）。揃わない
    # 偽の並びの金具が本物の対の内側に入って、本物の対が捨てられるのを防ぐ。
    counterparts = []
    seen_other = set()
    for _, _, other in found:
        if id(other) in seen_other:
            continue
        if len(found) >= 2 and match_counts.get(id(other), 0) < 1 and other is not nearest:
            continue
        seen_other.add(id(other))
        counterparts.extend(other.members)
    return (outward, counterparts)


def _line_outward(grid: Grid, line: _LugLine, p: Params) -> float:
    """線の外向き（段 2）。最初に見たときの機体の側を原に、地図の空きで確かめる。

    地図で線から外向きに lug_face_max_m までに空きのマスが無ければ、地図の空き側
    （内向き）を外向きにする。どちらも空きでなければ、見た側のまま。
    """
    d = line.dir_rad
    normals = [wrap_angle(d + math.pi / 2.0), wrap_angle(d - math.pi / 2.0)]
    seen = _seen_side(line.members, d)
    if _has_free_toward(grid, line.members, normals[seen], p):
        return normals[seen]
    if _has_free_toward(grid, line.members, normals[1 - seen], p):
        return normals[1 - seen]
    return normals[seen]


def _pairs_on_line(line: _LugLine, p: Params, forbidden=frozenset(),
                   counterparts: Optional[Sequence[LedgerLug]] = None) -> List[Tuple[LedgerLug, LedgerLug]]:
    """線の上の金具を線に沿って並べ、隣り合う 2 個を 1 面の対にする（段 3）。

    対の間隔は lug_pair_min_m〜lug_pair_max_m、隣の対との隙間は lug_between_max_m 以下
    （隣の対が無ければ問わない）。対にできる数が最も多くなる分け方を選び、それが
    1 通りに決まらない区間の盤は出さない（全最適解に共通する対だけ出す）。
    背中合わせの線の金具（counterparts）があるときは、最も多くなる分け方のうち
    相手の線の金具と両端がそろう対が最も多い分け方を数え、それが 1 通りなら
    その分け方の対をすべて出す（WP-AUTO-30）。2 通り以上なら今と同じ。
    """
    d = line.dir_rad
    ax, ay = math.cos(d), math.sin(d)
    ordered = sorted(line.members, key=lambda l: l.x * ax + l.y * ay)
    n = len(ordered)
    t = [l.x * ax + l.y * ay for l in ordered]

    def _gap_ok(gap: float) -> bool:
        """隣の対との隙間（前の対の末尾から次の対の頭まで）を通すか。

        lug_between_max_m 以下（隣り合う盤）か lug_pair_min_m 以上（間に見えていない
        金具・盤がある、または離れている）なら通す。その間は両方の盤の金具を
        混ぜる分け方になるので通さない。既定値（0.4 / 0.3）では常に通るが、値を
        変えたときのために条件として残す。隣の対が無ければ問わない。
        """
        return gap <= p.lug_between_max_m + 1e-9 or gap >= p.lug_pair_min_m - 1e-9
    from functools import lru_cache

    @lru_cache(maxsize=None)
    def best(i: int, prev_end: int):
        """i 番目から先の最大の対数と、その数え方（2 を上限）。prev_end は前の対の
        末尾の金具の番号（-1 は前の対が無い）。"""
        if i >= n:
            return (0, 1)
        cnt, ways = best(i + 1, prev_end)          # i を使わない
        if i + 1 < n:
            gap_ok = prev_end < 0 or _gap_ok(t[i] - t[prev_end])
            pair_ok = p.lug_pair_min_m - 1e-9 <= (t[i + 1] - t[i]) <= p.lug_pair_max_m + 1e-9
            if gap_ok and pair_ok and (i, i + 1) not in forbidden:
                c2, w2 = best(i + 2, i + 1)
                c2 += 1
                if c2 > cnt:
                    cnt, ways = c2, w2
                elif c2 == cnt:
                    ways = min(2, ways + w2)
        return (cnt, ways)

    # 全最適解を列挙して共通する対を求める（金具は少数なので足りる）
    optimum = best(0, -1)[0]
    optimal: List[List[Tuple[int, int]]] = []

    def walk(i: int, prev_end: int, chosen: List[Tuple[int, int]], count: int) -> None:
        if len(optimal) > 64:
            return
        if i >= n:
            if count == optimum:
                optimal.append(list(chosen))
            return
        if count + best(i + 1, prev_end)[0] == optimum:
            walk(i + 1, prev_end, chosen, count)   # i を使わない道でも最適に届く
        if i + 1 < n:
            gap_ok = prev_end < 0 or _gap_ok(t[i] - t[prev_end])
            pair_ok = p.lug_pair_min_m - 1e-9 <= (t[i + 1] - t[i]) <= p.lug_pair_max_m + 1e-9
            if gap_ok and pair_ok and (i, i + 1) not in forbidden:
                if count + best(i + 2, i + 1)[0] + 1 == optimum:
                    chosen.append((i, i + 1))
                    walk(i + 2, i + 1, chosen, count + 1)
                    chosen.pop()
    walk(0, -1, [], 0)
    if not optimal:
        return []
    if counterparts:
        # 相手の線の金具と両端がそろう対の数で分け方を絞る（WP-AUTO-30）。
        ct = sorted(l.x * ax + l.y * ay for l in counterparts)
        matched = [any(abs(tv - cv) <= p.lug_match_along_m for cv in ct) for tv in t]
        scores = [sum(1 for (i, j) in sol if matched[i] and matched[j]) for sol in optimal]
        best_score = max(scores)
        winners = [sol for sol, sc in zip(optimal, scores) if sc == best_score]
        if len(winners) == 1:
            return [(ordered[i], ordered[j]) for (i, j) in sorted(winners[0])]
    common = set(optimal[0])
    for sol in optimal[1:]:
        common &= set(sol)
    return [(ordered[i], ordered[j]) for (i, j) in sorted(common)]


def _pairs_on_line_filtered(line: _LugLine, counterparts: Sequence[LedgerLug],
                            grid: Grid, p: Params) -> List[Tuple[LedgerLug, LedgerLug]]:
    """盤と盤の間が空きの対候補を先に外し、2 面を混ぜた対も捨て直す（段 3）。

    隣り合う金具の対の内側が空きの対は、背中合わせの線の有無にかかわらず
    分け方を数える前に禁止する。背中合わせの線（counterparts）の金具が、対の
    内側（列に沿って両端から lug_match_along_m より内）に 2 個以上入る対は、
    隣り合う 2 面を混ぜた対として捨てる。その対を禁止して分け方を探し直す。
    同じ盤の奥の金具なら両端とそろうので内側に入らない。1 個だけの内側の金具は、
    列に沿ってずれた奥の対の金具でも起こるため捨てない。
    """
    d = line.dir_rad
    ax, ay = math.cos(d), math.sin(d)
    ordered = sorted(line.members, key=lambda l: l.x * ax + l.y * ay)
    index_of = {id(l): k for k, l in enumerate(ordered)}
    ct = sorted(l.x * ax + l.y * ay for l in counterparts)
    forbidden = {
        (k, k + 1) for k in range(len(ordered) - 1)
        if _inside_free(grid, (ordered[k], ordered[k + 1]), line.outward_rad, p)
    }
    while True:
        pairs = _pairs_on_line(line, p, frozenset(forbidden), counterparts)
        bad = []
        for pair in pairs:
            t0 = pair[0].x * ax + pair[0].y * ay
            t1 = pair[1].x * ax + pair[1].y * ay
            lo, hi = min(t0, t1), max(t0, t1)
            inside = sum(1 for t in ct if lo + p.lug_match_along_m < t < hi - p.lug_match_along_m)
            if inside >= 2:
                bad.append((index_of[id(pair[0])], index_of[id(pair[1])]))
        if not bad:
            return pairs
        new = [b for b in bad if b not in forbidden and (b[1], b[0]) not in forbidden]
        if not new:
            return pairs
        forbidden.update(new)
        forbidden.update((b[1], b[0]) for b in new)


def _pair_mid(pair) -> Tuple[float, float]:
    return ((pair[0].x + pair[1].x) / 2.0, (pair[0].y + pair[1].y) / 2.0)


def _pair_spacing(pair) -> float:
    return math.hypot(pair[1].x - pair[0].x, pair[1].y - pair[0].y)


def _inside_free(grid: Grid, pair, outward: float, p: Params) -> bool:
    """対の内側（線から内向きに lug_inside_check_m）の地図に空きのマスがあるか（段 8）。

    分からないマスは空きでない（捨てない）。
    """
    ix, iy = -math.cos(outward), -math.sin(outward)
    mx, my = _pair_mid(pair)
    for along_frac in (0.25, 0.5, 0.75):
        bx = pair[0].x + (pair[1].x - pair[0].x) * along_frac
        by = pair[0].y + (pair[1].y - pair[0].y) * along_frac
        for dist in (p.lug_inside_check_m * 0.5, p.lug_inside_check_m):
            if _cell_free(grid, bx + dist * ix, by + dist * iy, p):
                return True
    return False


def _depth_guess(grid: Grid, front_edge_cx: float, front_edge_cy: float,
                 outward: float, p: Params) -> float:
    """奥行きの見当（段 6）。正面の辺から内向きに塞がったマスが続く長さ。

    panel_depth_min_m〜panel_depth_max_m に収め、見当が付かなければ panel_depth_max_m。
    """
    ix, iy = -math.cos(outward), -math.sin(outward)
    run = 0.0
    steps = int(p.panel_depth_max_m / 0.05)
    for s in range(1, steps + 1):
        dist = s * 0.05
        if _cell_occupied(grid, front_edge_cx + dist * ix, front_edge_cy + dist * iy, p):
            run = dist
        else:
            break
    if run <= 0.0:
        return p.panel_depth_max_m
    return min(p.panel_depth_max_m, max(p.panel_depth_min_m, run))


def _median(values) -> Optional[float]:
    vs = sorted(values)
    if not vs:
        return None
    mid = len(vs) // 2
    if len(vs) % 2:
        return vs[mid]
    return (vs[mid - 1] + vs[mid]) / 2.0


def estimate_panels(ledger: Sequence[LedgerLug], grid: Grid, prev_panels: Sequence[Panel],
                    params: Params) -> List[Panel]:
    """台帳と地図から盤の一覧を推定する（§2.9 の表 1〜9・§3）。

    返る盤の panel_id は、作り直す前の盤と手前の対の中点が recheck_match_max_m 以内なら
    引き継ぐ（§2.9）。そうでなければ空で返すので、Runner が新しい ID を付ける。
    """
    p = params
    lugs = [LedgerLug(l.x, l.y, l.height_m, l.weight_sum, l.count, l.first_pose) for l in ledger]
    # WP-AUTO-25: 1 回の推定の中で使い回す覚え（端点の組・線の金具の組で鍵にする）
    between_cache: Dict[tuple, bool] = {}
    b2b_cache: Dict[tuple, object] = {}
    lines = _lug_lines(lugs, grid, p, _between_cache=between_cache, _b2b_cache=b2b_cache)
    pair_lines0 = [ln for ln in lines if len(ln.members) >= 2]
    for line in pair_lines0:
        line.dir_rad = _line_dir(line.members)
    back_to_back = _back_to_back(pair_lines0, grid, p, _cache=b2b_cache,
                                 _between_cache=between_cache)
    for line in pair_lines0:
        if id(line) in back_to_back:
            line.outward_rad = back_to_back[id(line)][0]
        else:
            line.outward_rad = _line_outward(grid, line, p)
    # 1 個だけの線は段 5 で手前の線と平行なものとして扱う（向きは結ぶときに見る）
    one_lines = [ln for ln in lines if len(ln.members) == 1]
    pair_lines = [ln for ln in lines if len(ln.members) >= 2]
    # 対ごとに盤の候補を作る（段 3・4・8）
    # cand = dict(line, pair, mid, spacing, front_cx, front_cy, outward, lugs_in_pair)
    _pairs_for_cache: Dict[int, list] = {}

    def _pairs_for(line):
        cached = _pairs_for_cache.get(id(line))
        if cached is None:
            counterparts = back_to_back.get(id(line), (None, []))[1]
            cached = _pairs_on_line_filtered(line, counterparts, grid, p)
            _pairs_for_cache[id(line)] = cached
        return cached

    cands = []
    for line in pair_lines:
        for pair in _pairs_for(line):
            if _inside_free(grid, pair, line.outward_rad, p):
                continue
            mx, my = _pair_mid(pair)
            ox, oy = math.cos(line.outward_rad), math.sin(line.outward_rad)
            cands.append(dict(line=line, pair=pair, mid=(mx, my),
                              spacing=_pair_spacing(pair),
                              front=(mx + p.lug_front_inset_m * ox, my + p.lug_front_inset_m * oy),
                              outward=line.outward_rad, single=None))
    for line in one_lines:
        # 1 個だけの線は、そのままでは盤にしない（段 5 の L 字の奥の 1 個としてだけ使う）
        pass
    # 奥の対と結ぶ（段 5）。候補は両方向で数える：どちらかから見ても候補が 2 つ以上なら
    # 結ばない（取り違えより、分からないを選ぶ）。結べた盤は、見えた回数の多い線を
    # 正面として作る（最初に見た側を正面に保つ。両方向が見える盤は 1 枚だけ出す）。
    cand_index = {}
    for ci, cand in enumerate(cands):
        cand_index[(id(cand["line"]), id(cand["pair"][0]), id(cand["pair"][1]))] = ci
    for cand in cands:
        line = cand["line"]
        found = []
        for other in pair_lines:
            if other is line:
                continue
            if abs(abs(angle_diff(other.outward_rad, cand["outward"])) - math.pi) > p.row_yaw_tol_rad:
                continue
            if abs(angle_diff(other.dir_rad, line.dir_rad)) > p.row_yaw_tol_rad and \
               abs(abs(angle_diff(other.dir_rad, line.dir_rad)) - math.pi) > p.row_yaw_tol_rad:
                continue
            # 奥の対ごとに、手前の対の中点から正面の向きに沿って測る。
            nx, ny = math.cos(cand["outward"]), math.sin(cand["outward"])
            for opair in _pairs_for(other):
                omx, omy = _pair_mid(opair)
                dist_line = abs((omx - cand["mid"][0]) * nx
                                + (omy - cand["mid"][1]) * ny)
                ax, ay = math.cos(line.dir_rad), math.sin(line.dir_rad)
                along = abs((omx - cand["mid"][0]) * ax + (omy - cand["mid"][1]) * ay)
                if along > p.lug_match_along_m:
                    continue
                if abs(_pair_spacing(opair) - cand["spacing"]) > p.lug_match_width_m:
                    continue
                if not (p.panel_depth_min_m <= dist_line <= p.panel_depth_max_m):
                    continue
                if _between_free(grid, cand["mid"][0], cand["mid"][1], omx, omy, p, _cache=between_cache):
                    continue    # 線の間に空きがあれば奥の対と結ばない
                found.append((other, opair, dist_line))
        single_found = []
        for sline in one_lines:
            lug = sline.members[0]
            nx, ny = math.cos(cand["outward"]), math.sin(cand["outward"])
            dist_line = abs((lug.x - cand["mid"][0]) * nx + (lug.y - cand["mid"][1]) * ny)
            if not (p.panel_depth_min_m <= dist_line <= p.panel_depth_max_m):
                continue
            ax, ay = math.cos(line.dir_rad), math.sin(line.dir_rad)
            t_lug = lug.x * ax + lug.y * ay
            t_ends = (cand["pair"][0].x * ax + cand["pair"][0].y * ay,
                      cand["pair"][1].x * ax + cand["pair"][1].y * ay)
            if min(abs(t_lug - t_ends[0]), abs(t_lug - t_ends[1])) > p.lug_match_along_m:
                continue
            if _between_free(grid, cand["mid"][0], cand["mid"][1], lug.x, lug.y, p, _cache=between_cache):
                continue    # 対と 1 個の間に空きがあれば L 字の奥の 1 個と結ばない
            single_found.append((sline, lug, dist_line))
        cand["pair_candidates"] = found
        cand["single_candidates"] = single_found
    # WP-AUTO-32: 奥の対の候補がちょうど 1 つのとき、その 1 個の奥の対の線と
    # 手前の線の間の 1 個（2 つの線の間・見えた回数が明らかに少ない）を
    # L 字の奥の 1 個の候補として数えない。盤の天面に 1 回だけ見えた偽の金具が
    # 10 回見えた 4 個と並んで候補を 2 つにし、結びを止めるのを防ぐ。
    def _effective_singles(cand):
        found = cand["pair_candidates"]
        singles = cand["single_candidates"]
        if len(found) != 1:
            return singles
        other, opair, pair_dist = found[0]
        counts = (cand["pair"][0].count, cand["pair"][1].count,
                  opair[0].count, opair[1].count)
        lo = min(counts)
        return [ent for ent in singles
                if not (pair_dist - ent[2] >= p.lug_match_width_m
                        and 2 * ent[1].count < lo)]
    bound = {}      # index -> dict(back_pair, back_line, dist, single)
    for ci, cand in enumerate(cands):
        found = cand["pair_candidates"]
        single_found = _effective_singles(cand)
        if len(found) == 1 and not single_found:
            other, opair, dist_line = found[0]
            oi = cand_index.get((id(other), id(opair[0]), id(opair[1])))
            if oi is not None and len(cands[oi]["pair_candidates"]) != 1:
                continue    # 向こうから見ると候補が 2 つ以上（取り違え側）
            bound[ci] = dict(back_pair=opair, back_line=other, dist=dist_line, single=None,
                             other_index=oi)
        elif len(found) == 0 and len(single_found) == 1:
            sline, lug, dist_line = single_found[0]
            sline.outward_rad = wrap_angle(cand["outward"] + math.pi)
            bound[ci] = dict(back_pair=None, back_line=sline, dist=dist_line, single=lug,
                             other_index=None)
    # 盤を作る順：見えた回数の多い線の対から（最初の正面を保つ）
    order = sorted(range(len(cands)),
                   key=lambda ci: (-(cands[ci]["pair"][0].count + cands[ci]["pair"][1].count), ci))
    used_lugs = set()
    panels: List[Panel] = []
    rects = []   # 重なり判定用（center, outward, width, depth）
    for ci in order:
        cand = cands[ci]
        lug_ids = {id(cand["pair"][0]), id(cand["pair"][1])}
        if lug_ids & used_lugs:
            continue    # 別の盤の奥の対として使われた対は、別に盤にしない
        line = cand["line"]
        width = cand["spacing"] + 2.0 * p.lug_side_inset_m
        heights = [l.height_m for l in cand["pair"] if l.height_m is not None]
        if ci in bound:
            b = bound[ci]
            used_lugs |= lug_ids
            if b["back_pair"] is not None:
                used_lugs |= {id(b["back_pair"][0]), id(b["back_pair"][1])}
            depth = b["dist"] + 2.0 * p.lug_front_inset_m
            if b["back_pair"] is not None:
                heights += [l.height_m for l in b["back_pair"] if l.height_m is not None]
                nlugs = 4
            else:
                if b["single"].height_m is not None:
                    heights.append(b["single"].height_m)
                nlugs = 3
            # 中心は正面の辺から内向きに depth/2（段 4 と同形）。列に沿った位置は
            # 手前の対の中点とし、奥の金具（奥の対・奥の 1 個）は奥行きを決めるのに
            # だけ使う（奥の対の中点は lug_match_along_m 以内で一致するので、奥の対の
            # ときも手前の対の中点でそろえる）。奥の 1 個列に沿った位置から中心を取ると
            # 列に沿って奥の 1 個の側へずれる（WP-AUTO-21）。
            ox, oy = math.cos(cand["outward"]), math.sin(cand["outward"])
            cx = cand["front"][0] - (depth / 2.0) * ox
            cy = cand["front"][1] - (depth / 2.0) * oy
            measured, n_lugs = True, nlugs
            hh = _median(heights)
            height = (hh - p.lug_ring_above_top_m) if hh is not None else p.top_height_default_m
            panels.append(Panel("", cx, cy, cand["outward"], depth / 2.0, width,
                                measured, n_lugs, height))
            rects.append((cx, cy, cand["outward"], width, depth, len(panels) - 1))
        else:
            used_lugs |= lug_ids
            depth = _depth_guess(grid, cand["front"][0], cand["front"][1], cand["outward"], p)
            ox, oy = math.cos(cand["outward"]), math.sin(cand["outward"])
            cx = cand["front"][0] - (depth / 2.0) * ox
            cy = cand["front"][1] - (depth / 2.0) * oy
            hh = _median(heights)
            height = (hh - p.lug_ring_above_top_m) if hh is not None else p.top_height_default_m
            panels.append(Panel("", cx, cy, cand["outward"], depth / 2.0, width,
                                False, 2, height))
            rects.append((cx, cy, cand["outward"], width, depth, len(panels) - 1))
    # 奥の対と結べなかった奥の対は、手前の対の盤と重なるなら盤として出さない（§2.9）
    keep = [True] * len(panels)
    def _front_outside_occupied(rect) -> bool:
        """盤の正面の辺の外（出た側すぐ）が塞がっているか。真の正面は外が空く。"""
        cx, cy, oyaw, w, d, idx = rect
        ox, oy = math.cos(oyaw), math.sin(oyaw)
        px = cx + (d / 2.0 + 0.15) * ox
        py = cy + (d / 2.0 + 0.15) * oy
        return _cell_occupied(grid, px, py, p)
    for i, rect_i in enumerate(rects):
        for j, rect_j in enumerate(rects):
            if i >= j or not keep[i] or not keep[j]:
                continue
            cx, cy, oyaw, w, d, idx = rect_i
            ox2, oy2, oyaw2, w2, d2, jdx = rect_j
            # 中心が奥行き方向に重なり、列に沿って重なるとき重なるとみなす
            fx, fy = math.cos(oyaw), math.sin(oyaw)
            rx, ry = -fy, fx
            dxm, dym = ox2 - cx, oy2 - cy
            along = abs(dxm * rx + dym * ry)
            lon = abs(dxm * fx + dym * fy)
            # 同じ盤を2つの見え方で出したものだけを落とす。幅は対の間隔＋2×insetなので、
            # 隙間なく並ぶ隣の盤と数cm重なることがある。その場合は列に沿った中心の差が
            # 狭い方の幅の半分より小さい（ほぼ同じ位置）ときだけ重なりとみなす。
            if along < min(w, w2) / 2.0 and lon < (d + d2) / 2.0:
                # 疑わしい方の正面の外が塞がっている（盤の内側を向いている）方を落とす。
                # どちらも同じなら奥行きが測れていない方を落とす（両方同じなら j）。
                if _front_outside_occupied(rect_i) and not _front_outside_occupied(rect_j):
                    keep[idx] = False
                elif _front_outside_occupied(rect_j) and not _front_outside_occupied(rect_i):
                    keep[jdx] = False
                elif not panels[idx].depth_measured and panels[jdx].depth_measured:
                    keep[idx] = False
                elif panels[idx].depth_measured and not panels[jdx].depth_measured:
                    keep[jdx] = False
                else:
                    keep[jdx] = False
    out: List[Panel] = []
    # ID の引き継ぎ（§2.9。新しい盤の正面の辺の中点か背面の辺の中点が、
    # 前の盤の正面の辺の中点から recheck_match_max_m 以内。背面の辺で合ったときは
    # 前の盤の正面の向きで出すため front_yaw を π 回す。中心・front_half・
    # front_length・depth_measured・lugs・高さは変えない）
    # 前の盤の 1 つの ID は新しい盤のうち距離が最も近い 1 面にだけ付ける
    # （同じ ID が 2 面に付くと、選択と結果が 1 つの ID で 2 面を指す）。
    prev_fronts = []
    for prev in prev_panels:
        fx, fy = math.cos(prev.front_yaw), math.sin(prev.front_yaw)
        prev_fronts.append((prev.panel_id, prev.x + prev.front_half_m * fx,
                            prev.y + prev.front_half_m * fy))
    kept = [(idx, pn) for idx, pn in enumerate(panels) if keep[idx]]
    # (新しい盤, 前の盤, 距離) の組を距離の小さい順に並べ、どちらもまだ使っていない
    # 組から確定する（貪欲に割り当てる。距離が同じ組は前の盤の ID と新しい盤の
    # 中心・向きで順序を決めるので、新しい盤の入力順に依らない）
    candidates = []
    for idx, pn in kept:
        fx, fy = math.cos(pn.front_yaw), math.sin(pn.front_yaw)
        front_cx, front_cy = pn.x + pn.front_half_m * fx, pn.y + pn.front_half_m * fy
        back_cx, back_cy = pn.x - pn.front_half_m * fx, pn.y - pn.front_half_m * fy
        for prev_id, px, py in prev_fronts:
            dd_front = math.hypot(front_cx - px, front_cy - py)
            if dd_front <= p.recheck_match_max_m:
                candidates.append((dd_front, prev_id, pn.x, pn.y, pn.front_yaw,
                                   False, idx))
            dd_back = math.hypot(back_cx - px, back_cy - py)
            if dd_back <= p.recheck_match_max_m:
                candidates.append((dd_back, prev_id, pn.x, pn.y, pn.front_yaw,
                                   True, idx))
    candidates.sort(key=lambda c: (c[0], c[1], c[2], c[3], c[4], c[5]))
    assigned = {}   # idx -> (pid, best_back)
    used_prev = set()
    for dd, prev_id, _x, _y, _yaw, is_back, idx in candidates:
        if idx in assigned or prev_id in used_prev:
            continue
        assigned[idx] = (prev_id, is_back)
        used_prev.add(prev_id)
    for idx, pn in kept:
        if idx not in assigned:
            out.append(pn)
            continue
        pid, best_back = assigned[idx]
        if best_back:
            out.append(Panel(pid, pn.x, pn.y, wrap_angle(pn.front_yaw + math.pi),
                             pn.front_half_m, pn.front_length_m, pn.depth_measured,
                             pn.lugs, pn.top_height_m))
        else:
            out.append(Panel(pid, pn.x, pn.y, pn.front_yaw, pn.front_half_m, pn.front_length_m,
                             pn.depth_measured, pn.lugs, pn.top_height_m))
    return out


# ---------------------------------------------------------------------------
# frontier_waypoints（§2.10・WP-AUTO-16）
# ---------------------------------------------------------------------------

def _source_bits(grid: Grid, params: Params) -> Tuple[List[int], List[int], List[int]]:
    """塞がったマス・分からないマス・空きのマスの行ごとのビット列（地図全体で 1 回）。"""
    p = params
    width, height = grid.width, grid.height
    data = grid.data
    occ_min = p.map_occupied_min
    occ: List[int] = []
    unk: List[int] = []
    free: List[int] = []
    for row in range(height):
        o = u = 0
        f = 0
        base = row * width
        for col in range(width):
            v = data[base + col]
            if v < 0:
                u |= 1 << col
            elif v >= occ_min:
                o |= 1 << col
            else:
                f |= 1 << col
        occ.append(o)
        unk.append(u)
        free.append(f)
    return occ, unk, free


def _near_bits(src: List[int], width: int, height: int, res: float,
               clear_r: float, strict: bool) -> List[int]:
    """「src のマスから clear_r 以内（strict のときは clear_r 未満）のマス」を
    行ごとのビット列で返す（地図全体で 1 回の距離の計算。WP-AUTO-18）。

    塞がったマス・分からないマスから explore_clear_m 以上離れた候補が、境のマスが
    多い地図でも速く決められるよう、候補ごとのまわりの走査をやめた。円盤の膨張は
    行（Python の整数としてのビット列）を水平シフトで膨らませ、縦に重ねる。
    距離はマスの中心どうしのユークリッド距離で数える。
    """
    if clear_r < 0:
        return [0] * height
    rad = int(math.ceil(clear_r / res)) if res > 0 else 0

    def _blocked(dx: int, dy: int) -> bool:
        d = res * math.hypot(dx, dy)
        if strict:
            return d < clear_r - 1e-9
        return d <= clear_r + 1e-9

    # 行方向の膨張（半径 a ごとのビット列）
    hd: List[List[int]] = [list(src)]
    for a in range(1, rad + 1):
        prev = hd[-1]
        hd.append([(prev[r] | ((src[r] << a) & ((1 << width) - 1)) | (src[r] >> a))
                   for r in range(height)])
    near = [0] * height
    for dy in range(rad, -rad - 1, -1):
        m = rad
        while m > 0 and not _blocked(m, dy):
            m -= 1
        if not _blocked(m, dy):
            continue
        hd_m = hd[m]
        for r in range(height):
            rs = r - dy
            if 0 <= rs < height:
                near[r] |= hd_m[rs]
    mask = (1 << width) - 1
    return [n & mask for n in near]


def _clear_tables(grid: Grid, params: Params) -> Tuple[List[int], List[int], List[int]]:
    """(候補にしてよい空きのマス, 空きのマス, 分からないマス) の行ごとのビット列。

    候補は空きのマスのうち、塞がったマスから clear_r 以内に無いもの
    （clear_r 以内を数える）で、分からないマスから clear_r 未満でないもの
    （ちょうど clear_r の点は通す）。地図全体で 1 回の距離の計算。
    地図の範囲の外は分からないマスとして扱う（§2.10・WP-AUTO-24）。範囲の外を
    「何も無い」とすると、地図の端のすぐ外に壁があるとき端のマスが分からない
    マスから遠いと見なされてしまう。分からない側の距離表は、地図を 1 マス分
    ひろげて外周を分からないマスにしてから計算し、内側だけ切り出す。一番近い
    外のマスは縁のすぐ外なので、1 マス分の外周で足りる（計算の時間はほぼ変わらない）。"""
    p = params
    res = grid.resolution
    width, height = grid.width, grid.height
    occ, unk, free = _source_bits(grid, p)
    if res <= 0:
        return [], free, unk
    near_occ = _near_bits(occ, width, height, res, p.explore_clear_m, strict=False)
    pw, ph = width + 2, height + 2
    full = (1 << pw) - 1
    padded_unk = [full] + [((1 << (pw - 1)) | (u << 1) | 1) for u in unk] + [full]
    near_unk_padded = _near_bits(padded_unk, pw, ph, res, p.explore_clear_m, strict=True)
    mask = (1 << width) - 1
    near_unk = [(near_unk_padded[row + 1] >> 1) & mask for row in range(height)]
    out = [free[row] & ~near_occ[row] & ~near_unk[row] for row in range(height)]
    return out, free, unk


def _nearest_clear_cells(grid: Grid, clear_bits: List[int],
                         params: Params,
                         targets: Optional[Sequence[int]] = None) -> Tuple[List[int], List[int]]:
    """各空きのマスから「一番近い置き場のマス」を 1 回の多点の幅優先で求める（WP-AUTO-18）。

    置き場は、境でない空きのマスのうち _clear_tables で候補にしてよいもの。
    幅優先は空きのマスだけをたどる（境を越えて向こう側の置き場を取らない）。
    返すのは (置き場のマスの番号, 置き場までの歩数) の地図全体の表。置き場が無い
    マスは -1。境のマスから下がる探索はこの表を引くだけになる。
    """
    p = params
    width, height = grid.width, grid.height
    data = grid.data
    n = width * height
    src = [-1] * n
    steps = [-1] * n
    queue: List[int] = []
    for row in range(height):
        bits = clear_bits[row]
        if not bits:
            continue
        for col in range(width):
            if not (bits >> col & 1):
                continue
            # 境のマス（4 近傍に分からないマスがあるか地図の縁のマス）は置き場にしない。
            if col == 0 or row == 0 or col == width - 1 or row == height - 1:
                continue
            if (data[row * width + col - 1] < 0 or data[row * width + col + 1] < 0
                    or data[(row - 1) * width + col] < 0
                    or data[(row + 1) * width + col] < 0):
                continue
            idx = row * width + col
            src[idx] = idx
            steps[idx] = 0
            queue.append(idx)
    # 境のマスは全部決まった時点で止める（地図全体を回る必要が無い）。
    remaining = set(targets) if targets else set()
    remaining.difference_update(queue)
    occ_min = p.map_occupied_min
    head = 0
    while head < len(queue) and remaining:
        idx = queue[head]
        head += 1
        row, col = divmod(idx, width)
        d = steps[idx]
        s = src[idx]
        for nidx, ncol, nrow in ((idx - 1, col - 1, row), (idx + 1, col + 1, row),
                                 (idx - width, col, row - 1), (idx + width, col, row + 1)):
            if not (0 <= ncol < width and 0 <= nrow < height):
                continue
            if steps[nidx] >= 0:
                continue
            v = data[nidx]
            if not (0 <= v < occ_min):
                continue    # 空きのマスだけをたどる
            src[nidx] = s
            steps[nidx] = d + 1
            queue.append(nidx)
            if nidx in remaining:
                remaining.discard(nidx)
    return src, steps


def _downhill_candidate(grid: Grid, rep: Tuple[int, int], nearest,
                        params: Params, dest: Optional[Tuple[float, float]] = None) -> Optional[Tuple[float, float]]:
    """境のマスから空きの側へ下がった候補の位置（地図の座標）を返す（§2.10）。

    境のマスそのものを候補にしない。境のマスから explore_view_range_m 以内にあり、
    塞がったマスからも分からないマスからも explore_clear_m 以上離れた空きのマスのうち、
    境のマスに最も近いもの（空きの側だけをたどる幅優先の距離で）を返す。
    そういうマスが範囲内に無ければ None（その境は候補にしない）。
    nearest は _nearest_clear_cells の表（引くだけで済む）。
    """
    p = params
    res = grid.resolution
    if p.explore_view_range_m <= 0 or p.explore_clear_m < 0:
        return None
    src, steps = nearest
    width = grid.width
    rc, rr = rep
    s = src[rr * width + rc]
    if s < 0:
        return None
    d = steps[rr * width + rc]
    if d <= 0:
        return None
    # 境から explore_view_range_m を超える候補は使わない
    gc, gs = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)

    def _center(col: int, row: int) -> Tuple[float, float]:
        lx, ly = (col + 0.5) * res, (row + 0.5) * res
        return (grid.origin_x + gc * lx - gs * ly, grid.origin_y + gs * lx + gc * ly)

    cx, cy = _center(s % width, s // width)
    rx, ry = _center(rc, rr)
    if math.hypot(cx - rx, cy - ry) > p.explore_view_range_m + 1e-9:
        return None
    return (cx, cy)


def frontier_waypoints(grid: Grid, current_xy: Tuple[float, float], destination: Pose,
                       tried: Sequence[Pose], params: Params) -> List[Pose]:
    """地図の「見ていない所との境」の中継の候補を、試す順に返す（§2.10）。

    - 境: 空きのマス（0 以上 map_occupied_min 未満）のうち、4 近傍に分からないマス
      （負の値）があるか地図の縁にあるもの。境のマスを explore_cluster_m 以内で
      まとめ（つながりで束ねる）。
    - 候補の置き場: 境のマスそのものではなく、そこから空きの側へ下がった
      「塞がったマスからも分からないマスからも explore_clear_m 以上離れた空きのマス」のうち
      境のマスに最も近いもの。境から explore_view_range_m 以内にそういうマスが無ければ
      その境は候補にしない。まとめごとに、目的地に最も近い境のマスから置き場を決める。
    - 今の位置から explore_min_move_m 未満の候補は外す。
    - 試した候補から explore_tried_m 以内の候補は外す。
    - 順は（今の位置→候補）＋（候補→目的地）の直線距離の小さい順。向きは目的地へ向く。
    """
    p = params
    res = grid.resolution
    if res <= 0:
        return []
    gc, gs = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)

    def center(col: int, row: int) -> Tuple[float, float]:
        lx, ly = (col + 0.5) * res, (row + 0.5) * res
        return (grid.origin_x + gc * lx - gs * ly, grid.origin_y + gs * lx + gc * ly)

    # 離れているか・一番近い置き場の表を、地図全体で 1 回求める
    # （空き・分からないマスのビット列も境のマスの拾いに使う）。
    clear_bits, free_bits, unk_bits = _clear_tables(grid, p)
    width, height = grid.width, grid.height
    # 境のマス（空きで、4 近傍に分からないマスか地図の縁）。ビット列のシフトで拾う。
    edge_row = (1 << width) - 1
    frontier: List[Tuple[int, int]] = []
    for row in range(height):
        fr = free_bits[row]
        if not fr:
            continue
        adj = unk_bits[row] | (unk_bits[row] << 1) | (unk_bits[row] >> 1) \
            | 1 | (1 << (width - 1))    # 地図の縁の列
        if row > 0:
            adj |= unk_bits[row - 1]
        if row + 1 < height:
            adj |= unk_bits[row + 1]
        if row == 0 or row == height - 1:
            adj = edge_row
        fr &= adj
        while fr:
            lsb = fr & -fr
            frontier.append((lsb.bit_length() - 1, row))
            fr ^= lsb
    if not frontier:
        return []
    centers = {cell: center(*cell) for cell in frontier}
    # 境のマスを explore_cluster_m 以内でまとめる（つながりで束ねる）。
    # 行のスライディング窓だけを見る（境のマスが多い地図で総当たりを避ける）。
    # 同じ成分のペアは距離を数える前に飛ばす（密集した境では大半がそうなる）。
    n_frontier = len(frontier)
    comp = list(range(n_frontier))
    members: List[List[int]] = [[i] for i in range(n_frontier)]
    cluster_r = p.explore_cluster_m
    if cluster_r > 0:
        row_cells: List[List[int]] = [[] for _ in range(height)]
        grid_index = [-1] * (width * height)
        for i, (col, row) in enumerate(frontier):
            grid_index[row * width + col] = i
            row_cells[row].append(col)
        rad = int(math.ceil(cluster_r / res))
        limit2 = ((cluster_r + 1e-9) / res) ** 2
        # 行の隔たり dy ごとに、つながる列の幅（dx² + dy² <= limit2）
        dxmax = [-1] * (rad + 1)
        for dy in range(rad + 1):
            rest = limit2 - dy * dy
            if rest < 0:
                continue    # この行の隔たりではつながり得ない
            m = int(math.sqrt(rest))
            while (m + 1) * (m + 1) <= rest:
                m += 1
            while m * m > rest:
                m -= 1
            dxmax[dy] = m
        for i, (col, row) in enumerate(frontier):
            ci = comp[i]
            for r2 in range(max(0, row - rad), row + 1):
                cols = row_cells[r2]
                if not cols:
                    continue
                w_ = dxmax[row - r2]
                if w_ < 0:
                    continue
                lo = bisect.bisect_left(cols, col - w_)
                # 境のマスは行優先の順なので、上（同じ行は左）のマスだけが候補
                hi = bisect.bisect_right(cols, col + w_) if r2 < row \
                    else bisect.bisect_left(cols, col)
                if lo >= hi:
                    continue
                base = r2 * width
                for k in range(lo, hi):
                    j = grid_index[base + cols[k]]
                    if comp[j] == ci:
                        continue
                    # 小さい成分を大きい成分に取り込む
                    ri, rj = ci, comp[j]
                    if len(members[ri]) < len(members[rj]):
                        ri, rj = rj, ri
                    for m in members[rj]:
                        comp[m] = ri
                    members[ri].extend(members[rj])
                    members[rj] = []
                    ci = ri
    groups: Dict[int, List[Tuple[int, int]]] = {}
    for i, cell in enumerate(frontier):
        groups.setdefault(comp[i], []).append(cell)
    # 置き場は境のマスそのものではなく、そこから空きの側へ下がった離れた空きのマス。
    # 離れているか・一番近い置き場は、地図全体で 1 回求めた表を引くだけにする。
    nearest = _nearest_clear_cells(grid, clear_bits, p,
                                   targets=[r * width + c for c, r in frontier])
    out: List[Tuple[float, Pose]] = []
    seen = set()
    for cells in groups.values():
        # まとまりごとに候補を 1 つ出す。目的地に最も近い境のマスから置き場を決めるのが
        # 第一候補。その置き場が試した候補に近い・今の位置に近い・前に出した候補と同じときは、
        # 次に近い境のマスから置き場を決め直す（代表だけを見てまとまり全体を捨てることが
        # ないよう。WP-AUTO-16 の総当たりのため）。
        ordered = sorted(cells, key=lambda c: math.hypot(centers[c][0] - destination.x,
                                                         centers[c][1] - destination.y))
        cand = None
        for rep in ordered:
            c = _downhill_candidate(grid, rep, nearest, p,
                                    dest=(destination.x, destination.y))
            if c is None:
                continue    # 境から explore_view_range_m 以内に置き場が無い境は候補にしない
            if c in seen:
                continue    # 別のまとまりと同じ置き場（近い境どうし）は 1 つだけ出す
            if math.hypot(c[0] - current_xy[0], c[1] - current_xy[1]) \
                    < p.explore_min_move_m - 1e-9:
                continue
            if any(math.hypot(c[0] - t.x, c[1] - t.y) <= p.explore_tried_m + 1e-9
                   for t in tried):
                continue
            cand = c
            break
        if cand is None:
            continue
        seen.add(cand)
        cx, cy = cand
        score = (math.hypot(cx - current_xy[0], cy - current_xy[1])
                 + math.hypot(destination.x - cx, destination.y - cy))
        yaw = wrap_angle(math.atan2(destination.y - cy, destination.x - cx))
        out.append((score, Pose(cx, cy, yaw)))
    out.sort(key=lambda e: e[0])
    return [pose for _, pose in out]


def needs_explore(grid: Grid, pose: Pose, params: Params) -> bool:
    """目的地が地図の外か分からないマスで、まわりにも空きが無いか（§2.10 の中継に入る判定）。

    目的地のマスが地図の外（None）か分からないマス（負の値）で、かつ目的地から
    explore_known_m 以内に空きのマスが 1 つも無いときだけ真。空きのマスがあれば
    （今いる所のまわりが分からないだけのとき）中継に入らない。
    """
    v = _grid_cell(grid, pose.x, pose.y)
    if v is not None and v >= 0:
        return False
    p = params
    res = grid.resolution
    if res <= 0:
        return True
    r = p.explore_known_m
    if r < 0:
        return True
    gc, gs = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)
    wx, wy = pose.x - grid.origin_x, pose.y - grid.origin_y
    lx, ly = gc * wx + gs * wy, -gs * wx + gc * wy
    rad = int(math.ceil(r / res)) + 1
    c0, r0 = int(math.floor(lx / res)), int(math.floor(ly / res))
    for row in range(max(0, r0 - rad), min(grid.height, r0 + rad + 1)):
        for col in range(max(0, c0 - rad), min(grid.width, c0 + rad + 1)):
            val = grid.data[row * grid.width + col]
            if not (0 <= val < p.map_occupied_min):
                continue
            cx, cy = (col + 0.5) * res, (row + 0.5) * res
            if math.hypot(cx - lx, cy - ly) <= r + 1e-9:
                return False
    return True


def view_waypoints(grid: Grid, current_xy: Tuple[float, float], destination: Pose,
                   tried: Sequence[Pose], params: Params) -> List[Pose]:
    """見通しの候補（§2.10）。狭い所に中継を置かない代わりに、手前の広い所から
    LiDAR に向こうを見せて地図を広げる候補を返す。

    - 候補: 空きのマスを explore_view_step_m の格子で拾った点。まわり
      explore_clear_m 以内に塞がったマスがある点は外す（境の候補と同じ）。
      分からないマスから explore_clear_m 未満の点も外す（同じく離れた点だけ）。
    - その点から explore_view_range_m 以内に見える分からないマスの数
      （explore_view_rays 本の光線を地図の上でたどり、塞がったマスで止める）を
      数え、explore_view_min_cells 以上のものを返す。光線が地図の範囲の外へ
      出たら、そこから先は範囲の外のマス（解像度と同じ大きさ）として数える。
    - 順は見える数の多い順、同じなら今の位置から近い順。向きは目的地へ向く。
    - 見える数の多い順に取り、すでに取った候補から explore_view_sep_m 以内の
      候補は外す（同じあたりで explore_max_goals を使い切らないため）。
    - 今の位置から explore_min_move_m 未満、試した候補から explore_tried_m 以内
      の点は外す（境の候補と同じ）。
    """
    p = params
    res = grid.resolution
    if res <= 0 or p.explore_view_rays <= 0 or p.explore_view_range_m <= 0 \
            or p.explore_view_step_m <= 0 or p.explore_view_min_cells <= 0:
        return []
    gc, gs = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)
    stride = max(1, int(round(p.explore_view_step_m / res)))
    clear_r = p.explore_clear_m
    # 格子点の候補を集める（空きで、min_move・tried を通るもの）
    cand_cells: List[Tuple[int, int, float, float]] = []
    for row in range(0, grid.height, stride):
        for col in range(0, grid.width, stride):
            v = grid.data[row * grid.width + col]
            if not (0 <= v < p.map_occupied_min):
                continue
            lx, ly = (col + 0.5) * res, (row + 0.5) * res
            wx = grid.origin_x + gc * lx - gs * ly
            wy = grid.origin_y + gs * lx + gc * ly
            if math.hypot(wx - current_xy[0], wy - current_xy[1]) < p.explore_min_move_m - 1e-9:
                continue
            if any(math.hypot(wx - t.x, wy - t.y) <= p.explore_tried_m + 1e-9 for t in tried):
                continue
            cand_cells.append((col, row, wx, wy))
    if not cand_cells:
        return []
    # まわり explore_clear_m 以内に塞がったマスがある点は外す。分からないマスから
    # explore_clear_m 未満の点も外す（境の候補と同じく離れた点だけ）。
    # 離れているかは、地図全体で 1 回求めた距離の表（_clear_tables）を引くだけにする。
    clear_bits = _clear_tables(grid, p)[0]
    data = grid.data
    width, height = grid.width, grid.height
    occ_min = p.map_occupied_min
    kept = [(col, row, wx, wy) for col, row, wx, wy in cand_cells
            if clear_bits[row] >> col & 1]
    if not kept:
        return []
    # 見える分からないマスの数を数える。光線は格子の座標でたどる（原点の向きを回す）。
    n_rays = int(p.explore_view_rays)
    # 光線は少なくとも 0.2 m 刻みでたどる（細かい地図で計算の時間が膨らむため。
    # 計算の時間。§2.10）。1 マスの地図では刻みは 1 マスそのものになる。
    ray_step = max(res, 0.2)
    max_steps = int(math.ceil(p.explore_view_range_m / ray_step))
    step_cells = ray_step / res
    # 世界の向きの光線を格子の座標へ回す（格子座標 = 回転 -origin_yaw をかけたもの）。
    # 刻みはマス単位で持つ（候補の中心はマスの中心なので、たどるたびの換算を省く）。
    ray_steps = []
    for i in range(n_rays):
        a = 2.0 * math.pi * i / n_rays
        dx, dy = math.cos(a), math.sin(a)
        ray_steps.append(((gc * dx + gs * dy) * step_cells,
                          (-gs * dx + gc * dy) * step_cells))
    unk = bytes(1 if v < 0 else 0 for v in data)
    range_rad = int(math.ceil(p.explore_view_range_m / res)) + 1
    scored: List[Tuple[int, float, float, float]] = []
    for col, row, wx, wy in kept:
        # 見通し範囲の正方形に分からないマス（範囲の外のマスを含む）が min_cells
        # 未満なら光線をたどらない（正方形は円を含むので、見える数の上限になる）
        c0, c1 = max(0, col - range_rad), min(width - 1, col + range_rad)
        r0c, r1c = max(0, row - range_rad), min(height - 1, row + range_rad)
        side = 2 * range_rad + 1
        ub = side * side - (c1 - c0 + 1) * (r1c - r0c + 1)  # 範囲の外のマス
        for r2 in range(r0c, r1c + 1):
            ub += unk[r2 * width + c0:r2 * width + c1 + 1].count(1)
            if ub >= p.explore_view_min_cells:
                break
        if ub < p.explore_view_min_cells:
            continue
        seen = set()
        seen_add = seen.add
        floor = math.floor
        for sx, sy in ray_steps:
            x, y = col + 0.5, row + 0.5
            for _step in range(max_steps):
                x += sx
                y += sy
                c2, r2 = floor(x), floor(y)
                if 0 <= c2 < width and 0 <= r2 < height:
                    idx = r2 * width + c2
                    val = data[idx]
                    if val >= occ_min:
                        break
                    if val < 0:
                        seen_add(idx)
                else:
                    # 地図の範囲の外: 解像度と同じ大きさの分からないマスとして数える
                    seen_add((c2, r2))
        if len(seen) >= p.explore_view_min_cells:
            dist = math.hypot(wx - current_xy[0], wy - current_xy[1])
            scored.append((len(seen), dist, wx, wy))
    scored.sort(key=lambda e: (-e[0], e[1]))
    # 見える数の多い順に取り、すでに取った候補から explore_view_sep_m 以内のものは外す
    sep = p.explore_view_sep_m
    taken: List[Tuple[float, float]] = []
    out: List[Pose] = []
    for _cnt, _dist, wx, wy in scored:
        if sep > 0 and any((wx - tx) ** 2 + (wy - ty) ** 2 < (sep - 1e-9) ** 2
                           for tx, ty in taken):
            continue
        taken.append((wx, wy))
        yaw = wrap_angle(math.atan2(destination.y - wy, destination.x - wx))
        out.append(Pose(wx, wy, yaw))
    return out


# ---------------------------------------------------------------------------
# row_end_waypoints（§2.10・WP-AUTO-33）
# ---------------------------------------------------------------------------

def row_end_waypoints(grid: Grid, row_panels: Sequence[Panel],
                      current_xy: Tuple[float, float], destination: Pose,
                      tried: Sequence[Pose], params: Params) -> List[Pose]:
    """列の端の見通しの点（§2.10）。配置図の盤の列の端を越えた所に、正面側の通路から立って
    背面側を向く点を、境の候補・見通しの候補より先に試すための並びを返す。

    - 列の向き（正面の向きに直交）に盤の幅の端（中心 ± 幅/2 を列の向きに射影）を投影し、
      その最小・最大を両端にする。列の向きは列の盤の正面の向きの円平均から。
    - 点は端から外へ explore_row_end_m、そこから explore_row_step_m おきに
      explore_row_range_m まで（ちょうど range の点は含める）。正面の向きには端の盤の
      正面の面（中心＋奥行き/2）から explore_row_front_m の所に置く。向きは正面の向き＋π。
    - 残す点: 地図の範囲の中・そのマスが塞がっていない（分からないマスは可）・まわり
      explore_clear_m 以内に塞がったマスが無い（分からないマスは問わない）・今の位置から
      explore_min_move_m 以上・試した候補から explore_tried_m より遠い。
    - 並べ方: 端ごとに「今の位置 → その端の最初の点（フィルタの前の最初の点）＋その点 →
      目的地」の直線距離が小さい端を先に、端の中は列に近い順（端からの距離の小さい順）。
    """
    p = params
    res = grid.resolution
    if res <= 0 or not row_panels:
        return []
    row_yaw = _circ_mean([q.front_yaw for q in row_panels])
    fx, fy = math.cos(row_yaw), math.sin(row_yaw)
    ux, uy = _right_axis(row_yaw)

    def _along(x: float, y: float) -> float:
        return x * ux + y * uy

    # 盤の幅の端の射影の最小・最大（端の盤もいっしょに覚える）
    lo_proj = hi_proj = None
    lo_panel = hi_panel = None
    for q in row_panels:
        rx, ry = _right_axis(q.front_yaw)
        half = q.front_length_m / 2.0
        for s in (1.0, -1.0):
            proj = _along(q.x + s * half * rx, q.y + s * half * ry)
            if lo_proj is None or proj < lo_proj:
                lo_proj, lo_panel = proj, q
            if hi_proj is None or proj > hi_proj:
                hi_proj, hi_panel = proj, q
    if lo_proj is None or hi_proj is None or lo_panel is None or hi_panel is None:
        return []
    # 端からの距離（ちょうど range の点は含める）
    dists: List[float] = []
    d = p.explore_row_end_m
    while d <= p.explore_row_range_m + 1e-9:
        dists.append(d)
        if p.explore_row_step_m <= 0:
            break
        d += p.explore_row_step_m
    if not dists:
        return []
    gc, gs = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)
    occ_min = p.map_occupied_min
    clear_r = p.explore_clear_m
    rad = int(math.ceil(clear_r / res)) + 1 if clear_r >= 0 else 0

    def _world(along: float, front: float) -> Tuple[float, float]:
        return (along * ux + front * fx, along * uy + front * fy)

    def _keep(wx: float, wy: float) -> bool:
        v = _grid_cell(grid, wx, wy)
        if v is None or v >= occ_min:
            return False
        if clear_r >= 0:
            # まわり clear_r 以内に塞がったマスがある点は外す（分からないマスは問わない）
            lx, ly = gc * (wx - grid.origin_x) + gs * (wy - grid.origin_y), \
                -gs * (wx - grid.origin_x) + gc * (wy - grid.origin_y)
            c0, r0 = int(math.floor(lx / res)), int(math.floor(ly / res))
            for row in range(max(0, r0 - rad), min(grid.height, r0 + rad + 1)):
                for col in range(max(0, c0 - rad), min(grid.width, c0 + rad + 1)):
                    if grid.data[row * grid.width + col] < occ_min:
                        continue
                    cx, cy = (col + 0.5) * res, (row + 0.5) * res
                    if math.hypot(cx - lx, cy - ly) <= clear_r + 1e-9:
                        return False
        if math.hypot(wx - current_xy[0], wy - current_xy[1]) < p.explore_min_move_m - 1e-9:
            return False
        if any(math.hypot(wx - t.x, wy - t.y) <= p.explore_tried_m + 1e-9 for t in tried):
            return False
        return True

    # 端ごとに点を並べ（端の中は列に近い順）、端の順は最初の点（フィルタの前）のスコアで決める
    ends = []
    for proj, panel, sign in ((lo_proj, lo_panel, -1.0), (hi_proj, hi_panel, 1.0)):
        front = panel.x * fx + panel.y * fy + panel.front_half_m + p.explore_row_front_m
        first = _world(proj + sign * dists[0], front)
        score = (math.hypot(first[0] - current_xy[0], first[1] - current_xy[1])
                 + math.hypot(destination.x - first[0], destination.y - first[1]))
        pts = [_world(proj + sign * d, front) for d in dists]
        ends.append((score, pts))
    ends.sort(key=lambda e: e[0])
    yaw = wrap_angle(row_yaw + math.pi)
    out: List[Pose] = []
    for _score, pts in ends:
        for wx, wy in pts:
            if _keep(wx, wy):
                out.append(Pose(wx, wy, yaw))
    return out


# ---------------------------------------------------------------------------
# row_end_back_waypoint（§2.10・WP-AUTO-34）
# ---------------------------------------------------------------------------

def row_end_back_waypoint(grid: Grid, row_panels: Sequence[Panel], reached: Pose,
                          destination: Pose, tried: Sequence[Pose],
                          params: Params) -> Optional[Pose]:
    """列の端の裏側の点（§2.10）。列の端の見通しの点に着いても立ち位置が地図に
    入らない（まだ中継が要る）とき、次に試す列の裏側の点を返す。

    - 列の向きへの射影は着いた見通しの点（reached）のまま。その端の盤
      （reached に列の向きで近い側の端の盤）の背面の面（中心から正面の向きの
      逆へ奥行き/2）から、さらに正面の向きの逆へ explore_row_front_m の所に置く。
    - 向きは目的地へ向く（atan2）。
    - 残す条件は列の端の見通しの点と同じ（地図の範囲の中・塞がったマスでない
      〈分からないマスは可〉・まわり explore_clear_m 以内に塞がったマスが無い
      〈分からないマスは問わない〉）と、試した候補から explore_tried_m より遠い。
    - 満たさなければ None。
    """
    p = params
    res = grid.resolution
    if res <= 0 or not row_panels:
        return None
    row_yaw = _circ_mean([q.front_yaw for q in row_panels])
    fx, fy = math.cos(row_yaw), math.sin(row_yaw)
    ux, uy = _right_axis(row_yaw)

    def _along(x: float, y: float) -> float:
        return x * ux + y * uy

    # 盤の幅の端の射影の最小・最大（端の盤もいっしょに覚える。row_end_waypoints と同じ）
    lo_proj = hi_proj = None
    lo_panel = hi_panel = None
    for q in row_panels:
        rx, ry = _right_axis(q.front_yaw)
        half = q.front_length_m / 2.0
        for s in (1.0, -1.0):
            proj = _along(q.x + s * half * rx, q.y + s * half * ry)
            if lo_proj is None or proj < lo_proj:
                lo_proj, lo_panel = proj, q
            if hi_proj is None or proj > hi_proj:
                hi_proj, hi_panel = proj, q
    if lo_proj is None or hi_proj is None or lo_panel is None or hi_panel is None:
        return None
    # その端の盤: reached に列の向きで近い側の端の盤
    reached_along = _along(reached.x, reached.y)
    if abs(reached_along - lo_proj) <= abs(reached_along - hi_proj):
        panel = lo_panel
    else:
        panel = hi_panel
    # 背面の面（中心から正面の向きの逆へ奥行き/2）から、さらに正面の向きの逆へ
    front = panel.x * fx + panel.y * fy - panel.front_half_m - p.explore_row_front_m
    wx = reached_along * ux + front * fx
    wy = reached_along * uy + front * fy
    # 残す条件（row_end_waypoints の点と同じ。分からないマスは問わない）
    v = _grid_cell(grid, wx, wy)
    if v is None or v >= p.map_occupied_min:
        return None
    if p.explore_clear_m >= 0:
        gc, gs = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)
        lx, ly = gc * (wx - grid.origin_x) + gs * (wy - grid.origin_y), \
            -gs * (wx - grid.origin_x) + gc * (wy - grid.origin_y)
        rad = int(math.ceil(p.explore_clear_m / res)) + 1
        c0, r0 = int(math.floor(lx / res)), int(math.floor(ly / res))
        for row in range(max(0, r0 - rad), min(grid.height, r0 + rad + 1)):
            for col in range(max(0, c0 - rad), min(grid.width, c0 + rad + 1)):
                if grid.data[row * grid.width + col] < p.map_occupied_min:
                    continue
                cx, cy = (col + 0.5) * res, (row + 0.5) * res
                if math.hypot(cx - lx, cy - ly) <= p.explore_clear_m + 1e-9:
                    return None
    if any(math.hypot(wx - t.x, wy - t.y) <= p.explore_tried_m + 1e-9 for t in tried):
        return None
    yaw = wrap_angle(math.atan2(destination.y - wy, destination.x - wx))
    return Pose(wx, wy, yaw)


# ---------------------------------------------------------------------------
# stand_blocked・ss_result_valid
# ---------------------------------------------------------------------------

def stand_blocked(grid: Grid, stand: Pose, footprint_half_m: float,
                  map_occupied_min: int) -> bool:
    """立ち位置に機体が立てないか（True = 塞がっている）。

    立ち位置に、立ち位置の向きに回した一辺 2 × footprint_half_m の正方形を置き、その中に
    中心がある map_occupied_min 以上のマスが 1 つでもあれば塞がっている。
    −1（分からない）と地図の外は塞がっていないとみなす（DetailedDesign-auto.md §3）。
    """
    h = footprint_half_m
    eps = 1e-9
    # 正方形の外接の軸平行な箱（地図の座標）
    ext = h * (abs(math.cos(stand.yaw)) + abs(math.sin(stand.yaw)))
    ext_y = h * (abs(math.sin(stand.yaw)) + abs(math.cos(stand.yaw)))
    gc, gs = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)
    # 地図の座標 → 格子の座標（原点基準・格子の軸）
    corners = []
    for sx in (-ext, ext):
        for sy in (-ext_y, ext_y):
            wx, wy = stand.x + sx - grid.origin_x, stand.y + sy - grid.origin_y
            corners.append((gc * wx + gs * wy, -gs * wx + gc * wy))
    res = grid.resolution
    c0 = max(0, int(math.floor(min(c[0] for c in corners) / res)) - 1)
    c1 = min(grid.width - 1, int(math.floor(max(c[0] for c in corners) / res)) + 1)
    r0 = max(0, int(math.floor(min(c[1] for c in corners) / res)) - 1)
    r1 = min(grid.height - 1, int(math.floor(max(c[1] for c in corners) / res)) + 1)
    cy, sy_ = math.cos(stand.yaw), math.sin(stand.yaw)
    for row in range(r0, r1 + 1):
        for col in range(c0, c1 + 1):
            v = grid.data[row * grid.width + col]
            if v < 0 or v < map_occupied_min:
                continue
            lx, ly = (col + 0.5) * res, (row + 0.5) * res
            wx = grid.origin_x + gc * lx - gs * ly
            wy = grid.origin_y + gs * lx + gc * ly
            dx, dy = wx - stand.x, wy - stand.y
            ux, uy = cy * dx + sy_ * dy, -sy_ * dx + cy * dy
            if abs(ux) <= h + eps and abs(uy) <= h + eps:
                return True
    return False


def ss_result_valid(at_request: Optional[ThStatus], at_result: Optional[ThStatus],
                    waited_throughout: bool, ss_pose_tol_m: float,
                    ss_pose_tol_rad: float) -> bool:
    """ss の結果を使ってよいか。

    依頼した時点と結果の時点の th の様子が読めて、どちらも WAIT・自己位置が有効・地図の世代が
    同じで、依頼のあいだ状態がずっと WAIT（waited_throughout。状態機械が見張る）、位置の差が
    許容差以内なら使える。外れたら結果を捨てて依頼し直す。
    """
    if at_request is None or at_result is None or not waited_throughout:
        return False
    if at_request.state != "WAIT" or at_result.state != "WAIT":
        return False
    if not (at_request.pose_valid and at_result.pose_valid):
        return False
    if at_request.map_instance_id != at_result.map_instance_id:
        return False
    if math.hypot(at_result.x - at_request.x, at_result.y - at_request.y) > ss_pose_tol_m:
        return False
    return abs(angle_diff(at_result.yaw, at_request.yaw)) <= ss_pose_tol_rad


# ---------------------------------------------------------------------------
# 読めるかの判定（共通）
# ---------------------------------------------------------------------------

def _fresh(read_ms: Optional[float], now_ms: float, stale_ms: float) -> bool:
    """読めた時刻があり、今から stale_ms を超えて古くない。"""
    return read_ms is not None and (now_ms - read_ms) <= stale_ms


def _th_readable(s: Snapshot, p: Params) -> bool:
    return s.th is not None and _fresh(s.th.read_ms, s.now_ms, p.th_status_stale_ms)


def _lift_height_readable(s: Snapshot, p: Params) -> bool:
    return (s.lift is not None and s.lift.at_bottom is not None
            and _fresh(s.lift.height_read_ms, s.now_ms, p.lift_state_stale_ms))


def _mechanism_absent(s: Snapshot, p: Params = Params()) -> bool:
    """測定機構なしの道に入るか（DetailedDesign-auto.md §2.3）。入り口は本システムの設定。

    WAIVER(demo): W-1 アームの制御器と通信できないとき何も動かさない制限を、測定機構を
    搭載するまで既定でバイパスする（True は測定機構が付いていないものとして動く）。
    LiftStatus.mechanism_attached は残すが、道の判定には使わない（本物の昇降部は
    「付いていない」を出さない。hve protocol-modules §3）。
    """
    return bool(p.mechanism_bypass)


def _arm_readable(s: Snapshot, p: Params) -> bool:
    return (s.lift is not None and s.lift.arm_stowed is not None
            and _fresh(s.lift.arm_read_ms, s.now_ms, p.lift_state_stale_ms))


def _ss_readable(s: Snapshot, p: Params) -> bool:
    return (s.ss is not None and s.ss.state is not None
            and _fresh(s.ss.read_ms, s.now_ms, p.ss_status_stale_ms))


def _arm_reason(s: Snapshot, p: Params) -> Optional[str]:
    """腕の条件（通信・格納位置。バイパス中は除く）。満たさなければ理由キー。"""
    # WAIVER(demo): W-1 バイパス中は腕の条件を満たしているとみなす（§2.3）。
    if _mechanism_absent(s, p):
        return None
    if s.lift is None:
        return "state_unreadable"
    # バイパスでないときは、腕の制御器と通信できない（True でない）間は何も動かさない（§2.3）。
    if s.lift.arm_link_ok is not True:
        return "arm_link_lost"
    if not _arm_readable(s, p):
        return "state_unreadable"
    if not s.lift.arm_stowed:
        return "arm_not_stowed"
    return None


def _ss_reason(s: Snapshot, p: Params) -> Optional[str]:
    """ss の依頼が終わっている（状態が IDLE。本システム以外の依頼も含む）。"""
    if not _ss_readable(s, p):
        return "state_unreadable"
    if s.ss.state != "IDLE":
        return "ss_busy"
    return None


# ---------------------------------------------------------------------------
# gate・drive_watch（DetailedDesign-auto.md §4）
# ---------------------------------------------------------------------------

# 関門に渡す指示。th への指示は th の名前のまま（names.md §4.2・th の文書）。
# 昇降機を下げる・ss への依頼は、関門の中だけの名前（外には出さない。DetailedDesign-names.md §2）。
CMD_LIFT_LOWER = "lift.lower"
CMD_SS_REQUEST = "ss.request"
# お立会試験の仮の流れ（DetailedDesign-witness.md §3。WP-WIT-01）。外には出さない関門の中だけの名前。
CMD_WITNESS_START = "witness.start"
CMD_WITNESS_TURN = "witness.turn"
CMD_WITNESS_DONE = "witness.done"
CMD_LIFT_GOTO_UP = "lift.goto_up"
CMD_LIFT_GOTO_RESUME = "lift.goto_resume"
CMD_LIFT_GOTO_HOME = "lift.goto_home"
CMD_LIFT_STOP = "lift.stop"
CMD_ARM_GOTO_DEPLOY = "arm.goto_deploy"
CMD_ARM_GOTO_STOW = "arm.goto_stow"
CMD_ARM_MEASURE = "arm.measure"
CMD_ARM_STOP = "arm.stop"
CMD_ARM_STOW_CONFIRM = "arm.stow_confirm"  # WAIVER(demo): W-4 格納の確かめ（§8.2）
# 自律測定の盤前の作業（DetailedDesign-panel.md §4。WP-PANEL-01）。外には出さない関門の中だけの名前。
CMD_PANEL_TURN = "panel.turn"
CMD_PANEL_TRANSLATE = "panel.translate"
CMD_PANEL_LIFT_UP = "panel.lift_up"
CMD_PANEL_LIFT_RESUME = "panel.lift_resume"
CMD_PANEL_DEPLOY = "panel.deploy"
CMD_PANEL_STOW = "panel.stow"
CMD_PANEL_MEASURE = "panel.measure"
_MOVING_COMMANDS = ("meas.goal", "meas.start", "meas.reroute", "meas.turn")
_ALWAYS_COMMANDS = ("meas.stop", "meas.abort", "meas.finish", CMD_LIFT_STOP, CMD_ARM_STOP)
_WITNESS_ALWAYS = (CMD_LIFT_STOP, CMD_ARM_STOP)


@dataclass(frozen=True)
class WitnessCtx:
    """仮の流れの関門に、Snapshot だけでは足りない物を渡す（純関数。DetailedDesign-witness.md §3）。

    yaw0: 始める前に覚えた向き。raise_height_mm / range_target_mm / lower_max_mm: 画面の 3 つの値。
    clearance_result / clearance_age_ms: 直前の範囲の問い合わせの結果と古さ。
    runner_idle: 自律測定の Runner が IDLE か。lift_moving: 昇降機が動いているか。
    """
    yaw0: Optional[float] = None
    # WP-WIT-05（§9 #1）: 側の向き（yaw0 ± π/2。側が決まる前は None）
    side_yaw: Optional[float] = None
    raise_height_mm: Optional[float] = None
    range_target_mm: Optional[float] = None
    lower_max_mm: Optional[float] = None
    clearance_result: Optional[str] = None
    clearance_age_ms: Optional[float] = None
    runner_idle: bool = False
    lift_moving: bool = False
    # WAIVER(demo): W-4 格納の確かめの関門が見る段（IDLE か STOW_CONFIRM か。§8.2）
    witness_phase: str = ""


@dataclass(frozen=True)
class PanelCtx:
    """盤前の作業の関門に、Snapshot だけでは足りない物を渡す（DetailedDesign-panel.md §4）。
    raise_mm: 「十分に上げる」高さ。side_yaw: 腕を起こす側の向き。target_yaw: 今の点への向き。
    clearance_result / clearance_age_ms: 直前の範囲の問い合わせの結果と古さ。
    lift_moving: 昇降機が動いているか。
    """
    raise_mm: Optional[float] = None
    side_yaw: Optional[float] = None
    target_yaw: Optional[float] = None
    clearance_result: Optional[str] = None
    clearance_age_ms: Optional[float] = None
    lift_moving: bool = False


def _witness_th_at_panel(s: Snapshot, p: Params) -> bool:
    """th が停止命令の間（AT_PANEL / WORKING）で、読める（古くない）。"""
    return bool(s.th is not None and _th_readable(s, p) and s.th.mode == "AT_PANEL"
                and s.th.state == "WORKING")


def _witness_arm_ok(s: Snapshot, p: Params) -> bool:
    """腕の制御器と繋がり、状態が新しく読める（witness_arm_stale_ms 以内）。"""
    return bool(s.arm is not None
                and _fresh(s.arm.read_ms, s.now_ms, p.witness_arm_stale_ms))


def _witness_lift_height_ok(s: Snapshot, p: Params) -> bool:
    """昇降機の高さが読める（height_mm がある・古くない）。"""
    return bool(s.lift is not None and s.lift.height_mm is not None
                and _fresh(s.lift.height_read_ms, s.now_ms, p.lift_state_stale_ms))


def _witness_clear_ok(ctx: WitnessCtx, p: Params) -> bool:
    """直前の問い合わせが CLEAR で、witness_clear_max_age_ms 以内。"""
    return bool(ctx.clearance_result == "CLEAR" and ctx.clearance_age_ms is not None
                and ctx.clearance_age_ms <= p.witness_clear_max_age_ms)


def _witness_gate(command: str, s: Snapshot, p: Params, ctx: WitnessCtx) -> GateResult:
    """仮の流れの関門（DetailedDesign-witness.md §3 の表）。"""
    if command in _ALWAYS_COMMANDS:
        return GateResult(True)
    if command in _WITNESS_ALWAYS:
        return GateResult(True)
    if command == CMD_WITNESS_START:
        if not _th_readable(s, p):
            return GateResult(False, "state_unreadable")
        if not _witness_th_at_panel(s, p):
            return GateResult(False, "th_not_at_panel")
        if not s.th.pose_valid:
            return GateResult(False, "pose_invalid")
        if not _witness_arm_ok(s, p):
            return GateResult(False, "arm_link_lost")
        if s.arm.state in ("FAULT", "ESTOP"):
            return GateResult(False, "arm_fault")
        if s.arm.stowed is not True:
            return GateResult(False, "arm_not_stowed")
        if not _witness_lift_height_ok(s, p):
            return GateResult(False, "state_unreadable")
        if not ctx.runner_idle:
            return GateResult(False, "runner_not_idle")
        h = ctx.raise_height_mm
        r = ctx.range_target_mm
        lo = ctx.lower_max_mm
        if not (h is not None and 0.0 < h <= p.witness_raise_height_max_mm):
            return GateResult(False, "bad_argument")
        if not (r is not None and 60.0 <= r <= 400.0):
            return GateResult(False, "bad_argument")
        if not (lo is not None and 1.0 <= lo <= 600.0):
            return GateResult(False, "bad_argument")
        return GateResult(True)
    if command == CMD_WITNESS_TURN:
        if not _th_readable(s, p):
            return GateResult(False, "state_unreadable")
        if not _witness_th_at_panel(s, p):
            return GateResult(False, "th_not_at_panel")
        if not _witness_arm_ok(s, p):
            return GateResult(False, "arm_link_lost")
        if s.arm.stowed is True:
            pass
        elif (s.arm.deployed is True and s.arm.meas_phase == "idle" and not s.arm.tip_moving
              and s.arm.tip_clear is True):
            # WP-WIT-05（§9 #2）: 腕が出ている間は、LIFT_UP の高さ − tol 以上でなければ旋回しない
            if not _witness_lift_height_ok(s, p):
                return GateResult(False, "state_unreadable")
            if ctx.raise_height_mm is None or s.lift.height_mm < ctx.raise_height_mm - p.witness_height_tol_mm:
                return GateResult(False, "lift_too_low")
        else:
            return GateResult(False, "arm_not_stowed")
        if ctx.lift_moving:
            return GateResult(False, "lift_moving")
        return GateResult(True)
    if command == CMD_WITNESS_DONE:
        if not _th_readable(s, p):
            return GateResult(False, "state_unreadable")
        if not _witness_th_at_panel(s, p):
            return GateResult(False, "th_not_at_panel")
        if not _witness_arm_ok(s, p):
            return GateResult(False, "arm_link_lost")
        if s.arm.stowed is not True:
            return GateResult(False, "arm_not_stowed")
        return GateResult(True)
    if command == CMD_LIFT_GOTO_UP:
        if not _th_readable(s, p):
            return GateResult(False, "state_unreadable")
        if not _witness_th_at_panel(s, p):
            return GateResult(False, "th_not_at_panel")
        if not _witness_arm_ok(s, p):
            return GateResult(False, "arm_link_lost")
        if s.arm.stowed is not True:
            return GateResult(False, "arm_not_stowed")
        if ctx.side_yaw is None or abs(angle_diff(s.th.yaw, ctx.side_yaw)) > p.witness_turn_tol_rad:
            return GateResult(False, "yaw_mismatch")
        return GateResult(True)
    if command == CMD_LIFT_GOTO_RESUME:
        if not _witness_arm_ok(s, p):
            return GateResult(False, "arm_link_lost")
        if not (s.arm.deployed is True and s.arm.meas_phase == "idle" and not s.arm.tip_moving):
            return GateResult(False, "arm_busy")
        return GateResult(True)
    if command == CMD_LIFT_GOTO_HOME:
        if not _witness_arm_ok(s, p):
            return GateResult(False, "arm_link_lost")
        if s.arm.stowed is not True:
            return GateResult(False, "arm_not_stowed")
        return GateResult(True)
    if command == CMD_ARM_GOTO_DEPLOY:
        if not _th_readable(s, p):
            return GateResult(False, "state_unreadable")
        if not _witness_th_at_panel(s, p):
            return GateResult(False, "th_not_at_panel")
        if not _witness_lift_height_ok(s, p):
            return GateResult(False, "state_unreadable")
        if ctx.raise_height_mm is None or abs(s.lift.height_mm - ctx.raise_height_mm) > p.witness_height_tol_mm:
            return GateResult(False, "lift_height_mismatch")
        if not _witness_clear_ok(ctx, p):
            return GateResult(False, "clearance_not_clear")
        if ctx.side_yaw is None or abs(angle_diff(s.th.yaw, ctx.side_yaw)) > p.witness_turn_tol_rad:
            return GateResult(False, "yaw_mismatch")
        return GateResult(True)
    if command == CMD_ARM_GOTO_STOW:
        if not _th_readable(s, p):
            return GateResult(False, "state_unreadable")
        if not _witness_th_at_panel(s, p):
            return GateResult(False, "th_not_at_panel")
        if not _witness_clear_ok(ctx, p):
            return GateResult(False, "clearance_not_clear")
        if ctx.side_yaw is None or abs(angle_diff(s.th.yaw, ctx.side_yaw)) > p.witness_turn_tol_rad:
            return GateResult(False, "yaw_mismatch")
        return GateResult(True)
    # WAIVER(demo): W-4 格納の確かめ（§8.2）。腕の制御器と繋がっている／
    # stow_confirm_wait が true／段が IDLE か STOW_CONFIRM／昇降機が動いていない。
    if command == CMD_ARM_STOW_CONFIRM:
        if not _witness_arm_ok(s, p):
            return GateResult(False, "arm_link_lost")
        if s.arm.stow_confirm_wait is not True:
            return GateResult(False, "stow_confirm_not_waiting")
        if ctx.witness_phase not in ("IDLE", "STOW_CONFIRM"):
            return GateResult(False, "phase_not_accepting")
        if ctx.lift_moving:
            return GateResult(False, "lift_moving")
        return GateResult(True)
    if command == CMD_ARM_MEASURE:
        if not _th_readable(s, p):
            return GateResult(False, "state_unreadable")
        if not _witness_th_at_panel(s, p):
            return GateResult(False, "th_not_at_panel")
        if not _witness_arm_ok(s, p):
            return GateResult(False, "arm_link_lost")
        if s.arm.deployed is not True:
            return GateResult(False, "arm_not_deployed")
        if s.arm.meas_ready is not True:
            return GateResult(False, "arm_not_ready")
        if ctx.yaw0 is None or abs(angle_diff(s.th.yaw, ctx.yaw0)) > p.witness_turn_tol_rad:
            return GateResult(False, "yaw_mismatch")
        return GateResult(True)
    return GateResult(False, "not_listed")


def _panel_th_waiting(s: Snapshot, p: Params) -> bool:
    """th が座っている（AUTO_MEASURE/WAIT または AT_PANEL/WORKING）で、読める（古くない）。
    自律測定は AUTO_MEASURE/WAIT のままで盤前の作業を行う（Runner の AT_PANEL は th のモードを
    変えない。th の meas.turn・meas.translate はどちらでも受ける）。
    """
    if s.th is None or not _th_readable(s, p):
        return False
    return ((s.th.mode == "AT_PANEL" and s.th.state == "WORKING")
            or (s.th.mode == "AUTO_MEASURE" and s.th.state == "WAIT"))


def _panel_gate(command: str, s: Snapshot, p: Params, ctx: PanelCtx) -> GateResult:
    """盤前の作業の関門（DetailedDesign-panel.md §4 の表）。th の座っている条件は
    _panel_th_waiting とする（AUTO_MEASURE/WAIT も通す）。お立会試験と同じ形。"""
    if command in _ALWAYS_COMMANDS or command in _WITNESS_ALWAYS:
        return GateResult(True)
    if command in (CMD_PANEL_TURN, CMD_PANEL_TRANSLATE):
        if not _th_readable(s, p):
            return GateResult(False, "state_unreadable")
        if not _panel_th_waiting(s, p):
            return GateResult(False, "th_not_at_panel")
        if not _witness_arm_ok(s, p):
            return GateResult(False, "arm_link_lost")
        if s.arm.stowed is True:
            pass
        elif (s.arm.deployed is True and s.arm.meas_phase == "idle" and not s.arm.tip_moving
              and s.arm.tip_clear is True):
            if not _witness_lift_height_ok(s, p):
                return GateResult(False, "state_unreadable")
            if ctx.raise_mm is None or s.lift.height_mm < ctx.raise_mm - p.witness_height_tol_mm:
                return GateResult(False, "lift_too_low")
        else:
            return GateResult(False, "arm_not_stowed")
        if ctx.lift_moving:
            return GateResult(False, "lift_moving")
        return GateResult(True)
    if command == CMD_PANEL_LIFT_UP:
        if not _th_readable(s, p):
            return GateResult(False, "state_unreadable")
        if not _panel_th_waiting(s, p):
            return GateResult(False, "th_not_at_panel")
        if not _witness_arm_ok(s, p):
            return GateResult(False, "arm_link_lost")
        if s.arm.stowed is not True:
            return GateResult(False, "arm_not_stowed")
        if ctx.side_yaw is None or abs(angle_diff(s.th.yaw, ctx.side_yaw)) > p.witness_turn_tol_rad:
            return GateResult(False, "yaw_mismatch")
        return GateResult(True)
    if command == CMD_PANEL_LIFT_RESUME:
        if not _witness_arm_ok(s, p):
            return GateResult(False, "arm_link_lost")
        if not (s.arm.deployed is True and s.arm.meas_phase == "idle" and not s.arm.tip_moving):
            return GateResult(False, "arm_busy")
        return GateResult(True)
    if command == CMD_PANEL_DEPLOY:
        if not _th_readable(s, p):
            return GateResult(False, "state_unreadable")
        if not _panel_th_waiting(s, p):
            return GateResult(False, "th_not_at_panel")
        if not _witness_lift_height_ok(s, p):
            return GateResult(False, "state_unreadable")
        if ctx.raise_mm is None or abs(s.lift.height_mm - ctx.raise_mm) > p.witness_height_tol_mm:
            return GateResult(False, "lift_height_mismatch")
        if not _witness_clear_ok(ctx, p):
            return GateResult(False, "clearance_not_clear")
        if ctx.side_yaw is None or abs(angle_diff(s.th.yaw, ctx.side_yaw)) > p.witness_turn_tol_rad:
            return GateResult(False, "yaw_mismatch")
        return GateResult(True)
    if command == CMD_PANEL_STOW:
        if not _th_readable(s, p):
            return GateResult(False, "state_unreadable")
        if not _panel_th_waiting(s, p):
            return GateResult(False, "th_not_at_panel")
        if not _witness_clear_ok(ctx, p):
            return GateResult(False, "clearance_not_clear")
        if ctx.side_yaw is None or abs(angle_diff(s.th.yaw, ctx.side_yaw)) > p.witness_turn_tol_rad:
            return GateResult(False, "yaw_mismatch")
        return GateResult(True)
    if command == CMD_PANEL_MEASURE:
        if not _th_readable(s, p):
            return GateResult(False, "state_unreadable")
        if not _panel_th_waiting(s, p):
            return GateResult(False, "th_not_at_panel")
        if not _witness_arm_ok(s, p):
            return GateResult(False, "arm_link_lost")
        if s.arm.deployed is not True:
            return GateResult(False, "arm_not_deployed")
        if s.arm.meas_ready is not True:
            return GateResult(False, "arm_not_ready")
        if ctx.target_yaw is None or abs(angle_diff(s.th.yaw, ctx.target_yaw)) > p.witness_turn_tol_rad:
            return GateResult(False, "yaw_mismatch")
        return GateResult(True)
    return GateResult(False, "not_listed")


def gate(command: str, snapshot: Snapshot, params: Params = Params(),
         ctx=None) -> GateResult:
    """th への指示と昇降機への命令の関門。通すなら allowed、通さないなら理由キー。

    条件が複数欠けたときは、次の順で最初に当たった 1 つを返す。
    - meas.goal・meas.start・meas.reroute・meas.turn: th の様子（読めない → state_unreadable）→ th の版
      （version_mismatch）→ 入り直し（reentry_required）→ 昇降機の高さ（読めない → state_unreadable、
      下端でない → lift_not_bottom）→ 腕（読めない → state_unreadable、格納位置でない →
      arm_not_stowed）→ ss（読めない → state_unreadable、IDLE でない → ss_busy）。
    - meas.stop・meas.abort・meas.finish: いつでも通す。
    - 昇降機を下げる（CMD_LIFT_LOWER）: 腕の通信（arm_link_lost。通信が切れていれば腕の状態が読めない
      のも当然なので先に見る）→ 腕 → ss。
    - ss への依頼（CMD_SS_REQUEST）: th（読めない → state_unreadable、WAIT でない → th_not_waiting）
      → 昇降機の高さが読める（state_unreadable）→ 腕（読めない → state_unreadable、格納位置でない →
      arm_not_stowed）。
    - 表に無い指示は not_listed。
    バイパス中（mechanism_bypass）は腕の条件（通信を含む）を外す。昇降機の高さが
    読めないときは腕の欄だけを外しても動かない（下の _lift_height_readable の順）。
    仮の流れの指示（witness.start 等。ctx を渡す）は _witness_gate が見る
    （DetailedDesign-witness.md §3 の表）。
    """
    s, p = snapshot, params
    if isinstance(ctx, PanelCtx) or command in (CMD_PANEL_TURN, CMD_PANEL_TRANSLATE,
                                                  CMD_PANEL_LIFT_UP, CMD_PANEL_LIFT_RESUME,
                                                  CMD_PANEL_DEPLOY, CMD_PANEL_STOW,
                                                  CMD_PANEL_MEASURE):
        return _panel_gate(command, s, p, ctx or PanelCtx())
    if ctx is not None or command in (CMD_WITNESS_START, CMD_WITNESS_TURN, CMD_WITNESS_DONE,
                                      CMD_LIFT_GOTO_UP, CMD_LIFT_GOTO_RESUME, CMD_LIFT_GOTO_HOME,
                                      CMD_ARM_GOTO_DEPLOY, CMD_ARM_GOTO_STOW, CMD_ARM_MEASURE,
                                      CMD_ARM_STOW_CONFIRM):
        return _witness_gate(command, s, p, ctx or WitnessCtx())
    if command in _ALWAYS_COMMANDS:
        return GateResult(True)
    if command in _MOVING_COMMANDS:
        if not _th_readable(s, p):
            return GateResult(False, "state_unreadable")
        if s.th.interface_version != p.th_interface_version:
            return GateResult(False, "version_mismatch")
        if s.th.reentry_required:
            return GateResult(False, "reentry_required")
        if not _lift_height_readable(s, p):
            return GateResult(False, "state_unreadable")
        if not s.lift.at_bottom:
            return GateResult(False, "lift_not_bottom")
        r = _arm_reason(s, p) or _ss_reason(s, p)
        return GateResult(False, r) if r else GateResult(True)
    if command == CMD_LIFT_LOWER:
        if not _mechanism_absent(s, p) and (s.lift is None or s.lift.arm_link_ok is not True):
            return GateResult(False, "arm_link_lost")
        r = _arm_reason(s, p) or _ss_reason(s, p)
        return GateResult(False, r) if r else GateResult(True)
    if command == CMD_SS_REQUEST:
        if not _th_readable(s, p):
            return GateResult(False, "state_unreadable")
        if s.th.state != "WAIT":
            return GateResult(False, "th_not_waiting")
        if not _lift_height_readable(s, p):
            return GateResult(False, "state_unreadable")
        r = _arm_reason(s, p)
        return GateResult(False, r) if r else GateResult(True)
    return GateResult(False, "not_listed")


_WATCHED_TH_STATES = ("NAV", "ALIGN", "BLOCKED")


def drive_watch(snapshot: Snapshot, params: Params = Params()) -> WatchResult:
    """走っている間の見張り。止めるなら stop=True と理由キー。

    th の状態が NAV・ALIGN・BLOCKED のときだけ見る（ADJUST を含むそれ以外は何もしない）。
    th の状態が古くても、最後に読めた state で判定する。th の状態の通り道が不調でも生存確認は出続け、
    th は走り続けうるので、その間の昇降機の見張りを外さない（迷ったら止める側）。
    一度も読めていない（th が None）ときだけ何もしない。
    昇降機の高さか腕の状態（測定機構なしを除く）が lift_state_stale_ms を超えて届かない →
    state_unreadable。下端から lift_drift_stop_mm 以上離れた → lift_drift。
    """
    s, p = snapshot, params
    if s.th is None or s.th.state not in _WATCHED_TH_STATES:
        return WatchResult(False)
    height_ok = (s.lift is not None and s.lift.height_above_bottom_mm is not None
                 and _fresh(s.lift.height_read_ms, s.now_ms, p.lift_state_stale_ms))
    if not height_ok:
        return WatchResult(True, "state_unreadable")
    if not _mechanism_absent(s, p) and not _arm_readable(s, p):
        return WatchResult(True, "state_unreadable")
    if s.lift.height_above_bottom_mm >= p.lift_drift_stop_mm:
        return WatchResult(True, "lift_drift")
    return WatchResult(False)


# ---------------------------------------------------------------------------
# can_run
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class RunDecision:
    """人の「走行」の結果。kind は "run"（meas.start を出してよい）・"lower_first"（先に下げる）・
    "reject"（拒否。reason に理由キー）。"""
    kind: str
    reason: Optional[str] = None


def can_run(snapshot: Snapshot, params: Params = Params()) -> RunDecision:
    """人の「走行」で発進してよいか。

    拒否の順: th の様子（state_unreadable）→ 版（version_mismatch）→ 入り直し（reentry_required）→
    th が PAUSE でない（phase_not_accepting）→ 腕（state_unreadable・arm_not_stowed）→
    ss（state_unreadable・ss_busy）→ 昇降機の高さが読めない（state_unreadable）。
    すべて通って下端でなければ「先に下げる」（拒否ではない）。
    """
    s, p = snapshot, params
    if not _th_readable(s, p):
        return RunDecision("reject", "state_unreadable")
    if s.th.interface_version != p.th_interface_version:
        return RunDecision("reject", "version_mismatch")
    if s.th.reentry_required:
        return RunDecision("reject", "reentry_required")
    if s.th.state != "PAUSE":
        return RunDecision("reject", "phase_not_accepting")
    r = _arm_reason(s, p) or _ss_reason(s, p)
    if r:
        return RunDecision("reject", r)
    if not _lift_height_readable(s, p):
        return RunDecision("reject", "state_unreadable")
    if not s.lift.at_bottom:
        return RunDecision("lower_first")
    return RunDecision("run")


# ---------------------------------------------------------------------------
# classify_skip・classify_halt
# ---------------------------------------------------------------------------

class SkipEvent(Enum):
    """盤を飛ばす出来事（DetailedDesign-auto.md §2.1。Spec-auto.md §6 の上段）。"""
    PATH_NOT_FOUND = 1           # 経路の再計算をしても解けない
    STAND_AREA_OCCUPIED = 2      # 正面側の床が地図で塞がっていて立てない
    TOP_NOT_FOUND = 4            # 着いて認識し直しても天面が見つからない（確からしさ不足を含む）
    ARM_SPACE_BLOCKED = 5        # 腕が振れる範囲が左右とも塞がっている（測定機構の口が返す）
    MECHANISM_ABSENT = 6         # 測定機構が付いていない
    SS_TIMEOUT = 7               # ss の結果が時間内に来ない
    SS_RESULT_UNUSABLE = 8       # 依頼し直しても使える結果が得られない
    CAMERA_TOO_LOW = 9           # ss が必要な高さまで上がれない
    CEILING_UNKNOWN = 10         # ss が天井までの距離が分からず上がれない（ss の口の版 2）


class HaltEvent(Enum):
    """全体を止める出来事（Spec-auto.md §6 の下段・§7）。"""
    ARM_STUCK = 1                # 腕が出たまま動けない
    LIFT_CANNOT_LOWER = 2        # 昇降機を下げられない
    LIFT_OR_ARM_UNREADABLE = 3   # 昇降機の高さか腕の状態が読めない
    SS_CLEANUP_NOT_DONE = 4      # ss の後片付けの完了が来ない
    SS_LINK_LOST = 5             # ss と通信できない
    ARM_LINK_LOST = 6            # 腕が出ている間に腕の制御器と通信できない


_SKIP_REASONS = {
    SkipEvent.PATH_NOT_FOUND: "no_path",
    SkipEvent.STAND_AREA_OCCUPIED: "stand_blocked",
    SkipEvent.TOP_NOT_FOUND: "top_not_found",
    SkipEvent.ARM_SPACE_BLOCKED: "arm_space_blocked",
    SkipEvent.MECHANISM_ABSENT: "no_mechanism",
    SkipEvent.SS_TIMEOUT: "ss_failed",
    SkipEvent.SS_RESULT_UNUSABLE: "ss_failed",
    SkipEvent.CAMERA_TOO_LOW: "camera_too_low",
    SkipEvent.CEILING_UNKNOWN: "ceiling_unknown",
}

_HALT_REASONS = {
    HaltEvent.ARM_STUCK: "arm_stuck",
    HaltEvent.LIFT_CANNOT_LOWER: "lift_not_lowered",
    HaltEvent.LIFT_OR_ARM_UNREADABLE: "state_unreadable",
    HaltEvent.SS_CLEANUP_NOT_DONE: "ss_cleanup_timeout",
    HaltEvent.SS_LINK_LOST: "ss_link_lost",
    HaltEvent.ARM_LINK_LOST: "arm_link_lost",
}


def ss_cleanup_deadline_ms(result_received_ms: Optional[float], cleanup_limit_s: Optional[float],
                           wait_started_ms: float, margin_s: float, timeout_s: float) -> float:
    """ss の後片付けの完了を待つ上限の時刻（DetailedDesign-auto.md §2.4）。

    結果を受けていて cleanup_limit_s が有限かつ 0 以上 → 結果を受けた時刻 ＋ (limit ＋ margin)。
    それ以外（結果が無い・None・NaN・inf・負）→ 待ち始めの時刻 ＋ timeout。
    """
    if (result_received_ms is not None and cleanup_limit_s is not None
            and math.isfinite(cleanup_limit_s) and cleanup_limit_s >= 0):
        return result_received_ms + (cleanup_limit_s + margin_s) * 1000.0
    return wait_started_ms + timeout_s * 1000.0


def classify_skip(event: SkipEvent) -> str:
    """飛ばす出来事 → 飛ばす理由キー（names.md §4.3）。"""
    return _SKIP_REASONS[event]


def classify_halt(event: HaltEvent) -> str:
    """止める出来事 → 止める理由キー（names.md §4.3）。"""
    return _HALT_REASONS[event]
