"""WP-AUTO-12 純関数（lug_to_map・merge_lugs・estimate_panels）の試験。"""
import dataclasses
import math
import pytest

from fk_auto import core
from fk_auto.core import (Grid, LedgerLug, MapLug, Params, Panel, Pose, SsLug, estimate_panels,
                          lug_to_map, merge_lugs)

P = Params()


# ---------------------------------------------------------------------------
# 地図の道具（塞がった盤の矩形がある地図。res 0.1・原点 (-2,-2)・80x80）
# ---------------------------------------------------------------------------

def make_grid(occupied=(), unknown=False):
    w = h = 80
    res = 0.1
    ox, oy = -2.0, -2.0
    data = [-1 if unknown else 0] * (w * h)
    for (x0, y0, x1, y1) in occupied:
        for row in range(h):
            for col in range(w):
                cx, cy = ox + (col + 0.5) * res, oy + (row + 0.5) * res
                if x0 <= cx <= x1 and y0 <= cy <= y1:
                    data[row * w + col] = 100
    return Grid(res, ox, oy, w, h, data)


def lug(x, y, first=None, height=None):
    return LedgerLug(x, y, height, 1.0, 1, first)


# 盤: 中心 (1,0)・正面の向き π（-x 側）・幅 1.0・奥行き 1.0。
# 手前の金具: x=0.6・y=±0.4。奥の金具: x=1.4・y=±0.4（線の距離 0.8）。
PANEL_OCC = [(0.5, -0.55, 1.5, 0.55)]
FRONT_LUGS = [lug(0.6, -0.4, Pose(0, 0, 0)), lug(0.6, 0.4, Pose(0, 0, 0))]
BACK_LUGS = [lug(1.4, -0.4, Pose(3, 0, math.pi)), lug(1.4, 0.4, Pose(3, 0, math.pi))]


def test_lug_to_map_rotates_and_measures_distance():
    m = lug_to_map(SsLug(1.0, 0.5, 2.39, 0.9), Pose(10.0, 20.0, math.pi / 2))
    # 機体基準 (1, 0.5) を 90 度回す: x' = -0.5, y' = 1.0
    assert abs(m.x - 9.5) < 1e-9 and abs(m.y - 21.0) < 1e-9
    assert abs(m.distance_m - math.hypot(1.0, 0.5)) < 1e-9
    assert m.height_m == 2.39 and m.conf == 0.9


def test_merge_lugs_weighted_average_by_distance():
    # 距離方向に沿う見え方（1 m）と first_pose 不明の見え方（5 m）を合わせる。
    # 位置は情報行列の合成、weight_sum と高さ・向きの重みは情報行列の trace。
    s1 = P.lug_sigma0_m + P.lug_sigma_k * 1.0 ** 2
    s5 = P.lug_sigma0_m + P.lug_sigma_k * 5.0 ** 2
    w1 = 1.0 / s1 ** 2 + 1.0 / (P.lug_sigma_bearing0_m + P.lug_sigma_bearing_k * 1.0) ** 2
    w5 = 2.0 / s5 ** 2  # 2 回目は first_pose が無いので等方
    expected = (1.0 / s1 ** 2 * 1.0 + 1.0 / s5 ** 2 * 1.04) / (1.0 / s1 ** 2 + 1.0 / s5 ** 2)
    ledger = merge_lugs([], [MapLug(1.0, 0.0, distance_m=1.0)], P, first_pose=Pose(0, 0, 0))
    ledger = merge_lugs(ledger, [MapLug(1.04, 0.0, distance_m=5.0)], P)
    assert len(ledger) == 1
    assert abs(ledger[0].x - expected) < 1e-9
    assert ledger[0].count == 2
    assert abs(ledger[0].weight_sum - (w1 + w5)) < 1e-6
    # 単純平均ではない
    assert abs(ledger[0].x - 1.02) > 0.005


def _direct_observation_information(point, origin, distance, params=P):
    """試験側で幾何から独立に計算する 2×2 情報行列。"""
    sr = params.lug_sigma0_m + params.lug_sigma_k * distance ** 2
    radial = 1.0 / sr ** 2
    dx, dy = point[0] - origin[0], point[1] - origin[1]
    norm = math.hypot(dx, dy)
    if norm <= 0.001:
        return radial, 0.0, radial
    ux, uy = dx / norm, dy / norm
    sb = params.lug_sigma_bearing0_m + params.lug_sigma_bearing_k * distance
    bearing = 1.0 / sb ** 2
    return (radial * ux ** 2 + bearing * uy ** 2,
            (radial - bearing) * ux * uy,
            radial * uy ** 2 + bearing * ux ** 2)


def _direct_inverse(matrix):
    xx, xy, yy = matrix
    det = xx * yy - xy ** 2
    return yy / det, -xy / det, xx / det


def _direct_matvec(matrix, vector):
    xx, xy, yy = matrix
    return xx * vector[0] + xy * vector[1], xy * vector[0] + yy * vector[1]


def test_merge_lugs_different_view_directions_cancel_range_error():
    # 真値 (3,0)。両方の見え方は d=3 として与え、別方位の距離方向誤差 +0.2 m を含む。
    obs = [((3.2, 0.0), (0.0, 0.0)), ((3.0, 0.2), (3.0, -3.0))]
    info = [_direct_observation_information(pt, origin, 3.0) for pt, origin in obs]
    total = tuple(sum(m[i] for m in info) for i in range(3))
    rhs = [0.0, 0.0]
    for (x, y), matrix in zip((o[0] for o in obs), info):
        bx, by = _direct_matvec(matrix, (x, y))
        rhs[0] += bx
        rhs[1] += by
    cxx, cxy, cyy = _direct_inverse(total)
    expected = (cxx * rhs[0] + cxy * rhs[1], cxy * rhs[0] + cyy * rhs[1])
    ledger = merge_lugs([], [MapLug(3.2, 0.0, distance_m=3.0)], P, first_pose=Pose(0, 0, 0))
    ledger = merge_lugs(ledger, [MapLug(3.0, 0.2, distance_m=3.0)], P, first_pose=Pose(3, -3, 0))
    assert len(ledger) == 1 and ledger[0].count == 2
    assert math.dist((ledger[0].x, ledger[0].y), (3.0, 0.0)) < 0.03
    old_round_error = math.dist((3.1, 0.1), (3.0, 0.0))
    actual_error = math.dist((ledger[0].x, ledger[0].y), (3.0, 0.0))
    assert math.dist((ledger[0].x, ledger[0].y), expected) < 1e-9
    assert old_round_error - actual_error >= 0.1


def test_merge_lugs_oblique_view_directions_cancel_range_error():
    # 真値 (2,2)。2 つの距離方向はそれぞれ ±45°で、距離誤差 +0.2 m を含む。
    root2 = math.sqrt(2.0)
    observations = (
        ((2.0 + 0.2 / root2, 2.0 + 0.2 / root2), (0.0, 0.0)),
        ((2.0 - 0.2 / root2, 2.0 + 0.2 / root2), (4.0, 0.0)),
    )
    sigma_r = P.lug_sigma0_m + P.lug_sigma_k * 3.0 ** 2
    sigma_b = P.lug_sigma_bearing0_m + P.lug_sigma_bearing_k * 3.0
    radial_info, bearing_info = 1.0 / sigma_r ** 2, 1.0 / sigma_b ** 2
    total_xx = total_xy = total_yy = rhs_x = rhs_y = 0.0
    for (x, y), (ox, oy) in observations:
        dx, dy = x - ox, y - oy
        distance = math.hypot(dx, dy)
        ux, uy = dx / distance, dy / distance
        # I = radial_info * u*u^T + bearing_info * v*v^T, v=(-uy, ux).
        obs_xx = radial_info * ux ** 2 + bearing_info * uy ** 2
        obs_xy = (radial_info - bearing_info) * ux * uy
        obs_yy = radial_info * uy ** 2 + bearing_info * ux ** 2
        total_xx += obs_xx
        total_xy += obs_xy
        total_yy += obs_yy
        rhs_x += obs_xx * x + obs_xy * y
        rhs_y += obs_xy * x + obs_yy * y
    determinant = total_xx * total_yy - total_xy ** 2
    expected_x = (total_yy * rhs_x - total_xy * rhs_y) / determinant
    expected_y = (total_xx * rhs_y - total_xy * rhs_x) / determinant

    ledger = merge_lugs([], [MapLug(*observations[0][0], distance_m=3.0)], P,
                        first_pose=Pose(0.0, 0.0, 0.0))
    ledger = merge_lugs(ledger, [MapLug(*observations[1][0], distance_m=3.0)], P,
                        first_pose=Pose(4.0, 0.0, 0.0))
    assert len(ledger) == 1 and ledger[0].count == 2
    assert abs(ledger[0].x - expected_x) < 1e-9
    assert abs(ledger[0].y - expected_y) < 1e-9
    assert math.dist((ledger[0].x, ledger[0].y), (2.0, 2.0)) < 0.03


def test_merge_lugs_same_range_direction_keeps_range_error():
    first = Pose(0.0, 0.0, 0.0)
    ledger = merge_lugs([], [MapLug(3.2, 0.0, distance_m=3.0)], P, first_pose=first)
    ledger = merge_lugs(ledger, [MapLug(3.2, 0.0, distance_m=3.0)], P, first_pose=first)
    assert len(ledger) == 1 and ledger[0].count == 2
    assert math.dist((ledger[0].x, ledger[0].y), (3.2, 0.0)) < 0.01


def test_merge_lugs_anisotropic_match_range_but_not_bearing():
    seed = merge_lugs([], [MapLug(3.0, 0.0, distance_m=3.0)], P, first_pose=Pose(0, 0, 0))
    radial = merge_lugs(seed, [MapLug(3.25, 0.0, distance_m=3.25)], P, first_pose=Pose(0, 0, 0))
    bearing = merge_lugs(seed, [MapLug(3.0, 0.15, distance_m=3.0)], P, first_pose=Pose(0, 0, 0))
    # 0.10 m 方位差は C_obs を足すと閾値内だが、台帳共分散だけでは閾値外。
    bearing_near = merge_lugs(seed, [MapLug(3.0, 0.10, distance_m=3.0)], P, first_pose=Pose(0, 0, 0))
    assert len(radial) == 1 and radial[0].count == 2
    assert len(bearing) == 2
    assert len(bearing_near) == 1 and bearing_near[0].count == 2
    ledger_cov = _direct_inverse(_direct_observation_information((3.0, 0.0), (0.0, 0.0), 3.0))
    obs_near = _direct_observation_information((3.0, 0.10), (0.0, 0.0), 3.0)
    obs_near_cov = _direct_inverse(obs_near)
    near_s_yy = ledger_cov[2] + obs_near_cov[2] + P.lug_cov_floor_m ** 2
    assert 0.10 ** 2 / near_s_yy < P.lug_merge_chi2
    assert 0.10 ** 2 / (ledger_cov[2] + P.lug_cov_floor_m ** 2) > P.lug_merge_chi2
    obs = _direct_observation_information((3.25, 0.0), (0.0, 0.0), 3.25)
    obs_cov = _direct_inverse(obs)
    s = (ledger_cov[0] + obs_cov[0] + P.lug_cov_floor_m ** 2,
         ledger_cov[1] + obs_cov[1], ledger_cov[2] + obs_cov[2] + P.lug_cov_floor_m ** 2)
    q = _direct_inverse(s)
    assert q[0] * 0.25 ** 2 <= P.lug_merge_chi2
    obs_b = _direct_observation_information((3.0, 0.15), (0.0, 0.0), 3.0)
    cb = _direct_inverse(obs_b)
    sb = (ledger_cov[0] + cb[0] + P.lug_cov_floor_m ** 2,
          ledger_cov[1] + cb[1], ledger_cov[2] + cb[2] + P.lug_cov_floor_m ** 2)
    qb = _direct_inverse(sb)
    assert qb[2] * 0.15 ** 2 > P.lug_merge_chi2


def test_merge_lugs_oblique_45_degree_association_uses_radial_and_bearing_axes():
    root2 = math.sqrt(2.0)
    seed_xy = (3.0 / root2, 3.0 / root2)
    pose = Pose(0.0, 0.0, 0.0)
    seed = merge_lugs([], [MapLug(*seed_xy, distance_m=3.0)], P, first_pose=pose)

    radial_xy = (seed_xy[0] + 0.25 / root2, seed_xy[1] + 0.25 / root2)
    radial = merge_lugs(seed, [MapLug(*radial_xy, distance_m=3.25)], P, first_pose=pose)
    bearing_xy = (seed_xy[0] - 0.15 / root2, seed_xy[1] + 0.15 / root2)
    bearing = merge_lugs(seed, [MapLug(*bearing_xy, distance_m=math.hypot(*bearing_xy))],
                         P, first_pose=pose)

    assert len(radial) == 1 and radial[0].count == 2
    assert len(bearing) == 2


def test_merge_lugs_covariance_floor_prevents_overconfident_split():
    repeated = [MapLug(1.0, 0.0, distance_m=1.0) for _ in range(20)]
    ledger = merge_lugs([], repeated, P, first_pose=Pose(0, 0, 0))
    near = merge_lugs(ledger, [MapLug(1.0, 0.04, distance_m=1.0)], P,
                      first_pose=Pose(0, 0, 0))
    no_floor = merge_lugs(ledger, [MapLug(1.0, 0.04, distance_m=1.0)],
                          Params(lug_cov_floor_m=0.0), first_pose=Pose(0, 0, 0))
    assert len(near) == 1 and near[0].count == 21
    assert len(no_floor) == 2
    ledger_info = tuple(20.0 * v for v in _direct_observation_information((1.0, 0.0), (0, 0), 1.0))
    ledger_cov = _direct_inverse(ledger_info)
    obs_cov = _direct_inverse(_direct_observation_information((1.0, 0.04), (0, 0), 1.0))
    with_floor = ledger_cov[2] + obs_cov[2] + P.lug_cov_floor_m ** 2
    without_floor = ledger_cov[2] + obs_cov[2]
    assert 0.04 ** 2 / with_floor < P.lug_merge_chi2
    assert 0.04 ** 2 / without_floor > P.lug_merge_chi2


def test_merge_lugs_legacy_isotropic_ledger_is_upgraded():
    old_weight = 100.0
    old_x, old_y = 1.0, 0.0
    observation = (1.02, 0.0)
    distance = math.hypot(*observation)
    sigma_r = P.lug_sigma0_m + P.lug_sigma_k * distance ** 2
    sigma_b = P.lug_sigma_bearing0_m + P.lug_sigma_bearing_k * distance
    radial_info, bearing_info = 1.0 / sigma_r ** 2, 1.0 / sigma_b ** 2
    ux, uy = observation[0] / distance, observation[1] / distance
    obs_xx = radial_info * ux ** 2 + bearing_info * uy ** 2
    obs_xy = (radial_info - bearing_info) * ux * uy
    obs_yy = radial_info * uy ** 2 + bearing_info * ux ** 2

    # 旧台帳は I=diag(W/2,W/2)、b=I*p として観測の I・b を加える。
    old_diag = old_weight / 2.0
    total_xx, total_xy, total_yy = old_diag + obs_xx, obs_xy, old_diag + obs_yy
    rhs_x = old_diag * old_x + obs_xx * observation[0] + obs_xy * observation[1]
    rhs_y = old_diag * old_y + obs_xy * observation[0] + obs_yy * observation[1]
    determinant = total_xx * total_yy - total_xy ** 2
    expected_x = (total_yy * rhs_x - total_xy * rhs_y) / determinant
    expected_y = (total_xx * rhs_y - total_xy * rhs_x) / determinant
    expected_trace = total_xx + total_yy

    legacy = LedgerLug(old_x, old_y, None, old_weight, 1, Pose(0, 0, 0))
    merged = merge_lugs([legacy], [MapLug(*observation, distance_m=distance)], P, Pose(0, 0, 0))
    assert len(merged) == 1
    assert abs(merged[0].x - expected_x) < 1e-6
    assert abs(merged[0].y - expected_y) < 1e-6
    assert abs(merged[0].info_xx + merged[0].info_yy - expected_trace) < 1e-6
    assert abs(merged[0].weight_sum - expected_trace) < 1e-6


def test_merge_lugs_seam_yaw_filter_precedes_mahalanobis_match():
    pose = Pose(0, 0, 0)
    seam = [MapLug(2.0, 0.0, distance_m=2.0, ring_yaw_rad=_deg(0), ring_yaw_std_deg=8),
            MapLug(2.0, 0.05, distance_m=2.0, ring_yaw_rad=_deg(40), ring_yaw_std_deg=8)]
    ledger = merge_lugs([], seam, P, pose)
    assert len(ledger) == 2
    cov_l = _direct_inverse(_direct_observation_information((2.0, 0.0), (0, 0), 2.0))
    cov_o = _direct_inverse(_direct_observation_information((2.0, 0.05), (0, 0), 2.0))
    s = (cov_l[0] + cov_o[0] + P.lug_cov_floor_m ** 2, cov_l[1] + cov_o[1],
         cov_l[2] + cov_o[2] + P.lug_cov_floor_m ** 2)
    q = _direct_inverse(s)
    assert q[2] * 0.05 ** 2 < P.lug_merge_chi2  # 距離判定だけならまとめる範囲


def test_merge_lugs_missing_or_coincident_first_pose_uses_isotropic_fallback():
    same = MapLug(1.0, 2.0, distance_m=1.0)
    for pose in (None, Pose(1.0005, 2.0, 0.0)):
        ledger = merge_lugs([], [same], P, first_pose=pose)
        ledger = merge_lugs(ledger, [same], P, first_pose=pose)
        assert len(ledger) == 1 and ledger[0].count == 2
        assert abs(ledger[0].info_xy) < 1e-9
        assert abs(ledger[0].info_xx - ledger[0].info_yy) < 1e-9


def test_merge_lugs_same_lug_from_two_poses_is_one():
    ledger = merge_lugs([], [MapLug(0.8, 0.4, distance_m=1.0)], P, first_pose=Pose(0, 0, 0))
    ledger = merge_lugs(ledger, [MapLug(0.81, 0.39, distance_m=1.7)], P)
    assert len(ledger) == 1
    ledger = merge_lugs(ledger, [MapLug(0.8, -0.4, distance_m=1.0)], P)
    assert len(ledger) == 2


def test_estimate_single_panel_depth_measured():
    panels = estimate_panels(FRONT_LUGS + BACK_LUGS, make_grid(PANEL_OCC), [], P)
    assert len(panels) == 1
    pn = panels[0]
    assert pn.depth_measured
    assert pn.lugs == 4
    assert abs(pn.x - 1.0) < 0.05 and abs(pn.y - 0.0) < 0.05
    assert abs(pn.front_yaw - math.pi) < 1e-6 or abs(abs(pn.front_yaw) - math.pi) < 1e-6
    assert abs(2 * pn.front_half_m - 1.07) < 0.05   # 線の距離 0.8 + 2 × lug_front_inset_m 0.135


def test_estimate_front_only_depth_unknown():
    panels = estimate_panels(FRONT_LUGS, make_grid(PANEL_OCC), [], P)
    assert len(panels) == 1
    assert not panels[0].depth_measured
    assert panels[0].lugs == 2
    assert abs(panels[0].front_length_m - 0.85) < 0.05   # 対の間隔 0.8 + 2 × lug_side_inset_m 0.025


def test_estimate_adjacent_panels_not_mixed_up():
    # 隙間なく並ぶ同じ幅の盤 2 つ。金具の対の分け方で取り違えない。
    lugs = []
    for yc in (0.0, 1.0):
        for dy in (-0.4, 0.4):
            lugs.append(lug(0.8, yc + dy, Pose(0, yc, 0)))
    panels = estimate_panels(lugs, make_grid([(0.7, -0.55, 1.3, 1.55)]), [], P)
    assert len(panels) == 2
    centers = sorted(p.y for p in panels)
    assert abs(centers[0] - 0.0) < 0.05 and abs(centers[1] - 1.0) < 0.05
    for pn in panels:
        assert abs(pn.front_length_m - 0.85) < 0.05


def _pairs_at(*xs):
    """線に沿った座標 xs の金具の線の対（期待値は手で決める。配置は x 方向）。"""
    line = core._LugLine([lug(x, 0.0, Pose(0, 0, 0)) for x in xs], 0.0)
    return sorted((round(a.x, 6), round(b.x, 6)) for a, b in core._pairs_on_line(line, P))


def test_pairs_three_adjacent_panels():
    # 隣り合う 3 面: 隙間 0.14 は lug_between_max_m 以下
    assert _pairs_at(0, 0.56, 0.7, 1.26, 1.4, 1.96) == [(0.0, 0.56), (0.7, 1.26), (1.4, 1.96)]


def test_pairs_middle_panel_unseen():
    # 間の 1 面が見えない: 隙間 0.84 は離れているので通す（隣の盤が無ければ問わない）
    assert _pairs_at(0, 0.56, 1.4, 1.96) == [(0.0, 0.56), (1.4, 1.96)]


def test_pairs_two_distant_panels():
    # 離れた 2 面: 隙間 1.94 も通す
    assert _pairs_at(0, 0.56, 2.5, 3.06) == [(0.0, 0.56), (2.5, 3.06)]


def test_pairs_missing_lug_does_not_mix_panels():
    # 1 個欠け（1.26 が欠け）: (0.7, 1.4) と (1.4, 1.96) のどちらとも取れるので
    # 2 面を混ぜた対 (0.7, 1.4) を出さず、(0, 0.56) だけ残る
    pairs = _pairs_at(0, 0.56, 0.7, 1.4, 1.96)
    assert pairs == [(0.0, 0.56)]
    assert (0.7, 1.4) not in pairs


def test_estimate_missing_lug_ambiguous_no_panel():
    # 金具が 1 個欠けて左右どちらとも対になれる区間は盤を出さない。
    lugs = [lug(0.8, -0.4, Pose(0, 0, 0)), lug(0.8, 0.4, Pose(0, 0, 0)),
            lug(0.8, 1.2, Pose(0, 1.2, 0))]
    panels = estimate_panels(lugs, make_grid([(0.7, -0.55, 1.3, 1.35)]), [], P)
    assert panels == []


def test_estimate_two_back_candidates_not_bound():
    # 奥の対の候補が 2 つあれば結ばない。
    lugs = list(FRONT_LUGS)
    for x in (1.4, 1.55):   # 奥に 2 本の線（どちらも奥行きの範囲）
        for dy in (-0.4, 0.4):
            lugs.append(lug(x, dy, Pose(3, dy, math.pi)))
    panels = estimate_panels(lugs, make_grid([(0.5, -0.55, 1.75, 0.55)]), [], P)
    front = [p for p in panels if abs(abs(p.front_yaw) - math.pi) < 0.1]
    assert len(front) == 1
    assert not front[0].depth_measured
    assert front[0].lugs == 2


def test_estimate_along_offset_back_pair_not_bound():
    # 列に沿った中心の差が lug_match_along_m を超える奥の対とは結ばない。
    back = [lug(1.4, 0.05, Pose(3, 0, math.pi)), lug(1.4, 0.85, Pose(3, 0.8, math.pi))]
    panels = estimate_panels(FRONT_LUGS + back, make_grid([(0.5, -0.55, 1.55, 1.0)]), [], P)
    front = [p for p in panels if abs(abs(p.front_yaw) - math.pi) < 0.1]
    assert len(front) == 1
    assert not front[0].depth_measured


def test_estimate_l_shape_three_lugs_bound():
    # 奥が 1 個だけ（L 字の 3 個）でも結ぶ。
    lugs = list(FRONT_LUGS) + [lug(1.4, 0.4, Pose(3, 0.4, math.pi))]
    panels = estimate_panels(lugs, make_grid([(0.5, -0.55, 1.55, 0.55)]), [], P)
    assert len(panels) == 1
    pn = panels[0]
    assert pn.depth_measured
    assert pn.lugs == 3
    assert abs(2 * pn.front_half_m - (0.8 + 0.27)) < 0.05   # 線の距離 0.8 + 2 × lug_front_inset_m 0.135


def test_estimate_l_shape_center_is_front_pair_mid():
    # WP-AUTO-21。手前の対の間隔 0.56 m（幅 0.56 + 2 × lug_side_inset_m 0.025 = 0.61 m）。奥の線の金具が
    # 1 個だけ手前の対の片方とそろう場面で、中心の列に沿った位置（ここでは y）は
    # 手前の対の中点（y=0）のままにする。奥の 1 個から中心を取ると y が ±0.14 ずれる。
    # 奥行きは線の距離 0.8 + 2 × lug_front_inset_m 0.135 = 1.07 m。左右どちらの 1 個でも同じ。
    for single_y in (-0.28, 0.28):
        lugs = [lug(0.6, -0.28, Pose(0, 0, 0)), lug(0.6, 0.28, Pose(0, 0, 0)),
                lug(1.4, single_y, Pose(3, single_y, math.pi))]
        panels = estimate_panels(lugs, make_grid([(0.5, -0.42, 1.5, 0.42)]), [], P)
        assert len(panels) == 1, panels
        pn = panels[0]
        assert pn.depth_measured
        assert pn.lugs == 3
        assert abs(pn.y - 0.0) < 0.01, pn          # 列に沿った中心 = 手前の対の中点
        assert abs(pn.x - 1.0) < 0.01, pn          # 0.6 - 0.135 + 1.07 / 2
        assert abs(2 * pn.front_half_m - 1.07) < 0.01, pn
        assert abs(pn.front_length_m - 0.61) < 0.01, pn


def test_estimate_outward_faces_seen_side():
    # 見た側が外向きになる（正面と背面を逆にしない）。
    panels = estimate_panels(FRONT_LUGS, make_grid(PANEL_OCC), [], P)
    assert len(panels) == 1
    # 正面の向きは機体の側（-x）へ向く
    assert math.cos(panels[0].front_yaw) < -0.9


def test_estimate_non_panel_inside_free_discarded():
    # 対の内側の地図が空きなら盤でない物として捨てる。
    grid = make_grid([], unknown=False)   # 全部空き
    panels = estimate_panels(FRONT_LUGS, grid, [], P)
    assert panels == []


def test_estimate_inside_unknown_not_discarded():
    # 分からないマスなら捨てない（地図ができる前の盤を消さない）。
    # 盤の面（x=0.5〜0.6 の帯）は塞がっている（段 1 の面の支えに要る）。内側は分からない。
    grid = make_grid_custom(background=-1, occupied=[(0.5, -0.55, 0.7, 0.55)])
    panels = estimate_panels(FRONT_LUGS, grid, [], P)
    assert len(panels) == 1


def test_estimate_id_carried_over():
    prev = [Panel("P007", 1.0, 0.0, math.pi, 0.5, 1.0)]
    panels = estimate_panels(FRONT_LUGS + BACK_LUGS, make_grid(PANEL_OCC), prev, P)
    assert len(panels) == 1
    assert panels[0].panel_id == "P007"


# WP-AUTO-26 の場面（架空の値。期待値は場面の値から手で書く）
# 背中合わせの盤: 中心 (1,0)・幅 1.0・奥行き 1.0。手前の線 x=0.6・奥の線 x=1.4。
# 見えた回数（LedgerLug.count）が多い線を正面にする。手前の回数が多い台帳では
# 正面の向きは π（-x 側）、奥の回数が多い台帳では 0（+x 側）になる。
def _flip_lugs(front_count, back_count):
    front = [LedgerLug(0.6, -0.4, None, 1.0, front_count, Pose(0, 0, 0)),
             LedgerLug(0.6, 0.4, None, 1.0, front_count, Pose(0, 0, 0))]
    back = [LedgerLug(1.4, -0.4, None, 1.0, back_count, Pose(3, 0, math.pi)),
            LedgerLug(1.4, 0.4, None, 1.0, back_count, Pose(3, 0, math.pi))]
    return front + back


def test_estimate_flip_inherits_id_and_front_yaw():
    # 手前の回数が多い台帳で推定して ID を付け、次に奥の回数を手前より多くした
    # 台帳で前の盤を渡して推定し直す。同じ ID・同じ正面の向き・同じ中心になる。
    # 前の盤: 中心 (1,0)・正面の向き π・front_half_m 0.5（奥行き 1.0）・幅 1.0。
    prev = [Panel("P007", 1.0, 0.0, math.pi, 0.5, 1.0, True, 4, 2.35)]
    panels = estimate_panels(_flip_lugs(1, 5), make_grid(PANEL_OCC), prev, P)
    assert len(panels) == 1
    pn = panels[0]
    assert pn.panel_id == "P007"
    assert abs(pn.x - 1.0) < 0.01 and abs(pn.y - 0.0) < 0.01
    assert abs(pn.front_yaw - math.pi) < 1e-6     # π 回して前の正面の向きで出す
    assert abs(2 * pn.front_half_m - 1.07) < 0.01
    assert abs(pn.front_length_m - 0.85) < 0.01
    assert pn.depth_measured and pn.lugs == 4


def test_estimate_flip_without_prev_uses_majority_line():
    # 前の盤が無いときは今までどおり見えた回数の多い線を正面にする。
    front = estimate_panels(_flip_lugs(5, 1), make_grid(PANEL_OCC), [], P)
    assert len(front) == 1
    assert abs(front[0].front_yaw - math.pi) < 1e-6
    assert abs(front[0].x - 1.0) < 0.01 and abs(front[0].y - 0.0) < 0.01
    back = estimate_panels(_flip_lugs(1, 5), make_grid(PANEL_OCC), [], P)
    assert len(back) == 1
    assert abs(back[0].front_yaw) < 1e-6           # 回数を入れ替えると向きが π 違う
    assert abs(back[0].x - 1.0) < 0.01 and abs(back[0].y - 0.0) < 0.01


def test_estimate_one_prev_id_only_to_nearest_panel():
    # 差し戻し（WP-AUTO-26）（架空の値。期待値は場面の値から手で書く）
    # 前の盤の正面の辺の中点 (0.5, 0) に対して、正面の辺で合う盤と背面の辺で
    # 合う盤の 2 面が出る。2 面とも重なりで落ちない（列に沿った中心の差 0.28 m
    # は幅 0.5 m の半分 0.25 m を超える）。前の盤の ID は距離が最も近い 1 面
    # （背面の辺で一致する盤。距離 0）にだけ付き、ほかの盤は空になる。
    # 盤 A: 西の線だけ（金具 x=0.6・y=0.28±0.15）。正面の辺の中点 (0.5, 0.28)。
    # 盤 B: 東の線だけ（金具 x=1.4・y=0±0.15）。背面の辺の中点 (0.5, 0)。
    # いずれも奥行きは地図の見当（1.0 m ほど。front_half_m は 0.475〜0.5 になる）。
    lugs = [LedgerLug(0.6, 0.13, None, 1.0, 5, Pose(-3, 0.28, 0)),
            LedgerLug(0.6, 0.43, None, 1.0, 5, Pose(-3, 0.28, 0)),
            LedgerLug(1.4, -0.15, None, 1.0, 5, Pose(3, 0, math.pi)),
            LedgerLug(1.4, 0.15, None, 1.0, 5, Pose(3, 0, math.pi))]
    grid = make_grid([(0.5, -0.25, 1.5, 0.55)])
    without_prev = estimate_panels(lugs, grid, [], P)
    assert len(without_prev) == 2
    # 前の盤: 中心 (1,0)・正面の向き π・front_half_m 0.5 なので正面の辺の中点は (0.5, 0)
    prev = [Panel("P007", 1.0, 0.0, math.pi, 0.5, 0.5, True, 2, 2.35)]
    panels = estimate_panels(lugs, grid, prev, P)
    assert len(panels) == 2
    assert sum(1 for pn in panels if pn.panel_id == "P007") == 1
    nearest = [pn for pn in panels if pn.panel_id == "P007"][0]
    assert abs(nearest.x - 1.0) < 0.05 and abs(nearest.y - 0.0) < 0.01
    # 背面の辺で合ったので前の盤の正面の向き（π）で出す
    assert abs(nearest.front_yaw - math.pi) < 1e-6
    other = [pn for pn in panels if pn.panel_id != "P007"][0]
    assert other.panel_id == ""
    assert abs(other.y - 0.28) < 0.01
    assert abs(other.front_yaw - math.pi) < 1e-6


def test_estimate_front_match_does_not_rotate():
    # 正面の辺の中点で合う場合は今までどおり（向きを回さない）。
    prev = [Panel("P007", 1.0, 0.0, math.pi, 0.5, 1.0, True, 4, 2.35)]
    panels = estimate_panels(_flip_lugs(5, 1), make_grid(PANEL_OCC), prev, P)
    assert len(panels) == 1
    pn = panels[0]
    assert pn.panel_id == "P007"
    assert abs(pn.front_yaw - math.pi) < 1e-6
    assert abs(pn.x - 1.0) < 0.01 and abs(pn.y - 0.0) < 0.01


def test_estimate_height_from_lug_ring():
    lugs = [lug(0.8, -0.4, Pose(0, 0, 0), height=2.39), lug(0.8, 0.4, Pose(0, 0, 0), height=2.39)]
    panels = estimate_panels(lugs, make_grid(PANEL_OCC), [], P)
    assert abs(panels[0].top_height_m - 2.35) < 1e-9


def test_estimate_height_default_without_ring_height():
    panels = estimate_panels(FRONT_LUGS, make_grid(PANEL_OCC), [], P)
    assert panels[0].top_height_m == P.top_height_default_m


def test_estimate_height_default_with_custom_top_height_default_m():
    # top_height_default_m を変えると、リング高さがないときの既定の高さが変わる
    p2 = dataclasses.replace(P, top_height_default_m=2.2)
    panels = estimate_panels(FRONT_LUGS, make_grid(PANEL_OCC), [], p2)
    assert panels[0].top_height_m == 2.2


def test_top_height_default_m_validation():
    # 有限・0 より大きい・2.9 以下でなければ ValueError
    with pytest.raises(ValueError, match="top_height_default_m"):
        Params(top_height_default_m=0.0)
    with pytest.raises(ValueError, match="top_height_default_m"):
        Params(top_height_default_m=float("nan"))
    with pytest.raises(ValueError, match="top_height_default_m"):
        Params(top_height_default_m=3.0)
    # 2.9 は通り、2.35 は通り
    assert Params(top_height_default_m=2.9).top_height_default_m == 2.9
    assert Params().top_height_default_m == 2.35


def test_top_height_default_m_matches_params_yaml():
    # params.yaml と Params の既定値が一致する
    import os
    here = os.path.dirname(__file__)
    yml = os.path.join(here, "..", "..", "fk_bringup", "config", "params.yaml")
    with open(yml, encoding="utf-8") as f:
        text = f.read()
    assert "    top_height_default_m: 2.35\n" in text
    assert Params().top_height_default_m == 2.35


# ---------------------------------------------------------------------------
# WP-AUTO-14 の場面 A〜D（架空の値。期待値は場面の値から手で書く）
# 列は y 方向。盤の幅 0.7 m（金具の間隔 0.5 m）。手前の線 x=0.8・奥の線 x=1.6。
# 機体は x=0 側。手前の金具の first_pose は (0, y)、奥の金具は (3, y)。
# ---------------------------------------------------------------------------

def _row_lugs(xs, ys, pose_x):
    return [lug(x, y, Pose(pose_x, y, 0)) for x in xs for y in ys]


ROW_Y = (-0.25, 0.25, 0.45, 0.95, 1.15, 1.65, 1.85, 2.35)
ROW_OCC = [(0.7, -0.4, 1.3, 2.5)]


def test_scene_a_false_lug_does_not_steal_row_lug():
    # 場面 A: 手前の線に 4 面分の金具＋線から 0.4 m 外れた偽の金具 1 個（(1.2, 0.25)）。
    # 偽の金具は (0.8, 0.25) と 2 個の線を作るが、4 面とも出る。
    # 偽の金具を台帳の先頭に置く（最初に見つかった線に取られる形）
    false_lug = LedgerLug(1.2, 0.25, None, 5.0, 5, Pose(0, 0.25, 0))
    lugs = [false_lug] + _row_lugs([0.8], ROW_Y, 0)
    # 偽の線に組む金具を見えた回数を多くして、回数で先に取れることも確かめる
    lugs[1] = LedgerLug(0.8, -0.25, None, 5.0, 5, Pose(0, -0.25, 0))
    panels = estimate_panels(lugs, make_grid(ROW_OCC), [], P)
    assert len(panels) == 4
    assert sorted(round(p.y, 6) for p in panels) == [0.0, 0.7, 1.4, 2.1]
    for pn in panels:
        assert abs(pn.front_length_m - 0.55) < 0.05
        assert math.cos(pn.front_yaw) < -0.9


def test_scene_b_mixed_pair_not_made():
    # 場面 B: 幅 0.7 m の 4 面。手前は 2 面目の右 (0.95) と 3 面目の左 (1.15) が欠け、
    # 奥の線は 8 個とも見えている。混ぜた幅の盤は出ない。1・4 面目は出て奥と結ぶ。
    front_y = (-0.25, 0.25, 0.45, 1.65, 1.85, 2.35)
    lugs = _row_lugs([0.8], front_y, 0) + _row_lugs([1.6], ROW_Y, 3)
    # 奥の線の先（x>1.6）も塞がっている地図（背中合わせの列の奥）
    panels = estimate_panels(lugs, make_grid([(0.7, -0.4, 2.0, 2.5)]), [], P)
    # 混ぜた対 (0.45, 1.65) の幅 1.25 m ほど・中心 y=1.05 の盤は無い
    assert all(pn.front_length_m < 0.9 for pn in panels)
    assert all(abs(pn.y - 1.05) > 0.05 or pn.front_length_m < 0.9 for pn in panels)
    bound = [pn for pn in panels if pn.depth_measured]
    assert sorted(round(pn.y, 6) for pn in bound) == [0.0, 2.1]
    for pn in bound:
        assert pn.depth_measured
        assert pn.lugs == 4
        assert abs(2 * pn.front_half_m - 1.07) < 0.05   # 線の距離 0.8 + 2 × lug_front_inset_m 0.135


def test_scene_c_back_line_outward_opposite_robot():
    # 場面 C: 奥の金具も機体側 (x=0) から見えている。奥の線の先（x>1.6）も地図で
    # 塞がっている（見た側も向こう側も空きでない）。背中合わせで外向きは逆になり、
    # 手前と奥の対が結ばれて奥行きが線の距離＋2×inset になる。
    lugs = _row_lugs([0.8], (-0.4, 0.4), 0) + _row_lugs([1.6], (-0.4, 0.4), 0)
    panels = estimate_panels(lugs, make_grid([(0.7, -0.55, 2.0, 0.55)]), [], P)
    assert len(panels) == 1
    pn = panels[0]
    assert pn.depth_measured
    assert pn.lugs == 4
    assert math.cos(pn.front_yaw) < -0.9
    assert abs(2 * pn.front_half_m - 1.07) < 0.05


def test_scene_d_single_line_outward_is_seen_side():
    # 場面 D: 平行な線が 1 本だけなら、外向きは見た側のまま。
    panels = estimate_panels(FRONT_LUGS, make_grid(PANEL_OCC), [], P)
    assert len(panels) == 1
    assert math.cos(panels[0].front_yaw) < -0.9
    assert not panels[0].depth_measured


# WP-AUTO-15 の場面 E〜H。地図は背景が分からない（-1）で、空きの矩形だけ 0。
def make_grid_custom(background=-1, free=(), occupied=()):
    w = h = 80
    res = 0.1
    ox, oy = -2.0, -2.0
    data = [background] * (w * h)
    for (x0, y0, x1, y1) in free:
        for row in range(h):
            for col in range(w):
                cx, cy = ox + (col + 0.5) * res, oy + (row + 0.5) * res
                if x0 <= cx <= x1 and y0 <= cy <= y1:
                    data[row * w + col] = 0
    for (x0, y0, x1, y1) in occupied:
        for row in range(h):
            for col in range(w):
                cx, cy = ox + (col + 0.5) * res, oy + (row + 0.5) * res
                if x0 <= cx <= x1 and y0 <= cy <= y1:
                    data[row * w + col] = 100
    return Grid(res, ox, oy, w, h, data)


# 場面 E・F の地図: 列の線（x=0.8）より機体側（通路）が空き、向こう（盤の中）は分からない。
# 盤の面（x=0.7〜0.8 の帯）は塞がっている（段 1 の面の支えに要る。WP-AUTO-20 で足した）。
CORRIDOR_GRID = make_grid_custom(background=-1, free=[(-2.0, -2.0, 0.8, 6.0)],
                                  occupied=[(0.7, -0.55, 1.3, 2.5)])


def test_scene_e_corridor_false_line_not_back_to_back():
    # 場面 E: 隙間なく並ぶ 4 面の手前の線（x=0.8）と、その線から機体側へ 0.6 m の
    # 所（x=0.2）に偽の金具 3 個が列に沿って並ぶ。線の間の地図は通路で空き。
    # 4 面とも外向きが機体側のまま、正しい列に沿った中心で出る。
    false_lugs = [lug(0.2, y, Pose(0, y, 0)) for y in (-0.25, 0.25, 0.45)]
    lugs = _row_lugs([0.8], ROW_Y, 0) + false_lugs
    panels = estimate_panels(lugs, CORRIDOR_GRID, [], P)
    assert len(panels) == 4
    assert sorted(round(p.y, 6) for p in panels) == [0.0, 0.7, 1.4, 2.1]
    for pn in panels:
        assert math.cos(pn.front_yaw) < -0.9
        assert abs(pn.front_length_m - 0.55) < 0.05
        assert not pn.depth_measured
        assert pn.lugs == 2


def test_scene_f_corridor_single_not_l_shape():
    # 場面 F: 手前の対 1 組（x=0.8・y=±0.4）と、その対の片方の金具から機体側へ
    # 0.6 m の所（x=0.2・y=0.4）に偽の金具 1 個。対と 1 個の間の地図は空き。
    # L 字に結ばれず、奥行きが分からない盤として出る。
    lugs = [lug(0.8, -0.4, Pose(0, 0, 0)), lug(0.8, 0.4, Pose(0, 0, 0)),
            lug(0.2, 0.4, Pose(0, 0, 0))]
    panels = estimate_panels(lugs, CORRIDOR_GRID, [], P)
    assert len(panels) == 1
    pn = panels[0]
    assert not pn.depth_measured
    assert pn.lugs == 2
    assert abs(pn.y - 0.0) < 0.05
    assert abs(pn.front_length_m - 0.85) < 0.05
    assert math.cos(pn.front_yaw) < -0.9


def test_scene_g_true_back_to_back_still_bound():
    # 場面 G: 本当の背中合わせ（2 本の線の間の地図が分からない・塞がっている）は
    # 今までどおり結ばれる。場面 C と同じ形（既存の試験 test_scene_c の再掲ではなく、
    # 線の間に空きが無いことは背景を分からないに置いて確かめる）。
    lugs = _row_lugs([0.8], (-0.4, 0.4), 0) + _row_lugs([1.6], (-0.4, 0.4), 0)
    grid = make_grid_custom(background=-1, occupied=[(0.7, -0.55, 2.0, 0.55)],
                            free=[(-2.0, -2.0, 0.6, 6.0)])
    panels = estimate_panels(lugs, grid, [], P)
    assert len(panels) == 1
    pn = panels[0]
    assert pn.depth_measured
    assert pn.lugs == 4
    assert math.cos(pn.front_yaw) < -0.9
    assert abs(2 * pn.front_half_m - 1.07) < 0.05


def test_scene_h_far_pair_across_free_not_bound():
    # 場面 H（段 5 の奥の対を縛る）: 手前の線（x=0.8）と奥の線（x=1.6 ではなく
    # 1.4）の間は、線の中点どうしの中ほどだけ空き（通路）、近くは分からない。
    # 手前の対の内側の確かめ（段 8）は通るが、線の間に空きがあるので結ばない。
    # 盤の面（x=0.7〜0.9 の帯）は塞がっている（段 1 の面の支えに要る）。
    grid = make_grid_custom(background=-1, occupied=[(0.7, -0.55, 0.9, 0.55)],
                            free=[(-2.0, -2.0, 0.6, 2.0), (1.6, -2.0, 6.0, 2.0),
                                  (1.15, -0.55, 1.25, 0.55)])
    lugs = [lug(0.8, -0.4, Pose(0, 0, 0)), lug(0.8, 0.4, Pose(0, 0, 0)),
            lug(1.4, -0.4, Pose(3, 0, math.pi)), lug(1.4, 0.4, Pose(3, 0, math.pi))]
    panels = estimate_panels(lugs, grid, [], P)
    front = [pn for pn in panels if math.cos(pn.front_yaw) < -0.9]
    assert len(front) == 1
    assert not front[0].depth_measured
    assert front[0].lugs == 2
    assert abs(front[0].y - 0.0) < 0.05


def test_between_free_ignores_unknown_and_inset():
    # _between_free は分からないマスを空きにせず、両端の inset の中は見ない。
    # 線分 (0.8,0)-(0.2,0): 全部分からない地図では空き無し。
    assert not core._between_free(make_grid_custom(background=-1), 0.8, 0.0, 0.2, 0.0, P)
    # 空きが端の inset の内側だけ（x=0.85 のマス。端から 0.135 m は見ない）なら空き無し。
    grid = make_grid_custom(background=-1, free=[(0.82, -0.06, 0.88, 0.06)])
    assert not core._between_free(grid, 0.8, 0.0, 0.2, 0.0, P)
    # 空きが区間の真ん中にあるなら空き有り。
    grid = make_grid_custom(background=-1, free=[(0.44, -0.06, 0.56, 0.06)])
    assert core._between_free(grid, 0.8, 0.0, 0.2, 0.0, P)


def test_overlap_adjacent_panels_all_kept():
    # 隣り合う盤が「重なる」とみなされて落ちないこと。幅は対の間隔＋2×lug_side_inset_m。
    # 対 (3.55,4.21)・(4.36,4.91)・(5.06,5.61) → 幅 0.71・0.60・0.60、中心 3.88・4.635・5.335
    ys = (3.55, 4.21, 4.36, 4.91, 5.06, 5.61)
    panels = estimate_panels(_row_lugs([0.8], ys, 0), make_grid([(0.7, 3.4, 1.3, 5.8)]), [], P)
    assert len(panels) == 3
    assert sorted(round(pn.y, 6) for pn in panels) == [3.88, 4.635, 5.335]
    assert sorted(round(pn.front_length_m, 6) for pn in panels) == [0.6, 0.6, 0.71]


def test_overlap_six_panels_front_and_back_lines_all_kept():
    # 幅0.74mの盤が6面隙間なく並ぶ（中心の間隔0.7m）。手前の線の対は1・2・4・6面目、
    # 奥の線の対は3・5面目。6面とも出る（3・5面目は奥の線から奥行き不明として）。
    front_y = (-0.27, 0.27, 0.43, 0.97, 1.83, 2.37, 3.23, 3.77)
    back_y = (1.13, 1.67, 2.53, 3.07)
    lugs = _row_lugs([0.8], front_y, 0) + _row_lugs([1.6], back_y, 3)
    panels = estimate_panels(lugs, make_grid([(0.7, -0.4, 1.7, 3.9)]), [], P)
    assert len(panels) == 6
    assert sorted(round(pn.y, 6) for pn in panels) == [0.0, 0.7, 1.4, 2.1, 2.8, 3.5]
    for pn in panels:
        assert abs(pn.front_length_m - 0.59) < 0.05
        assert not pn.depth_measured


def test_overlap_same_panel_front_and_unbound_back_is_one():
    # 同じ盤の手前の対と結べなかった奥の対（列に沿って同じ位置）は1面にまとまる。
    # 奥の対の間隔（0.5m）が手前（0.8m）と違い lug_match_width_m を超えるので結ばない。
    lugs = [lug(0.6, -0.4, Pose(0, 0, 0)), lug(0.6, 0.4, Pose(0, 0, 0)),
            lug(1.4, -0.25, Pose(3, 0, math.pi)), lug(1.4, 0.25, Pose(3, 0, math.pi))]
    panels = estimate_panels(lugs, make_grid(PANEL_OCC), [], P)
    assert len(panels) == 1


# WP-AUTO-20 の場面（架空の値。期待値は手で書く）
# 隙間なく並ぶ幅 0.7 m の盤 6 面の手前の線（x=0.8・金具は対の間隔 0.5 m・12 個）。
# その線の延長上に、最後の金具（y=3.75）から 3 m・6 m・9 m の所に偽の金具 3 個。
SIX_Y = (-0.25, 0.25, 0.45, 0.95, 1.15, 1.65, 1.85, 2.35, 2.55, 3.05, 3.25, 3.75)
SIX_OCC = [(0.7, -0.4, 1.3, 3.9)]


def test_line_cut_by_gap_keeps_six_panels():
    lugs = _row_lugs([0.8], SIX_Y, 0) + [lug(0.8, y, Pose(0, y, 0)) for y in (6.75, 9.75, 12.75)]
    panels = estimate_panels(lugs, make_grid(SIX_OCC), [], P)
    assert len(panels) == 6
    assert sorted(round(p.y, 6) for p in panels) == [0.0, 0.7, 1.4, 2.1, 2.8, 3.5]
    for pn in panels:
        assert abs(pn.front_length_m - 0.55) < 0.05
        assert math.cos(pn.front_yaw) < -0.9
        assert not pn.depth_measured


def _diag_scene_lugs():
    # 隙間なく並ぶ幅 0.7 m の盤 6 面の手前の線（x=0.8・12 個。列の反対側（東）から見ている）。
    # 列の外の通路に、偽の金具 4 個を 1.2 m おきに、列の線と 30° の角度で、
    # 列の金具 1 個（0.8, 0.25）と一直線になるように置く（偽の線には盤の面が沿わない）。
    row = [lug(0.8, y, Pose(3, y, math.pi)) for y in SIX_Y]
    base = (0.8, 0.25)
    false = []
    for k in (1, 2, 3, 4):
        fx = base[0] - 0.5 * 1.2 * k           # 列の線（y 方向）と 30° の角度
        fy = base[1] + 0.8660254 * 1.2 * k
        false.append(lug(fx, fy, Pose(0, fy, 0)))
    return row + false


def test_face_supported_line_keeps_six_panels_against_diagonal_false_line():
    panels = estimate_panels(_diag_scene_lugs(), make_grid(SIX_OCC), [], P)
    assert len(panels) == 6
    assert sorted(round(p.y, 6) for p in panels) == [0.0, 0.7, 1.4, 2.1, 2.8, 3.5]
    for pn in panels:
        assert abs(pn.front_length_m - 0.55) < 0.05
        assert math.cos(pn.front_yaw) < -0.9
        assert not pn.depth_measured


def test_face_support_off_loses_panels_to_diagonal_false_line():
    # lug_face_support_min を 0 にすると（面の確かめを外すと）、斜めの偽の線が
    # 列の金具を取って、列の線が割れ、出ない面ができる。
    import dataclasses
    panels = estimate_panels(_diag_scene_lugs(), make_grid(SIX_OCC), [],
                             dataclasses.replace(P, lug_face_support_min=0.0))
    assert len(panels) != 6


def test_line_not_cut_when_gap_max_is_large():
    # lug_line_gap_max_m を 20 にすると線を切らない（切ることが効いていることを線で確かめる）。
    # 同じ線の上の偽の金具は対にならない（間隔 3 m > lug_pair_max_m）ので、盤の数だけでは
    # 切る／切らないの差が出ない。切ったあとの線の金具の数で確かめる。
    import dataclasses
    lugs = _row_lugs([0.8], SIX_Y, 0) + [lug(0.8, y, Pose(0, y, 0)) for y in (6.75, 9.75, 12.75)]
    grid = make_grid(SIX_OCC)
    cut = core._lug_lines(lugs, grid, P)
    assert sorted(len(l.members) for l in cut) == [1, 1, 1, 12]
    uncut = core._lug_lines(lugs, grid, dataclasses.replace(P, lug_line_gap_max_m=20.0))
    assert sorted(len(l.members) for l in uncut) == [1, 1, 1, 15] or \
        sorted(len(l.members) for l in uncut) == [15]


# WP-AUTO-22 の場面（架空の値。期待値は手で書く）
# 隙間なく並ぶ幅 0.7 m の盤 6 面の手前の線（x=0.8・対の間隔 0.5 m・12 個）。
# 列の反対側（東）から見ているので外向きは東（x 方向）。外向きの地図が
# 分からないマスだけの金具を除いて割合を数える（§2.9 の段 1）。
SIX_EAST_Y = SIX_Y


def _six_east_lugs():
    return [lug(0.8, y, Pose(3, y, math.pi)) for y in SIX_EAST_Y]


def test_face_unknown_only_line_keeps_six_panels():
    # (1) 外向き（東）の地図が全部分からないマス → 6 面とも出る。
    # 分からないマスを支えなしと同じに数えると割合が 0 になり面の線でなくなる。
    panels = estimate_panels(_six_east_lugs(), make_grid_custom(background=-1), [], P)
    assert len(panels) == 6
    assert sorted(round(p.y, 6) for p in panels) == [0.0, 0.7, 1.4, 2.1, 2.8, 3.5]
    for pn in panels:
        assert abs(pn.front_length_m - 0.55) < 0.05
        assert math.cos(pn.front_yaw) > 0.9    # 見た側（東）が外向き
        assert not pn.depth_measured


def test_face_two_supported_rest_unknown_keeps_six_panels():
    # (2) 外向きのうち 2 個だけに盤の面（塞がったマス）、残りは分からないマス → 6 面とも出る。
    # 割合は 2 / (2 + 0) = 1.0。分からないマスを支えなしと同じに数えると 2 / 12 で落ちる。
    grid = make_grid_custom(
        background=-1,
        occupied=[(0.85, -0.35, 1.05, -0.15), (0.85, 0.15, 1.05, 0.35)])
    panels = estimate_panels(_six_east_lugs(), grid, [], P)
    assert len(panels) == 6
    assert sorted(round(p.y, 6) for p in panels) == [0.0, 0.7, 1.4, 2.1, 2.8, 3.5]
    for pn in panels:
        assert abs(pn.front_length_m - 0.55) < 0.05
        assert math.cos(pn.front_yaw) > 0.9    # 見た側（東）が外向き
        assert not pn.depth_measured


def test_face_ratio_ignores_unknown_lugs_directly():
    # 割合の手計算: 金具 4 個中、塞がり 1 個・空き 1 個・分からない 2 個 → 1 / (1 + 1) = 0.5。
    # 線の方向は y 方向、外向きは東（x 方向）。金具は x=0.8 に並ぶ。
    lugs = [lug(0.8, y, Pose(3, y, math.pi)) for y in (-0.25, 0.25, 0.45, 0.95)]
    grid = make_grid_custom(
        background=-1,
        free=[(0.85, 0.15, 1.05, 0.35)],
        occupied=[(0.85, -0.35, 1.05, -0.15)])
    ratio = core._face_support_ratio(lugs, 0.0, grid, P)
    assert abs(ratio - 0.5) < 1e-9
    assert core._face_support_ratio(lugs, 0.0, make_grid_custom(background=-1), P) == 1.0


# WP-AUTO-31 の場面（架空の値。期待値は場面の値から手で書く）
# 隙間なく並ぶ幅 0.7 m の盤 6 面。手前の線 x=0.8・奥の線 x=1.6（線の距離 0.8 m）。
# 地図は盤の列（x=0.7〜1.7）が塞がり、両側の通路は空き（make_grid の既定）。
# 奥の線の金具は大半を手前の通路（x=0 側）から見ており、端の何個かだけ奥の
# 通路（x=3 側）から見ている。奥の線から 0.05 m 外れた偽の金具 1 個は、端の
# 盤の 2 個の間（y=-0.1）に置き、奥の通路から見ている。偽の金具と端のほうの
# 奥の金具で少し斜めの線（4 個）を作り、見た側（奥の通路）に空きがあるので
# 20 個の奥の線より先に選ばれる。
SUPER_Y = (-0.25, 0.25, 0.45, 0.95, 1.15, 1.65, 1.85, 2.35, 2.55, 3.05, 3.25, 3.75)
SUPER_OCC = [(0.7, -0.4, 1.7, 3.9)]


def _super_lugs(back_seen_first=2):
    lugs = [lug(0.8, y, Pose(0, y, 0)) for y in SUPER_Y]
    lugs += [lug(1.6, y, Pose(3 if i < back_seen_first else 0, y, 0))
             for i, y in enumerate(SUPER_Y)]
    return lugs


def test_superset_replaces_diagonal_short_line():
    # (a) 斜めの短い線: 偽の金具（奥の線から 0.05 m 外・端の盤の 2 個の間）を足す。
    # 直す前の実装では斜めの線（偽の金具＋端のほうの奥の金具 3 個）が奥の線の
    # 金具を取って端の盤の奥行きが測れなくなる（この試験は直す前は落ちる）。
    # 直したあとは奥の線（12 個）が 1 本になり、列の盤がすべて奥行きが測れる。
    # 偽の金具は許容差の境界に置き、奥の線の帯には入らない（斜めの線には入る）。
    lugs = _super_lugs(3) + [lug(1.650001, -0.1, Pose(3, -0.1, 0))]
    grid = make_grid(SUPER_OCC)
    lines = core._lug_lines(lugs, grid, P)
    assert sorted(len(l.members) for l in lines) == [1, 12, 12]
    panels = estimate_panels(lugs, grid, [], P)
    assert len(panels) == 6
    assert sorted(round(p.y, 6) for p in panels) == [0.0, 0.7, 1.4, 2.1, 2.8, 3.5]
    for pn in panels:
        assert pn.depth_measured


def test_superset_does_not_replace_when_two_lugs_differ():
    # (b) 2 個以上違う線は取り替えない: 奥の線から 0.045 m 外れた偽の金具 1 個では
    # なく、奥の通路から見た偽の金具 2 個（(1.54, 0.65)・(1.50, 1.15)）を、
    # 端の奥の金具（(1.6, 0.25)・(1.6, 0.45)）と一直線に置く。斜めの線（4 個）が
    # 先に選ばれる。1 個しか違わない 5 個の線（端の盤のもう 1 個の金具を含むもの）に
    # 取り替わるが、より多い奥の線（12 個）はこの線の金具のうち偽の金具 2 個を
    # 含まないので、取り替えない。2 面目の奥行きは測れないまま。
    lugs = _super_lugs(3) + [lug(1.54, 0.65, Pose(3, 0.65, 0)),
                             lug(1.50, 1.15, Pose(3, 1.15, 0))]
    grid = make_grid(SUPER_OCC)
    lines = core._lug_lines(lugs, grid, P)
    assert sorted(len(l.members) for l in lines) == [5, 9, 12]
    panels = estimate_panels(lugs, grid, [], P)
    assert len(panels) == 6
    by_y = {round(p.y, 6): p for p in panels}
    assert by_y[0.0].depth_measured and not by_y[0.7].depth_measured
    assert all(by_y[y].depth_measured for y in (1.4, 2.1, 2.8, 3.5))


def test_superset_does_not_replace_with_ineligible_line():
    # (c) 使えない多い線は取らない: (a) と同じ金具の並びだが、地図は盤の列のうち
    # 手前の面の帯（x=0.65〜1.15）と奥の面の帯（x=1.65〜1.75）だけが塞がり、奥の
    # 線の西（盤の中の通路に当たる所）は空き。そのため奥の線（11 個）は面の線でも
    # 盤越しの奥の線でもなく使えない（_eligible が偽）。使える 5 個の線（奥の線の
    # 帯のうち東へずれた金具を含むもの）が先に選ばれ、より多い奥の線は使えな
    # いので取り替えない。
    lugs = _super_lugs(3) + [lug(1.650001, -0.1, Pose(3, -0.1, 0))]
    # 奥の線の 1 個（y=1.15）を東へ 0.06 m ずらす: 斜めの線の帯にその金具を入れない
    # （斜めの線が 4 個のままになる）。奥の線（11 個）はこの金具を含まない。
    lugs = [lug(1.66, l.y, l.first_pose) if (round(l.x, 6) == 1.6 and round(l.y, 6) == 1.15) else l
            for l in lugs]
    grid = make_grid([(0.65, -0.4, 1.15, 3.9), (1.65, -0.4, 1.75, 3.9)])
    lines = core._lug_lines(lugs, grid, P)
    assert sorted(len(l.members) for l in lines) == [1] * 7 + [6, 12]
    panels = estimate_panels(lugs, grid, [], P)
    assert len(panels) == 6
    assert all(not pn.depth_measured for pn in panels)


# WP-AUTO-32 の場面（架空の値。期待値は場面の値から手で書く）
# 盤の天面の中ほどに 1 回だけ見えた偽の金具 1 個が、10 回ほど見えた手前と奥の
# 4 個と並んで L 字の奥の 1 個の候補になり、奥の対との結びを止める。
# 盤: 中心 (1.5,0)・幅 1.0・奥行き 2.0。手前の線 x=0.6・奥の線 x=2.4（線の距離 1.8 m）。
# 手前の金具は (0.6,±0.4) を西の通路から、奥の金具は (2.4,±0.4) を東の通路から見ている。
# 偽の金具は手前の対の片方（y=0.4）と列に沿って並ぶ（y=0.4）。
WP32_OCC = [(0.5, -0.55, 2.55, 0.55)]


def _wp32_lugs(spur_x, spur_count, count=10):
    return [LedgerLug(0.6, -0.4, None, 1.0, count, Pose(0, -0.4, 0)),
            LedgerLug(0.6, 0.4, None, 1.0, count, Pose(0, 0.4, 0)),
            LedgerLug(2.4, -0.4, None, 1.0, count, Pose(3, -0.4, math.pi)),
            LedgerLug(2.4, 0.4, None, 1.0, count, Pose(3, 0.4, math.pi)),
            LedgerLug(spur_x, 0.4, None, 1.0, spur_count, Pose(0, 0.4, 0))]


def test_single_guess_does_not_block_pair_binding():
    # (a) 2 つの線の間（手前の線から 1.2 m・奥の線まで 0.6 m）に count=1 の金具 1 個。
    # 奥の対と結ばれて 1 面で depth_measured が真になる（直す前は偽になる）。
    # 奥行きは線の距離 1.8 + 2 × lug_front_inset_m 0.135 = 2.07 m。
    panels = estimate_panels(_wp32_lugs(1.8, 1), make_grid(WP32_OCC), [], P)
    assert len(panels) == 1
    pn = panels[0]
    assert pn.depth_measured
    assert pn.lugs == 4
    assert abs(2 * pn.front_half_m - 2.07) < 0.01


def test_single_guess_same_count_still_blocks():
    # (b) 1 個の見えた回数が 4 個の最小（10）の半分以上（5）のときは今と同じく結ばない。
    panels = estimate_panels(_wp32_lugs(1.8, 5), make_grid(WP32_OCC), [], P)
    assert len(panels) == 1
    assert not panels[0].depth_measured
    assert panels[0].lugs == 2
    # 4 個の回数が揃っていない場面でも、どれよりも少なければ除く、で縛る。
    # 手前が 10・奥が 20・1 個が 8 のとき、2 × 8 = 16 は奥の 20 より小さいが
    # 手前の 10 ではない。1 個の回数をそのまま比べる（2 倍を外す）変異も縛る。
    lugs = [LedgerLug(0.6, -0.4, None, 1.0, 10, Pose(0, -0.4, 0)),
            LedgerLug(0.6, 0.4, None, 1.0, 10, Pose(0, 0.4, 0)),
            LedgerLug(2.4, -0.4, None, 1.0, 20, Pose(3, -0.4, math.pi)),
            LedgerLug(2.4, 0.4, None, 1.0, 20, Pose(3, 0.4, math.pi)),
            LedgerLug(1.8, 0.4, None, 1.0, 8, Pose(0, 0.4, 0))]
    panels = estimate_panels(lugs, make_grid(WP32_OCC), [], P)
    assert len(panels) == 1
    assert not panels[0].depth_measured
    assert panels[0].lugs == 2


def test_single_guess_outside_gap_still_blocks():
    # (c) 1 個が奥の線とほぼ同じ距離（手前の線から 1.71 m・差 0.09 m が
    # lug_match_width_m 0.1 m 未満）のときは、奥の側から見て 1 個が候補に
    # ならない（奥の線から 0.09 m で panel_depth_min_m 未満）ため、main と
    # 同じく奥の側から結んで測れている盤が出る。
    panels = estimate_panels(_wp32_lugs(2.31, 1), make_grid(WP32_OCC), [], P)
    assert len(panels) == 1
    pn = panels[0]
    assert pn.depth_measured
    assert pn.lugs == 4
    assert abs(2 * pn.front_half_m - 2.07) < 0.01
    assert abs(pn.front_yaw) < 0.1


def test_single_guess_back_side_binds_when_front_single_remains():
    # 手前の対から見て L 字の 1 個の候補が残っても、奥の対の側から見て
    # 候補が奥の対 1 つだけなら、向こうの候補数は奥の対だけで数える
    # （L 字の 1 個は数えない。段 5）。1 個の見えた回数は 4 個と同じ 10 だが、
    # 向こうの候補に数えないため奥の側から結ばれる。
    panels = estimate_panels(_wp32_lugs(2.31, 10), make_grid(WP32_OCC), [], P)
    assert len(panels) == 1
    pn = panels[0]
    assert pn.depth_measured
    assert pn.lugs == 4
    assert abs(2 * pn.front_half_m - 2.07) < 0.01
    assert abs(pn.front_yaw) < 0.1


def test_single_guess_back_view_is_one_panel():
    # (d) 奥の対の側から見ても同じ場面で盤が 2 面に分かれず 1 面だけ出る。
    panels = estimate_panels(_wp32_lugs(1.8, 1), make_grid(WP32_OCC), [], P)
    assert len(panels) == 1
    assert panels[0].depth_measured
    assert panels[0].lugs == 4
    assert abs(panels[0].x - 1.5) < 0.05
    assert abs(panels[0].y - 0.0) < 0.05


# WP-AUTO-37 の場面（金具は前面から 0.135 m・横の縁から 0.025 m。期待値は手で書く）
def _ledger(x, y, count, first):
    return LedgerLug(x, y, None, 1.0, count, first)


def test_insets_front_and_side_separately():
    # 幅 1.0 m・奥行き 1.2 m の盤が 2 面、隙間なく並ぶ（中心 y=0 と 1.0）。正面は西（-x）。
    # 手前の金具: 正面の辺 x=0.5 から 0.135 m 内側の x=0.635、横の縁から 0.025 m 内側で
    # 中心 ±0.475。隣り合う盤の金具どうしの間隔は 0.05 m（y=0.475 と 0.525）。
    # 奥の金具: 背面の辺 x=1.7 から 0.135 m 内側の x=1.565、同じ y。
    lugs = []
    for cy in (0.0, 1.0):
        for dy in (-0.475, 0.475):
            lugs.append(_ledger(0.635, cy + dy, 5, Pose(0, cy + dy, 0)))
            lugs.append(_ledger(1.565, cy + dy, 1, Pose(3, cy + dy, math.pi)))
    panels = estimate_panels(lugs, make_grid([(0.5, -0.5, 1.7, 1.5)]), [], P)
    assert len(panels) == 2
    by_y = sorted(panels, key=lambda pn: pn.y)
    for pn, cy in zip(by_y, (0.0, 1.0)):
        assert abs(pn.y - cy) < 0.01, pn            # 隣の盤の金具と取り違えない
        assert abs(pn.x - 1.1) < 0.01, pn
        assert abs(pn.front_length_m - 1.0) < 0.01, pn   # 間隔 0.95 + 2 × 0.025
        assert abs(2 * pn.front_half_m - 1.2) < 0.01, pn  # 線の距離 0.93 + 2 × 0.135
        front_x = pn.x + math.cos(pn.front_yaw) * pn.front_half_m
        assert abs(front_x - 0.5) < 0.01, pn         # 正面の辺は線から外向き 0.135
        assert pn.depth_measured and pn.lugs == 4


def test_inset_back_to_back_depth():
    # 背中合わせの盤: 幅 0.8 m・奥行き 1.6 m・中心 (2,0)・正面は東（+x）。
    # 手前の金具は正面の辺 x=2.8 から 0.135 m 内側の x=2.665、横の縁から 0.025 m 内側で
    # y=±0.375。奥の金具は背面の辺 x=1.2 から 0.135 m 内側の x=1.335、同じ y。
    lugs = []
    for dy in (-0.375, 0.375):
        lugs.append(_ledger(2.665, dy, 5, Pose(5, dy, math.pi)))
        lugs.append(_ledger(1.335, dy, 1, Pose(0, dy, 0)))
    panels = estimate_panels(lugs, make_grid([(1.2, -0.4, 2.8, 0.4)]), [], P)
    assert len(panels) == 1, panels
    pn = panels[0]
    assert pn.depth_measured and pn.lugs == 4
    assert abs(2 * pn.front_half_m - 1.6) < 0.01, pn   # 線の距離 1.33 + 2 × 0.135
    assert abs(pn.x - 2.0) < 0.01 and abs(pn.y - 0.0) < 0.01, pn
    assert abs(pn.front_length_m - 0.8) < 0.01, pn     # 間隔 0.75 + 2 × 0.025


def test_between_free_excludes_front_inset_not_side():
    # 両端から除くのは奥行き方向の lug_front_inset_m（0.135）。細かい地図（res 0.01）で、
    # 手前の端から 0.07〜0.09 m の所だけが空きなら見ない（横の 0.025 なら見えてしまう）。
    w = h = 200
    res, ox, oy = 0.01, -1.0, -1.0
    def grid_with(free):
        data = [-1] * (w * h)
        for row in range(h):
            for col in range(w):
                cx, cy = ox + (col + 0.5) * res, oy + (row + 0.5) * res
                if free[0] <= cx <= free[1] and free[2] <= cy <= free[3]:
                    data[row * w + col] = 0
        return Grid(res, ox, oy, w, h, data)
    near_end = grid_with((0.71, 0.73, -0.006, 0.006))
    assert not core._between_free(near_end, 0.8, 0.0, 0.0, 0.0, P)
    middle = grid_with((0.39, 0.41, -0.006, 0.006))
    assert core._between_free(middle, 0.8, 0.0, 0.0, 0.0, P)


def test_inset_defaults_and_params_yaml():
    # WP-AUTO-37: 既定値と params.yaml が同じ手の数（前 0.135・横 0.025）であること。
    assert Params().lug_front_inset_m == 0.135
    assert Params().lug_side_inset_m == 0.025
    import os
    here = os.path.dirname(__file__)
    yml = os.path.join(here, "..", "..", "fk_bringup", "config", "params.yaml")
    text = open(yml, encoding="utf-8").read()
    assert "    lug_front_inset_m: 0.135\n" in text
    assert "    lug_side_inset_m: 0.025\n" in text


# WP-AUTO-38: リング面の向きもまとめる条件に使う（ss の口の版 5）
# 角度は度で考えて rad に直す。金具の向きは 180° 周期で [0, π)。
def _deg(d):
    return math.radians(d)


def _map_lug(x, y, yaw_deg=None, std_deg=1.0, distance_m=1.0):
    return MapLug(x, y, None, 0.9, distance_m,
                  None if yaw_deg is None else _deg(yaw_deg),
                  None if yaw_deg is None else std_deg)


def test_lug_to_map_adds_pose_yaw_and_folds_pi():
    # 機体の向き 100° で機体基準 120° → 地図 220° → π で畳んで 40°
    m = lug_to_map(SsLug(1.0, 0.0, None, 0.9, _deg(120), 2.0), Pose(0.0, 0.0, _deg(100)))
    assert abs(m.ring_yaw_rad - _deg(40)) < 1e-9
    assert m.ring_yaw_std_deg == 2.0
    # 向きが無い金具は None のまま
    m2 = lug_to_map(SsLug(1.0, 0.0), Pose(0.0, 0.0, _deg(100)))
    assert m2.ring_yaw_rad is None and m2.ring_yaw_std_deg is None


def test_merge_seam_pair_not_merged_when_yaw_differs():
    # 継ぎ目をはさむ 2 個（50 mm 離れ・向きが 40° 違う）を 2 か所から見た結果として
    # 台帳に入れると 2 個のまま（同じ金具の見え方はまとまるが、継ぎ目の 2 個は 1 個にしない）
    first = [_map_lug(0.0, 0.325, 40), _map_lug(0.0, 0.375, 80)]
    second = [_map_lug(0.0, 0.325, 40), _map_lug(0.0, 0.375, 80)]
    ledger = merge_lugs([], first, P, first_pose=Pose(-1, 0.35, 0))
    assert len(ledger) == 2            # 同じ見え方の中でも向きで分けている
    ledger = merge_lugs(ledger, second, P)
    assert len(ledger) == 2            # 2 か所から見ても 2 個のまま（4 個に増えない）
    assert all(l.count == 2 for l in ledger)
    # 向きが無いときは今までどおり距離（0.08 m 以内）だけで 1 個にまとまる
    ledger = merge_lugs([], [_map_lug(0.0, 0.325), _map_lug(0.0, 0.375)], P,
                        first_pose=Pose(-1, 0.35, 0))
    ledger = merge_lugs(ledger, [_map_lug(0.0, 0.325), _map_lug(0.0, 0.375)], P)
    assert len(ledger) == 1


def test_merge_same_lug_yaw_diff_10_merges():
    ledger = merge_lugs([], [_map_lug(0.0, 0.0, 30)], P, first_pose=Pose(-1, 0, 0))
    ledger = merge_lugs(ledger, [_map_lug(0.01, 0.0, 40)], P)
    assert len(ledger) == 1
    assert ledger[0].count == 2


def test_merge_close_lug_ignores_yaw_diff():
    # 同じ金具を 2 か所から見たもの（位置の差 8 mm・向きの差 30°・両方のばらつき 3°）は
    # 近いので向きを見ずに 1 個にまとめる（WP-AUTO-40）
    ledger = merge_lugs([], [_map_lug(0.0, 0.0, 30, std_deg=3.0)], P, first_pose=Pose(-1, 0, 0))
    ledger = merge_lugs(ledger, [_map_lug(0.008, 0.0, 60, std_deg=3.0)], P)
    assert len(ledger) == 1
    assert ledger[0].count == 2


def test_merge_always_boundary():
    # lug_merge_always_m（0.02 m）以内なら向きの差 40° でもまとまり、超えると分かれる
    for dist, expected in ((0.019, 1), (0.021, 2)):
        ledger = merge_lugs([], [_map_lug(0.0, 0.0, 20, std_deg=3.0)], P,
                            first_pose=Pose(-1, 0, 0))
        ledger = merge_lugs(ledger, [_map_lug(dist, 0.0, 60, std_deg=3.0)], P)
        assert len(ledger) == expected, dist


def test_merge_nearest_candidate_wins_regardless_of_ledger_order():
    # 新しい金具から 8 mm の A と 45 mm の B が両方まとまりうるとき（B との向きの差 5°）、
    # 台帳の順にかかわらず近い A にまとまり、B の位置は動かない（WP-AUTO-40 差し戻し）
    w = 2.0 / (P.lug_sigma0_m + P.lug_sigma_k) ** 2
    pose = Pose(-1, 0, 0)
    lug_a = LedgerLug(0.008, 0.0, None, w, 1, pose, _deg(80), 3.0)
    lug_b = LedgerLug(0.045, 0.0, None, w, 1, pose, _deg(30), 3.0)
    new = _map_lug(0.0, 0.0, 35, std_deg=3.0)   # B との向きの差 5°・A からは 8 mm
    for ledger_in in ([lug_b, lug_a], [lug_a, lug_b]):
        out = merge_lugs(ledger_in, [new], P)
        assert len(out) == 2
        unchanged_b = [l for l in out if l.x == 0.045 and l.y == 0.0 and l.count == 1]
        merged_a = [l for l in out if l.count == 2]
        assert len(unchanged_b) == 1, out
        assert len(merged_a) == 1 and merged_a[0].x < 0.008, out


def test_merge_candidate_uses_smallest_mahalanobis_not_euclidean_distance():
    # A は 70 mm と近いが強い情報で不確かさが小さく、B は 150 mm 遠くても不確かさが大きい。
    # どちらも候補閾値内だが、d² が小さい B にまとめる。
    pose = Pose(0, 0, 0)
    a = LedgerLug(1.07, 0.0, None, 10000.0, 1, pose)
    b = LedgerLug(1.15, 0.0, None, 0.1, 1, pose)
    result = merge_lugs([a, b], [MapLug(1.0, 0.0, distance_m=1.0)], P, pose)
    assert len(result) == 2
    assert result[0].count == 1 and result[1].count == 2


def test_merge_yaw_diff_compared_to_k_times_combined_std():
    # 向きの差が lug_merge_yaw_k（2.0）× hypot(ばらつき 1, ばらつき 2) を超えたら分かれる（WP-AUTO-41）
    # 両方のばらつき 8° なら閾値は 2.0 × 11.3 = 22.6°。距離は 50 mm（向きを見る範囲）
    for diff, expected in ((25, 2), (20, 1)):
        ledger = merge_lugs([], [_map_lug(0.0, 0.0, 20, std_deg=8.0)], P,
                            first_pose=Pose(-1, 0, 0))
        ledger = merge_lugs(ledger, [_map_lug(0.05, 0.0, 20 + diff, std_deg=8.0)], P)
        assert len(ledger) == expected, diff


def test_merge_yaw_k_scales_with_std_instead_of_fixed_limit():
    # ばらつき 2° なら閾値 5.7° で差 25° は分かれる（昔の固定 15° のときはまとめていた側）
    ledger = merge_lugs([], [_map_lug(0.0, 0.0, 20, std_deg=2.0)], P,
                        first_pose=Pose(-1, 0, 0))
    ledger = merge_lugs(ledger, [_map_lug(0.05, 0.0, 45, std_deg=2.0)], P)
    assert len(ledger) == 2
    # ばらつき 20° なら閾値 56.6° で差 40° はまとまる（昔のばらつきの上限 10° では比べない側）
    ledger = merge_lugs([], [_map_lug(0.0, 0.0, 20, std_deg=20.0)], P,
                        first_pose=Pose(-1, 0, 0))
    ledger = merge_lugs(ledger, [_map_lug(0.05, 0.0, 60, std_deg=20.0)], P)
    assert len(ledger) == 1


def test_merge_yaw_k_uses_both_stds():
    # 閾値は hypot(ばらつき 1, ばらつき 2)。片方だけの 2.0 × 2 = 4° ではないので、
    # どちらか一方だけが大きくても（2° と 20°）差 30° はまとまる
    for ledger_std, new_std in ((2.0, 20.0), (20.0, 2.0)):
        ledger = merge_lugs([], [_map_lug(0.0, 0.0, 20, std_deg=ledger_std)], P,
                            first_pose=Pose(-1, 0, 0))
        ledger = merge_lugs(ledger, [_map_lug(0.05, 0.0, 50, std_deg=new_std)], P)
        assert len(ledger) == 1, (ledger_std, new_std)


def test_merge_missing_std_volatility_ignores_yaw_diff():
    # どちらか一方にばらつきが無い（None）ときは向きを見ず距離だけでまとめる（WP-AUTO-41）
    for ledger_std, new_std in ((None, 3.0), (3.0, None), (None, None)):
        ledger = merge_lugs([], [_map_lug(0.0, 0.0, 20, std_deg=ledger_std)], P,
                            first_pose=Pose(-1, 0, 0))
        ledger = merge_lugs(ledger, [_map_lug(0.05, 0.0, 80, std_deg=new_std)], P)
        assert len(ledger) == 1, (ledger_std, new_std)


def test_merge_yaw_period_180():
    # 向き 2° と 178° は差 4° として扱う（まとまる）
    ledger = merge_lugs([], [_map_lug(0.0, 0.0, 2)], P, first_pose=Pose(-1, 0, 0))
    ledger = merge_lugs(ledger, [_map_lug(0.0, 0.0, 178)], P)
    assert len(ledger) == 1
    # 平均も周期を畳んで 0° 付近（90° にならない）。重みが同じ距離なら 0°
    yaw = ledger[0].ring_yaw_rad
    assert min(yaw, math.pi - yaw) < _deg(1)


def test_merge_yaw_mean_weighted_period():
    # 2° と 178° の平均は 0° 付近。2°（近い）と 80°（遠い）なら近いの重みが勝って 2° 寄り
    ledger = merge_lugs([], [_map_lug(0.0, 0.0, 2, distance_m=1.0)], P,
                        first_pose=Pose(-1, 0, 0))
    ledger = merge_lugs(ledger, [_map_lug(0.0, 0.0, 178, distance_m=1.0)], P)
    assert min(ledger[0].ring_yaw_rad, math.pi - ledger[0].ring_yaw_rad) < _deg(1)


def test_merge_yaw_params_defaults_and_yaml():
    assert Params().lug_merge_yaw_k == 2.0
    assert Params().lug_merge_always_m == 0.02
    assert Params().lug_merge_m == 0.5
    assert Params().lug_merge_chi2 == 9.0
    assert Params().lug_cov_floor_m == 0.015
    assert Params().lug_sigma_k == 0.012
    assert Params().lug_sigma_bearing0_m == 0.005
    assert Params().lug_sigma_bearing_k == 0.006
    import os
    here = os.path.dirname(__file__)
    yml = os.path.join(here, "..", "..", "fk_bringup", "config", "params.yaml")
    text = open(yml, encoding="utf-8").read()
    assert "    lug_merge_yaw_k: 2.0\n" in text
    assert "    lug_merge_always_m: 0.02\n" in text
    assert "    lug_merge_m: 0.5\n" in text
    assert "    lug_merge_chi2: 9.0\n" in text
    assert "    lug_cov_floor_m: 0.015\n" in text
    assert "    lug_sigma_k: 0.012\n" in text
    assert "    lug_sigma_bearing0_m: 0.005\n" in text
    assert "    lug_sigma_bearing_k: 0.006\n" in text


def _scene38_ledger(ring_yaw):
    # 幅 0.7 m・奥行き 1.0 m の盤が 3 面（中心 (1.1, 0/0.7/1.4)・正面は西 -x）。
    # 金具は前面から 0.135 m・横の縁から 0.025 m（手前 x=0.735・奥 x=1.465、
    # y は中心 ±0.325）。偽の ss で 2 か所（西側の 2 点）から見る。
    from fk_auto.fakes import SsRequestRecord, scene_lug_responder
    panels = [(1.1, cy, math.pi, 0.7, 1.0) for cy in (0.0, 0.7, 1.4)]
    holder = {}
    responder = scene_lug_responder(lambda: holder["pose"], panels,
                                    ring_yaw=ring_yaw)
    ledger = []
    for pose in (Pose(0.0, 0.7, 0.0), Pose(0.0, 0.2, 0.0)):
        holder["pose"] = pose
        resp = responder(SsRequestRecord("x", -math.pi, 2 * math.pi, 5.0, 10, 0))
        new = [lug_to_map(l, pose) for l in reversed(resp.lugs)]
        ledger = merge_lugs(ledger, new, P, first_pose=pose)
    return ledger


def test_scene38_fake_ss_ring_yaw_assembles_all_panels():
    grid = make_grid([(0.6, -0.35, 1.6, 1.75)])
    ledger = _scene38_ledger(True)
    assert len(ledger) == 12
    panels = estimate_panels(ledger, grid, [], P)
    assert len(panels) == 3, panels
    for pn, cy in zip(sorted(panels, key=lambda p: p.y), (0.0, 0.7, 1.4)):
        assert abs(pn.x - 1.1) < 0.01, pn
        assert abs(pn.y - cy) < 0.01, pn
        assert abs(pn.front_length_m - 0.7) < 0.01, pn
        assert abs(2 * pn.front_half_m - 1.0) < 0.01, pn
        assert pn.depth_measured and pn.lugs == 4
    # 向きを返さない偽の ss では継ぎ目の金具がまとまり、組めない盤が出る（今の不具合）
    ledger_no_yaw = _scene38_ledger(False)
    panels_no = estimate_panels(ledger_no_yaw, grid, [], P)
    assert len(panels_no) < 3, panels_no


# WP-AUTO-38 差し戻し: 機体の向きが 0 でない場面（偽の ss が機体基準で返す向きから
# 機体の向きを引くことを縛る。向き 0 の場面だけでは引き忘れても緑になる）
SCENE38_CENTERS = (0.0, 0.7, 1.4)
SCENE38_POSES_YAW_DEG = (100, 37)


def _scene38_corners():
    # 試験 6 と同じ盤（中心 (1.1, cy)・幅 0.7・奥行き 1.0・正面は西）
    # の金具の位置と、その盤の中心の組。金具は前面から 0.135・横から 0.025 内側。
    out = []
    for cy in SCENE38_CENTERS:
        for x in (1.1 - 0.5 + 0.135, 1.1 + 0.5 - 0.135):
            for dy in (-0.325, 0.325):
                out.append((x, cy + dy, 1.1, cy))
    return out


def _scene38_nonzero_views():
    from fk_auto.fakes import SsRequestRecord, scene_lug_responder
    panels = [(1.1, cy, math.pi, 0.7, 1.0) for cy in SCENE38_CENTERS]
    holder = {}
    responder = scene_lug_responder(lambda: holder["pose"], panels, ring_yaw=True)
    views = []
    for yaw_deg in SCENE38_POSES_YAW_DEG:
        pose = Pose(0.0, 0.7 if yaw_deg == 100 else 0.2, _deg(yaw_deg))
        holder["pose"] = pose
        resp = responder(SsRequestRecord("x", -math.pi, 2 * math.pi, 5.0, 10, 0))
        views.append((pose, [lug_to_map(l, pose) for l in resp.lugs]))
    return views


def test_scene38_fake_ss_yaw_matches_map_direction_at_nonzero_pose_yaw():
    # 機体の向き 100° と 37° から見た金具を lug_to_map で地図に直すと、向きは
    # 金具から盤の中心への地図上の向きと 1° 以内で一致する。偽の ss が機体基準の
    # 向きを返すとき機体の向きを引いていなければ、ここでずれる。
    corners = _scene38_corners()
    for pose, mapped in _scene38_nonzero_views():
        assert len(mapped) == len(corners)
        for m in mapped:
            assert m.ring_yaw_rad is not None
            x, y, cx, cy = min(corners, key=lambda c: math.hypot(c[0] - m.x, c[1] - m.y))
            assert math.hypot(x - m.x, y - m.y) < 1e-9
            expected = math.atan2(cy - y, cx - x) % math.pi
            d = (m.ring_yaw_rad - expected) % math.pi
            diff_deg = math.degrees(min(d, math.pi - d))
            assert diff_deg < 1.0, (pose, m, expected)


def test_scene38_fake_ss_nonzero_pose_yaws_assemble_all_panels():
    # 機体の向きが違う 2 か所（100° と 37°）から見た結果を台帳にまとめても
    # 同じ金具は 1 個にまとまり（向きのずれで二重にならない）、全部の盤が組める。
    ledger = []
    for pose, mapped in _scene38_nonzero_views():
        ledger = merge_lugs(ledger, list(reversed(mapped)), P, first_pose=pose)
    assert len(ledger) == 12
    panels = estimate_panels(ledger, make_grid([(0.6, -0.35, 1.6, 1.75)]), [], P)
    assert len(panels) == 3, panels
    for pn, cy in zip(sorted(panels, key=lambda p: p.y), SCENE38_CENTERS):
        assert abs(pn.x - 1.1) < 0.01, pn
        assert abs(pn.y - cy) < 0.01, pn
        assert abs(pn.front_length_m - 0.7) < 0.01, pn
        assert abs(2 * pn.front_half_m - 1.0) < 0.01, pn
        assert pn.depth_measured and pn.lugs == 4
