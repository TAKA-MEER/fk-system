"""WP-AUTO-10 純関数（DetailedDesign-auto.md §3 の needs_back・order_back・
back_stand_pose）。境目の値を含む。"""
import math

import pytest

from fk_auto import core
from fk_auto.core import Panel

P = core.Params()
NEEDS = dict(arm_reach_m=P.arm_reach_m, front_approach_min_m=P.front_approach_min_m,
             corner_inset_m=P.corner_inset_m)


def panel(depth, measured=True, pid="P001", x=0.0, y=0.0, yaw=math.pi, length=1.0):
    return Panel(pid, x, y, yaw, depth / 2.0, length, measured)


# --- needs_back ---

@pytest.mark.parametrize("depth,expected", [(1.0, False), (1.4, True), (2.0, True)])
def test_needs_back_depth_boundary(depth, expected):
    assert core.needs_back(panel(depth), **NEEDS) is expected


def test_needs_back_unmeasured_always_true():
    assert core.needs_back(panel(0.6, measured=False), **NEEDS) is True
    assert core.needs_back(panel(0.0, measured=False), **NEEDS) is True


def test_needs_back_exact_threshold_is_false():
    # depth - inset == reach - approach なら超えていないので偽
    depth = NEEDS["arm_reach_m"] - NEEDS["front_approach_min_m"] + NEEDS["corner_inset_m"]
    assert core.needs_back(panel(depth), **NEEDS) is False
    assert core.needs_back(panel(depth + 0.001), **NEEDS) is True


def test_params_defaults_for_back():
    p = core.Params()
    assert (p.arm_reach_m, p.front_approach_min_m, p.corner_inset_m, p.panel_depth_max_m) == \
        (1.76, 0.58, 0.10, 2.04)


# --- back_stand_pose ---

def test_back_stand_pose_is_behind_back_face_facing_panel():
    # front_yaw = pi（正面は -x へ外向き）。盤は原点，奥行き 2.0。背面の面は x=+1.0，
    # 立ち位置はそこから外（+x）へ 0.389、向きは盤へ（0 rad）
    pose = core.back_stand_pose(panel(2.0), P.panel_depth_max_m,
                                 P.stand_distance_min_m, P.stand_margin_m)
    assert pose.x == pytest.approx(1.0 + 0.389)
    assert pose.y == pytest.approx(0.0)
    # 向きは盤へ: front_yaw(pi) のまま（背面から中心へ向かう向き）
    assert pose.yaw == pytest.approx(math.pi)


def test_back_stand_pose_unmeasured_uses_panel_depth_max():
    pose = core.back_stand_pose(panel(0.86, measured=False), P.panel_depth_max_m,
                                 P.stand_distance_min_m, P.stand_margin_m)
    # 正面の面 x=-0.43 から内向き（+x）へ 2.04 → 背面 x=1.61、そこから外へ 0.389
    assert pose.x == pytest.approx(-0.43 + 2.04 + 0.389)


def test_back_stand_pose_measured_does_not_use_max():
    pose = core.back_stand_pose(panel(1.0), P.panel_depth_max_m,
                                 P.stand_distance_min_m, P.stand_margin_m)
    assert pose.x == pytest.approx(0.5 + 0.389)


# --- order_back ---

def _order(panels, cur, rows):
    return core.order_back(panels, cur, rows, P.panel_depth_max_m,
                           P.stand_distance_min_m, P.stand_margin_m)


def test_order_back_nearest_row_first_and_nearest_end():
    # 1 列: R1 = [P001(y=0), P002(y=3)]、R2 = [P003(y=10)]。正面 yaw=pi なので
    # 背面の立ち位置は盤の +x 側。現在位置は y=3 側（P002 の近く）
    ps = [panel(0.6, pid="P001", x=0.0, y=0.0), panel(0.6, pid="P002", x=0.0, y=3.0),
          panel(0.6, pid="P003", x=0.0, y=10.0)]
    rows = [["P001", "P002"], ["P003"]]
    assert _order(ps, (1.0, 2.9), rows) == ["P002", "P001", "P003"]


def test_order_back_second_row_from_last_stand():
    # 現在位置は R1 の近く。R1 を終えた位置（y=0 側）から近い R2 を次に
    ps = [panel(0.6, pid="P001", x=0.0, y=0.0), panel(0.6, pid="P002", x=0.0, y=3.0),
          panel(0.6, pid="P003", x=0.0, y=-2.0)]
    rows = [["P001", "P002"], ["P003"]]
    assert _order(ps, (1.0, 0.1), rows) == ["P001", "P002", "P003"]


def test_order_back_empty_and_singleton_not_in_rows():
    assert _order([], (0.0, 0.0), []) == []
    ps = [panel(0.6, pid="P009", x=5.0)]
    assert _order(ps, (0.0, 0.0), []) == ["P009"]
