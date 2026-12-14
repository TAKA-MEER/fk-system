"""WP-AUTO-25 の試験。盤の推定（estimate_panels）の結果が速くても変わらないこと。

場面はすべて試験の中で合成した架空の値。期待値は、直す前の実装（main の core.py）で
同じ場面を回した結果を書き込んだもの（盤の並びを ID・位置・向き・幅・奥行きで）。
"""
import math
import time

from fk_auto.core import (Grid, LedgerLug, Params, Pose, _grid_cell, estimate_panels)

P = Params()


def make_grid(w=200, h=200, res=0.1, ox=-2.0, oy=-2.0, background=0, occupied=(), free=()):
    data = [background] * (w * h)
    for (x0, y0, x1, y1) in occupied:
        for row in range(h):
            for col in range(w):
                cx, cy = ox + (col + 0.5) * res, oy + (row + 0.5) * res
                if x0 <= cx <= x1 and y0 <= cy <= y1:
                    data[row * w + col] = 100
    for (x0, y0, x1, y1) in free:
        for row in range(h):
            for col in range(w):
                cx, cy = ox + (col + 0.5) * res, oy + (row + 0.5) * res
                if x0 <= cx <= x1 and y0 <= cy <= y1:
                    data[row * w + col] = 0
    return Grid(res, ox, oy, w, h, data)


def lug(x, y, pose_x):
    return LedgerLug(x, y, None, 1.0, 1, Pose(pose_x, y, 0))


def row_lugs(xs, ys, pose_x):
    return [lug(x, y, pose_x) for x in xs for y in ys]


def as_tuples(panels):
    # 盤の並びと向きの表し方（π と −π）は、Python の版・機械で変わる（直す前の実装でも
    # ホストとコンテナで並びと向きの符号が逆になることを確かめた）。位置で並べ、
    # 向きは 0〜2π に直して比べる。
    out = [(pn.panel_id, round(pn.x, 3), round(pn.y, 3),
            round(pn.front_yaw % (2.0 * math.pi), 3),
            round(pn.front_length_m, 3), round(2 * pn.front_half_m, 3),
            pn.depth_measured, pn.lugs, round(pn.top_height_m, 3)) for pn in panels]
    return sorted(out)


# ---------------------------------------------------------------------------
# 場面 (a) 背中合わせ: 隙間なく並ぶ 8 面の列を手前と奥から見た金具
# ---------------------------------------------------------------------------

def scene_a():
    ys = []
    for k in range(8):
        ys += [k * 0.7 - 0.25, k * 0.7 + 0.25]
    lugs = row_lugs([0.8], ys, 0) + row_lugs([1.6], ys, 3)
    grid = make_grid(occupied=[(0.7, -0.4, 2.0, 5.2)])
    return lugs, grid


def test_scene_a_back_to_back_same_result():
    lugs, grid = scene_a()
    assert as_tuples(estimate_panels(lugs, grid, [], P)) == EXPECTED_A


# ---------------------------------------------------------------------------
# 場面 (b) 2 列が通路を挟んで向き合う（地図は一部分からない）
# ---------------------------------------------------------------------------

def scene_b():
    ys = [-0.25, 0.25, 0.45, 0.95, 1.15, 1.65, 1.85, 2.35]
    lugs = row_lugs([0.8], ys, 0) + [lug(3.2, y, 6) for y in ys]
    grid = make_grid(w=80, h=80, background=-1,
                     occupied=[(0.7, -0.4, 1.3, 2.5), (2.7, -0.4, 3.3, 2.5)],
                     free=[(-2.0, -2.0, 0.7, 6.0), (1.3, -2.0, 2.7, 6.0), (3.3, -2.0, 6.0, 6.0)])
    return lugs, grid


def test_scene_b_two_rows_across_corridor_same_result():
    lugs, grid = scene_b()
    assert as_tuples(estimate_panels(lugs, grid, [], P)) == EXPECTED_B


# ---------------------------------------------------------------------------
# 場面 (c) 偽の金具（列の線の延長の上に数 m おき）
# ---------------------------------------------------------------------------

SIX_Y = (-0.25, 0.25, 0.45, 0.95, 1.15, 1.65, 1.85, 2.35, 2.55, 3.05, 3.25, 3.75)


def scene_c():
    lugs = row_lugs([0.8], SIX_Y, 0) + [lug(0.8, y, 0) for y in (6.75, 9.75, 12.75)]
    grid = make_grid(occupied=[(0.7, -0.4, 1.3, 3.9)])
    return lugs, grid


def test_scene_c_false_lugs_on_extension_same_result():
    lugs, grid = scene_c()
    assert as_tuples(estimate_panels(lugs, grid, [], P)) == EXPECTED_C


# ---------------------------------------------------------------------------
# 場面 (d) 大きな場面（金具 150 個: 何列か＋偽の金具）
# ---------------------------------------------------------------------------

def scene_d():
    lugs = []
    occ = []
    for X in [0.8, 5.0, 9.2, 13.4, 17.6]:
        ys = []
        for k in range(6):
            ys += [k * 0.7 - 0.25, k * 0.7 + 0.25]
        lugs += row_lugs([X], ys, X - 3)
        lugs += row_lugs([X + 0.8], ys, X + 3)
        occ.append((X - 0.1, -0.4, X + 1.0, 3.9))
    for X in [0.8, 5.0, 9.2, 13.4, 17.6]:
        for y in (6.75, 9.75, 12.75):
            lugs.append(lug(X, y, X - 3))
    for k in range(15):
        lugs.append(lug(2.0 + 0.7 * k, 5.5 + 0.37 * k, 0))
    grid = make_grid(w=260, h=160, occupied=occ)
    return lugs, grid


def test_scene_d_large_same_result():
    lugs, grid = scene_d()
    assert len(lugs) == 150
    assert as_tuples(estimate_panels(lugs, grid, [], P)) == EXPECTED_D


def test_scene_d_large_within_time():
    lugs, grid = scene_d()
    times = []
    for _ in range(3):
        t0 = time.perf_counter()
        estimate_panels(lugs, grid, [], P)
        times.append(time.perf_counter() - t0)
    # WP-AUTO-28: 遅い PC・負荷の高いときにぶれるので、回帰の見張りとして 1.0 s 以内
    assert min(times) < 1.0


# ---------------------------------------------------------------------------
# 場面 (e) 同じ手前の線から、通路を挟む線と背中合わせの線の両方を見る
# （_between_free の覚えを端点で取り違えたら結果が変わる場面）
# ---------------------------------------------------------------------------

def scene_e():
    ys = [-0.25, 0.25, 0.45, 0.95, 1.15, 1.65, 1.85, 2.35]
    lugs = row_lugs([0.8], ys, 0) + row_lugs([1.6], ys, 3)
    lugs += [lug(0.2, y, 0) for y in (-0.25, 0.25, 0.45)]
    grid = make_grid(w=80, h=80, background=-1,
                     occupied=[(0.7, -0.4, 2.0, 2.5)],
                     free=[(-2.0, -2.0, 0.7, 6.0)])
    return lugs, grid


def test_scene_e_corridor_and_back_to_back_same_result():
    lugs, grid = scene_e()
    assert as_tuples(estimate_panels(lugs, grid, [], P)) == EXPECTED_E


# ---------------------------------------------------------------------------
# 地図の原点の向き（_grid_cell の前もって計算した cos・sin を縛る）
# ---------------------------------------------------------------------------

def test_grid_cell_with_rotated_origin():
    # origin_yaw = π/2 の地図。地図の座標 (x, y) は格子座標 (y, -x) になる。
    grid = Grid(1.0, 0.0, 0.0, 4, 4, list(range(16)), origin_yaw=math.pi / 2)
    assert _grid_cell(grid, -0.5, 0.5) == 0     # 格子 (0, 0)
    assert _grid_cell(grid, -0.5, 1.5) == 1     # 格子 (1, 0)
    assert _grid_cell(grid, -1.5, 0.5) == 4     # 格子 (0, 1)
    assert _grid_cell(grid, 0.5, -0.5) is None  # 格子 (-1, 0) は地図の外


EXPECTED_A = [('', 1.2, -0.0, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 1.2, 0.7, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 1.2, 1.4, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 1.2, 2.1, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 1.2, 2.8, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 1.2, 3.5, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 1.2, 4.2, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 1.2, 4.9, 3.142, 0.55, 1.07, True, 4, 2.35)]
EXPECTED_B = [('', 0.965, -0.0, 3.142, 0.55, 0.6, False, 2, 2.35), ('', 0.965, 0.7, 3.142, 0.55, 0.6, False, 2, 2.35), ('', 0.965, 1.4, 3.142, 0.55, 0.6, False, 2, 2.35), ('', 0.965, 2.1, 3.142, 0.55, 0.6, False, 2, 2.35), ('', 3.035, 0.0, 0.0, 0.55, 0.6, False, 2, 2.35), ('', 3.035, 0.7, 0.0, 0.55, 0.6, False, 2, 2.35), ('', 3.035, 1.4, 0.0, 0.55, 0.6, False, 2, 2.35), ('', 3.035, 2.1, 0.0, 0.55, 0.6, False, 2, 2.35)]
EXPECTED_C = [('', 0.965, -0.0, 3.142, 0.55, 0.6, False, 2, 2.35), ('', 0.965, 0.7, 3.142, 0.55, 0.6, False, 2, 2.35), ('', 0.965, 1.4, 3.142, 0.55, 0.6, False, 2, 2.35), ('', 0.965, 2.1, 3.142, 0.55, 0.6, False, 2, 2.35), ('', 0.965, 2.8, 3.142, 0.55, 0.6, False, 2, 2.35), ('', 0.965, 3.5, 3.142, 0.55, 0.6, False, 2, 2.35)]
EXPECTED_D = [('', 1.2, -0.0, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 1.2, 0.7, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 1.2, 1.4, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 1.2, 2.1, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 1.2, 2.8, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 1.2, 3.5, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 5.4, -0.0, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 5.4, 0.7, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 5.4, 1.4, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 5.4, 2.1, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 5.4, 2.8, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 5.4, 3.5, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 9.6, -0.0, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 9.6, 0.7, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 9.6, 1.4, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 9.6, 2.1, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 9.6, 2.8, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 9.6, 3.5, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 13.8, -0.0, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 13.8, 0.7, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 13.8, 1.4, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 13.8, 2.1, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 13.8, 2.8, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 13.8, 3.5, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 18.0, -0.0, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 18.0, 0.7, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 18.0, 1.4, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 18.0, 2.1, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 18.0, 2.8, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 18.0, 3.5, 3.142, 0.55, 1.07, True, 4, 2.35)]
EXPECTED_E = [('', 1.2, -0.0, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 1.2, 0.7, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 1.2, 1.4, 3.142, 0.55, 1.07, True, 4, 2.35), ('', 1.2, 2.1, 3.142, 0.55, 1.07, True, 4, 2.35)]
