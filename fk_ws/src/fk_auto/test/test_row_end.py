"""WP-AUTO-33 列の端の見通しの点（§2.10）の試験。期待値は場面から手で書く。

場面: 盤 3 面の列 A（中心 (0,-2.0)(-1.0)(0.0)、幅 0.8 m・奥行き 0.6 m・正面は西 yaw=π、
前面 x=-0.3）と、その延長上に 1.2 m の通り道（A の端 y=0.4 と列 B の始まり y=1.6 の間）
を空けて列 B（中心 (0,2.2)(3.2)(4.2)）。地図は解像度 0.05 m、正面側の通路だけが空きで
分からないマスを 1 割点々と混ぜ（c%5==0 かつ r%2==0）、背面側（x>0.45）は地図の範囲の外。
この地図では今の境の候補・見通しの候補が 0 件になる（分からないマスから explore_clear_m
未満の空きが everywhere）。列の端の見通しの点は、端（y=0.4・y=-2.4）から外へ
end_m=0.6・step 0.5・range 3.0 の点が、前面（x=-0.3）から front_m=1.0 の x=-1.3 に出る。
"""
import math
import os

from fk_auto import core
from fk_auto.core import Grid, Panel, Params, Pose
from test_runner_world import WPanel, World

RES = 0.05
OX, OY = -3.0, -5.5
W, H = 69, 220

A_Y = (-2.0, -1.0, 0.0)
B_Y = (2.2, 3.2, 4.2)


def panels_a():
    return [Panel(f"A{i}", 0.0, y, math.pi, 0.3, 0.8) for i, y in enumerate(A_Y)]


def panels_b():
    return [Panel(f"B{i}", 0.0, y, math.pi, 0.3, 0.8) for i, y in enumerate(B_Y)]


def scene_grid():
    data = [0] * (W * H)
    all_p = panels_a() + panels_b()
    for r in range(H):
        for c in range(W):
            cx, cy = OX + (c + 0.5) * RES, OY + (r + 0.5) * RES
            if any(-0.3 <= cx <= 0.3 and q.y - 0.4 <= cy <= q.y + 0.4 for q in all_p):
                data[r * W + c] = 100
            elif c % 5 == 0 and r % 2 == 0:
                data[r * W + c] = -1
    return Grid(RES, OX, OY, W, H, data)


def xy(poses):
    return [(round(p.x, 3), round(p.y, 3)) for p in poses]


CUR = (-2.0, 0.0)
DEST = Pose(1.5, 1.0, 0.0)

# 手で書いた期待値。端: 最大 y=0.4・最小 y=-2.4。前面 x=-0.3 から front 1.0 で x=-1.3。
# 距離 0.6・1.1・1.6・2.1・2.6（3.1 は range を超えるので無し）。
MAX_END = [(-1.3, 1.0), (-1.3, 1.5), (-1.3, 2.0), (-1.3, 2.5), (-1.3, 3.0)]
MIN_END = [(-1.3, -3.0), (-1.3, -3.5), (-1.3, -4.0), (-1.3, -4.5), (-1.3, -5.0)]


def test_existing_candidates_are_zero_and_row_end_points_are_returned():
    g = scene_grid()
    p = Params()
    # 今の実装の境の候補・見通しの候補がこの地図で 0 件であること（分からないマスが
    # 点々と残ってまばらで、explore_clear_m 以上離れた空きが無い）
    assert core.frontier_waypoints(g, CUR, DEST, [], p) == []
    assert core.view_waypoints(g, CUR, DEST, [], p) == []
    out = core.row_end_waypoints(g, panels_a(), CUR, DEST, [], p)
    # 通り道の正面の点 (-1.3, 1.0) が含まれ、最大の端（目的地に近い側）が先。
    # 端の中は列に近い順（端からの距離の小さい順）。
    assert xy(out) == MAX_END + MIN_END
    assert (-1.3, 1.0) in xy(out)
    for pose in out:
        assert abs(core.wrap_angle(pose.yaw - 0.0)) < 1e-9   # 正面の向き＋π（背面側を向く）


def test_row_end_points_remain_when_end_panel_is_missing_from_layout():
    # 通り道側の端の盤（y=0.0）を row_panels から外す。新しい端は y=-1.0+0.4=-0.6。
    # 点は -0.6+0.6=0.0・0.5・1.0・1.5・2.0。通り道の正面の点 (-1.3,1.0) は含まれる。
    g = scene_grid()
    out = core.row_end_waypoints(g, panels_a()[:2], CUR, DEST, [], Params())
    assert xy(out) == [(-1.3, 0.0), (-1.3, 0.5), (-1.3, 1.0), (-1.3, 1.5), (-1.3, 2.0)] \
        + MIN_END
    assert (-1.3, 1.0) in xy(out)


def test_point_near_occupied_cell_is_excluded():
    # explore_clear_m=0.4 にして、(-1.3,1.5) の 0.33 m 先に塞がったマスを置く。
    # その点だけが外れ、隣（0.5 m 先）は残る。
    g = scene_grid()
    data = list(g.data)
    col = int((-1.0 - OX) / RES)
    row = int((1.5 - OY) / RES)
    data[row * W + col] = 100
    g = Grid(RES, OX, OY, W, H, data)
    out = core.row_end_waypoints(g, panels_a(), CUR, DEST, [],
                                 Params(explore_clear_m=0.4))
    got = xy(out)
    assert (-1.3, 1.5) not in got
    assert (-1.3, 1.0) in got and (-1.3, 2.0) in got


def test_point_outside_map_is_excluded():
    # range を 8.0 にすると地図の y の範囲（-5.5〜5.5）を超える点が出るが、遠側の縁
    # （y=5.5、最後のマスの外）は出ない。近側の縁（y=-5.5）は第 1 マスの中なので入る。
    g = scene_grid()
    out = core.row_end_waypoints(g, panels_a(), CUR, DEST, [],
                                 Params(explore_row_range_m=8.0))
    got = xy(out)
    assert (-1.3, 5.0) in got and (-1.3, -5.5) in got
    assert (-1.3, 5.5) not in got
    for x, y in got:
        assert OX <= x < OX + W * RES and OY <= y < OY + H * RES


def test_point_near_tried_candidate_is_excluded():
    # 試した候補 (-1.3,2.2) から 0.5 m 以内の 2 点（y=2.0・2.5）が外れ、y=1.5 は残る
    g = scene_grid()
    out = core.row_end_waypoints(g, panels_a(), CUR, DEST, [Pose(-1.3, 2.2, 0.0)], Params())
    got = xy(out)
    assert (-1.3, 2.0) not in got and (-1.3, 2.5) not in got
    assert (-1.3, 1.5) in got


def test_end_nearest_to_destination_comes_first():
    # 目的地を最小の端（y=-3.0 付近）へ移すと、最小の端の点が先になる
    g = scene_grid()
    out = core.row_end_waypoints(g, panels_a(), CUR, Pose(1.5, -3.0, 0.0), [], Params())
    assert xy(out) == MIN_END + MAX_END
    assert xy(out)[0] == (-1.3, -3.0)


def test_row_end_point_on_unknown_cell_is_returned():
    # 通り道の正面の点（-1.3,1.0）と前後の点のマスを分からないマス（-1）にする。
    # 分からないマスの上の点は捨てない（背面側が地図に見えていないのがこの直しの前提）。
    g = scene_grid()
    data = list(g.data)
    for y in (0.5, 1.0, 1.5):
        col = int((-1.3 - OX) / RES)
        row = int((y - OY) / RES)
        data[row * W + col] = -1
    g = Grid(RES, OX, OY, W, H, data)
    out = core.row_end_waypoints(g, panels_a(), CUR, DEST, [], Params())
    got = xy(out)
    assert got == MAX_END + MIN_END
    assert (-1.3, 1.0) in got


def test_point_exactly_at_range_is_included():
    # end_m=0.5・step 0.5・range 2.0: 距離 0.5・1.0・1.5・2.0 の 4 点。
    # ちょうど range の点（最大の端: y=0.4+2.0=2.4）は含める。
    g = scene_grid()
    out = core.row_end_waypoints(g, panels_a(), CUR, DEST, [],
                                 Params(explore_row_end_m=0.5, explore_row_step_m=0.5,
                                        explore_row_range_m=2.0))
    assert xy(out) == [(-1.3, 0.9), (-1.3, 1.4), (-1.3, 1.9), (-1.3, 2.4),
                       (-1.3, -2.9), (-1.3, -3.4), (-1.3, -3.9), (-1.3, -4.4)]


def test_row_params_move_the_points():
    # 値の通し: front_m を 2.0 にすると x=-2.3、end_m を 1.1 にすると最初の点が y=1.5
    g = scene_grid()
    out = core.row_end_waypoints(g, panels_a(), CUR, DEST, [],
                                 Params(explore_row_front_m=2.0))
    assert xy(out)[0] == (-2.3, 1.0)
    out2 = core.row_end_waypoints(g, panels_a(), CUR, DEST, [],
                                  Params(explore_row_end_m=1.1))
    assert xy(out2)[0] == (-1.3, 1.5)


# --- 状態機械（偽の th）---

def unknown_beyond(w, x_from=4.05):
    g = w.th.model.grid
    data = list(g.data)
    for row in range(g.height):
        for col in range(g.width):
            cx = g.origin_x + (col + 0.5) * g.resolution
            if cx >= x_from:
                data[row * g.width + col] = -1
    w.th.model.grid = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                           g.origin_yaw)


def goals(w):
    return [c for c in w.th.sent if c.command == "meas.goal"]


def test_back_visit_explores_via_row_end_point_first():
    # 盤 3 面の列（中心 (3,-2)(-1)(0)、幅 0.8・奥行き 2.0・正面は西）。背面側の立ち位置
    # (4.389,y) は地図の分からない所。列の端の見通しの点は前面 x=2.0 から 1.0 西で x=1.0、
    # 端 y=0.4 から 0.6 北で y=1.0。最初の背面側の訪問ではこれが最初の meas.goal。
    w = World([WPanel(3.0, -2.0, w=0.8, d=2.0),
               WPanel(3.0, -1.0, w=0.8, d=2.0),
               WPanel(3.0, 0.0, w=0.8, d=2.0)])
    unknown_beyond(w)

    def expand(model):
        # 列の端の見通しの点（1.0,1.0）に着たら背面側の地図が広がる
        if abs(model.x - 1.0) > 0.3 or abs(model.y - 1.0) > 0.3:
            return
        g = model.grid
        data = list(g.data)
        for row in range(g.height):
            for col in range(g.width):
                if g.origin_x + (col + 0.5) * g.resolution >= 4.05:
                    data[row * g.width + col] = 0
        model.grid = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                          g.origin_yaw)
    w.th.model.expand_fn = expand
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "SKIPPED", "no_mechanism", "front"),
        ("P002", "SKIPPED", "no_mechanism", "front"),
        ("P003", "SKIPPED", "no_mechanism", "front"),
        ("P003", "SKIPPED", "no_mechanism", "back"),
        ("P002", "SKIPPED", "no_mechanism", "back"),
        ("P001", "SKIPPED", "no_mechanism", "back"),
    ]
    gs = goals(w)
    # 立ち位置（正面 (1.611, y)・背面 (4.389, y)）でない最初の goal が最初の
    # 中継で、列の端の見通しの点 (1.0, 1.0) である
    wps = [g for g in gs if not (abs(g.x - 1.611) < 0.05 or abs(g.x - 4.389) < 0.05)]
    assert wps, "中継の目的地が出ていない"
    assert abs(wps[0].x - 1.0) < 0.05 and abs(wps[0].y - 1.0) < 0.05, (wps[0].x, wps[0].y)
    # 着いたあと地図が広がって背面側の立ち位置へ出し直している
    assert gs[-1].x > 4.3
    assert ("back" in [r[3] for r in w.results_side()])


# --- 列の端の裏側の点（§2.10・WP-AUTO-34）。期待値は場面から手で書く。---

WIDE_W = 190


def scene_grid_wide():
    # scene_grid と同じ盤・通り道に、裏側（x>0.45）まで地図を広げたもの。裏側は
    # 通り道の線（y=1.0）に沿った帯だけ空き、ほかは分からない（背面側が地図に
    # 見えていない場面）。
    data = [0] * (WIDE_W * H)
    all_p = panels_a() + panels_b()
    for r in range(H):
        for c in range(WIDE_W):
            cx, cy = OX + (c + 0.5) * RES, OY + (r + 0.5) * RES
            if any(-0.3 <= cx <= 0.3 and q.y - 0.4 <= cy <= q.y + 0.4 for q in all_p):
                data[r * WIDE_W + c] = 100
            elif cx > 0.45 and abs(cy - 1.0) > 0.15:
                data[r * WIDE_W + c] = -1
            elif c % 5 == 0 and r % 2 == 0:
                data[r * WIDE_W + c] = -1
    return Grid(RES, OX, OY, WIDE_W, H, data)


REACHED = Pose(-1.3, 1.0, 0.0)      # 通り道の正面の見通しの点（手で書いた既知の点）
DEST_BACK = Pose(1.3, 3.0, 0.0)     # 裏側の点から見て真北（yaw=+π/2）


def test_row_end_back_waypoint_is_behind_the_near_end_panel():
    # reached (-1.3,1.0) の列の向きの射影（-y で -1.0）に最も近い端の盤は y=0.0 の盤。
    # 背面の面（中心から正面の向きの逆へ奥行き/2=0.3 で x=0.3）からさらに 1.0 で x=1.3。
    # 列の向き・正面の向きは見通しの点と同じ。向きは目的地（真北）へ向く。
    pt = core.row_end_back_waypoint(scene_grid_wide(), panels_a(), REACHED, DEST_BACK, [], Params())
    assert pt is not None
    assert (round(pt.x, 3), round(pt.y, 3)) == (1.3, 1.0)
    assert abs(core.wrap_angle(pt.yaw - math.pi / 2.0)) < 1e-9


def test_row_end_back_waypoint_on_unknown_cell_is_returned():
    # 裏側の点のマスが分からないマスでも返す（背面側が地図に見えていないのが前提）。
    g = scene_grid_wide()
    data = list(g.data)
    col = int((1.3 - OX) / RES)
    row = int((1.0 - OY) / RES)
    data[row * WIDE_W + col] = -1
    g = Grid(RES, OX, OY, WIDE_W, H, data)
    pt = core.row_end_back_waypoint(g, panels_a(), REACHED, DEST_BACK, [], Params())
    assert pt is not None
    assert (round(pt.x, 3), round(pt.y, 3)) == (1.3, 1.0)


def test_row_end_back_waypoint_near_occupied_cell_is_none():
    # 裏側の点（1.3,1.0）から 0.5 m 先に塞がったマスを置く（explore_clear_m=0.95 以内）
    g = scene_grid_wide()
    data = list(g.data)
    col = int((1.3 - OX) / RES) + 10
    row = int((1.0 - OY) / RES)
    data[row * WIDE_W + col] = 100
    g = Grid(RES, OX, OY, WIDE_W, H, data)
    assert core.row_end_back_waypoint(g, panels_a(), REACHED, DEST_BACK, [], Params()) is None


def test_row_end_back_waypoint_outside_map_is_none():
    # 狭い地図（x の範囲 -3.0〜0.45）では裏側の点 x=1.3 は範囲の外
    assert core.row_end_back_waypoint(scene_grid(), panels_a(), REACHED, DEST_BACK, [], Params()) is None


def test_row_end_back_waypoint_near_tried_candidate_is_none():
    # 試した候補（1.3,1.4）から 0.4 m（explore_tried_m=0.5 以内）では出ない。1.0 m 先では出る
    g = scene_grid_wide()
    assert core.row_end_back_waypoint(g, panels_a(), REACHED, DEST_BACK,
                                      [Pose(1.3, 1.4, 0.0)], Params()) is None
    pt = core.row_end_back_waypoint(g, panels_a(), REACHED, DEST_BACK,
                                    [Pose(1.3, 2.0, 0.0)], Params())
    assert pt is not None
    assert (round(pt.x, 3), round(pt.y, 3)) == (1.3, 1.0)


def test_row_end_back_waypoint_uses_near_end_panel_depth():
    # 列の両端で奥行きを違う盤にする。y=0.0 の端の盤は奥行き 1.0 m（背面の面 x=0.5）、
    # y=-2.0 の端の盤は奥行き 0.6 m（背面の面 x=0.3）。近い側の奥行きが効く。
    panels = [Panel("A0", 0.0, -2.0, math.pi, 0.3, 0.8),
              Panel("A1", 0.0, -1.0, math.pi, 0.3, 0.8),
              Panel("A2", 0.0, 0.0, math.pi, 0.5, 0.8)]
    g = scene_grid_wide()
    pt = core.row_end_back_waypoint(g, panels, REACHED, DEST_BACK, [], Params())
    assert pt is not None
    assert (round(pt.x, 3), round(pt.y, 3)) == (1.5, 1.0)   # 0.5+1.0
    pt2 = core.row_end_back_waypoint(g, panels, Pose(-1.3, -3.0, 0.0), DEST_BACK, [], Params())
    assert pt2 is not None
    assert (round(pt2.x, 3), round(pt2.y, 3)) == (1.3, -3.0)   # 0.3+1.0


def road_band(w):
    # 裏側（x>=4.05）は通り道の線（y=1.0）に沿った帯だけ空き、ほかは分からない。
    # 裏側の点 (5.0,1.0) は帯の中（空き）で、偽の th が着ける。立ち位置 (4.389,y) は
    # 帯から離れて分からない所のまま（まだ中継が要る）。
    g = w.th.model.grid
    data = list(g.data)
    for row in range(g.height):
        for col in range(g.width):
            cx = g.origin_x + (col + 0.5) * g.resolution
            cy = g.origin_y + (row + 0.5) * g.resolution
            if cx >= 4.05:
                data[row * g.width + col] = 0 if abs(cy - 1.0) <= 0.25 else -1
    w.th.model.grid = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                           g.origin_yaw)


def expand_at_back(w):
    def fn(model):
        if abs(model.x - 5.0) > 0.3 or abs(model.y - 1.0) > 0.3:
            return
        g = model.grid
        data = list(g.data)
        for row in range(g.height):
            for col in range(g.width):
                if g.origin_x + (col + 0.5) * g.resolution >= 4.05:
                    data[row * g.width + col] = 0
        model.grid = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                          g.origin_yaw)
    w.th.model.expand_fn = fn


def wps_of(w):
    return [g for g in goals(w) if not (abs(g.x - 1.611) < 0.05 or abs(g.x - 4.389) < 0.05)]


def test_back_visit_explores_via_row_end_then_back_point():
    # 背面側の訪問: 列の端の見通しの点 (1.0,1.0) に着く（地図はまだ立ち位置を含まない）
    # → 列の端の裏側の点 (5.0,1.0) に着く（偽の th の地図を差し替えて立ち位置を空きにする）
    # → 立ち位置へ meas.goal。
    w = World([WPanel(3.0, -2.0, w=0.8, d=2.0),
               WPanel(3.0, -1.0, w=0.8, d=2.0),
               WPanel(3.0, 0.0, w=0.8, d=2.0)])
    unknown_beyond(w)
    road_band(w)
    expand_at_back(w)
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "SKIPPED", "no_mechanism", "front"),
        ("P002", "SKIPPED", "no_mechanism", "front"),
        ("P003", "SKIPPED", "no_mechanism", "front"),
        ("P003", "SKIPPED", "no_mechanism", "back"),
        ("P002", "SKIPPED", "no_mechanism", "back"),
        ("P001", "SKIPPED", "no_mechanism", "back"),
    ]
    wps = wps_of(w)
    assert len(wps) >= 2
    assert abs(wps[0].x - 1.0) < 0.05 and abs(wps[0].y - 1.0) < 0.05, (wps[0].x, wps[0].y)
    assert abs(wps[1].x - 5.0) < 0.05 and abs(wps[1].y - 1.0) < 0.05, (wps[1].x, wps[1].y)
    assert goals(w)[-1].x > 4.3


def test_back_point_none_goes_to_remaining_row_end_point():
    # 裏側の点（5.0,1.0）の近くに塞がったマスを置くと裏側の点は出ず、次は残りの列の端の
    # 見通しの点 (1.0,2.0)（(1.0,1.5) は試した見通しの点から 0.5 m）が出る。
    w = World([WPanel(3.0, -2.0, w=0.8, d=2.0),
               WPanel(3.0, -1.0, w=0.8, d=2.0),
               WPanel(3.0, 0.0, w=0.8, d=2.0)])
    unknown_beyond(w)
    road_band(w)
    g = w.th.model.grid
    data = list(g.data)
    col = int((5.5 - g.origin_x) / g.resolution)
    row = int((1.0 - g.origin_y) / g.resolution)
    data[row * g.width + col] = 100
    w.th.model.grid = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                           g.origin_yaw)
    w.to_select()
    w.start()
    w.until(lambda: len(wps_of(w)) >= 2)
    wps = wps_of(w)
    assert abs(wps[0].x - 1.0) < 0.05 and abs(wps[0].y - 1.0) < 0.05
    assert abs(wps[1].x - 1.0) < 0.05 and abs(wps[1].y - 2.0) < 0.05, (wps[1].x, wps[1].y)
    w.until_phase("FINISH")
    # 地図は広がらないので背面側の訪問は explore_max_goals で止まり no_path
    assert w.results_side()[3:] == [
        ("P003", "SKIPPED", "no_path", "back"),
        ("P002", "SKIPPED", "no_path", "back"),
        ("P001", "SKIPPED", "no_path", "back"),
    ]


def test_after_back_point_row_end_points_are_not_sent_again():
    # 裏側の点に着いたあと、まだ中継が要るときは境の候補か見通しの候補が出て、
    # 列の端の見通しの点（x=1.0 の点）は出ない。
    w = World([WPanel(3.0, -2.0, w=0.8, d=2.0),
               WPanel(3.0, -1.0, w=0.8, d=2.0),
               WPanel(3.0, 0.0, w=0.8, d=2.0)])
    unknown_beyond(w)
    road_band(w)

    def expand_patch(model):
        # 裏側の点 (5.0,1.0) に着いたら北側にだけ地図を広げる（立ち位置 (4.389,0) は
        # まだ分からない所。境の候補・見通しの候補は北の広がった所に出る）。
        if abs(model.x - 5.0) > 0.3 or abs(model.y - 1.0) > 0.3:
            return
        g = model.grid
        data = list(g.data)
        for row in range(g.height):
            for col in range(g.width):
                cx = g.origin_x + (col + 0.5) * g.resolution
                cy = g.origin_y + (row + 0.5) * g.resolution
                if cx >= 4.05 and cy >= 2.5:
                    data[row * g.width + col] = 0
        model.grid = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                          g.origin_yaw)
    w.th.model.expand_fn = expand_patch
    w.to_select()
    w.start()
    w.until(lambda: len(wps_of(w)) >= 3)
    wps = wps_of(w)
    assert abs(wps[0].x - 1.0) < 0.05 and abs(wps[0].y - 1.0) < 0.05
    assert abs(wps[1].x - 5.0) < 0.05 and abs(wps[1].y - 1.0) < 0.05
    nxt = wps[2]
    assert abs(nxt.x - 1.0) > 0.05, (nxt.x, nxt.y)   # 列の端の見通しの点は出ない（次は境の候補か見通しの候補）
    w.until_phase("FINISH")


def test_back_point_rejected_goes_to_remaining_row_end_point():
    # 裏側の点への meas.goal が corner_obstacle で断られたら、その点は試した候補に
    # 入り、次は残りの列の端の見通しの点 (1.0,2.0) へ進み、explore_max_goals で止まる。
    w = World([WPanel(3.0, -2.0, w=0.8, d=2.0),
               WPanel(3.0, -1.0, w=0.8, d=2.0),
               WPanel(3.0, 0.0, w=0.8, d=2.0)])
    unknown_beyond(w)
    road_band(w)
    model = w.th.model
    orig_reject = model._reject_by_state

    def reject(cmd, args):
        if cmd == "meas.goal" and abs(args.get("x", 0) - 5.0) < 0.05 and abs(args.get("y", 0) - 1.0) < 0.05:
            return "corner_obstacle"
        return orig_reject(cmd, args)
    model._reject_by_state = reject
    w.to_select()
    w.start()
    w.until(lambda: len(wps_of(w)) >= 3)
    wps = wps_of(w)
    assert abs(wps[0].x - 1.0) < 0.05 and abs(wps[0].y - 1.0) < 0.05
    assert abs(wps[1].x - 5.0) < 0.05 and abs(wps[1].y - 1.0) < 0.05
    assert abs(wps[2].x - 1.0) < 0.05 and abs(wps[2].y - 2.0) < 0.05, (wps[2].x, wps[2].y)
    w.until_phase("FINISH")
    assert w.results_side()[3:] == [
        ("P003", "SKIPPED", "no_path", "back"),
        ("P002", "SKIPPED", "no_path", "back"),
        ("P001", "SKIPPED", "no_path", "back"),
    ]


def test_back_point_on_unknown_cell_is_sent():
    # (a) 裏側の点のマスが分からないマス（地図の範囲の中）でも meas.goal が出る。
    # 本物の th は走りながら地図を広げて着く（sim で確認）。帯は無し（裏側は全部分からない）。
    w = World([WPanel(3.0, -2.0, w=0.8, d=2.0),
               WPanel(3.0, -1.0, w=0.8, d=2.0),
               WPanel(3.0, 0.0, w=0.8, d=2.0)])
    unknown_beyond(w)
    w.to_select()
    w.start()
    w.until(lambda: len(wps_of(w)) >= 2)
    wps = wps_of(w)
    assert abs(wps[0].x - 1.0) < 0.05 and abs(wps[0].y - 1.0) < 0.05
    assert abs(wps[1].x - 5.0) < 0.05 and abs(wps[1].y - 1.0) < 0.05, (wps[1].x, wps[1].y)
    w.until_phase("FINISH")


def test_back_point_is_sent_once_per_visit():
    # (b) 裏側の点 (5.0,1.0) が断られたあと、別の列の端の見通しの点に着いても
    # 裏側の点は出ない（訪問ごとに 1 回だけ）。次は残りの見通しの点 (1.0,3.0)
    # （(1.0,2.5) は試した見通しの点から 0.5 m）が出る。
    w = World([WPanel(3.0, -2.0, w=0.8, d=2.0),
               WPanel(3.0, -1.0, w=0.8, d=2.0),
               WPanel(3.0, 0.0, w=0.8, d=2.0)])
    unknown_beyond(w)
    road_band(w)
    model = w.th.model
    orig_reject = model._reject_by_state

    def reject(cmd, args):
        if cmd == "meas.goal" and abs(args.get("x", 0) - 5.0) < 0.05 and abs(args.get("y", 0) - 1.0) < 0.05:
            return "corner_obstacle"
        return orig_reject(cmd, args)
    model._reject_by_state = reject
    w.to_select()
    w.start()
    w.until(lambda: len(wps_of(w)) >= 4)
    wps = wps_of(w)
    assert abs(wps[0].x - 1.0) < 0.05 and abs(wps[0].y - 1.0) < 0.05
    assert abs(wps[1].x - 5.0) < 0.05 and abs(wps[1].y - 1.0) < 0.05
    assert abs(wps[2].x - 1.0) < 0.05 and abs(wps[2].y - 2.0) < 0.05
    assert abs(wps[3].x - 1.0) < 0.05 and abs(wps[3].y - 3.0) < 0.05, (wps[3].x, wps[3].y)
    assert not any(abs(g.x - 5.0) < 0.05 and abs(g.y - 2.0) < 0.05 for g in goals(w))
    w.until_phase("FINISH")


def unknown_from(w, x_from):
    g = w.th.model.grid
    data = list(g.data)
    for row in range(g.height):
        for col in range(g.width):
            cx = g.origin_x + (col + 0.5) * g.resolution
            if cx >= x_from:
                data[row * g.width + col] = -1
    w.th.model.grid = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                           g.origin_yaw)


def test_back_point_outside_map_is_not_sent():
    # (c) 盤 (8.5,0) の裏側の点は (10.5,1.1) で地図の範囲（x<10.0）の外。
    # 出ず、次は残りの列の端の見通しの点 (6.5,2.1) へ進む。
    w = World([WPanel(8.5, 0.0, d=2.0)])
    unknown_from(w, 9.0)
    w.to_select()
    w.start()
    w.until(lambda: len([g for g in goals(w)
                         if abs(g.x - 7.111) > 0.05 and abs(g.x - 9.889) > 0.05]) >= 2)
    wps = [g for g in goals(w) if abs(g.x - 7.111) > 0.05 and abs(g.x - 9.889) > 0.05]
    assert abs(wps[0].x - 6.5) < 0.05 and abs(wps[0].y + 1.1) < 0.05, (wps[0].x, wps[0].y)
    assert abs(wps[1].x - 6.5) < 0.05 and abs(wps[1].y + 2.1) < 0.05, (wps[1].x, wps[1].y)
    assert not any(g.x > 10.0 for g in goals(w))
    w.until_phase("FINISH")


def test_explore_max_goals_default_is_12():
    # WP-AUTO-33・34 で列の端の点（最大 6 個）と裏側の点が加わり、8 では足りない。
    assert Params().explore_max_goals == 12
    here = os.path.dirname(__file__)
    yml = os.path.join(here, "..", "..", "fk_bringup", "config", "params.yaml")
    text = open(yml, encoding="utf-8").read()
    assert "    explore_max_goals: 12\n" in text


def test_front_visit_explore_does_not_use_row_end_point():
    # 正面側の立ち位置は stand_margin_m=0.5 で西の (1.111,0)。そのまわり 0.6 m の空きを
    # 分からないマスにする（中継に入る。盤の面に近い所は空きのまま残し、盤の推定の
    # 向きが反転するのを避ける）。境の候補は出るが、列の端の見通しの点 ((1.0,±1.1))
    # は出ない。最初の waypoint が列の端の点でないことを縛る（正面側で
    # row_end_waypoints を使う誤りを検じる）。
    p = Params(mechanism_bypass=True, stand_margin_m=0.5)
    w = World([WPanel(3.0, 0.0, d=2.0)], params=p)
    g = w.th.model.grid
    data = list(g.data)
    for row in range(g.height):
        for col in range(g.width):
            cx = g.origin_x + (col + 0.5) * g.resolution
            cy = g.origin_y + (row + 0.5) * g.resolution
            # 塞がったマス（盤の中身）は残し、空きのマスだけ分からないマスにする
            if data[row * g.width + col] == 0 and math.hypot(cx - 1.111, cy) <= 0.6:
                data[row * g.width + col] = -1
    w.th.model.grid = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                           g.origin_yaw)
    w.to_select()
    w.start()
    w.until(lambda: any(abs(c.x - 1.111) > 0.05 and abs(c.y) > 0.05 for c in goals(w)))
    gs = goals(w)
    wps = [c for c in gs if abs(c.x - 1.111) > 0.05 or abs(c.y) > 0.05]
    first_wp = wps[-1]
    assert math.hypot(first_wp.x - 1.0, first_wp.y - 1.1) > 0.05
    assert math.hypot(first_wp.x - 1.0, first_wp.y + 1.1) > 0.05
    w.until_phase("FINISH")
