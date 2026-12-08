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
