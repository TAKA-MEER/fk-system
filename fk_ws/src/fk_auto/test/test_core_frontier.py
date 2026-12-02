"""WP-AUTO-16 純関数 frontier_waypoints（§2.10）の試験。期待値は場面から手で書く。
WP-AUTO-17: needs_explore（explore_known_m）・view_waypoints（見通しの候補）・計算の時間もここ。"""
import dataclasses
import math

from fk_auto import core
from fk_auto.core import Grid, Params, Pose

P = Params(explore_cluster_m=0.5, explore_clear_m=0.5,
           explore_min_move_m=0.5, explore_tried_m=0.5)


def grid(rows):
    """rows: 文字列の並び。'.'=空き '?'=分からない '#'=塞がっている。1 マス = 1.0 m、原点 (0,0)。"""
    data = []
    for r in rows:
        data.extend({".": 0, "?": -1, "#": 100}[ch] for ch in r)
    return Grid(1.0, 0.0, 0.0, len(rows[0]), len(rows), data)


def xy(poses):
    return [(round(p.x, 3), round(p.y, 3)) for p in poses]


def test_only_frontier_cells_are_candidates():
    # 左 3 列が空き、右 3 列が分からない。境は x=2 の列か地図の縁（x=0 の列）だけ。
    # 中の空き（x=1）は候補に含まれない。
    g = grid(["...???"] * 6)
    out = core.frontier_waypoints(g, (0.5, 0.5), Pose(5.5, 2.5, 0.0), [], P)
    got = xy(out)
    assert (2.5, 2.5) in got and (0.5, 2.5) in got
    assert (1.5, 2.5) not in got          # 中の空きマス（境でない）
    # 向きは目的地へ向く
    for p in out:
        assert abs(core.wrap_angle(p.yaw - math.atan2(2.5 - p.y, 5.5 - p.x))) < 1e-9


def test_occupied_near_candidate_excludes_it_unknown_does_not():
    # 境の列 x=2 の y=2（中心 2.5,2.5）のまわり 0.5 m に塞がったマス（1.5,2.5）がある候補は外す。
    # ほかの候補は残る。分からないマス（x>=3）は塞がったマスとして数えないので、
    # そのせいで外れる候補は無い。
    g = grid([
        "...???",
        "...???",
        ".#..??",
        "...???",
        "...???",
        "...???",
    ])
    out = core.frontier_waypoints(g, (0.5, 0.5), Pose(5.5, 2.5, 0.0), [], P)
    got = xy(out)
    assert (2.5, 2.5) not in got          # 塞がったマスがまわりにある
    assert (2.5, 1.5) in got              # 塞がったマスから 1.0 m 離れている
    assert (2.5, 3.5) in got


def test_order_is_current_to_candidate_plus_candidate_to_destination():
    # 1 行の地図。境の候補は (2.5,0.5) と縁の (0.5,0.5)。今の位置 (0.5,0.5)・目的地 (5.5,0.5) では
    # (2.5,0.5): 2.0 + 3.0 = 5.0、(0.5,0.5) は今の位置から 0.5 m 未満なので外れる（次の試験）。
    # 目的地を逆向きにすると順が変わることも確かめる。
    g = grid(["...???"] * 3)
    out = core.frontier_waypoints(g, (0.5, 0.5), Pose(5.5, 0.5, 0.0), [], P)
    # (1.5,0.5) と (2.5,0.5) は同点（1.0+4.0 = 2.0+3.0 = 5.0）で先頭 2 つになる
    assert set(xy(out)[:2]) == {(1.5, 0.5), (2.5, 0.5)}
    out2 = core.frontier_waypoints(g, (5.5, 0.5), Pose(0.5, 0.5, 0.0), [], P)
    # (0.5,0.5) は目的地そのもの（今の位置からは遠い）で先頭になる:
    # (0.5,0.5): 5.0 + 0.0 = 5.0、(2.5,0.5): 3.0 + 2.0 = 5.0。同点なので順は問わない。
    assert xy(out2)[0] == (0.5, 0.5)      # 目的地そのもの（5.0+0.0）が最短
    assert set(xy(out2)[:2]) == {(0.5, 0.5), (1.5, 0.5)}


def test_tried_candidate_within_tried_m_is_excluded():
    g = grid(["...???"] * 3)
    tried = [Pose(2.5, 1.5, 0.0)]
    out = core.frontier_waypoints(g, (0.5, 0.5), Pose(5.5, 1.5, 0.0), tried, P)
    got = xy(out)
    assert (2.5, 1.5) not in got          # 試した候補そのもの（0 m 以内）
    assert (2.5, 0.5) in got              # 1.0 m 離れている（tried_m=0.5 の外）
    # tried_m を 1.0 にすると 1.0 m 離れた候補も外れる（「以内は外す」）
    p2 = Params(explore_cluster_m=0.5, explore_clear_m=0.5,
                explore_min_move_m=0.5, explore_tried_m=1.0)
    got2 = xy(core.frontier_waypoints(g, (0.5, 0.5), Pose(5.5, 1.5, 0.0), tried, p2))
    assert (2.5, 0.5) not in got2


def test_candidate_closer_than_min_move_to_current_is_excluded():
    g = grid(["...???"])
    # 今の位置 (2.4,0.5) から境の候補 (2.5,0.5) は 0.1 m（min_move_m=0.5 未満）なので外れる
    out = core.frontier_waypoints(g, (2.4, 0.5), Pose(5.5, 0.5, 0.0), [], P)
    assert (2.5, 0.5) not in xy(out)


def test_cluster_picks_cell_closest_to_destination_and_no_frontier_returns_empty():
    # cluster_m=1.5 で境のマスを 1 つにまとめると、目的地に最も近い 1 マスだけが候補になる
    g = grid(["...???"] * 3)
    p = Params(explore_cluster_m=1.5, explore_clear_m=0.5,
               explore_min_move_m=0.5, explore_tried_m=0.5)
    out = core.frontier_waypoints(g, (0.5, 0.5), Pose(5.5, 2.5, 0.0), [], p)
    # 上下の縁のマスがつないで境は 1 まとまり。目的地に最も近い (2.5,2.5) だけが候補
    assert xy(out) == [(2.5, 2.5)]
    # 今の位置が候補の上にある候補は min_move 未満で外れる
    out2 = core.frontier_waypoints(g, (2.5, 2.5), Pose(5.5, 2.5, 0.0), [], p)
    assert (2.5, 2.5) not in xy(out2)


# --- needs_explore（中継に入る判定。§2.10）---

def test_needs_explore_unknown_stand_with_free_cell_within_known_m_does_not_enter():
    # 立ち位置のマスは分からない（x=3 の列）だが、空きのマス（x=2 の列の中心 2.5）から
    # 1.0 m（explore_known_m=1.0 の以内）にある。今いる所のまわりが分からないだけなので入らない。
    g = grid(["...???"] * 3)
    p = Params(explore_known_m=1.0)
    assert not core.needs_explore(g, Pose(3.5, 1.5, 0.0), p)


def test_needs_explore_unknown_stand_without_free_cell_within_known_m_enters():
    # 分からないマスに囲まれ、まわり 1.0 m 以内に空きが無い（壁で囲まれた分からない所）
    g = grid(["#####", "#???#", "#####"])
    p = Params(explore_known_m=1.0)
    assert core.needs_explore(g, Pose(2.5, 1.5, 0.0), p)
    # explore_known_m を大きくすると（10 m）まわりの空きではなく塞がったマスも数えないので
    # この地図に空きが無いため、やはり入る
    assert core.needs_explore(g, Pose(2.5, 1.5, 0.0), Params(explore_known_m=10.0))


def test_needs_explore_outside_map_enters():
    g = grid(["...???"] * 3)
    assert core.needs_explore(g, Pose(99.0, 1.5, 0.0), Params(explore_known_m=0.5))
    # 地図の中の空きのマスは入らない
    assert not core.needs_explore(g, Pose(0.5, 1.5, 0.0), Params(explore_known_m=0.5))


# --- view_waypoints（見通しの候補。§2.10）---

def _gap_grid():
    """1 マス 0.5 m、20×12。x=5 の壁（塞がった列）に幅 1.5 m の切れ目（y=2.5..4.0）。
    西（x>5）は分からない、東は空き。縁のマスは塞がったマスにする
    （縁の外の分からないマスで北や南の点が候補にならないように）。"""
    w, h = 20, 12
    data = [0] * (w * h)
    for r in range(h):
        for c in range(w):
            if c == 10:
                data[r * w + c] = -1 if r in (5, 6, 7) else 100
            elif c > 10:
                data[r * w + c] = -1
    for c in range(w):
        data[c] = 100
        data[(h - 1) * w + c] = 100
    for r in range(h):
        data[r * w] = 100
        data[r * w + w - 1] = 100
    return Grid(0.5, 0.0, 0.0, w, h, data)


def _view_params(**over):
    kw = dict(explore_clear_m=0.5, explore_view_step_m=0.5, explore_view_range_m=6.0,
              explore_view_rays=72, explore_view_min_cells=10,
              explore_min_move_m=0.5, explore_tried_m=0.5)
    kw.update(over)
    return Params(**kw)


def _find(poses, x, y):
    for i, p in enumerate(poses):
        if abs(p.x - x) < 0.01 and abs(p.y - y) < 0.01:
            return i
    return None


def test_view_candidate_in_front_of_gap_ranks_above_far_point():
    # 切れ目の正面の点 (4.75,3.25) は切れ目から見える分からないマスが多いので先頭。
    # 同じ y で遠い点 (1.25,3.25) より上位になる。間引きは別に縛るので sep=0.5 で回す。
    out = core.view_waypoints(_gap_grid(), (0.25, 3.25), Pose(8.0, 3.25, 0.0), [],
                              _view_params(explore_view_sep_m=0.5))
    near = _find(out, 4.75, 3.25)
    far = _find(out, 1.25, 3.25)
    assert near == 0
    assert far is not None and far > near
    # 向きは目的地へ向く
    assert abs(core.wrap_angle(out[0].yaw - math.atan2(3.25 - out[0].y, 8.0 - out[0].x))) < 1e-9


def test_view_rays_stop_at_occupied_cells_wall_beyond_is_not_counted():
    # 南の点 (4.75,0.75) は西へ壁（塞がったマス）で光線が止まる。向こうの分からない
    # マスは数えないので候補にならない（min_cells=10 未満）。
    out = core.view_waypoints(_gap_grid(), (0.25, 3.25), Pose(8.0, 3.25, 0.0), [], _view_params())
    assert _find(out, 4.75, 0.75) is None
    # 壁を無くすと（切れ目だけの壁でない地図）南の点からも分からないマスが見える:
    # 壁の列を全部分からないマスにすると南の点も候補になる
    g = _gap_grid()
    data = list(g.data)
    for r in range(g.height):
        data[r * g.width + 10] = -1
    g2 = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data, g.origin_yaw)
    out2 = core.view_waypoints(g2, (0.25, 3.25), Pose(8.0, 3.25, 0.0), [],
                               _view_params(explore_view_sep_m=0.5))
    assert _find(out2, 4.75, 1.25) is not None


def test_view_rays_stop_at_solid_wall_no_candidate_behind_it():
    # 切れ目の無い壁（塞がった列）の向こうは分からない所。東の点は壁で光線が止まるので
    # 見える分からないマスは 0 で、候補は 1 つも出ない。光線を止めなければ出てしまう。
    w, h = 20, 12
    data = [0] * (w * h)
    for r in range(h):
        for c in range(w):
            if c == 10:
                data[r * w + c] = 100
            elif c > 10:
                data[r * w + c] = -1
    for c in range(w):
        data[c] = 100
        data[(h - 1) * w + c] = 100
    for r in range(h):
        data[r * w] = 100
        data[r * w + w - 1] = 100
    g = Grid(0.5, 0.0, 0.0, w, h, data)
    out = core.view_waypoints(g, (0.25, 3.25), Pose(8.0, 3.25, 0.0), [], _view_params())
    assert out == []


def test_view_candidate_in_front_of_gap_beyond_map_edge_ranks_first():
    """地図の範囲の西の端が切れ目の途中にある場面（切れ目の向こうは範囲の外）。

    1 マス 0.5 m、12×12。西端の 2 列（x<1.0）が壁で、y=3.0..3.5 の 1 マスの切れ目だけ
    通る。西（x<0）は地図の範囲の外。縁のマスは塞がったマスにする。切れ目の正面の点
    (1.25,3.25) は切れ目を通って範囲の外の分からないマスを一番多く見るので 1 番目になる。
    """
    w, h = 12, 12
    data = [0] * (w * h)
    for r in range(h):
        for c in range(w):
            if c <= 1:
                data[r * w + c] = 0 if r == 6 else 100
            if r == 0 or r == h - 1 or c == w - 1:
                data[r * w + c] = 100
    g = Grid(0.5, 0.0, 0.0, w, h, data)
    out = core.view_waypoints(g, (4.75, 3.25), Pose(-2.0, 3.25, 0.0), [], _view_params())
    assert out, "切れ目の向こうが範囲の外でも候補が出ない"
    assert (round(out[0].x, 2), round(out[0].y, 2)) == (1.25, 3.25), [
        (round(p.x, 2), round(p.y, 2)) for p in out]


def test_view_candidates_are_separated_by_explore_view_sep_m():
    # 返る候補どうしが explore_view_sep_m（既定 1.5 m）以上離れている
    out = core.view_waypoints(_gap_grid(), (0.25, 3.25), Pose(8.0, 3.25, 0.0), [], _view_params())
    assert len(out) >= 2
    for i, a in enumerate(out):
        for b in out[i + 1:]:
            assert math.hypot(a.x - b.x, a.y - b.y) >= 1.5 - 1e-9, (a, b)


def test_view_min_cells_excludes_candidates_seeing_too_little():
    out = core.view_waypoints(_gap_grid(), (0.25, 3.25), Pose(8.0, 3.25, 0.0), [],
                              _view_params(explore_view_min_cells=100000))
    assert out == []


def test_view_and_frontier_within_time_budget_on_300x300_map():
    # 300×300 マス (0.05 m) の地図で、境の候補と見通しの候補を合わせて 0.2 s 以内（§2.10）。
    import time
    w = h = 300
    data = [0] * (w * h)
    for row in range(h):
        for col in range(w):
            cx, cy = (col + 0.5) * 0.05, (row + 0.5) * 0.05
            if 2 <= cx <= 13 and (2 <= cy <= 3 or 5 <= cy <= 6 or 8 <= cy <= 9):
                data[row * w + col] = 100
            if 10 <= cx < 10.2 and not (6.5 <= cy < 8.0):
                data[row * w + col] = 100
            if cx >= 10.2:
                data[row * w + col] = -1
    g = Grid(0.05, 0.0, 0.0, w, h, data)
    t0 = time.perf_counter()
    f = core.frontier_waypoints(g, (1.0, 7.0), Pose(12.0, 7.0, 0.0), [], Params())
    v = core.view_waypoints(g, (1.0, 7.0), Pose(12.0, 7.0, 0.0), [], Params())
    dt = time.perf_counter() - t0
    assert f and v
    assert dt < 0.2, f"{dt:.3f}s"


def test_gap_1_5m_between_occupied_cells_yields_candidate_at_0_72_not_0_95():
    # 幅 1.5 m の切れ目（盤と盤の間）が列の向こうへの唯一の通り道の場面。
    # 1 マス = 0.25 m。y=0.125 と y=1.875 の行が塞がり（面は y=0.25 と y=1.75 で 1.5 m 離れる）、
    # 中は空き、x>=2.0 の先は分からない。切れ目の中央のマス（y=0.875 / 1.125）の中心は
    # 両側の塞がったマスの中心から 0.75 m しかない。
    w, h = 12, 8
    data = [0] * (w * h)
    for row in range(h):
        for col in range(w):
            cx = (col + 0.5) * 0.25
            if cx >= 2.0:
                data[row * w + col] = -1
            elif row == 0 or row == h - 1:
                data[row * w + col] = 100
    g = Grid(0.25, 0.0, 0.0, w, h, data)
    dest = Pose(3.0, 1.0, 0.0)
    p72 = Params(explore_clear_m=0.72)
    out = core.frontier_waypoints(g, (0.125, 1.0), dest, [], p72)
    # 切れ目の中（x=1.875 の境）に候補が出る。両側の塞がったマスの中心から 0.75 m > 0.72
    assert any(round(p.x, 3) == 1.875 for p in out), xy(out)
    # 既定（0.95。WP-AUTO-17）では切れ目の中の候補が 1 つも出ない（0.75 < 0.95 で外れる）
    out_def = core.frontier_waypoints(g, (0.125, 1.0), dest, [], Params())
    assert not any(round(p.x, 3) == 1.875 for p in out_def), xy(out_def)
    # 0.89 でも同じ（0.75 < 0.89 で外れる）
    p89 = dataclasses.replace(Params(), explore_clear_m=0.89)
    out89 = core.frontier_waypoints(g, (0.125, 1.0), dest, [], p89)
    assert not any(round(p.x, 3) == 1.875 for p in out89), xy(out89)
