"""WP-AUTO-16 純関数 frontier_waypoints（§2.10）の試験。期待値は場面から手で書く。"""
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


def test_gap_1_5m_between_occupied_cells_yields_candidate_at_0_72_not_0_89():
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
    # 既定（0.72）でも同じ
    out_def = core.frontier_waypoints(g, (0.125, 1.0), dest, [], Params())
    assert any(round(p.x, 3) == 1.875 for p in out_def), xy(out_def)
    # 0.89 では切れ目の候補が 1 つも出ない（0.75 < 0.89 で外れる）
    p89 = dataclasses.replace(Params(), explore_clear_m=0.89)
    out89 = core.frontier_waypoints(g, (0.125, 1.0), dest, [], p89)
    assert not any(round(p.x, 3) == 1.875 for p in out89), xy(out89)
