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


def test_candidates_are_downhill_of_frontier_not_frontier_cells():
    # 左 3 列が空き、右 3 列が分からない（WP-AUTO-18）。候補は境のマスそのものではなく、
    # 境から空きの側へ下がった、境でない空きのマス（x=1 の列・縁でない行）。境の列
    # (x=2.5) でも地図の縁 (x=0.5) でもない。分からないマス（x>=3 の列の中心 3.5）から
    # すべて explore_clear_m=0.5 以上（実際は 2.0 m）離れている。
    g = grid(["...???"] * 6)
    out = core.frontier_waypoints(g, (0.5, 0.5), Pose(5.5, 2.5, 0.0), [], P)
    got = set(xy(out))
    assert got == {(1.5, 1.5), (1.5, 2.5), (1.5, 3.5), (1.5, 4.5)}
    for x, y in got:
        assert x != 2.5 and x != 0.5          # 境のマスでも縁でもない
        assert math.hypot(x - 3.5, 0.0) >= 0.5
    # 向きは目的地へ向く
    for p in out:
        assert abs(core.wrap_angle(p.yaw - math.atan2(2.5 - p.y, 5.5 - p.x))) < 1e-9


def test_candidates_stay_clear_of_occupied_and_unknown_cells():
    # 塞がったマス（中心 1.5,2.5）のまわり 0.5 m の候補は外れる。分からないマスからも
    # explore_clear_m 未満の候補は外れる。候補はそのどちらからも 0.5 m 以上離れる。
    g = grid([
        "...???",
        "...???",
        ".#..??",
        "...???",
        "...???",
        "...???",
    ])
    out = core.frontier_waypoints(g, (0.5, 0.5), Pose(5.5, 2.5, 0.0), [], P)
    for p in out:
        assert math.hypot(p.x - 1.5, p.y - 2.5) > 0.5          # 塞がったマスから
        assert math.hypot(p.x - 3.5, p.y - 2.5) >= 0.5        # 分からないマスから
    # 塞がったマスに隣接する内側のマス (1.5,2.5) は塞がったマスそのものなので候補でない
    assert (1.5, 2.5) not in set(xy(out))


def test_border_with_unseen_occupied_beyond_keeps_candidates_clear_of_it():
    # 境の先（分からない列の次）0.5 m に見えていない塞がったマスがある場面（WP-AUTO-18）。
    # 1 マス 1.0 m、10×10。cols 0-3 が空き、col 4 が分からない、col 5 が塞がり、
    # cols 6-9 が分からない。候補は分からない列（中心 4.5）からも塞がったマス
    # （中心 5.5）からも explore_clear_m=0.95 以上離れるので、発進前の確認の
    # 距離 0.689 m よりも離れている。境のマス（中心 3.5）は候補にしない。
    w = 10
    data = []
    for r in range(10):
        row = []
        for c in range(10):
            row.append(0 if c <= 3 else 100 if c == 5 else -1)
        data.extend(row)
    g = Grid(1.0, 0.0, 0.0, w, 10, data)
    out = core.frontier_waypoints(g, (0.5, 4.5), Pose(9.5, 4.5, 0.0), [], Params())
    assert out
    occ_cx, occ_cy = 5.5, 4.5
    for p in out:
        assert p.x != 3.5                       # 境のマスそのものは候補でない
        assert math.hypot(p.x - occ_cx, p.y - occ_cy) >= 0.689
        assert math.hypot(p.x - 4.5, p.y - 4.5) >= 0.95 - 1e-9   # 分からないマスから


def test_order_is_current_to_candidate_plus_candidate_to_destination():
    # 6×6 の地図。候補は (1.5,1.5)〜(1.5,4.5)。今の位置 (0.5,0.5)・目的地 (5.5,5.5) での
    # スコアは候補ごとに (今の位置→候補) + (候補→目的地)。y が小さいほど先になる。
    g = grid(["...???"] * 6)
    out = core.frontier_waypoints(g, (0.5, 0.5), Pose(5.5, 5.5, 0.0), [], P)
    assert xy(out) == [(1.5, 1.5), (1.5, 2.5), (1.5, 3.5), (1.5, 4.5)]
    # 順はスコアの小さい順になる（目的地を逆側にすると逆に近い候補が先になる）
    out2 = core.frontier_waypoints(g, (5.5, 5.5), Pose(0.5, 5.5, 0.0), [], P)
    # (1.5,4.5): 4.12 + 1.0 = 5.12 と最も小さい（目的地に近い候補が先になる）
    assert xy(out2)[0] == (1.5, 4.5)


def test_tried_candidate_within_tried_m_is_excluded():
    g = grid(["...???"] * 6)
    tried = [Pose(1.5, 2.5, 0.0)]
    out = core.frontier_waypoints(g, (0.5, 0.5), Pose(5.5, 2.5, 0.0), tried, P)
    got = set(xy(out))
    assert (1.5, 2.5) not in got               # 試した候補そのもの（0 m 以内）
    assert (1.5, 1.5) in got                   # 1.0 m 離れている（tried_m=0.5 の外）
    assert (1.5, 3.5) in got
    # tried_m を 1.0 にすると 1.0 m 離れた候補も外れる（「以内は外す」）
    p2 = Params(explore_cluster_m=0.5, explore_clear_m=0.5,
                explore_min_move_m=0.5, explore_tried_m=1.0)
    got2 = set(xy(core.frontier_waypoints(g, (0.5, 0.5), Pose(5.5, 2.5, 0.0), tried, p2)))
    assert (1.5, 1.5) not in got2 and (1.5, 3.5) not in got2
    assert (1.5, 4.5) in got2                  # 2.0 m 離れている


def test_candidate_closer_than_min_move_to_current_is_excluded():
    g = grid(["...???"] * 6)
    # 今の位置 (1.4,2.5) から候補 (1.5,2.5) は 0.1 m（min_move_m=0.5 未満）なので外れる
    out = core.frontier_waypoints(g, (1.4, 2.5), Pose(5.5, 2.5, 0.0), [], P)
    assert (1.5, 2.5) not in set(xy(out))
    assert (1.5, 1.5) in set(xy(out))          # 1.0 m 離れている


def test_cluster_picks_cell_closest_to_destination():
    # cluster_m=1.5 で境のマスを 1 つにまとめると候補は 1 つになる。目的地に最も近い
    # 境のマス（中心 2.5,2.5）から下がった (1.5,2.5)（縁の行なので (1.5,1.5) になる）。
    g = grid(["...???"] * 3)
    p = Params(explore_cluster_m=1.5, explore_clear_m=0.5,
               explore_min_move_m=0.5, explore_tried_m=0.5)
    out = core.frontier_waypoints(g, (0.5, 0.5), Pose(5.5, 2.5, 0.0), [], p)
    assert xy(out) == [(1.5, 1.5)]


def test_no_candidate_within_view_range_excludes_that_frontier():
    # 置き場が境から explore_view_range_m 以内に出ない境は候補にしない。range を 0.5 m に
    # すると、境（x=2 の列）から置き場（x=1 の列の中心）までの 1.0 m が範囲の外で、
    # 候補は 1 つも出ない。
    g = grid(["...???"] * 6)
    p = Params(explore_cluster_m=0.5, explore_clear_m=0.5, explore_min_move_m=0.5,
               explore_tried_m=0.5, explore_view_range_m=0.5)
    assert core.frontier_waypoints(g, (0.5, 0.5), Pose(5.5, 2.5, 0.0), [], p) == []


# --- 地図の範囲の外は分からないマス（§2.10・WP-AUTO-24）---

def test_outside_map_is_unknown_empty_map_frontier_candidate_stays_clear_of_edge():
    # 全部空きの地図（16x16、1 マス 0.25 m、4.0x4.0 m）。分からないマス・塞がった
    # マスが地図の中に無いので、範囲の外を数えなければ縁のマスも「離れている」
    # ことになってしまう。距離はマスの中心どうしで数える（_near_bits）。
    # 東の縁から 1 マスの内側（列 14 の中心 x=3.625）は、範囲の外のマスの中心
    # （x=4.125）から 0.5 m しかなく explore_clear_m=0.95 未満なので候補にならない。
    # 候補になるのは範囲の外のマスの中心から 0.95 m 以上のマスで、東から見ると
    # 列 12 の中心 x=3.125（外の中心から 1.0 m）が一番外側のもの。境（東の列の
    # 中心 x=3.875、行 7 の中心 y=1.875）から下がった候補はそこ。
    g = Grid(0.25, 0.0, 0.0, 16, 16, [0] * (16 * 16))
    out = core.frontier_waypoints(g, (0.125, 1.875), Pose(5.0, 2.0, 0.0), [], Params())
    assert xy(out) == [(3.125, 1.875)]
    for p in out:
        # 範囲の外のマスの中心（-0.125 / 4.125）から 0.95 m 以上離れている
        d_outside = min(p.x - (-0.125), 4.125 - p.x, p.y - (-0.125), 4.125 - p.y)
        assert d_outside >= 0.95 - 1e-9
    assert (3.625, 1.875) not in set(xy(out))    # 縁から 1 マスの内側は外の中心から 0.5 m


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


def test_view_candidates_stay_clear_of_unknown_cells():
    # WP-AUTO-18: 分からないマスから explore_clear_m 未満の点は見通しの候補にならない。
    # 切れ目の正面の点 (4.75,3.25) は分からないマスの中心（5.25,3.25）から 0.5 m。
    # explore_clear_m=0.5（ちょうど）では候補に残り、0.75 では外れる。
    out05 = core.view_waypoints(_gap_grid(), (0.25, 3.25), Pose(8.0, 3.25, 0.0), [],
                                _view_params(explore_view_sep_m=0.5))
    assert _find(out05, 4.75, 3.25) is not None
    out075 = core.view_waypoints(_gap_grid(), (0.25, 3.25), Pose(8.0, 3.25, 0.0), [],
                                 _view_params(explore_clear_m=0.75, explore_view_sep_m=0.5))
    assert _find(out075, 4.75, 3.25) is None
    for p in out075:
        # 分からないマスの中心（5.25,3.25 ほか）から 0.75 m 以上離れている
        assert math.hypot(p.x - 5.25, p.y - 3.25) >= 0.75 - 1e-9


def test_view_candidates_stay_clear_of_outside_map_on_empty_map():
    # WP-AUTO-24: 全部空きの地図（16x16、1 マス 0.25 m）でも、範囲の外は
    # 分からないマスなので、縁に近い見通しの候補は外れる。見通しの候補は
    # explore_view_step_m=0.5 の格子の点で拾う（中心 x=0.125, 0.625, 1.125, ...）。
    # x=0.625 の点は範囲の外のマスの中心（x=-0.125）から 0.75 m で、x=1.125 の点は
    # 1.25 m。explore_clear_m=0.95 なので前者は外れ、後者は候補になりうる。
    # 範囲の外を数えない形に戻すと x=0.625 の点も候補になって落ちる。
    g = Grid(0.25, 0.0, 0.0, 16, 16, [0] * (16 * 16))
    p = Params(explore_view_sep_m=0.0, explore_view_min_cells=10)
    out = core.view_waypoints(g, (0.125, 0.625), Pose(5.0, 2.0, 0.0), [], p)
    assert _find(out, 0.625, 1.125) is None
    assert _find(out, 0.125, 1.125) is None
    assert _find(out, 1.125, 1.125) is not None
    for q in out:
        d_outside = min(q.x - (-0.125), 4.125 - q.x, q.y - (-0.125), 4.125 - q.y)
        assert d_outside >= 0.95 - 1e-9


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


def _time_both(g, current_xy, dest):
    """境の候補と見通しの候補を両方出す時間（候補が無い場合は失敗させる）。"""
    import time
    t0 = time.perf_counter()
    f = core.frontier_waypoints(g, current_xy, dest, [], Params())
    v = core.view_waypoints(g, current_xy, dest, [], Params())
    assert f and v
    return time.perf_counter() - t0


def test_view_and_frontier_within_time_budget_on_300x300_map():
    # 300×300 マス (0.05 m) の地図で、境の候補と見通しの候補を合わせて回帰の見張りとして
    # 0.5 s 以内（runner_stall_ms の値）。中継の候補は今も状態機械の中で呼ぶので、これを超えると
    # 生存確認が止まる。負荷で揺れるため 0.2 s の目安では縛らない（WP-AUTO-28 の追加）。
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
    # 3 回のうち一番速いものを取る（混雑した機械での単発計測の揺れを避ける。閾値は同じ）
    dt = min(_time_both(g, (1.0, 7.0), Pose(12.0, 7.0, 0.0)) for _ in range(3))
    assert dt < 0.5, f"{dt:.3f}s"


def test_view_and_frontier_within_time_budget_on_dense_frontier_map():
    # 境のマスが多い地図（実際の 270×275 マス・0.05 m。縁を乱した中央の空き領域が 1/3 くらい、
    # その中に分からない穴が数十個、幅 1.5 m の通路を数本）で、境の候補と見通しの候補を
    # 合わせて 0.15 s 以内（WP-AUTO-18）。境のマスが多いと、候補ごとのまわりの走査では
    # 時間に収まらない（300×300 の試験では境のマスが少なく検出できない）。
    import random
    import time
    rng = random.Random(42)
    w, h = 270, 275
    res = 0.05
    data = [-1] * (w * h)
    free = [[False] * w for _ in range(h)]
    cx0, cy0 = 6.5, 6.875
    ax, ay = 3.0, 4.6
    rowjit = [rng.uniform(-0.35, 0.35) for _ in range(h)]
    coljit = [rng.uniform(-0.35, 0.35) for _ in range(w)]
    for row in range(h):
        y = (row + 0.5) * res
        for col in range(w):
            x = (col + 0.5) * res
            v = ((x - cx0) / ax) ** 2 + ((y - cy0) / ay) ** 2
            if v < 1.0 + rowjit[row] * 0.3 + coljit[col] * 0.3:
                free[row][col] = True
    for (y0, y1, x0, x1) in [(2.0, 3.5, 3.0, 10.0), (6.0, 7.5, 3.0, 10.0),
                             (10.0, 11.5, 3.0, 10.0), (2.0, 11.5, 5.75, 7.25)]:
        for row in range(h):
            y = (row + 0.5) * res
            if not (y0 <= y < y1):
                continue
            for col in range(w):
                x = (col + 0.5) * res
                if x0 <= x < x1:
                    free[row][col] = True
    for row in range(h):
        for col in range(w):
            if free[row][col]:
                data[row * w + col] = 0
    for _ in range(80):
        hr = rng.randrange(5, h - 15)
        hc = rng.randrange(5, w - 15)
        hh = rng.randrange(4, 12)
        hw = rng.randrange(4, 12)
        for row in range(hr, min(hr + hh, h)):
            for col in range(hc, min(hc + hw, w)):
                if data[row * w + col] == 0:
                    data[row * w + col] = -1
    for row in range(60, 110):
        data[row * w + 100] = 100
    for col in range(150, 200):
        data[200 * w + col] = 100
    g = Grid(res, 0.0, 0.0, w, h, data)
    # 3 回のうち一番速いものを取る（混雑した機械での単発計測の揺れを避ける。閾値は同じ）
    dt = min(_time_both(g, (4.0, 6.9), Pose(12.0, 6.9, 0.0)) for _ in range(3))
    assert dt < 0.15, f"{dt:.3f}s"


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
    # WP-AUTO-18: 候補は境のマス（x=1.875）ではなく、空きの側へ下がったマス。
    # (1.375, 0.875) は分からない列の中心（2.125）から 0.75 m、塞がった行の中心
    # （y=0.125 / 1.875）から 0.75 m で、どちらも 0.72 m 以上離れている。
    assert any(round(p.x, 3) == 1.375 for p in out), xy(out)
    assert not any(round(p.x, 3) == 1.875 for p in out), xy(out)
    # 既定（0.95）では、切れ目の内側のどの候補も塞がった行から 0.75 m しか離れず、
    # 候補が 1 つも出ない（WP-AUTO-17 の意図。狭い所に中継を置かない）。
    out_def = core.frontier_waypoints(g, (0.125, 1.0), dest, [], Params())
    assert out_def == []
    # 0.89 でも同じ（0.75 < 0.89 で外れる）
    p89 = dataclasses.replace(Params(), explore_clear_m=0.89)
    out89 = core.frontier_waypoints(g, (0.125, 1.0), dest, [], p89)
    assert out89 == []
