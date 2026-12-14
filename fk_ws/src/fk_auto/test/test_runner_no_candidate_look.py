"""WP-AUTO-35: 中継の候補が無いときの見回し（§2.10）。

開始の地図は LiDAR の死角で細い帯だけ（候補が立つ空きが無い）ものとして合成する。
旋回のあと地図を広げる場面は、偽の th の grid_after_turn（旋回が DONE で終わったら
与えた地図に差し替える選び）で作る。場面はすべて試験の中で合成した架空の値。
"""
import dataclasses
import math

from fk_auto.core import Grid, Params
from fk_auto.ports import ThResult
from test_runner_world import WPanel, World

# WPanel(3.0, 0.0)（正面 yaw=π・奥行き 0.6）の正面側の立ち位置（盤の東）。
STAND_X = 3.0 + 0.3 + Params().stand_distance_min_m + Params().stand_margin_m


def _grid_of(w):
    g = w.th.model.grid
    return Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height,
                list(g.data), g.origin_yaw)


def thin_grid(w):
    """細い帯だけ分かる地図: 盤の矩形（塞がったマス）は残し、残りは分からないマスにし、
    対角の細い帯（幅 1 マス）だけ空きにする。空きはどこも分からないマスから
    explore_clear_m 未満しか離れていないので、境の候補も見通しの候補も出ない。
    立ち位置も分からないマスの上で、まわり explore_known_m 以内に空きが無い。"""
    g = w.th.model.grid
    data = []
    for row in range(g.height):
        for col in range(g.width):
            cx = g.origin_x + (col + 0.5) * g.resolution
            cy = g.origin_y + (row + 0.5) * g.resolution
            old = g.data[row * g.width + col]
            if old >= 100:
                data.append(old)               # 盤の矩形は塞がったまま
            elif abs(cx - cy) < g.resolution:
                data.append(0)                 # 細い帯だけ空き
            else:
                data.append(-1)
    return Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                g.origin_yaw)


def intermediate_grid(w):
    """帯より広がった地図: x < 1.8 は空き（盤の矩形は塞がったまま）、東は分からない。
    立ち位置 (STAND_X, 0) はまだ分からない所だが、境の候補は出る大きさには広がっている。"""
    g = w.th.model.grid
    data = []
    for row in range(g.height):
        for col in range(g.width):
            cx = g.origin_x + (col + 0.5) * g.resolution
            old = g.data[row * g.width + col]
            if old >= 100:
                data.append(old)
            elif cx < 1.8:
                data.append(0)
            else:
                data.append(-1)
    return Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                g.origin_yaw)


def turns(w):
    return [c for c in w.th.sent if c.command == "meas.turn"]


def goals(w):
    return [c for c in w.th.sent if c.command == "meas.goal"]


def test_no_candidate_look_once_then_rebuilds_candidates_and_reaches_panel():
    """候補が無い地図から始め、旋回のあと地図が広がると、同じ目的地を出し直さず
    候補を作り直して中継を出し、そのあと立ち位置を出して盤にたどり着く（WP-AUTO-35）。"""
    w = World([WPanel(3.0, 0.0)])
    full = _grid_of(w)                         # 広がり切ったあとの地図（盤の矩形のみ塞がり）
    w.th.model.grid = thin_grid(w)
    w.th.model.grid_after_turn = intermediate_grid(w)

    def expand(model):
        # 中継に着く所まで来たら、残りの地図も広がる（列の切れ目を抜けた場面）
        if model.x >= 0.75:
            model.grid = full
    w.th.model.expand_fn = expand
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results() == [("P001", "SKIPPED", "no_mechanism")]   # 盤にたどり着いた
    ts = turns(w)
    assert len(ts) == 1
    assert abs(ts[0].angle_rad - math.radians(Params().look_turn_deg)) < 1e-9
    gs = goals(w)
    it = w.th.sent.index(ts[0])
    after = [c for c in w.th.sent[it + 1:] if c.command == "meas.goal"]
    assert after, "旋回のあとに meas.goal が出ていない"
    # 旋回のあとは立ち位置ではなく作り直した中継の候補が出る（出し直しではない）
    assert abs(after[0].x - STAND_X) > 0.05, after[0]
    # 中継に着いて地図が広がったあとは立ち位置が出て盤にたどり着く
    assert abs(gs[-1].x - STAND_X) < 0.05, gs[-1]


def test_no_candidate_look_after_expand_stand_becomes_free_sends_stand():
    """旋回のあと広がった地図で立ち位置が空きになっていれば、候補を作り直さず
    立ち位置を出す（今の explore の段の入り口と同じ判定）。"""
    w = World([WPanel(3.0, 0.0)])
    w.th.model.grid_after_turn = _grid_of(w)   # 旋回のあと全部分かる地図になる
    w.th.model.grid = thin_grid(w)
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results() == [("P001", "SKIPPED", "no_mechanism")]
    assert len(turns(w)) == 1
    gs = goals(w)
    assert len(gs) == 1 and abs(gs[0].x - STAND_X) < 0.05, gs


def test_no_candidate_look_exhausted_is_no_path_with_look_angles():
    """旋回しても地図が広がらなければ、look_max 回旋回したあと no_path で飛ばす。
    角度は 1 回目 look_turn_deg・2 回目 -2 × look_turn_deg。"""
    w = World([WPanel(3.0, 0.0)])
    w.th.model.grid = thin_grid(w)             # 広がる仕掛けは無い
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results() == [("P001", "SKIPPED", "no_path")]
    ts = turns(w)
    # WP-AUTO-36: no_path の訪問は終わりに 1 回だけ試し直す。各回 look_max 回旋回する
    assert len(ts) == 2 * Params().look_max
    assert abs(ts[0].angle_rad - math.radians(Params().look_turn_deg)) < 1e-9
    assert abs(ts[1].angle_rad - math.radians(-2.0 * Params().look_turn_deg)) < 1e-9
    assert abs(ts[2].angle_rad - math.radians(Params().look_turn_deg)) < 1e-9
    assert abs(ts[3].angle_rad - math.radians(-2.0 * Params().look_turn_deg)) < 1e-9
    assert goals(w) == []                      # 候補も立ち位置も出せていない


def test_no_candidate_look_rejected_is_no_path_immediately():
    """旋回を th が断ったら、その場で no_path（2 回目を回そうとしない）。"""
    w = World([WPanel(3.0, 0.0)])
    w.th.model.grid = thin_grid(w)
    model = w.th.model
    orig_reject = model._reject_by_state

    def reject(cmd, args):
        if cmd == "meas.turn":
            return "state_not_accepting"
        return orig_reject(cmd, args)
    model._reject_by_state = reject
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results() == [("P001", "SKIPPED", "no_path")]
    assert len(turns(w)) == 2       # 各回 1 回だけ（WP-AUTO-36 の試し直しで計 2 回）
    assert goals(w) == []


def test_no_candidate_look_cancelled_is_no_path_immediately():
    """旋回が取り消されたら、その場で no_path（2 回目を回そうとしない）。"""
    w = World([WPanel(3.0, 0.0)])
    w.th.model.grid = thin_grid(w)
    model = w.th.model
    orig_handle = model._handle

    def handle(cid, cmd, args):
        orig_handle(cid, cmd, args)
        if cmd == "meas.turn":
            model.out_results = [
                dataclasses.replace(r, result="CANCELLED") if r.command_id == cid else r
                for r in model.out_results]
    model._handle = handle
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results() == [("P001", "SKIPPED", "no_path")]
    assert len(turns(w)) == 2       # 各回 1 回だけ（WP-AUTO-36 の試し直しで計 2 回）
    assert goals(w) == []


def test_no_candidate_look_shares_count_with_path_unknown_look():
    """同じ訪問で path_unknown の見回しを 1 回使ったあとなら、候補が無いときの見回しは
    残りの 1 回だけ（look_max を共有する。3 回目を回さず no_path）。"""
    w = World([WPanel(3.0, 0.0)],
              th_kw=dict(yaw_blocked_yaw=0.0, yaw_blocked_tol_rad=0.1))
    w.th.model.grid = intermediate_grid(w)     # 最初は候補がある（中継が出る）
    w.to_select()
    w.start()
    # 中継の目的地が path_unknown で止まり、見回し 1 回目（+30°）のあと出し直される
    w.until(lambda: len(turns(w)) == 1 and len(goals(w)) == 2)
    # 出し直した目的地を th が受けて走り出した（NAV）のを確かめてから、盤の所の地図が
    # 細い帯だけの場面に変わる（中継に着いても、候補が立つ空きが無い地図になる）。
    # 走り出す前に変えると、その目的地自体が分からない所になって path_unknown に戻る。
    w.until(lambda: w.th.model.state in ("NAV", "ALIGN")
            and w.th.model.pending is not None)
    w.th.model.grid = thin_grid(w)
    w.until_phase("FINISH")
    assert w.results() == [("P001", "SKIPPED", "no_path")]
    ts = turns(w)
    # 各回 path_unknown 1 回 + 候補無し 1 回だけ。WP-AUTO-36 の試し直しでもう 1 回同じ回し方をする
    assert len(ts) == 2 * Params().look_max
    assert abs(ts[0].angle_rad - math.radians(Params().look_turn_deg)) < 1e-9
    assert abs(ts[1].angle_rad - math.radians(-2.0 * Params().look_turn_deg)) < 1e-9


def test_candidate_exists_sends_waypoint_without_turn():
    """候補がある地図では旋回せず、今までどおり中継を出す。"""
    w = World([WPanel(3.0, 0.0)])
    full = _grid_of(w)
    w.th.model.grid = intermediate_grid(w)

    def expand(model):
        if model.x >= 0.75:
            model.grid = full
    w.th.model.expand_fn = expand
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results() == [("P001", "SKIPPED", "no_mechanism")]
    assert turns(w) == []
    gs = goals(w)
    assert abs(gs[0].x - STAND_X) > 0.05       # 最初に出るのは中継の候補
    assert abs(gs[-1].x - STAND_X) < 0.05      # 最後は立ち位置
