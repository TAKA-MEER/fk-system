"""WP-AUTO-27。奥行きの測れた盤を、測れていない推定で置き換えない（runner の置き換え）。

場面の道具は偽の ss と偽の th（DetailedDesign-auto.md §2.9）。
- A の背面側まで済ませて奥行きが測れたあと、別の盤 B の盤前で A の奥の対が
  結ばれない台帳（奥の線の中点の金具が増えて対の分け方が 1 通りに決まらない）
  になるとき、配信される配置図の A は測れたときの値のまま
- 前が測れていない盤は、作り直しで測れた盤になれば置き換わる（今までどおり）
"""
import math
from dataclasses import replace

from fk_auto.core import Params, SsLug
from fk_auto.fakes import scene_lug_responder
from test_runner_world import World

LUG_PARAMS = Params(mechanism_bypass=True)
# 背中合わせの 2 面（中心 (3,0) と (3,1.4)・幅 1.2・奥行き 1.0）。手前の金具 x=2.6・
# 奥の金具 x=3.4。
PANELS2 = [(3.0, 0.0, math.pi, 1.2, 1.0), (3.0, 1.4, math.pi, 1.2, 1.0)]
GRID2 = ((2.5, -0.6, 3.5, 1.95),)


def make_grid(rects=GRID2):
    w = h = 100
    res = 0.1
    ox, oy = -5.0, -5.0
    data = [0] * (w * h)
    for row in range(h):
        for col in range(w):
            cx, cy = ox + (col + 0.5) * res, oy + (row + 0.5) * res
            if any(x0 <= cx <= x1 and y0 <= cy <= y1 for (x0, y0, x1, y1) in rects):
                data[row * w + col] = 100
    from fk_auto.core import Grid
    return Grid(res, ox, oy, w, h, data)


def _with_extra_lug(resp, w, xy):
    """応答に地図の座標 (xy) の金具を足して返す（今の自己位置で機体基準に直す）。"""
    pose = w.pose()
    dx, dy = xy[0] - pose.x, xy[1] - pose.y
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    bx, by = c * dx + s * dy, -s * dx + c * dy
    return replace(resp, lugs=resp.lugs + (SsLug(bx, by, None, 0.9),))


def _by_id(w):
    return {p.panel_id: p for p in w.runner.get_layout().panels}


def test_measured_panel_kept_when_next_panel_recheck_unbinds_back_pair():
    """A の背面側まで測れたあと B の盤前で A の奥の対が結ばれなくなるとき、
    配置図の A は測れたときの値のまま（中心・奥行き・lugs）。"""
    w = World([], params=LUG_PARAMS)
    w.th.model.grid = make_grid()
    front = scene_lug_responder(w.pose, PANELS2, hide_back=True)
    all_lugs = scene_lug_responder(w.pose, PANELS2, hide_back=False)
    recheck = [0]

    def responder(rec):
        is_recheck = rec.azimuth_span_rad < 2 * math.pi - 1e-6
        if not is_recheck:
            return front(rec)
        recheck[0] += 1
        # A の背面側（2 回目）は全部返す -> A が測れる。
        # B の盤前（3 回目）は奥の線の中点の金具を足して A の奥の対を結べなくする。
        resp = (all_lugs if recheck[0] == 2 else front)(rec)
        if recheck[0] == 3:
            resp = _with_extra_lug(resp, w, (3.365, 0.0))
        return resp

    w.ss.responder = responder
    w.to_select()
    assert w.ids() == ["P001", "P002"]
    # A の背面側まで済ませる
    w.start(["P001"])
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "SKIPPED", "no_mechanism", "front"),
        ("P001", "SKIPPED", "no_mechanism", "back"),
    ]
    before = _by_id(w)["P001"]
    assert before.depth_measured and before.lugs == 4
    assert abs(before.x - 3.0) < 0.1 and abs(before.depth_m - 1.0) < 0.1
    # B の盤前を回す
    w.start(["P002"])
    w.until(lambda: ("P002", "SKIPPED", "no_mechanism", "front")
            in w.results_side())
    after = _by_id(w)["P001"]
    assert after.depth_measured
    assert (after.x, after.depth_m, after.lugs) == (before.x, before.depth_m, before.lugs)


def test_back_cur_judged_by_kept_measured_panel():
    """SURVEY で測れた深い盤について、正面側の作り直しで新しい推定が
    測れていないになっても前の値が残り、背面側の判定もその値で進む
    （top_not_found にならない）。"""
    w = World([], params=LUG_PARAMS)
    w.th.model.grid = make_grid(((2.0, -0.6, 4.0, 0.6),))
    panel = [(3.0, 0.0, math.pi, 1.2, 2.0)]
    front = scene_lug_responder(w.pose, panel, hide_back=True)
    all_lugs = scene_lug_responder(w.pose, panel, hide_back=False)

    def responder(rec):
        is_recheck = rec.azimuth_span_rad < 2 * math.pi - 1e-6
        if not is_recheck:
            return all_lugs(rec)      # SURVEY は全部見える -> 測れる
        # 盤前の作り直しは手前の金具だけ（奥の線の中点の金具も足して奥の対を
        # 結べなくする。台帳に入った中点が残るので推定は測れていないになる）
        return _with_extra_lug(front(rec), w, (3.865, 0.0))

    w.ss.responder = responder
    w.to_select()
    assert _by_id(w)["P001"].depth_measured
    w.start(["P001"])
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "SKIPPED", "no_mechanism", "front"),
        ("P001", "SKIPPED", "no_mechanism", "back"),
    ]
    pn = _by_id(w)["P001"]
    assert pn.depth_measured and pn.lugs == 4
    assert abs(pn.x - 3.0) < 0.1 and abs(pn.depth_m - 2.0) < 0.1


def test_unmeasured_panel_replaced_by_measured_survey_rescan():
    """前が測れていない盤は、作り直しで測れた盤になれば置き換わる（SURVEY）。"""
    w = World([], params=LUG_PARAMS)
    w.th.model.grid = make_grid()
    w.ss.responder = scene_lug_responder(w.pose, PANELS2, hide_back=True)
    w.to_select()
    before = _by_id(w)
    assert all(not p.depth_measured for p in before.values())
    w.ss.responder = scene_lug_responder(w.pose, PANELS2, hide_back=False)
    w.cmd("auto.rescan")
    w.until_phase("SELECT")
    after = _by_id(w)
    assert set(after) == set(before)
    assert all(p.depth_measured for p in after.values())
    assert all(p.lugs == 4 for p in after.values())
