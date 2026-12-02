"""WP-AUTO-12 状態機械（§2.9）。lug_layout が真のとき金具の台帳で回す。"""
import math

from fk_auto.core import Grid, Params
from fk_auto.fakes import scene_lug_responder
from test_runner_world import World

LUG_PARAMS = Params(mechanism_bypass=True, lug_layout=True)
# 深い盤: 中心 (3,0)・正面の向き π・幅 1.2・奥行き 2.0。手前の金具 x=2.1・奥 x=3.9。
PANEL = [(3.0, 0.0, math.pi, 1.2, 2.0)]


def make_grid(rects=((2.0, -0.6, 4.0, 0.6),)):
    w = h = 100
    res = 0.1
    ox, oy = -5.0, -5.0
    data = [0] * (w * h)   # 空き。盤の矩形だけ塞がっている
    for row in range(h):
        for col in range(w):
            cx, cy = ox + (col + 0.5) * res, oy + (row + 0.5) * res
            if any(x0 <= cx <= x1 and y0 <= cy <= y1 for (x0, y0, x1, y1) in rects):
                data[row * w + col] = 100
    return Grid(res, ox, oy, w, h, data)


def lug_world(hide_back=True, with_height=True, max_distance_m=None, false_lugs=()):
    w = World([], params=LUG_PARAMS)
    w.th.model.grid = make_grid()
    w.ss.responder = scene_lug_responder(w.pose, PANEL, hide_back=hide_back,
                                         with_height=with_height, max_distance_m=max_distance_m,
                                         false_lugs=false_lugs)
    return w


# 隣り合う 2 面（中心 (3,0) と (3,1.4)・幅 1.2・奥行き 1.0）。手前の金具 x=2.6・
# y=±0.5 と 1.4±0.5（隙間 0.4）。奥の金具 x=3.4。
PANELS2 = [(3.0, 0.0, math.pi, 1.2, 1.0), (3.0, 1.4, math.pi, 1.2, 1.0)]
GRID2 = ((2.5, -0.6, 3.5, 1.95),)


def two_panel_world(extra_recheck_lug=None):
    import math as _m
    from fk_auto.core import SsLug
    from fk_auto.fakes import SsResponse
    try:
        from dataclasses import replace
    except ImportError:
        raise
    w = World([], params=LUG_PARAMS)
    w.th.model.grid = make_grid(GRID2)
    base_front = scene_lug_responder(w.pose, PANELS2, hide_back=True)
    base_all = scene_lug_responder(w.pose, PANELS2, hide_back=False)

    def responder(rec):
        is_recheck = rec.azimuth_span_rad < 2 * _m.pi - 1e-6
        # extra の場面では奥の金具を返さない（見えた盤の数え方の変化だけを起こす）
        resp = (base_all if (is_recheck and extra_recheck_lug is None) else base_front)(rec)
        if is_recheck and extra_recheck_lug is not None:
            pose = w.pose()
            dx, dy = extra_recheck_lug[0] - pose.x, extra_recheck_lug[1] - pose.y
            c, s = _m.cos(pose.yaw), _m.sin(pose.yaw)
            bx, by = c * dx + s * dy, -s * dx + c * dy
            resp = replace(resp, lugs=resp.lugs + (SsLug(bx, by, None, 0.9),))
        return resp
    w.ss.responder = responder
    return w


def test_front_recheck_measures_neighbor_depth():
    # 正面側の RECHECK で隣の盤の奥の金具が見えると、配置図のその隣の盤の
    # depth_measured が真になる（今の盤だけを入れていたら落ちる）
    w = two_panel_world()
    w.to_select()
    layout = w.runner.get_layout()
    assert len(layout.panels) == 2
    assert all(not p.depth_measured for p in layout.panels)
    w.start(["P001"])
    w.until(lambda: w.results_side()[:1] == [("P001", "SKIPPED", "no_mechanism", "front")])
    layout = w.runner.get_layout()
    by_id = {p.panel_id: p for p in layout.panels}
    assert by_id["P002"].depth_measured
    assert by_id["P002"].lugs == 4


def test_disappeared_panel_stays_in_layout():
    # 作り直しで出なくなった盤（奥の金具が増えてどちらとも取れる区間になった）は、
    # 前の値のまま配置図に残る（選択と回る順・結果がその ID を持っているので消さない）
    w = two_panel_world(extra_recheck_lug=(2.6, 1.4))
    w.to_select()
    layout = w.runner.get_layout()
    assert len(layout.panels) == 2
    before = {p.panel_id: p for p in layout.panels}
    assert not before["P002"].depth_measured
    w.start(["P001"])
    w.until(lambda: w.results_side()[:1] == [("P001", "SKIPPED", "no_mechanism", "front")])
    layout = w.runner.get_layout()
    by_id = {p.panel_id: p for p in layout.panels}
    assert "P002" in by_id
    assert by_id["P002"].depth_measured == before["P002"].depth_measured
    assert by_id["P002"].lugs == before["P002"].lugs
    assert by_id["P002"].x == before["P002"].x


def test_survey_from_lugs_and_back_recheck_measures_depth():
    w = lug_world(hide_back=True)
    w.to_select()
    layout = w.runner.get_layout()
    assert len(layout.panels) == 1
    assert not layout.panels[0].depth_measured     # 奥の金具が見えていない
    assert layout.panels[0].lugs == 2
    w.start()
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "SKIPPED", "no_mechanism", "front"),
        ("P001", "SKIPPED", "no_mechanism", "back"),
    ]
    layout = w.runner.get_layout()
    assert layout.panels[0].depth_measured       # 背面側で奥の金具が見えた
    assert layout.panels[0].lugs == 4
    assert abs(layout.panels[0].depth_m - 2.0) < 0.1


def test_back_recheck_without_back_lugs_is_top_not_found():
    # 奥の金具が見える場面でない（からは見える側だけ返す場面: max_distance で奥だけ届かない）
    w = lug_world(hide_back=False, max_distance_m=0.1)
    w.to_select()
    # 全部届かないので配置図は空のまま終わる（金具が 1 つも無い）
    layout = w.runner.get_layout()
    assert layout.panels == []
    w.start.__self__  # noqa
    assert w.phase == "SELECT"


def test_id_carried_over_across_reestimate():
    w = lug_world(hide_back=True)
    w.to_select()
    pid_before = w.ids()
    assert pid_before == ["P001"]
    w.start()
    # 正面側の RECHECK で金具を足して作り直しても ID が変わらない
    w.until(lambda: ("P001", "SKIPPED") in [(r.panel_id, r.result)
                                            for r in w.runner.get_results()])
    assert w.ids() == ["P001"]
    w.until_phase("FINISH")
    assert all(r.panel_id == "P001" for r in w.runner.get_results())


def test_false_lug_on_non_panel_is_ignored():
    # 盤でない物の上の偽の金具（盤の奥の、内側が空きの場所）。盤は 1 枚だけ出る。
    w = lug_world(hide_back=False, false_lugs=[(4.5, 2.0), (4.5, 2.8)])
    w.to_select()
    layout = w.runner.get_layout()
    assert len(layout.panels) == 1
    assert layout.panels[0].panel_id == "P001"


def test_survey_without_height_still_builds_layout():
    w = lug_world(hide_back=True, with_height=False)
    w.to_select()
    layout = w.runner.get_layout()
    assert len(layout.panels) == 1
    assert layout.panels[0].top_height_m == 2.35
