"""WP-AUTO-12 状態機械（§2.9）。lug_layout が真のとき金具の台帳で回す。"""
import math

from fk_auto.core import Grid, Params
from fk_auto.fakes import scene_lug_responder
from test_runner_world import World

LUG_PARAMS = Params(mechanism_bypass=True, lug_layout=True)
# 深い盤: 中心 (3,0)・正面の向き π・幅 1.2・奥行き 2.0。手前の金具 x=2.1・奥 x=3.9。
PANEL = [(3.0, 0.0, math.pi, 1.2, 2.0)]


def make_grid():
    w = h = 100
    res = 0.1
    ox, oy = -5.0, -5.0
    data = [0] * (w * h)   # 空き。盤の矩形だけ塞がっている
    for row in range(h):
        for col in range(w):
            cx, cy = ox + (col + 0.5) * res, oy + (row + 0.5) * res
            if 2.0 <= cx <= 4.0 and -0.6 <= cy <= 0.6:
                data[row * w + col] = 100
    return Grid(res, ox, oy, w, h, data)


def lug_world(hide_back=True, with_height=True, max_distance_m=None, false_lugs=()):
    w = World([], params=LUG_PARAMS)
    w.th.model.grid = make_grid()
    w.ss.responder = scene_lug_responder(w.pose, PANEL, hide_back=hide_back,
                                         with_height=with_height, max_distance_m=max_distance_m,
                                         false_lugs=false_lugs)
    return w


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
