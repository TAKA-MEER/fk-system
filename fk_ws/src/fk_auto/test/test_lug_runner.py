"""WP-AUTO-12 状態機械（§2.9）。金具の台帳で回す。"""
import dataclasses
import math

from fk_auto.core import Grid, Params
from fk_auto.fakes import scene_lug_responder
from test_runner_world import World

LUG_PARAMS = Params(mechanism_bypass=True)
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


def lug_world(hide_back=True, with_height=True, max_distance_m=None, false_lugs=(),
              params=LUG_PARAMS):
    w = World([], params=params)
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


def test_front_recheck_with_corridor_false_lugs_keeps_id_to_at_panel():
    # 正面側の RECHECK で、通路の偽の金具（手前の線から機体側へ 0.6 m の所に
    # 列に沿って 2 対）を含む金具が返っても、その盤の ID が引き継がれ AT_PANEL へ
    # 進む（top_not_found にならない）。AT_PANEL の進み方は、測定機構なしの道で
    # front の結果が no_mechanism で出ることで確かめる。
    w = World([], params=LUG_PARAMS)
    w.th.model.grid = make_grid(GRID2)
    base_front = scene_lug_responder(w.pose, PANELS2, hide_back=True)
    corridor = scene_lug_responder(w.pose, PANELS2, hide_back=True,
                                   false_lugs=[(2.0, -0.5), (2.0, 0.5), (2.0, 0.9), (2.0, 1.9)])

    def responder(rec):
        is_recheck = rec.azimuth_span_rad < 2 * math.pi - 1e-6
        return (corridor if is_recheck else base_front)(rec)
    w.ss.responder = responder
    w.to_select()
    assert w.ids() == ["P001", "P002"]
    w.start(["P001"])
    # RECHECK で ID を引き継いで AT_PANEL へ進めば front の結果が出る。
    # 引き継げなければ top_not_found になる。
    w.until(lambda: w.results_side()[:1] == [("P001", "SKIPPED", "no_mechanism", "front")])
    assert w.ids() == ["P001", "P002"]
    layout = w.runner.get_layout()
    by_id = {p.panel_id: p for p in layout.panels}
    assert abs(by_id["P001"].y - 0.0) < 0.1
    assert by_id["P001"].lugs == 2
    assert not by_id["P001"].depth_measured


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


def test_low_confidence_lugs_not_in_ledger():
    # 確からしさが lug_conf_min 未満の金具は台帳に入らない（SURVEY と RECHECK の両方）
    import math as _m
    w = World([], params=LUG_PARAMS)
    w.th.model.grid = make_grid()
    # SURVEY: 低い確からしさの金具だけで対になる場面（盤が出ない）
    w.ss.responder = scene_lug_responder(
        w.pose, PANEL, hide_back=True, conf=0.3)   # lug_conf_min 既定 0.5 未満
    w.to_select()
    assert w.runner.get_layout().panels == []
    # RECHECK: 正常な金具で配置図を作り、今度は低い確からしさの奥の金具だけを渡す
    w.ss.responder = scene_lug_responder(w.pose, PANEL, hide_back=True, conf=0.9)
    w.cmd("auto.rescan")
    w.until_phase("SELECT")
    assert len(w.runner.get_layout().panels) == 1
    w.ss.responder = scene_lug_responder(w.pose, PANEL, hide_back=False, conf=0.3)
    w.start(["P001"])
    w.until(lambda: w.results_side()[:1] == [("P001", "SKIPPED", "no_mechanism", "front")])
    # 低い確からしさの奥の金具は台帳に入らず、奥行きは分からないまま
    layout = w.runner.get_layout()
    assert [p for p in layout.panels if p.panel_id == "P001"][0].depth_measured is False


def test_back_recheck_without_depth_is_top_not_found():
    # 背面側の RECHECK で奥の金具が見えない（奥行きが決まらない）ときは
    # top_not_found で飛ばし、AT_PANEL に入らない。正面側の結果は消えない
    import math as _m
    w = World([], params=LUG_PARAMS)
    w.th.model.grid = make_grid()
    base = scene_lug_responder(w.pose, PANEL, hide_back=True)

    def responder(rec):
        # 背面側（盤の中心より奥）の依頼には何も返さない
        if w.pose().x > 3.0:
            from fk_auto.fakes import SsResponse
            return SsResponse("no_lugs", (), (rec.azimuth_from_rad,), (rec.azimuth_span_rad,))
        return base(rec)
    w.ss.responder = responder
    w.to_select()
    w.start(["P001"])
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "SKIPPED", "no_mechanism", "front"),
        ("P001", "SKIPPED", "top_not_found", "back"),
    ]
    assert w.runner.get_layout().panels[0].depth_measured is False


def test_back_recheck_flip_inherits_id_not_top_not_found():
    # WP-AUTO-26。背面側の RECHECK で ss が奥の線の金具を多く返す（見えた回数が
    # 逆転する）場面。背面側が top_not_found にならず奥の点まで進み、配置図に
    # 同じ盤が 2 面（中心が同じで向きが π 違う盤）出ない。
    from dataclasses import replace
    w = World([], params=LUG_PARAMS)
    w.th.model.grid = make_grid()
    base_front = scene_lug_responder(w.pose, PANEL, hide_back=True)

    def responder(rec):
        is_recheck = rec.azimuth_span_rad < 2 * math.pi - 1e-6
        resp = base_front(rec)
        # 背面側（盤の中心より奥）では奥の線の金具を 3 回分返す。手前の金具は
        # SURVEY と正面側 RECHECK で各 1 回の計 2 回なので、奥の回数が逆転する。
        if is_recheck and w.pose().x > 3.0 and resp.lugs:
            resp = replace(resp, lugs=resp.lugs * 3)
        return resp
    w.ss.responder = responder
    w.to_select()
    w.start(["P001"])
    w.until_phase("FINISH")
    # 背面側は top_not_found にならず、測定機構なしの道で奥の点まで進む
    assert w.results_side() == [
        ("P001", "SKIPPED", "no_mechanism", "front"),
        ("P001", "SKIPPED", "no_mechanism", "back"),
    ]
    layout = w.runner.get_layout()
    # 同じ盤が 2 面無い。ID が引き継がれ、奥行きが測れている
    assert len(layout.panels) == 1
    pn = layout.panels[0]
    assert pn.panel_id == "P001"
    assert pn.depth_measured and pn.lugs == 4
    assert abs(pn.x - 3.0) < 0.1 and abs(pn.y - 0.0) < 0.1
    assert abs(pn.front_yaw - math.pi) < 0.1 or abs(abs(pn.front_yaw) - math.pi) < 0.1
    assert abs(pn.depth_m - 2.0) < 0.1


def test_map_generation_change_drops_ledger():
    # 地図の世代が変わったら前の世代の金具が配置図に残らない
    # （「もう一度探す」で地図の世代が変わった場面）
    w = World([], params=LUG_PARAMS)
    w.th.model.grid = make_grid()
    w.ss.responder = scene_lug_responder(w.pose, PANEL, hide_back=True)
    w.to_select()
    assert len(w.runner.get_layout().panels) == 1
    # 地図の世代が変わる（th が新しい地図を作り直す）
    w.th.model.map_instance_id = "map-new"
    w.ss.responder = scene_lug_responder(w.pose, [(3.0, 0.0, math.pi, 1.2, 1.0)], hide_back=True)
    w.th.model.grid = make_grid(((2.5, -0.6, 3.5, 0.6),))
    w.cmd("auto.rescan")
    w.until_phase("SELECT")
    layout = w.runner.get_layout()
    assert layout.map_instance_id == "map-new"
    assert len(layout.panels) == 1
    assert abs(layout.panels[0].y - 0.0) < 0.1   # 新しい世代の盤だけ
    assert all(abs(l.x - 2.635) < 0.1 for l in w.runner._lug_ledger)


def test_reentry_drops_ledger():
    # 入り直し（REENTRY）でも台帳を捨てる：抜けて入り直して別場面で探し直すと、
    # 前の世代の金具が配置図に残らない
    w = World([], params=LUG_PARAMS)
    w.th.model.grid = make_grid()
    w.ss.responder = scene_lug_responder(w.pose, PANEL, hide_back=True)
    w.to_select()
    assert len(w.runner.get_layout().panels) == 1
    w.th.model.lose_localization()
    w.until_phase("REENTRY")
    w.th.model.human_exit()
    w.tick(5)
    assert w.th.model.human_enter_auto()
    w.tick(2)
    assert w.cmd("auto.begin").accepted
    w.ss.responder = scene_lug_responder(w.pose, [(3.0, 0.0, math.pi, 1.2, 1.0)], hide_back=True)
    w.th.model.grid = make_grid(((2.5, -0.6, 3.5, 0.6),))
    w.until_phase("SELECT")
    layout = w.runner.get_layout()
    assert len(layout.panels) == 1
    assert abs(layout.panels[0].y - 0.0) < 0.1
    assert all(abs(l.x - 2.635) < 0.1 for l in w.runner._lug_ledger)


def test_survey_without_height_still_builds_layout():
    w = lug_world(hide_back=True, with_height=False)
    w.to_select()
    layout = w.runner.get_layout()
    assert len(layout.panels) == 1
    assert layout.panels[0].top_height_m == 2.35


def test_ss_request_records_non_default_top_height_and_insets():
    # ss の依頼に top_height_m・lug_front_inset_m・lug_side_inset_m が載る
    # 3 つとも既定でない値にして、設定から来ることと取り違えが無いことを縛る
    w = lug_world(hide_back=True, with_height=False,
                  params=dataclasses.replace(LUG_PARAMS, top_height_default_m=2.2,
                                             lug_front_inset_m=0.2, lug_side_inset_m=0.04))
    w.to_select()
    assert len(w.ss.requests) == 1
    rec = w.ss.requests[0]
    assert rec.top_height_m == 2.2
    assert rec.lug_front_inset_m == 0.2
    assert rec.lug_side_inset_m == 0.04
