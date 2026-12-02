"""WP-AUTO-10 状態機械（DetailedDesign-auto.md §2.6）。訪問（盤と側）で回す。"""
import math

import pytest

from fk_auto.core import Params
from fk_auto.fakes import FakeArm, SsResponse, scene_lug_responder
from test_runner_world import WPanel, World


def goals(w):
    return [c for c in w.th.sent if c.command == "meas.goal"]


# --- 回り込みの順 ---

def test_front_all_then_back_for_deep_panel_only():
    w = World([WPanel(3.0, 0.0, d=2.0), WPanel(5.0, 3.0, d=1.0)])
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    # 結果は正面側を両方回ったあと、背面側（2 m の盤だけ）が続く
    assert w.results_side() == [
        ("P001", "SKIPPED", "no_mechanism", "front"),
        ("P002", "SKIPPED", "no_mechanism", "front"),
        ("P001", "SKIPPED", "no_mechanism", "back"),
    ]
    gs = goals(w)
    assert len(gs) == 3
    assert gs[0].x < 3.0 and gs[1].x < 5.0      # 正面側の立ち位置
    assert gs[2].x > 3.0                          # 背面側の立ち位置（背面側は最後）


def test_back_visit_uses_arm_done_and_side_is_passed_to_arm():
    arm = FakeArm(work_ms=200)
    w = World([WPanel(3.0, 0.0, d=2.0)], mechanism=True, arm=arm)
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "DONE", "", "front"),
        ("P001", "DONE", "", "back"),
    ]
    assert arm.start_sides == ["front", "back"]


def test_back_is_queued_after_arm_space_blocked_too():
    arm = FakeArm(work_ms=200, outcome=("SKIPPED", "arm_space_blocked"))
    w = World([WPanel(3.0, 0.0, d=2.0)], mechanism=True, arm=arm)
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "SKIPPED", "arm_space_blocked", "front"),
        ("P001", "SKIPPED", "arm_space_blocked", "back"),
    ]


def test_shallow_panel_has_no_back_visit():
    w = World([WPanel(3.0, 0.0, d=1.0)])
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results_side() == [("P001", "SKIPPED", "no_mechanism", "front")]
    assert len(goals(w)) == 1


# --- 正面側に届かなかった盤には背面側を足さない ---

def test_no_back_when_front_at_panel_not_reached():
    w = World([WPanel(3.0, 0.0, d=2.0)])
    w.to_select()
    w.start()
    w.until_phase("RECHECK")
    w.ss.responder = lambda req: SsResponse("ss_rejected")   # 認識し直しに届かない
    w.until_phase("FINISH")
    assert w.results_side() == [("P001", "SKIPPED", "ss_failed", "front")]
    assert len(goals(w)) == 1


def test_back_skip_does_not_erase_front_result():
    # SURVEY では奥の金具が見えない（奥行きが分からない）。背面側の認識し直しでも
    # 奥の金具が見えなければ top_not_found で飛ばし、正面側の結果は消えない。
    w = World([WPanel(3.0, 0.0, d=2.0)])
    base = scene_lug_responder(w.pose, [(3.0, 0.0, math.pi, 1.0, 2.0)], hide_back=True)

    def responder(req):
        if w.pose().x > 3.0:      # 背面側では何も返さない
            return SsResponse("no_lugs", (), (req.azimuth_from_rad,), (req.azimuth_span_rad,))
        return base(req)

    w.ss.responder = responder
    w.to_select()
    assert w.runner.get_layout().panels[0].depth_measured is False
    w.start()
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "SKIPPED", "no_mechanism", "front"),
        ("P001", "SKIPPED", "top_not_found", "back"),
    ]


# --- 奥行きが測れていない盤 ---

def test_unmeasured_panel_back_measures_depth_and_centre():
    # SURVEY では奥の金具が見えないため奥行きが分からない（見当の奥行き）。
    # 背面側の認識し直しで奥の金具が見えれば、奥行きが測れ、中心も合う。
    w = World([WPanel(3.0, 0.0, d=1.86)])
    w.ss.responder = scene_lug_responder(w.pose, [(3.0, 0.0, math.pi, 1.0, 1.86)],
                                         hide_back=True)
    w.to_select()
    lay = w.runner.get_layout().panels[0]
    assert lay.depth_measured is False
    w.start()
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "SKIPPED", "no_mechanism", "front"),
        ("P001", "SKIPPED", "no_mechanism", "back"),
    ]
    lay = w.runner.get_layout().panels[0]
    assert lay.depth_measured is True
    assert lay.depth_m == pytest.approx(1.86)
    assert lay.x == pytest.approx(3.0) and lay.y == pytest.approx(0.0)
    assert lay.front_yaw == pytest.approx(math.pi)
    # 背面側の立ち位置は、奥行きが分からないときは panel_depth_max_m を仮定する
    # （正面の面から内向きに panel_depth_max_m ＋ stand 距離）
    gs = goals(w)
    assert len(gs) == 2
    assert gs[1].x > 3.0


# --- 入り直しで背面側の待ちを捨てる ---

def test_reentry_discards_back_wait():
    w = World([WPanel(3.0, 0.0, d=2.0), WPanel(5.0, 3.0, d=1.0)])
    w.to_select()
    w.start()
    w.until(lambda: any(r[3] == "front" for r in w.results_side()))
    assert w.runner._back_wait == ["P001"] or w.runner._back_wait  # 正面側の途中では待ちがある
    w.th.model.lose_localization()
    w.until_phase("REENTRY")
    assert w.runner._back_wait == []
