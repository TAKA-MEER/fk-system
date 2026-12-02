"""奥行きが測れていない盤の試験（金具の道。DetailedDesign-auto.md §2.9）。

- SURVEY で奥の金具が見えなければ depth_measured が偽の配置図になること
- 背面側の RECHECK で奥の金具が見えれば depth_measured が真になること
- ss が依頼を断ったときの survey_reason / 飛ばす理由が今までどおりなこと
"""
import math

import pytest

from fk_auto import core
from fk_auto.fakes import SsResponse, scene_lug_responder
from test_runner_world import WPanel, World


def _lug_world(hide_back=True, depth=0.86, width=1.0):
    w = World([WPanel(3.0, 0.0, w=width, d=depth)])
    panels = [(3.0, 0.0, math.pi, width, depth)]
    w.ss.responder = scene_lug_responder(w.pose, panels, hide_back=hide_back)
    return w


def test_survey_with_only_front_lugs_has_unmeasured_depth():
    w = _lug_world(hide_back=True)
    w.to_select()
    panels = w.runner.get_layout().panels
    assert len(panels) == 1
    assert panels[0].depth_measured is False
    assert panels[0].lugs == 2


def test_survey_with_all_lugs_has_measured_depth():
    w = _lug_world(hide_back=False)
    w.to_select()
    panels = w.runner.get_layout().panels
    assert len(panels) == 1
    assert panels[0].depth_measured is True
    assert panels[0].lugs == 4


def test_back_recheck_with_back_lugs_measures_depth():
    w = _lug_world(hide_back=True, depth=2.0)
    w.to_select()
    assert w.runner.get_layout().panels[0].depth_measured is False
    w.start()
    w.until_phase("FINISH")
    panel = w.runner.get_layout().panels[0]
    assert panel.depth_measured is True
    assert panel.lugs == 4


def test_survey_ss_rejected_appears_as_survey_reason():
    """ss が依頼を断った（reason ss_rejected）: SURVEY は今の作りのまま survey_reason に出る。"""
    w = World([WPanel(3.0, 0.0)])
    w.ss.responder = lambda req: SsResponse("ss_rejected")
    w.to_select()
    assert w.runner.get_layout().survey_reason == "ss_rejected"
    assert w.runner.get_layout().panels == []


def test_recheck_ss_rejected_skips_with_ss_failed():
    """RECHECK で ss_rejected は飛ばす（ss_failed）。"""
    w = World([WPanel(3.0, 0.0)])
    w.to_select()
    w.start()
    w.until_phase("RECHECK")
    w.ss.responder = lambda req: SsResponse("ss_rejected")
    w.until_phase("FINISH")
    assert w.results() == [("P001", "SKIPPED", "ss_failed")]


def test_panels_without_lugs_give_empty_layout():
    """ss が盤の矩形だけ返し金具を返さない場面では、配置図は空になる（矩形の道は無い）。"""
    w = World([WPanel(3.0, 0.0)])
    w.to_select()
    # World の偽物は金具も返すので、ここでは金具なしの応答に置き換える
    w2 = World([WPanel(3.0, 0.0)])
    orig = w2.respond

    def responder(req):
        r = orig(req)
        from dataclasses import replace
        return replace(r, lugs=())

    w2.ss.responder = responder
    w2.to_select()
    assert w2.runner.get_layout().panels == []
