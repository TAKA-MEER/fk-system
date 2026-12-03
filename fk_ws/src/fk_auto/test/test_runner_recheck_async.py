"""WP-AUTO-28 状態機械の試験。盤前の推定を頼む口（estimate_proxy）を渡したときの待ち方。

場面はすべて試験の中で合成した架空の値。World の盤は無い（金具の場面は
test_lug_runner の PANEL を使う）。
"""
import math

from fk_auto.core import Params
from fk_auto.fakes import FakeEstimateProxy, NeverEstimateProxy, scene_lug_responder
from test_lug_runner import PANEL, make_grid
from test_runner_world import World

LUG_PARAMS = Params(mechanism_bypass=True)


def async_world(proxy, **param_over):
    p = Params(mechanism_bypass=True, **param_over)
    w = World([], params=p, estimate_proxy=proxy)
    w.th.model.grid = make_grid()
    w.ss.responder = scene_lug_responder(w.pose, PANEL, hide_back=True)
    return w


def to_recheck(w):
    w.to_select()
    before = list(w.runner.get_layout().panels)
    assert len(before) == 1 and not before[0].depth_measured
    w.start(["P001"])
    w.until(lambda: w.phase == "RECHECK" and w.runner._estimate_proxy.submitted)
    return before


def test_waits_in_recheck_then_same_result():
    proxy = FakeEstimateProxy(delay_polls=3)
    w = async_world(proxy)
    before = to_recheck(w)
    # 返るまでの間、RECHECK のまま・配置図は変わらず・gate_reason は空
    w.tick(3)
    assert w.phase == "RECHECK"
    assert w.runner.get_state().gate_reason == ""
    assert list(w.runner.get_layout().panels) == before
    assert w.results_side() == []
    # 返ったら今までと同じ（AT_PANEL へ進み、測定機構なしの道で結果が出る）
    w.until(lambda: w.results_side()[:1] == [("P001", "SKIPPED", "no_mechanism", "front")])
    assert w.ids() == ["P001"]


def test_pause_during_wait_discards_late_result():
    proxy = FakeEstimateProxy()          # 手動で complete するまで返らない
    w = async_world(proxy)
    before = to_recheck(w)
    w.th.model.human_jog()
    w.until_phase("PAUSED")
    proxy.complete()                     # 遅れて返った結果
    w.tick(5)
    assert w.phase == "PAUSED"
    assert list(w.runner.get_layout().panels) == before
    assert w.results_side() == []
    # 再開しても古い結果は使われない（段の頭から依頼し直す。配置図は変わらない）
    assert w.cmd("auto.run").accepted
    w.until_phase("RECHECK")
    w.tick(5)
    assert w.phase == "RECHECK"
    assert list(w.runner.get_layout().panels) == before
    assert w.results_side() == []


def test_abort_during_wait_discards_late_result():
    proxy = FakeEstimateProxy()
    w = async_world(proxy)
    before = to_recheck(w)
    assert w.cmd("auto.abort").accepted
    w.until_phase("SELECT")
    proxy.complete()
    w.tick(5)
    assert w.phase == "SELECT"
    assert list(w.runner.get_layout().panels) == before
    assert w.results_side() == []


def test_reentry_during_wait_discards_late_result():
    proxy = FakeEstimateProxy()
    w = async_world(proxy)
    before = to_recheck(w)
    w.th.model.lose_localization()
    w.until_phase("REENTRY")
    proxy.complete()
    w.tick(5)
    assert w.phase == "REENTRY"
    assert list(w.runner.get_layout().panels) == before
    assert w.results_side() == []


def test_halt_during_wait_discards_late_result():
    proxy = FakeEstimateProxy()
    w = async_world(proxy)
    before = to_recheck(w)
    # RECHECK（th は WAIT）では昇降機の見張りが走らないため、止める口 (_halt) を直接呼ぶ
    from fk_auto.core import HaltEvent, classify_halt
    w.runner._halt(classify_halt(HaltEvent.LIFT_OR_ARM_UNREADABLE))
    proxy.complete()
    w.tick(5)
    assert w.phase == "HALTED"
    assert list(w.runner.get_layout().panels) == before
    assert w.results_side() == []


def test_timeout_is_top_not_found_and_late_result_discarded():
    proxy = NeverEstimateProxy()
    w = async_world(proxy, estimate_timeout_s=1.0)
    before = to_recheck(w)
    w.until(lambda: w.results_side()[:1] == [("P001", "SKIPPED", "top_not_found", "front")])
    proxy.complete()                     # 遅れて返った結果は捨てる
    w.tick(10)
    assert w.results_side() == [("P001", "SKIPPED", "top_not_found", "front")]
    assert list(w.runner.get_layout().panels) == before


def test_result_for_a_different_visit_is_discarded():
    # 頼んだときと違う訪問（盤）に結果を当てない。盤を差し替えて返っても配置図は変わらない
    proxy = FakeEstimateProxy()
    w = async_world(proxy)
    before = to_recheck(w)
    w.runner._cur = "P999"
    proxy.complete()
    w.tick(2)
    assert w.phase == "RECHECK"
    assert list(w.runner.get_layout().panels) == before
    assert w.results_side() == []


def test_result_after_map_change_is_discarded():
    # 待つ間に地図の ID が変わったら、遅れて返った結果を使わない（配置図は変わらず、盤前の作業へ進まない）
    proxy = FakeEstimateProxy()
    w = async_world(proxy)
    before = to_recheck(w)
    w.runner._layout_map_id = "map-changed"
    proxy.complete()
    w.tick(5)
    assert w.phase == "RECHECK"
    first = 1
    assert w.runner._recheck_pending is None or w.runner._recheck_pending.handle != first
    assert list(w.runner.get_layout().panels) == before
    assert w.results_side() == []


class RaisingEstimateProxy(FakeEstimateProxy):
    """推定が例外を投げる口。poll は (True, 例外) を返す（実際のスレッドの口と同じ形）。"""

    def poll(self, handle):
        if handle in self._jobs:
            try:
                self._jobs[handle][0]()
            except Exception as e:      # noqa: BLE001
                return (True, e)
        return (True, None)


def test_estimate_exception_skips_visit_as_top_not_found():
    def boom():
        raise RuntimeError("estimate failed")

    proxy = RaisingEstimateProxy()
    w = async_world(proxy)
    before = to_recheck(w)
    # 頼まれた仕事を例外を投げるものに差し替える
    for h in list(proxy._jobs):
        proxy._jobs[h][0] = boom
    w.until(lambda: w.results_side()[:1] == [("P001", "SKIPPED", "top_not_found", "front")])
    assert list(w.runner.get_layout().panels) == before
