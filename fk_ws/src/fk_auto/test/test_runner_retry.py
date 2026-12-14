"""WP-AUTO-45（DetailedDesign-auto.md §2.11）。飛ばした訪問の試し直し。"""
import dataclasses
import logging
import math

import pytest

from fk_auto import core
from fk_auto.fakes import FakeArm
from fk_auto.runner import logger as runner_logger
from test_runner_world import WPanel, World


class _LogCapture(logging.Handler):
    def __init__(self):
        super().__init__(level=logging.INFO)
        self.messages = []

    def emit(self, record):
        self.messages.append(record.getMessage())



def goals(w):
    return [c for c in w.th.sent if c.command == "meas.goal"]


def no_path_wait(w, panel_id, side="front"):
    w.until(lambda: (panel_id, "SKIPPED", "no_path", side) in w.results_side())


def test_retry_after_map_expands_measures_and_replaces_result():
    """① 最初の盤は地図の外で no_path。2 面目を回るうちに道が開け、終わりに試し直して測れる。"""
    retry_events = []
    w = World([WPanel(3.0, 0.0), WPanel(5.0, 3.0)], mechanism=True,
              arm=FakeArm(work_ms=200),
              diag=lambda kind, data: retry_events.append((kind, data)))
    w.to_select()
    w.start()
    w.until(lambda: w.th.model.state == "NAV")
    w.th.model.set_blocked(True)                # 最初の盤へは経路が引けない
    no_path_wait(w, "P001")
    w.th.model.set_blocked(False)               # 2 面目を回るうちに地図が広がった
    capture = _LogCapture()
    old_level = runner_logger.level
    runner_logger.addHandler(capture)
    runner_logger.setLevel(logging.INFO)
    try:
        w.until_phase("FINISH")
    finally:
        runner_logger.removeHandler(capture)
        runner_logger.setLevel(old_level)
    # 試し直しの結果が前の no_path を置き換える（同じ盤の結果は 1 つだけ）
    assert w.results_side() == [
        ("P001", "DONE", "", "front"),
        ("P002", "DONE", "", "front"),
    ]
    # meas.goal: P001 の初回・P002・P001 の試し直し の 3 回
    assert len(goals(w)) == 3
    retry_logs = [m for m in capture.messages if "試し直" in m]
    assert len(retry_logs) == 1 and "P001/front(no_path)" in retry_logs[0]
    assert [(kind, target["reason"]) for kind, data in retry_events if kind == "retry_skipped"
            for target in data["targets"]] == [("retry_skipped", "no_path")]


def test_retry_still_no_path_finishes_with_single_result_and_one_retry():
    """② 試し直しでも解けない: FINISH し、結果は no_path が 1 つ／盤（試し直しは 1 回だけ）。"""
    w = World([WPanel(3.0, 0.0), WPanel(5.0, 3.0)])
    w.to_select()
    w.start()
    w.until(lambda: w.th.model.state == "NAV")
    w.th.model.set_blocked(True)                # ずっと経路が引けない
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "SKIPPED", "no_path", "front"),
        ("P002", "SKIPPED", "no_path", "front"),
    ]
    # meas.goal: 各盤の初回 1 回＋試し直し 1 回 = 4 回（何度も試し直さない）
    assert len(goals(w)) == 4


def test_stand_blocked_is_retried_after_other_panel_and_measures():
    """stand_blocked の床がほかの盤を回る間に空き、試し直しで測れる。"""
    w = World([WPanel(3.0, 0.0), WPanel(5.0, 3.0)], mechanism=True,
              arm=FakeArm(work_ms=200))
    w.to_select()
    stand_x = 3.0 - 0.3 - 0.389
    grid = w.th.model.grid
    data = list(grid.data)
    col, row = int((stand_x + 10.0) / 0.1), int(10.0 / 0.1)
    blocked_index = row * grid.width + col
    data[blocked_index] = 100
    w.th.model.grid = core.Grid(grid.resolution, grid.origin_x, grid.origin_y,
                                grid.width, grid.height, data)
    w.start()
    w.until(lambda: ("P001", "SKIPPED", "stand_blocked", "front") in w.results_side())
    # 試験の偽の地図を更新する（runner の判定は本番のまま）。
    data[blocked_index] = 0
    w.th.model.grid = core.Grid(grid.resolution, grid.origin_x, grid.origin_y,
                                grid.width, grid.height, data)
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "DONE", "", "front"),
        ("P002", "DONE", "", "front"),
    ]
    assert len(goals(w)) == 2


def test_stand_blocked_still_blocked_is_retried_only_once():
    """stand_blocked が続いても 1 回だけ再訪し、結果は 1 つ。"""
    w = World([WPanel(3.0, 0.0), WPanel(5.0, 3.0)])
    w.to_select()
    stand_x = 3.0 - 0.3 - 0.389                 # P001 の正面側の立ち位置（手で求めた値）
    g = w.th.model.grid
    data = list(g.data)
    col, row = int((stand_x + 10.0) / 0.1), int((0.0 + 10.0) / 0.1)
    data[row * g.width + col] = 100
    w.th.model.grid = core.Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data)
    w.start()
    capture = _LogCapture()
    old_level = runner_logger.level
    runner_logger.addHandler(capture)
    runner_logger.setLevel(logging.INFO)
    try:
        w.until_phase("FINISH")
    finally:
        runner_logger.removeHandler(capture)
        runner_logger.setLevel(old_level)
    retry_logs = [message for message in capture.messages if "試し直" in message]
    assert len(retry_logs) == 1 and "P001/front(stand_blocked)" in retry_logs[0]
    assert w.results_side() == [
        ("P001", "SKIPPED", "stand_blocked", "front"),
        ("P002", "SKIPPED", "no_mechanism", "front"),
    ]
    assert len(goals(w)) == 1                   # 立ち位置判定で止まり、目的地は P002 だけ


class _RetryEstimateProxy:
    """RECHECK 1 回目を空にし、2 回目の推定だけ指定の変化を加える偽物。"""

    def __init__(self, update=None):
        self.update = update
        self.jobs = {}
        self.calls = 0

    def submit(self, fn):
        handle = len(self.jobs) + 1
        self.jobs[handle] = [fn, None]
        return handle

    def poll(self, handle):
        fn, result = self.jobs[handle]
        if result is None:
            self.calls += 1
            result = [] if self.calls == 1 else fn()
            if self.calls == 2 and self.update is not None:
                result = self.update(result)
            self.jobs[handle][1] = result
        return True, result


def _world_with_first_top_not_found(update=None, unmeasured=False):
    proxy = _RetryEstimateProxy(update)
    w = World([WPanel(3.0, 0.0, unmeasured=unmeasured), WPanel(5.0, 3.0)],
              mechanism=True, arm=FakeArm(work_ms=200), estimate_proxy=proxy)
    w.to_select()
    if unmeasured:
        w.runner._core_panels["P001"] = dataclasses.replace(
            w.runner._core_panels["P001"], depth_measured=False)
    w.start()
    w.until(lambda: ("P001", "SKIPPED", "top_not_found", "front") in w.results_side())
    return w


def test_top_not_found_is_retried_when_centre_moves_enough():
    def moved(panels):
        return [dataclasses.replace(p, x=p.x + 0.11) if p.panel_id == "P001" else p
                for p in panels]

    w = _world_with_first_top_not_found(moved)
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "DONE", "", "front"),
        ("P002", "DONE", "", "front"),
    ]
    assert len(goals(w)) == 3


def test_top_not_found_is_not_retried_when_estimate_is_unchanged():
    w = _world_with_first_top_not_found()
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "SKIPPED", "top_not_found", "front"),
        ("P002", "DONE", "", "front"),
    ]
    assert len(goals(w)) == 2


@pytest.mark.parametrize("change", ["yaw", "depth"])
def test_top_not_found_is_retried_for_yaw_or_depth_change_only(change):
    def changed(panels):
        out = []
        for panel in panels:
            if panel.panel_id == "P001":
                if change == "yaw":
                    panel = dataclasses.replace(
                        panel, front_yaw=core.wrap_angle(panel.front_yaw + math.radians(11)))
                else:
                    panel = dataclasses.replace(panel, depth_measured=True)
            out.append(panel)
        return out

    w = _world_with_first_top_not_found(changed, unmeasured=(change == "depth"))
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "DONE", "", "front"),
        ("P002", "DONE", "", "front"),
    ]
    assert len(goals(w)) == 3


def test_top_not_found_small_yaw_change_across_pi_is_not_retried():
    def near_wrap(panels):
        return [dataclasses.replace(p, x=p.x + 0.01, front_yaw=math.radians(-179))
                if p.panel_id == "P001" else p for p in panels]

    w = World([WPanel(3.0, 0.0, yaw=math.radians(179)), WPanel(5.0, 3.0)],
              mechanism=True, arm=FakeArm(work_ms=200),
              estimate_proxy=_RetryEstimateProxy(near_wrap))
    w.to_select()
    w.start()
    w.until(lambda: ("P001", "SKIPPED", "top_not_found", "front") in w.results_side())
    w.until_phase("FINISH")
    assert w.results_side()[0] == ("P001", "SKIPPED", "top_not_found", "front")
    assert len(goals(w)) == 2


def test_arm_space_blocked_is_not_retried():
    arm = FakeArm(work_ms=200, outcome=("SKIPPED", "arm_space_blocked"))
    w = World([WPanel(3.0, 0.0), WPanel(5.0, 3.0)], mechanism=True, arm=arm)
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "SKIPPED", "arm_space_blocked", "front"),
        ("P002", "SKIPPED", "arm_space_blocked", "front"),
    ]
    assert len(goals(w)) == 2


def test_back_stand_blocked_retry_measures_and_replaces_unreached_corners():
    arm = FakeArm(work_ms=200)
    w = World([WPanel(3.0, 0.0, d=2.0)], mechanism=True, arm=arm)
    w.to_select()
    panel = w.runner._core_panels["P001"]
    back = core.back_stand_pose(panel, w.p.panel_depth_max_m,
                                w.p.stand_distance_min_m, w.p.stand_margin_m)
    grid = w.th.model.grid
    col = int((back.x - grid.origin_x) / grid.resolution)
    row = int((back.y - grid.origin_y) / grid.resolution)
    blocked_index = row * grid.width + col
    data = list(grid.data)
    data[blocked_index] = 100
    w.th.model.grid = core.Grid(grid.resolution, grid.origin_x, grid.origin_y,
                                grid.width, grid.height, data)
    def reopen_after_retry(model):
        if ("P001", "back") in w.runner._retry_retried:
            data[blocked_index] = 0
            model.grid = core.Grid(grid.resolution, grid.origin_x, grid.origin_y,
                                   grid.width, grid.height, data)

    w.th.model.expand_fn = reopen_after_retry
    w.start()
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "DONE", "", "front"),
        ("P001", "DONE", "", "back"),
    ]
    assert arm.start_sides == ["front", "back"]
    assert len(goals(w)) == 2


def test_top_not_found_skip_snapshot_is_cleared_on_reselect():
    w = _world_with_first_top_not_found()
    w.until_phase("FINISH")
    w.start()
    w.until_phase("FINISH")
    assert len(goals(w)) == 4                  # 新しい回だけ。前回の top_not_found は試さない
    assert w.results_side() == [
        ("P001", "DONE", "", "front"),
        ("P002", "DONE", "", "front"),
    ]


def test_reselect_and_start_clears_retry_marker():
    """④ 人が選び直して「開始」すると、新しい回でまた 1 回試し直せる。"""
    w = World([WPanel(3.0, 0.0)])
    w.to_select()
    w.start()
    w.until(lambda: w.th.model.state == "NAV")
    w.th.model.set_blocked(True)
    w.until_phase("FINISH")                     # 初回＋試し直しの 2 回とも no_path
    assert w.results_side() == [("P001", "SKIPPED", "no_path", "front")]
    assert len(goals(w)) == 2
    w.start()                                   # 選び直して開始（新しい回。塞がったまま）
    w.until(lambda: w.th_cmds().count("meas.abort") >= 3)   # 新しい回の初回も no_path
    w.th.model.set_blocked(False)               # 道が開けた
    w.until_phase("FINISH")
    assert w.results_side() == [("P001", "SKIPPED", "no_mechanism", "front")]
    #meas.goal: 前の回 2 回＋新しい回の初回と試し直し 2 回 = 4 回
    assert len(goals(w)) == 4


def test_back_no_path_retry_replaces_unreached_corners():
    """⑤ 背面側の no_path を試し直して測れたら、奥の 2 隅の「届かず」が置き換わる。"""
    w = World([WPanel(3.0, 0.0, d=2.0)], mechanism=True, arm=FakeArm(work_ms=200))
    w.to_select()
    w.start()
    w.until(lambda: w.runner.get_state().side == "back")
    w.until(lambda: w.th.model.state == "NAV")
    w.th.model.set_blocked(True)                # 背面側へは経路が引けない
    no_path_wait(w, "P001", side="back")
    w.th.model.set_blocked(False)               # 試し直しのときには道が開ける
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "DONE", "", "front"),
        ("P001", "DONE", "", "back"),
    ]
    # meas.goal: 正面・背面の初回・背面の試し直し の 3 回
    assert len(goals(w)) == 3
