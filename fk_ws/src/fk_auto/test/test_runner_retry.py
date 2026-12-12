"""WP-AUTO-36（DetailedDesign-auto.md §2.11）。経路が見つからずに飛ばした訪問の試し直し。"""
import logging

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
    w = World([WPanel(3.0, 0.0), WPanel(5.0, 3.0)], mechanism=True,
              arm=FakeArm(work_ms=200))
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
    assert len(retry_logs) == 1 and "P001/front" in retry_logs[0]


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


def test_stand_blocked_is_not_retried():
    """③ stand_blocked で飛ばした盤は試し直さない。"""
    w = World([WPanel(3.0, 0.0), WPanel(5.0, 3.0)])
    w.to_select()
    stand_x = 3.0 - 0.3 - 0.389                 # P001 の正面側の立ち位置（手で求めた値）
    g = w.th.model.grid
    data = list(g.data)
    col, row = int((stand_x + 10.0) / 0.1), int((0.0 + 10.0) / 0.1)
    data[row * g.width + col] = 100
    w.th.model.grid = core.Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data)
    w.start()
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "SKIPPED", "stand_blocked", "front"),
        ("P002", "SKIPPED", "no_mechanism", "front"),
    ]
    assert len(goals(w)) == 1                   # P002 だけ。P001 は出さず・試し直しもしない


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
