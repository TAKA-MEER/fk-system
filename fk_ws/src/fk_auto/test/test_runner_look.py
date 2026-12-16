"""WP-AUTO-20: 見回し（path_unknown が続けば meas.abort -> meas.turn -> meas.goal）。

場面はすべて試験の中で合成した架空の値。偽の th は、機体の向きが
yaw_blocked_yaw に近い間だけ経路の先が分からない（path_unknown）ものとして
ThModel に yaw_blocked_yaw を与える。
"""
import math

from fk_auto.core import Params
from test_runner_world import WPanel, World


def _cmd_seq(w):
    return [c.command for c in w.th.sent]


def test_look_turns_and_reaches_when_turn_clears_path_unknown():
    """今の向きでは path_unknown が解けず、+30° で解ける場面: abort -> turn -> goal の順で着く。"""
    w = World([WPanel(3.0, 0.0)], th_kw=dict(yaw_blocked_yaw=0.0, yaw_blocked_tol_rad=0.1))
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results() == [("P001", "SKIPPED", "no_mechanism")]
    cmds = _cmd_seq(w)
    # abort -> turn -> goal の順（turn の後に同じ目的地の goal がもう一度出る）
    ia = cmds.index("meas.abort")
    it = cmds.index("meas.turn")
    ig = [i for i, c in enumerate(cmds) if c == "meas.goal"]
    assert ia < it < ig[-1]
    turn = [c for c in w.th.sent if c.command == "meas.turn"][0]
    assert abs(turn.angle_rad - math.radians(30.0)) < 1e-9
    assert cmds.count("meas.turn") == 1


def test_look_exhausted_counts_as_reroute_and_no_path():
    """向きを変えても path_unknown が解けない場面: 見回し 2 回のあと再計算として数え no_path。"""
    w = World([WPanel(3.0, 0.0)],
              th_kw=dict(yaw_blocked_yaw=0.0, yaw_blocked_tol_rad=10.0))
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results() == [("P001", "SKIPPED", "no_path")]
    cmds = _cmd_seq(w)
    turns = [c for c in w.th.sent if c.command == "meas.turn"]
    # WP-AUTO-36: no_path の訪問は終わりに 1 回だけ試し直す。各回、見回し 2 回
    assert len(turns) == 4
    assert abs(turns[0].angle_rad - math.radians(30.0)) < 1e-9
    assert abs(turns[1].angle_rad - math.radians(-60.0)) < 1e-9
    assert abs(turns[2].angle_rad - math.radians(30.0)) < 1e-9
    assert abs(turns[3].angle_rad - math.radians(-60.0)) < 1e-9
    # 見回しを 2 回したあと、今までどおり再計算として数える（試し直しの回も同じ数え方）
    assert cmds.count("meas.reroute") == 2 * Params().reroute_max


def test_fake_th_turn_changes_yaw_and_returns_done():
    """偽の th: meas.turn を受けて向きを変え DONE を返す。angle_rad が 0 なら bad_argument。"""
    from fk_auto.fakes import FakeTh, ThModel
    th = FakeTh(ThModel())
    th.advance(0)
    th.model.on_heartbeat("1", 0)
    th.model.human_enter_auto()
    th.advance(100)
    th.send("c1", "meas.turn", "", angle_rad=math.radians(30.0))
    th.advance(200)
    assert abs(th.model.yaw - math.radians(30.0)) < 1e-9
    assert [(r.command_id, r.result) for r in th.poll_results()] == [("c1", "DONE")]
    th.poll_replies()
    th.send("c2", "meas.turn", "", angle_rad=0.0)
    th.advance(300)
    assert th.poll_replies()[0].reject_reason == "bad_argument"
