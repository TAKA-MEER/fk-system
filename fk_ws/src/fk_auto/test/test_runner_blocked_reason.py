"""WP-AUTO-19: th の BLOCKED の理由（blocked_reason）で GOAL の扱いを分ける。

偽の th が blocked_reason を出す前提で、状態機械の分岐を縛る。
理由の出し方自体（th の二段の円・着く所の確認）は test_fakes_th.py で縛る。
場面は test_runner_frontier.py と同じ（2 m の盤 (3,0)。正面の立ち位置 (1.611,0) は
地図の中、背面の立ち位置 (4.389,0) は x>=4.05 が分からない所）。
"""
import dataclasses

from fk_auto.core import Params
from test_runner_frontier import expand_beyond, goals, unknown_beyond
from test_runner_world import WPanel, World

FRONT_X = 1.611
BACK_X = 4.389


def _is_waypoint(args):
    return abs(args.get("x", 0) - FRONT_X) > 0.05 and abs(args.get("x", 0) - BACK_X) > 0.05


def _reroutes_while_destination(w, bad_xy):
    # 塞がれた候補が目的地だった間に出た meas.reroute の回数（WP-AUTO-34。列の端の
    # 裏側の点は偽の th では path_unknown で止まり再計算が出るが、それは別の目的地の
    # 話で、この試験の意図（塞がれた候補を再計算として数えない）とは別）。
    n = 0
    last_goal = None
    for c in w.th.sent:
        if c.command == "meas.goal":
            last_goal = (c.x, c.y)
        elif c.command == "meas.reroute" and last_goal is not None \
                and abs(last_goal[0] - bad_xy[0]) < 1e-9 and abs(last_goal[1] - bad_xy[1]) < 1e-9:
            n += 1
    return n


def test_waypoint_goal_obstacle_is_tried_and_next_candidate_is_sent():
    """中継の目的地で goal_obstacle: その候補が「試した」になり、次の候補へ meas.goal が出る。"""
    w = World([WPanel(3.0, 0.0, d=2.0)])
    unknown_beyond(w)
    expand_beyond(w)
    model = w.th.model
    orig_goal_blocked = model._goal_blocked
    bad = []

    def goal_blocked():
        # 最初の中継の候補の着く所だけ物がある（「試した」にしなければ同じ候補を出し続ける）
        if model._goal is not None and _is_waypoint({"x": model._goal[0]}):
            if not bad:
                bad.append((model._goal[0], model._goal[1]))
            if (model._goal[0], model._goal[1]) == bad[0]:
                return True
        return orig_goal_blocked()
    model._goal_blocked = goal_blocked
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert bad, "中継の候補の着く所が塞がれなかった"
    assert w.results_side() == [
        ("P001", "SKIPPED", "no_mechanism", "front"),
        ("P001", "SKIPPED", "no_mechanism", "back"),
    ]
    gs = goals(w)
    assert gs[-1].x > 4.3                       # 次の候補を経て背面側の立ち位置へ
    assert "meas.abort" in w.th_cmds()          # 止めてから次へ
    # 塞がれた候補が目的地だった間は再計算として数えていない（WP-AUTO-34）
    assert _reroutes_while_destination(w, bad[0]) == 0


def test_stand_goal_obstacle_skips_with_stand_blocked():
    """立ち位置で goal_obstacle: その訪問が stand_blocked で飛ばされる（reroute ではない）。"""
    w = World([WPanel(3.0, 0.0)])
    model = w.th.model
    orig_goal_blocked = model._goal_blocked
    model._goal_blocked = lambda: True          # 着く所（立ち位置）に物がある
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results() == [("P001", "SKIPPED", "stand_blocked")]
    assert "meas.abort" in w.th_cmds()          # 止めてから飛ばす
    assert w.th_cmds().count("meas.reroute") == 0


def test_waypoint_corner_obstacle_is_tried_and_next_candidate_is_sent():
    """中継で corner_obstacle: その候補が「試した」になり、次の候補へ meas.goal が出る。"""
    w = World([WPanel(3.0, 0.0, d=2.0)])
    unknown_beyond(w)
    expand_beyond(w)
    model = w.th.model
    orig_handle = model._handle
    bad = []

    def handle(cid, cmd, args):
        if cmd == "meas.goal" and _is_waypoint(args):
            if not bad:
                bad.append((args["x"], args["y"]))
            if (args["x"], args["y"]) == bad[0]:
                model.corner_direction_obstacle = True   # 走り出す向きに物
        if cmd == "meas.abort":
            model.corner_direction_obstacle = False
        return orig_handle(cid, cmd, args)
    model._handle = handle
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert bad, "中継の候補が corner_obstacle にならなかった"
    assert w.results_side() == [
        ("P001", "SKIPPED", "no_mechanism", "front"),
        ("P001", "SKIPPED", "no_mechanism", "back"),
    ]
    assert goals(w)[-1].x > 4.3
    assert "meas.abort" in w.th_cmds()
    # 塞がれた候補が目的地だった間は再計算として数えていない（WP-AUTO-34）
    assert _reroutes_while_destination(w, bad[0]) == 0


def test_stand_corner_obstacle_counts_as_reroute_until_no_path():
    """立ち位置で corner_obstacle: 経路の再計算として数え、reroute_max で no_path。"""
    w = World([WPanel(3.0, 0.0), WPanel(3.0, 4.0)])
    model = w.th.model
    orig_handle = model._handle

    def handle(cid, cmd, args):
        if cmd == "meas.goal":
            model.corner_direction_obstacle = True       # 立ち位置への発進の向きに物
        return orig_handle(cid, cmd, args)
    model._handle = handle
    w.to_select()
    w.start(["P001"])
    w.until_phase("FINISH")
    assert w.results() == [("P001", "SKIPPED", "no_path")]
    # WP-AUTO-36: no_path の訪問は終わりに 1 回だけ試し直すので、再計算は 2 回ぶん（各回 reroute_max）
    assert w.th_cmds().count("meas.reroute") == 2 * Params().reroute_max
    assert ("P001", "SKIPPED", "stand_blocked") not in w.results()


def test_empty_blocked_reason_counts_as_before():
    """理由が空（古い th）なら今までどおり: BLOCKED は再計算として数え no_path になる。"""
    w = World([WPanel(3.0, 0.0)])
    orig_status = w.th.status
    w.th.status = lambda: dataclasses.replace(orig_status(), blocked_reason="")
    w.to_select()
    w.start()
    w.until(lambda: w.th.model.state == "NAV")
    w.th.model.set_blocked(True)
    w.until(lambda: ("P001", "SKIPPED", "no_path") in w.results(), 120_000)
    assert w.th_cmds().count("meas.reroute") == Params().reroute_max


def test_path_unknown_stop_and_go_keeps_progress_reset():
    """path_unknown の「止まっては進む」: 進んでいれば no_path にならない（WP-AUTO-18 を保つ）。"""
    w = World([WPanel(3.0, 0.0)],
              th_kw=dict(nav_time_ms=3000, stop_and_go_ms=6000, stop_and_go_count=5))
    reasons = []
    orig_status = w.th.model.status

    def status():
        s = orig_status()
        if s.state == "BLOCKED":
            reasons.append(s.blocked_reason)
        return s
    w.th.model.status = status
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results() == [("P001", "SKIPPED", "no_mechanism")]
    assert reasons and set(reasons) == {"path_unknown"}   # 止まり方は path_unknown
    assert ("P001", "SKIPPED", "no_path") not in w.results()
