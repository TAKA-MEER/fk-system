"""`check.py` の純関数の試験（ホストで回る。ROS 2 不要）。"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from check import (classify_end, count_results, format_table,  # noqa: E402
                   is_pass, match_layout_to_truth, nearest_truth)

TRUTHS = [{"id": "P001", "center": [5.1, 7.52]},
          {"id": "P002", "center": [5.9, 7.52]},
          {"id": "P003", "center": [6.8, 7.52]},
          {"id": "P004", "center": [3.0, 3.0]}]


def test_nearest_truth_picks_closest_not_first():
    truth, dist = nearest_truth((6.81, 7.51), TRUTHS)
    assert truth["id"] == "P003"
    assert abs(dist - 0.01414) < 0.001


def test_match_layout_to_truth():
    layout = [{"panel_id": "L1", "x": 3.01, "y": 3.0},
              {"panel_id": "L2", "x": 5.09, "y": 7.52}]
    rows = match_layout_to_truth(layout, TRUTHS)
    assert rows[0]["truth_id"] == "P004"
    assert rows[1]["truth_id"] == "P001"
    assert abs(rows[0]["center_err_m"] - 0.01) < 1e-9


def test_count_results_keeps_skipped_separate():
    results = [{"panel_id": "A", "result": "DONE", "reason": ""},
               {"panel_id": "B", "result": "SKIPPED", "reason": "no_mechanism"},
               {"panel_id": "C", "result": "SKIPPED", "reason": "no_path"}]
    assert count_results(results) == {"DONE": 1, "SKIPPED": 2, "other": 0}


def test_is_pass_done_and_no_mechanism_only():
    done = [{"panel_id": "A", "result": "DONE", "reason": ""}]
    assert is_pass(done, ["A"]) is True
    skipped_ok = [{"panel_id": "A", "result": "SKIPPED", "reason": "no_mechanism"}]
    assert is_pass(skipped_ok, ["A"]) is True
    skipped_bad = [{"panel_id": "A", "result": "SKIPPED", "reason": "no_path"}]
    assert is_pass(skipped_bad, ["A"]) is False
    assert is_pass([], ["A"]) is False


def test_classify_end():
    state = {"phase": "FINISH", "halt_reason": "", "gate_reason": ""}
    results = [{"panel_id": "A", "result": "DONE", "reason": ""}]
    assert classify_end(state, results, ["A"]) == "finished_waiting"
    assert classify_end({"halt_reason": "lift_not_lowered"}, [], []) == "halted"
    assert classify_end({"phase": "GOAL", "halt_reason": "", "gate_reason": ""},
                        [], ["A"]) == "running"


def test_classify_end_select_with_th_reject_and_remaining_is_rejected():
    # WP-SIM-08: 選んだ盤が残っているのに SELECT に戻り th_reject_reason が
    # 入っていたら、時間切れまで待たず rejected で終える。
    state = {"phase": "SELECT", "halt_reason": "", "gate_reason": "",
             "th_reject_reason": "corner_obstacle"}
    results = [{"panel_id": "A", "result": "SKIPPED", "reason": "top_not_found"}]
    assert classify_end(state, results, ["A", "B"]) == "rejected"
    # 結果が何も無い（最初の盤の発進を拒否された）場合も rejected。
    assert classify_end(state, [], ["A"]) == "rejected"


def test_classify_end_finish_with_failures():
    # WP-SIM-10: FINISH でも合格でなければ finished_with_failures で終える
    # （時間切れまで待たない）。合格なら finished_waiting。
    state = {"phase": "FINISH", "halt_reason": "", "gate_reason": ""}
    ok = [{"panel_id": "A", "result": "DONE", "reason": ""},
          {"panel_id": "B", "result": "SKIPPED", "reason": "no_mechanism"}]
    assert classify_end(state, ok, ["A", "B"]) == "finished_waiting"
    bad = [{"panel_id": "A", "result": "DONE", "reason": ""},
           {"panel_id": "B", "result": "SKIPPED", "reason": "top_not_found"}]
    assert classify_end(state, bad, ["A", "B"]) == "finished_with_failures"
    # 結果がまだ届いていない盤は、FINISH でも running（結果の受け取りは
    # AutoState より遅れる場合がある。実測 2026-11-25）。
    assert classify_end(state, bad[:1], ["A", "B"]) == "running"
    assert classify_end(state, [], ["A"]) == "running"
    # halt があれば halted が優先する（FINISH でも）。
    halted = {"phase": "FINISH", "halt_reason": "ss_failed", "gate_reason": ""}
    assert classify_end(halted, bad, ["A", "B"]) == "halted"


def test_format_failures_lists_skipped_with_reason():
    from check import format_failures
    results = [{"panel_id": "A", "result": "DONE", "reason": ""},
               {"panel_id": "B", "result": "SKIPPED", "reason": "top_not_found"},
               {"panel_id": "C", "result": "SKIPPED", "reason": "no_mechanism"},
               {"panel_id": "D", "result": "SKIPPED", "reason": "no_path"}]
    lines = format_failures(results, ["A", "B", "C", "D", "E"])
    assert lines == ["B: SKIPPED/top_not_found", "C: SKIPPED/no_mechanism",
                     "D: SKIPPED/no_path", "E: 結果なし"]
    # 選ばなかった盤の結果は出さない。
    assert format_failures(results, ["B"]) == ["B: SKIPPED/top_not_found"]


def test_classify_end_select_th_reject_does_not_preempt_finished_or_running():
    # 全盤が済んで指示待ちなら、残った th_reject_reason より finished を優先。
    state = {"phase": "SELECT", "halt_reason": "", "gate_reason": "",
             "th_reject_reason": "corner_obstacle"}
    results = [{"panel_id": "A", "result": "DONE", "reason": ""}]
    assert classify_end(state, results, ["A"]) == "finished_waiting"
    # GOAL など SELECT 以外では、th_reject_reason があっても running のまま。
    goal_state = {"phase": "GOAL", "halt_reason": "", "gate_reason": "",
                  "th_reject_reason": "corner_obstacle"}
    assert classify_end(goal_state, [], ["A"]) == "running"
    # SELECT でも th_reject_reason が無ければ running のまま。
    plain = {"phase": "SELECT", "halt_reason": "", "gate_reason": "",
             "th_reject_reason": ""}
    assert classify_end(plain, [], ["A"]) == "running"


def test_format_table():
    rows = [{"layout_id": "L1", "truth_id": "P004", "center_err_m": 0.01}]
    results = [{"panel_id": "L1", "result": "DONE", "reason": ""}]
    lines = format_table(rows, results)
    assert len(lines) == 1 and "P004" in lines[0] and "DONE" in lines[0]


# --- WP-SIM-06: 正解を visible_panels に絞る・欠けを表に出す ---

SCENE = {"robot": {"pose": [5.0, 4.0, 0.0],
                   "visible_panels": ["P001", "P002"],
                   "hidden_panels": [{"id": "P003", "reason": "far"}]},
         "panels": TRUTHS + [{"id": "P005", "center": [9.0, 9.0]}]}


def test_expected_visible_filters_by_visible_panels():
    from check import expected_visible
    assert expected_visible(SCENE) == ["P001", "P002"]
    # 古い scene.json（robot.visible_panels が無い）は全部を期待なす。
    old = {"panels": TRUTHS}
    assert expected_visible(old) == ["P001", "P002", "P003", "P004"]


def test_missing_visible_lists_expected_panels_absent_from_layout():
    from check import format_missing, missing_visible
    layout = [{"panel_id": "L1", "x": 5.09, "y": 7.52}]  # P001 だけ
    rows = missing_visible(layout, SCENE)
    assert [r["truth_id"] for r in rows] == ["P002"]
    # 距離は置き場（5, 4）から中心（5.9, 7.52）までの水平距離（独立計算）。
    assert abs(rows[0]["distance_m"] - 3.633) < 0.01
    assert format_missing(rows) == ["欠け P002: 置き場から 3.633 m"]


def test_missing_visible_empty_when_all_expected_present():
    from check import missing_visible
    layout = [{"panel_id": "L1", "x": 5.09, "y": 7.52},
              {"panel_id": "L2", "x": 5.91, "y": 7.52},
              {"panel_id": "L3", "x": 6.79, "y": 7.52}]
    assert missing_visible(layout, SCENE) == []


# --- WP-SIM-16: FINISH のあと結果が沈むまで待つ・盤と側の組で数える ---

FINISH = {"phase": "FINISH", "halt_reason": "", "gate_reason": ""}


def test_results_settle_default_is_10_seconds():
    from check import DEFAULT_RESULTS_SETTLE_S, ResultsSettle
    assert DEFAULT_RESULTS_SETTLE_S == 10.0
    assert ResultsSettle().settle_s == 10.0


def test_classify_end_finish_waits_for_results_to_settle():
    # FINISH のあと、結果が沈むまで running のまま待つ。
    # この待つを無くしてすぐ判定する壊し方で落ちる。
    from check import ResultsSettle
    settle = ResultsSettle(10.0)
    front = [{"panel_id": "A", "result": "DONE", "reason": "", "side": "front"}]
    assert classify_end(FINISH, front, ["A"], now=100.0,
                        results_settle=settle) == "running"
    assert classify_end(FINISH, front, ["A"], now=105.0,
                        results_settle=settle) == "running"
    # 結果が変わらないまま settle_s たてば判定する（ちょうど 10 s 含む）。
    assert classify_end(FINISH, front, ["A"], now=109.9,
                        results_settle=settle) == "running"
    assert classify_end(FINISH, front, ["A"], now=110.0,
                        results_settle=settle) == "finished_waiting"


def test_classify_end_finish_includes_late_back_result():
    # FINISH のあと settle の間に背面側の結果が届けば、それも含めて判定する。
    # 背面側の結果を数えない（盤の名前だけ見る）壊し方で落ちる。
    from check import ResultsSettle
    settle = ResultsSettle(10.0)
    front = [{"panel_id": "A", "result": "DONE", "reason": "", "side": "front"}]
    assert classify_end(FINISH, front, ["A"], now=100.0,
                        results_settle=settle) == "running"
    back = front + [{"panel_id": "A", "result": "DONE", "reason": "",
                     "side": "back"}]
    # 背面側の結果が来た（105 s）。沈みはここから数え直す。
    assert classify_end(FINISH, back, ["A"], now=105.0,
                        results_settle=settle) == "running"
    assert classify_end(FINISH, back, ["A"], now=114.9,
                        results_settle=settle) == "running"
    assert classify_end(FINISH, back, ["A"], now=115.0,
                        results_settle=settle) == "finished_waiting"


def test_classify_end_finish_settled_failure_is_not_passed():
    # 背面側が飛ばした結果が settle の間に届けば、finished_with_failures。
    from check import ResultsSettle
    settle = ResultsSettle(10.0)
    both = [{"panel_id": "A", "result": "DONE", "reason": "", "side": "front"},
            {"panel_id": "A", "result": "SKIPPED", "reason": "no_path",
             "side": "back"}]
    assert classify_end(FINISH, both, ["A"], now=100.0,
                        results_settle=settle) == "running"
    assert classify_end(FINISH, both, ["A"], now=110.0,
                        results_settle=settle) == "finished_with_failures"


def test_is_pass_counts_panel_and_side_pairs():
    # 同じ盤の正面と背面の結果が両方数えられる。
    front_done = {"panel_id": "A", "result": "DONE", "reason": "",
                  "side": "front"}
    back_done = {"panel_id": "A", "result": "DONE", "reason": "",
                 "side": "back"}
    back_ok = {"panel_id": "A", "result": "SKIPPED",
               "reason": "no_mechanism", "side": "back"}
    back_bad = {"panel_id": "A", "result": "SKIPPED", "reason": "no_path",
                "side": "back"}
    assert is_pass([front_done, back_done], ["A"]) is True
    assert is_pass([front_done, back_ok], ["A"]) is True
    # 背面側が飛ばした盤は、正面側が済んでいても合格でない（順番を両方で）。
    assert is_pass([front_done, back_bad], ["A"]) is False
    assert is_pass([back_bad, front_done], ["A"]) is False


def test_count_results_counts_both_sides():
    results = [{"panel_id": "A", "result": "DONE", "reason": "",
                "side": "front"},
               {"panel_id": "A", "result": "DONE", "reason": "",
                "side": "back"}]
    assert count_results(results) == {"DONE": 2, "SKIPPED": 0, "other": 0}


def test_format_table_lists_both_sides():
    rows = [{"layout_id": "L1", "truth_id": "P004", "center_err_m": 0.01}]
    results = [{"panel_id": "L1", "result": "DONE", "reason": "",
                "side": "front"},
               {"panel_id": "L1", "result": "SKIPPED", "reason": "no_path",
                "side": "back"}]
    lines = format_table(rows, results)
    assert len(lines) == 1
    assert "front=DONE/" in lines[0]
    assert "back=SKIPPED/no_path" in lines[0]


def test_format_failures_lists_failed_side():
    from check import format_failures
    results = [{"panel_id": "A", "result": "DONE", "reason": "",
                "side": "front"},
               {"panel_id": "A", "result": "SKIPPED", "reason": "no_path",
                "side": "back"}]
    assert format_failures(results, ["A"]) == ["A: back SKIPPED/no_path"]


def test_table_matches_layout_against_all_scene_panels():
    # WP-SIM-16: 対応の表は見えていた盤だけでなくシーンのすべての盤と比べる。
    # 見えていなかった盤のすぐそばに推定された盤が、その盤に対応する
    # （見えていた別の盤に対応しない）。
    from check import expected_visible, match_layout_to_truth, table_truths
    scene = {"robot": {"pose": [5.0, 4.0, 0.0],
                       "visible_panels": ["P001", "P002"]},
             "panels": TRUTHS}  # P004（3, 3）は見えていない
    assert expected_visible(scene) == ["P001", "P002"]
    assert [p["id"] for p in table_truths(scene)] == \
        ["P001", "P002", "P003", "P004"]
    layout = [{"panel_id": "L1", "x": 3.02, "y": 3.0}]  # P004 のすぐそば
    rows = match_layout_to_truth(layout, table_truths(scene))
    assert rows[0]["truth_id"] == "P004"
    assert rows[0]["truth_id"] not in ("P001", "P002")
    assert abs(rows[0]["center_err_m"] - 0.02) < 1e-9


# --- WP-SIM-17: FINISH のあと、増えた盤を選んで続ける ---


def test_next_round_panels_subtracts_every_chosen_round():
    from check import next_round_panels
    assert next_round_panels(["A", "B", "C"], [["A"]]) == ["B", "C"]
    assert next_round_panels(["A", "B", "C", "D"], [["A", "B"], ["C"]]) == ["D"]
    # どの回でも選んでいない盤が無いなら続けない（空）。
    assert next_round_panels(["A", "B"], [["A", "B"]]) == []
    # 選んだ盤を引かない（同じ盤を選び直す）壊し方で落ちる。
    assert next_round_panels(["A"], [["A"]]) != ["A"]


def test_should_start_next_round_only_after_finish_with_new_panels():
    from check import should_start_next_round
    assert should_start_next_round("finished_waiting", 1, 2, ["B"]) is True
    assert should_start_next_round("finished_with_failures", 1, 3, ["B"]) is True
    # --rounds 1 なら 2 回目を出さない。
    assert should_start_next_round("finished_waiting", 1, 1, ["B"]) is False
    # 上限に達した回では続けない。
    assert should_start_next_round("finished_waiting", 2, 2, ["C"]) is False
    # 新しい盤が無いなら続けない。
    assert should_start_next_round("finished_waiting", 1, 2, []) is False


def test_should_start_next_round_stops_after_halt_or_reject():
    from check import should_start_next_round
    for cls in ("halted", "rejected", "timeout", "running"):
        assert should_start_next_round(cls, 1, 3, ["B"]) is False, cls


def test_merge_results_keeps_previous_round_when_latest_cleared():
    from check import merged_results, merge_results
    before = merge_results(None, [{"panel_id": "A", "result": "DONE",
                                   "reason": "", "side": "front"}])
    # 2 回目の結果だけが来る（1 回目の結果が消えた）場面でも、前の回が残る。
    # 前の回を落とす壊し方で落ちる。
    after = merge_results(before, [{"panel_id": "B", "result": "DONE",
                                    "reason": "", "side": "front"}])
    ids = [r["panel_id"] for r in merged_results(after)]
    assert ids == ["A", "B"]
    assert "A" in ids


def test_run_py_rounds_wiring():
    import ast
    run_path = os.path.join(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))), "run.py")
    with open(run_path, encoding="utf-8") as f:
        src = f.read()
    assert '--rounds' in src
    assert '"rounds": rounds' in src or '"rounds"' in src
    assert 'next_round_panels' in src
    assert 'should_start_next_round' in src
    assert 'merge_results' in src
    tree = ast.parse(src)
    names = {n.id for n in ast.walk(tree) if isinstance(n, ast.Name)}
    assert 'next_round_panels' in names
    assert 'should_start_next_round' in names


def test_run_py_passes_results_settle_and_all_panels_table():
    # run.py が沈黙の係数と盤の対応の表の比べ先を渡していること。
    # 渡さなくなった・比べ先を見えていた盤に戻す壊し方で落ちる。
    import ast
    run_path = os.path.join(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))), "run.py")
    with open(run_path, encoding="utf-8") as f:
        src = f.read()
    assert "--results-settle-s" in src
    assert "ResultsSettle(args.results_settle_s)" in src
    assert "table_truths(scene)" in src
    tree = ast.parse(src)
    calls = [n for n in ast.walk(tree)
             if isinstance(n, ast.Call)
             and isinstance(n.func, ast.Name)
             and n.func.id == "classify_end"]
    assert calls, "classify_end の呼び出しが無い"
    for call in calls:
        keywords = {k.arg for k in call.keywords if k.arg}
        assert "results_settle" in keywords, \
            "classify_end へ results_settle を渡していない"
