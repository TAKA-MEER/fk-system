"""WP-SIM-15: `gate_reason` の保持（同じ理由が `gate_reject_hold_s` 続いたときだけ
`rejected`）の試験（ホストで回る。ROS 2 不要）。

時刻は合成の値で与える。盤に着いた直後の `th_not_waiting` のような
一瞬の理由で打ち切らないこと・理由が変われば数え直すこと・
`th_reject_reason` の即時判定が変わらないこと・`run.py` が時刻を
渡している（配線が壊れると落ちる）ことを縛る。
"""

import ast
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from check import (DEFAULT_GATE_REJECT_HOLD_S, GateRejectHold, classify_end)  # noqa: E402

BASE = {"phase": "GOAL", "halt_reason": "", "gate_reason": ""}


def gate_state(reason):
    return {**BASE, "gate_reason": reason}


def test_hold_default_is_10_seconds():
    assert DEFAULT_GATE_REJECT_HOLD_S == 10.0
    assert GateRejectHold().hold_s == 10.0


def test_transient_gate_reason_does_not_reject():
    # 2 s だけ出て消える: rejected にならない（running）。
    hold = GateRejectHold(10.0)
    assert classify_end(gate_state("th_not_waiting"), [], ["A"],
                        now=100.0, gate_hold=hold) == "running"
    assert classify_end(gate_state("th_not_waiting"), [], ["A"],
                        now=102.0, gate_hold=hold) == "running"
    assert classify_end(gate_state(""), [], ["A"],
                        now=102.0, gate_hold=hold) == "running"
    # 空に戻ったあとに同じ理由が再び出たものも、初めから数える。
    assert classify_end(gate_state("th_not_waiting"), [], ["A"],
                        now=103.0, gate_hold=hold) == "running"


def test_sustained_gate_reason_rejects_at_hold():
    # 同じ理由が 10 s 以上（ちょうど 10 s 含む）続く: rejected。
    hold = GateRejectHold(10.0)
    assert classify_end(gate_state("th_not_waiting"), [], ["A"],
                        now=100.0, gate_hold=hold) == "running"
    assert classify_end(gate_state("th_not_waiting"), [], ["A"],
                        now=109.9, gate_hold=hold) == "running"
    assert classify_end(gate_state("th_not_waiting"), [], ["A"],
                        now=110.0, gate_hold=hold) == "rejected"
    assert classify_end(gate_state("th_not_waiting"), [], ["A"],
                        now=115.0, gate_hold=hold) == "rejected"


def test_hold_s_is_argument_changeable():
    hold = GateRejectHold(3.0)
    assert classify_end(gate_state("th_not_waiting"), [], ["A"],
                        now=0.0, gate_hold=hold) == "running"
    assert classify_end(gate_state("th_not_waiting"), [], ["A"],
                        now=3.0, gate_hold=hold) == "rejected"


def test_reason_change_restarts_counting():
    # 理由が途中で変わる: 変わった時刻から数え直す。
    hold = GateRejectHold(10.0)
    assert classify_end(gate_state("th_not_waiting"), [], ["A"],
                        now=100.0, gate_hold=hold) == "running"
    assert classify_end(gate_state("th_not_waiting"), [], ["A"],
                        now=105.0, gate_hold=hold) == "running"
    assert classify_end(gate_state("lift_busy"), [], ["A"],
                        now=105.0, gate_hold=hold) == "running"
    # 105 s から 10 s にはまだ届いていない。
    assert classify_end(gate_state("lift_busy"), [], ["A"],
                        now=110.0, gate_hold=hold) == "running"
    assert classify_end(gate_state("lift_busy"), [], ["A"],
                        now=115.0, gate_hold=hold) == "rejected"


def test_gate_without_time_or_tracker_is_not_rejected():
    # 継続したことが確かめられていない観察では、すぐ rejected にしない。
    assert classify_end(gate_state("th_not_waiting"), [], ["A"]) == "running"
    assert classify_end(gate_state("th_not_waiting"), [], ["A"],
                        now=100.0) == "running"


def test_th_reject_reason_rejects_immediately_without_hold():
    # `th_reject_reason` の扱い（SELECT のまま）は従来どおりすぐ rejected。
    hold = GateRejectHold(10.0)
    state = {"phase": "SELECT", "halt_reason": "", "gate_reason": "",
             "th_reject_reason": "corner_obstacle"}
    assert classify_end(state, [], ["A"], now=100.0, gate_hold=hold) == \
        "rejected"


def test_run_py_passes_now_and_gate_hold_to_classify_end():
    # run.py のループが時刻と係数を渡していること。渡さなくなった・
    # 固定の時刻を渡すように壊すと落ちる。
    run_path = os.path.join(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))), "run.py")
    with open(run_path, encoding="utf-8") as f:
        src = f.read()
    assert "--gate-reject-hold-s" in src
    assert "now=time.time()" in src
    tree = ast.parse(src)
    calls = [n for n in ast.walk(tree)
             if isinstance(n, ast.Call)
             and isinstance(n.func, ast.Name)
             and n.func.id == "classify_end"]
    assert calls, "classify_end の呼び出しが無い"
    for call in calls:
        keywords = {k.arg for k in call.keywords if k.arg}
        assert "now" in keywords and "gate_hold" in keywords, \
            "classify_end へ now・gate_hold を渡していない"
    # 係数は引数で作られている。
    assert "GateRejectHold(args.gate_reject_hold_s)" in src
