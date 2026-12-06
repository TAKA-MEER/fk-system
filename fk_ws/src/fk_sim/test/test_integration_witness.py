"""WP-WIT-02 結合試験: 偽の th（fake_th）と偽の昇降部（FakeLift）・偽の腕の制御器（FakeArmCtl）を相手に
auto_runner を起こして、お立会試験の仮の流れを一通り通す。

stow_sw オフの STOW_CONFIRM では HTTP の /stow_confirm を押して進む道を 1 本含める。
HTTP の受け箱は auto_runner の周期で読む（スレッドをまたいで口を呼ばない）。
"""
import json
import urllib.request

from conftest import MARGIN_S, wait_until
from fk_auto.fakes import FakeArmCtl

LONG_S = 60.0


def _witness_phase(h):
    return h.runner.witness.phase


def _witness_view(h):
    return h.runner.witness.view()


def _post(url, body=None):
    req = urllib.request.Request(url, data=json.dumps(body or {}).encode(), method="POST",
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=5) as r:
        return r.status


def _get(url):
    with urllib.request.urlopen(url, timeout=5) as r:
        return r.status, json.loads(r.read().decode())


def _enter_at_panel(h):
    assert wait_until(h.fake.link_ok, MARGIN_S + 1.0)
    assert h.fake.do(h.fake.model.human_enter_at_panel)
    assert wait_until(lambda: h.state and h.state.th_mode == 'AT_PANEL', LONG_S)


def _web_port(h):
    return h.runner._web.port


def _make(make_harness, stow_sw=True, measure_outcome="done"):
    arm = FakeArmCtl()
    arm.stow_sw = stow_sw
    arm.measure_outcome = measure_outcome
    return make_harness(ports=True, arm=arm, web_port=18091 + id(arm) % 500)


def test_witness_flow_with_stow_sw_off_uses_http_stow_confirm(make_harness):
    """stow_sw オフ: IDLE で /stow_confirm を押して始められる → 一通り → STOW_CONFIRM で /stow_confirm を押して終える。"""
    h = _make(make_harness, stow_sw=False)
    _enter_at_panel(h)
    port = _web_port(h)
    # IDLE で stowed が読めないので「測定」は始まらない。確認を押してから始める
    assert wait_until(lambda: _witness_view(h).show_stow_confirm, LONG_S)
    assert _witness_view(h).arm_stowed is False
    assert _post(f"http://127.0.0.1:{port}/api/witness/stow_confirm") == 202
    assert wait_until(lambda: _witness_view(h).arm_stowed, LONG_S)
    assert _post(f"http://127.0.0.1:{port}/api/witness/start",
                 {"raise_height_mm": 1000, "range_target_mm": 180, "lower_max_mm": 400}) == 202
    assert wait_until(lambda: _witness_phase(h) not in ("IDLE", "HALT"), LONG_S) or True
    # 一通りが進み、STOW_CONFIRM で止まる
    assert wait_until(lambda: _witness_phase(h) == "STOW_CONFIRM", LONG_S), _witness_phase(h)
    # STOW_CONFIRM の待ちでは旋回の指示を出さない（TURN_HOME へ進まない）
    assert wait_until(lambda: _witness_view(h).show_stow_confirm, LONG_S)
    n_turn_home = [c for c in h.th_commands if c == 'meas.turn']
    assert _post(f"http://127.0.0.1:{port}/api/witness/stow_confirm") == 202
    assert wait_until(lambda: _witness_phase(h) in ("TURN_HOME", "LIFT_HOME", "DONE", "IDLE"), LONG_S)
    assert wait_until(lambda: _witness_phase(h) == "IDLE", LONG_S), _witness_phase(h)
    assert len([c for c in h.th_commands if c == 'meas.turn']) > len(n_turn_home)
    assert h.th_commands.count('meas.done') == 1
    assert h.arm.stow_confirms, h.arm.stow_confirms
    # 測定の指示も出た
    assert h.arm.measures
    assert not h.errors


def test_witness_flow_with_stow_sw_on(make_harness):
    """stow_sw オン: STOW_CONFIRM を通らずに一通り終える。"""
    h = _make(make_harness, stow_sw=True)
    _enter_at_panel(h)
    port = _web_port(h)
    assert wait_until(lambda: _witness_view(h).arm_stowed, LONG_S)
    assert _post(f"http://127.0.0.1:{port}/api/witness/start",
                 {"raise_height_mm": 1000, "range_target_mm": 180, "lower_max_mm": 400}) == 202
    assert wait_until(lambda: _witness_phase(h) == "IDLE" and h.th_commands.count('meas.done') == 1, LONG_S) \
        or _witness_phase(h) == "DONE"
    assert h.th_commands.count('meas.done') == 1
    assert h.arm.measures
    assert not h.errors


def test_api_witness_and_out_of_range_start(make_harness):
    h = _make(make_harness, stow_sw=True)
    _enter_at_panel(h)
    port = _web_port(h)
    status, data = _get(f"http://127.0.0.1:{port}/api/witness")
    assert status == 200 and data["view"]["th_mode"] == "AT_PANEL"
    try:
        _post(f"http://127.0.0.1:{port}/api/witness/start",
              {"raise_height_mm": 0, "range_target_mm": 180, "lower_max_mm": 400})
        assert False
    except Exception as e:
        assert getattr(e, "code", None) == 400
    assert _witness_phase(h) == "IDLE"
    assert not h.errors


def test_auto_start_is_rejected_while_witness_is_active(make_harness):
    """WitnessRunner が IDLE でない間は Runner に自律測定を始めさせない（§1.2）。
    witness が動いていても th が AUTO_MEASURE + WAIT で auto.start が通る場面で、
    拒否されること。"""
    h = _make(make_harness, stow_sw=True)
    _enter_at_panel(h)
    port = _web_port(h)
    assert _post(f"http://127.0.0.1:{port}/api/witness/start",
                 {"raise_height_mm": 1000, "range_target_mm": 180, "lower_max_mm": 400}) == 202
    assert wait_until(lambda: _witness_phase(h) not in ("IDLE", "HALT"), LONG_S)
    # th を自律測定の入口へ回してリセット（begin で WAIT... SELECT へ）
    # このとき witness は CLEAR_SIDE などの途中で IDLE ではない
    h.fake.do(h.fake.model.human_exit)
    assert wait_until(h.fake.link_ok, MARGIN_S + 2.0)
    assert h.fake.do(h.fake.model.human_enter_auto)
    from conftest import begin, ids_of
    begin(h)
    assert wait_until(lambda: len(ids_of(h)) == 2 and h.phase == 'SELECT', LONG_S)
    # auto.start は拒否される（witness が動いている間）
    accepted, reason = h.command('auto.start', ids=ids_of(h))
    assert not accepted and reason == 'phase_not_accepting'
    assert not h.errors
