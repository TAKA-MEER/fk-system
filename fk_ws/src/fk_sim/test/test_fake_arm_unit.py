"""アームの制御器の偽物（fk_sim.fake_arm）のホストで走る試験（WP-PANEL-02）。

ROS・aiohttp 不要の純粋な部分（model の段の進み・out の決め・cover の回数・やめ方）を
`fk_auto.ws_arm.arm_status_from_state` に通して確かめる。時刻は 20 ms 刻みで手で進める。
値はすべて試験の中で合成した架空のもの。
"""
import os
import sys

import pytest

# fk_auto を import できるようにする（fk_auto/test/conftest.py と同じ守り）。
_PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "fk_auto"))
if _PKG not in sys.path:
    sys.path.insert(0, _PKG)

from fk_auto.ws_arm import arm_status_from_state  # noqa: E402
from fk_sim.fake_arm import FakeArmConfig, FakeArmModel  # noqa: E402

STEP_MS = 20.0


def _cfg(**kw):
    base = dict(move_s=0.2, phase_s=0.1, lower_mm=100.0, cover_count=0)
    base.update(kw)
    return FakeArmConfig(**base)


def _model(**kw):
    return FakeArmModel(_cfg(**kw))


def _lift_state(height, *, link=True, out=True, owner=None, goto=None, height_ok=True):
    return {"t": "state", "height_mm": height, "height_ok": height_ok,
            "bottom": height <= 0, "owner": owner,
            "arm": {"link": link, "out": out}, "goto": goto}


def _goto_arrived(press, target):
    return {"by": "fk-arm", "press": press, "target_mm": target,
            "status": "ARRIVED", "reason": "NONE"}


class Drive:
    """model を進めながら昇降部の state を入れる試験用の手."""

    def __init__(self, model, height=1000):
        self.m = model
        self.t = 0.0
        self.height = height
        self.owner = None
        self.goto = None
        self._said_hello = False
        self.sent: list = []  # tick で拾った昇降部への命令（試験が確かめる）

    def tick(self, n=1):
        # 本物の口と同様、周期で ping を送る（200 ms ごとに送る側）。
        for _ in range(n):
            self.t += STEP_MS
            if self._said_hello and int(self.t / STEP_MS) % 10 == 0:
                self.m.on_pc({"t": "ping"}, self.t)
            self.m.on_lift_state(
                _lift_state(self.height, out=self.m.out_value(), owner=self.owner,
                            goto=self.goto), self.t)
            self.m.advance(self.t)
            self.sent.extend(self.m.due_lift_cmds(self.t))

    def settle(self, seconds=1.0):
        self.tick(int(seconds * 1000 / STEP_MS))

    def state(self):
        return self.m.state_dict(self.t)

    def status(self, now=None):
        st = self.state()
        return arm_status_from_state(st, self.t, self.t if now is None else now, 1000.0)

    def feed_lift(self):
        self.m.on_lift_state(
            _lift_state(self.height, out=self.m.out_value(), owner=self.owner,
                        goto=self.goto), self.t)

    def hello(self):
        self.m.on_pc({"t": "hello", "name": "fk"}, self.t)
        self._said_hello = True
        self.m.on_pc({"t": "ping"}, self.t)

    def goto_deploy(self):
        self.hello()
        self.m.on_pc({"t": "goto", "pos": "deploy"}, self.t)
        self.settle(2.0)

    def measure(self, mid=1):
        self.m.on_pc({"t": "measure", "id": mid, "range_target_mm": 180,
                      "lower_max_mm": 400}, self.t)

    def run_measure_to_done(self, mid=1):
        """measure を下げる（高さを下げる）→ contact → saved → tip_up → raise_back まで進める.

        昇降部側の動き（hold down で高さが下がる・goto で戻る）はここで再現する。
        """
        self.measure(mid)
        assert self.m.meas_phase == "lower"
        # lower: 高さを lower_mm まで下げる（毎 tick 5 mm ずつ）
        for _ in range(600):
            if self.m.meas_phase != "lower":
                break
            self.height = max(0.0, self.height - 5.0)
            self.tick()
        # contact → saved → tip_up は phase で進む（高さは不変）
        for _ in range(600):
            if self.m.meas_phase == "raise_back":
                break
            self.tick()
        assert self.m.meas_phase == "raise_back"
        # raise_back: goto の ARRIVED を返す
        cmds = self.m.due_lift_cmds(self.t)  # （tick が拾うので通常は空）
        goto_msg = self.m.lift_resend(self.t)
        assert goto_msg is not None and goto_msg["t"] == "goto"
        self.height = self.state()["meas"]["start_height_mm"]
        self.goto = _goto_arrived(goto_msg["press"], goto_msg["target_mm"])
        self.tick(2)
        self.goto = None
        return self.state()


def test_state_fields_read_by_ws_arm():
    """状態の dict を ws_arm に通すと、stowed・deployed・meas_phase・result・id・tip_clear・ready が読める."""
    d = Drive(_model())
    st = arm_status_from_state(d.state(), d.t, d.t, 1000.0)
    assert st is not None
    assert st.stowed is True and st.deployed is False
    assert st.meas_phase == "idle" and st.meas_result == ""
    assert st.meas_id is None and st.tip_clear is True and st.meas_ready is True
    assert st.meas_touch is True

    d.goto_deploy()
    assert d.m.state == "HOLD" and d.m.deployed is True
    st = arm_status_from_state(d.state(), d.t, d.t, 1000.0)
    assert st.deployed is True and st.stowed is False and st.state == "HOLD"


def test_out_values_by_stage():
    """out は起動直後 null、格納し止まっていれば false、PRECHECK 以降 true（§6）。"""
    d = Drive(_model())
    assert d.m.out_value() is None  # 起動直後（昇降部の state をまだ受けていない）
    d.feed_lift()
    d.tick(1)
    assert d.m.out_value() is False  # 格納し止まっている
    d.hello()
    d.m.on_pc({"t": "ping"}, d.t)
    d.m.on_pc({"t": "goto", "pos": "deploy"}, d.t)
    assert d.m.state == "PRECHECK"
    assert d.m.out_value() is True   # PRECHECK に入った時点で true
    d.settle(2.0)
    assert d.m.state == "HOLD"
    assert d.m.out_value() is True


def test_goto_deploy_waits_for_lift_out():
    """昇降部が out を覚えない（out が true で返らない）と PRECHECK で止まる."""
    d = Drive(_model())
    d.feed_lift()
    d.hello()
    d.m.on_pc({"t": "ping"}, d.t)
    d.m.on_pc({"t": "goto", "pos": "deploy"}, d.t)
    # 昇降部側が out を true にしない（state.arm.out が false のまま）。
    # Drive.tick は out を偽物の値で送るので、この区間だけ手で進める。
    for _ in range(50):
        d.t += STEP_MS
        d.m.on_lift_state(_lift_state(1000, out=False), d.t)
        d.m.on_pc({"t": "ping"}, d.t)
        d.m.advance(d.t)
    assert d.m.state == "PRECHECK"
    assert d.m.deployed is False
    # PRECHECK の締め切りで IDLE に戻る
    for _ in range(200):
        d.t += STEP_MS
        d.m.on_lift_state(_lift_state(1000, out=False), d.t)
        d.m.on_pc({"t": "ping"}, d.t)
        d.m.advance(d.t)
    assert d.m.state == "IDLE"


def test_goto_deploy_and_stow():
    d = Drive(_model())
    d.goto_deploy()
    assert d.m.state == "HOLD" and d.m.deployed is True
    d.m.on_pc({"t": "goto", "pos": "stow"}, d.t)
    d.settle(1.0)
    assert d.m.state == "IDLE" and d.m.stowed is True


def test_measure_full_flow():
    """hold down → 下げた量で止まる → saved → tip_up → goto で始めの高さへ戻って done。id が返る."""
    d = Drive(_model())
    d.goto_deploy()
    start_h = d.height
    d.measure(7)
    assert d.m.meas_phase == "lower"
    # 最初の下に出るのは hold down
    cmds = d.m.due_lift_cmds(d.t)
    assert any(c.get("dir") == "down" for c in cmds)
    st = d.run_measure_to_done(7)
    assert st["meas"]["phase"] == "idle"
    assert st["meas"]["result"] == "done"
    assert st["meas"]["id"] == 7
    assert st["meas"]["tip_clear"] is True
    assert st["meas"]["start_height_mm"] == start_h
    # raised back: goto の target は始めの高さ
    # （run_measure_to_done が ARRIVED まで進めたので done）。


def test_measure_not_reached_when_lower_max():
    """下げた量が lower_max_mm に届いたら not_reached で上げ戻す."""
    d = Drive(_model(lower_mm=1000.0))  # lower_mm を大きくして lower_max 側に届かせる
    d.goto_deploy()
    d.measure(3)
    for _ in range(900):
        if d.m.meas_phase != "lower":
            break
        d.height = max(0.0, d.height - 5.0)
        d.tick()
    assert d.m.meas_phase == "raise_back"
    goto_msg = d.m.lift_resend(d.t)
    d.height = d.state()["meas"]["start_height_mm"]
    d.goto = _goto_arrived(goto_msg["press"], goto_msg["target_mm"])
    d.tick(2)
    assert d.m.meas_result == "not_reached"


def test_cover_count_two_then_done():
    """fake_arm_cover_count = 2: 1・2 回目が cover、3 回目が done."""
    d = Drive(_model(cover_count=2))
    d.goto_deploy()
    for mid in (1, 2):
        d.measure(mid)
        assert d.m.meas_phase == "lower"
        # cover は lower の途中で止めて上げ戻す（phase_s 後の raise_back）
        d.settle(1.0)
        assert d.m.meas_phase == "raise_back", (mid, d.m.meas_phase)
        goto_msg = d.m.lift_resend(d.t)
        d.height = d.state()["meas"]["start_height_mm"]
        d.goto = _goto_arrived(goto_msg["press"], goto_msg["target_mm"])
        d.tick(2)
        d.goto = None
        assert d.m.meas_result == "cover", (mid, d.m.meas_result)
    # 3 回目はふつうの流れで done。
    d.run_measure_to_done(3)
    assert d.m.meas_result == "done"


def test_stop_aborts_and_keeps_tip_down():
    """stop: 結果 stopped、昇降部へ hold stop → release、先端は下がったまま tip_clear false."""
    d = Drive(_model())
    d.goto_deploy()
    d.measure(5)
    # lower まで進めて contact の途中で stop する
    for _ in range(600):
        if d.m.meas_phase != "lower":
            break
        d.height = max(0.0, d.height - 5.0)
        d.tick()
    assert d.m.meas_phase == "contact"
    d.tick(3)
    d.m.on_pc({"t": "stop"}, d.t)
    assert d.m.meas_phase == "idle"
    assert d.m.meas_result == "stopped"
    cmds = d.m.due_lift_cmds(d.t)
    kinds = [c.get("t") for c in cmds]
    assert "hold" in kinds and "release" in kinds
    hold = next(c for c in cmds if c.get("t") == "hold")
    assert hold["dir"] == "stop"
    assert d.m.tip_steps > 0
    assert d.m.tip_clear is False
    # 自分からは上げ戻さない（tip_up へ進まない）
    d.settle(1.0)
    assert d.m.meas_phase == "idle" and d.m.tip_steps > 0


def test_pc_link_loss_aborts_measure():
    """ping が途切れると測定の流れをやめ（stopped）、昇降部へ hold stop → release."""
    d = Drive(_model())
    d.goto_deploy()
    d.measure(6)
    d.tick(2)
    # ping を送らずに 1 秒超える
    d._said_hello = False
    d.settle(1.5)
    assert d.m.meas_phase == "idle"
    assert d.m.meas_result == "stopped"
    assert any(c.get("t") == "release" for c in d.sent)
    assert any(c.get("dir") == "stop" for c in d.sent)


def test_pc_link_loss_keeps_tip_down():
    """PC_LINK でやめても先端は下がったまま tip_clear false（§13.2）。"""
    d = Drive(_model())
    d.goto_deploy()
    d.measure(7)
    # lower が終わって contact まで進める（先端が下がっている）
    for _ in range(600):
        if d.m.meas_phase != "lower":
            break
        d.height = max(0.0, d.height - 5.0)
        d.tick()
    assert d.m.meas_phase == "contact"
    d.tick(3)
    assert d.m.tip_steps > 0
    # ping の瞬間を 1 秒以上前に巻き戻して advance する（流れが終わる前に切断が効く）
    steps_before = d.m.tip_steps
    d.m._last_ping_ms = d.t - 2000.0
    d.m.advance(d.t)
    assert d.m.meas_phase == "idle"
    assert d.m.meas_result == "stopped"
    assert d.m.tip_steps == steps_before and d.m.tip_steps > 0
    assert d.m.tip_clear is False
    # 自分からは上げ戻さない（落ち着いても先端は下がったまま）
    d.settle(1.0)
    assert d.m.tip_steps == steps_before and d.m.tip_clear is False


def test_measure_rejected_when_not_deployed():
    d = Drive(_model())
    d.feed_lift()
    d.tick(1)
    d.hello()
    d.m.on_pc({"t": "ping"}, d.t)
    d.measure(9)
    assert d.m.meas_result == "rejected"
    assert d.m.meas_id == 9


def test_stow_confirm_rejected_with_stow_sw_on():
    d = Drive(_model())
    d.feed_lift()
    d.tick(1)
    d.hello()
    d.m.on_pc({"t": "ping"}, d.t)
    d.m.on_pc({"t": "goto", "pos": "stow"}, d.t)
    d.settle(1.0)
    assert d.m.stowed is True
    d.m.on_pc({"t": "stow_confirm"}, d.t)
    assert d.m.stow_confirm_rejected is True
    st = d.state()
    assert st["stow_confirm_rejected"] is True
    assert st["stow_confirmed"] is False


def test_meas_phases_visible_in_state():
    """contact / saved / tip_up の phase も配信にそのまま出る（ws_arm が meas_phase を読む）。"""
    d = Drive(_model())
    d.goto_deploy()
    d.measure(11)
    seen = set()
    for _ in range(900):
        seen.add(d.m.meas_phase)
        if d.m.meas_phase == "raise_back":
            break
        if d.m.meas_phase == "lower":
            d.height = max(0.0, d.height - 5.0)
        d.tick()
    assert {"lower", "contact", "saved", "tip_up", "raise_back"} <= seen
    st = d.status()
    assert st.meas_phase == "raise_back"
