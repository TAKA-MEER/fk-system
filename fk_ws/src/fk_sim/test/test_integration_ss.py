"""WP-AUTO-06 結合試験: auto_runner（本物の ss の口 RosSsPort）＋ fake_th ＋ fake_ss を ROS 2 で通す。

既存の結合試験（test_integration_auto.py）と同じ土台で、ss の口だけ本物にする。
fake_ss は MultiThreadedExecutor で回す（アクションの実行が別スレッドで待つため）。
"""
import dataclasses
import math
import threading
import time
import uuid

import pytest

try:
    import rclpy
except ModuleNotFoundError:
    pytest.skip("ROS 2 (rclpy) が無い環境", allow_module_level=True)
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from unique_identifier_msgs.msg import UUID

from conftest import FAKE_PARAMS, RUNNER_PARAMS, begin, body_rect, grid_for_panels, wait_until
from fk_auto import core
from fk_auto.auto_runner import AutoRunner
from fk_auto.fakes import FakeLift, SsResponse, scene_lug_responder
from fk_msgs.msg import AutoState, Layout, PanelResults
from fk_msgs.srv import AutoCommand
from fk_sim.fake_ss import FakeSsNode
from fk_sim.fake_th import FakeThNode
from ss_msgs.msg import CleanupDone

LONG_S = 30.0
PANEL = (3.0, 0.0)


def ids_of(h):
    return [p.panel_id for p in h.layouts[-1].panels] if h.layouts else []


class SsHarness:
    """auto_runner (ros_ss=True) と fake_th と fake_ss を別スレッドで回し、probe で見る。"""

    def __init__(self, ss_version='6', survey_depth=0.6, recheck_depth=None,
                 recheck_measured=True, reject=False, result_delay_ms=200,
                 cleanup_delay_ms=200, fake_params=None, panels=None, runner_params=None):
        self.errors = []
        # panels: [(x, y, depth)] の一覧。指定したら survey_depth 等より優先する
        # （背中合わせの盤（2 m）など複数を置く用。WP-AUTO-10）。
        self.panels_spec = panels
        self.survey_depth = survey_depth
        self.recheck_depth = recheck_depth
        self.recheck_measured = recheck_measured
        self.lift = FakeLift(mechanism_attached=True)   # 測定機構なしの道は mechanism_bypass で入る
        self.runner = AutoRunner(lift=self.lift, ros_ss=True, pre_step=[self.lift.advance],
                                 parameter_overrides=[Parameter(k, value=v)
                                                      for k, v in dict(RUNNER_PARAMS,
                                                                     **(runner_params or {})).items()])
        fp = dict(FAKE_PARAMS, **(fake_params or {}))
        self.fake = FakeThNode(parameter_overrides=[Parameter(k, value=v) for k, v in fp.items()])
        self.ssnode = FakeSsNode(parameter_overrides=[
            Parameter('interface_version', value=ss_version),
            Parameter('result_delay_ms', value=result_delay_ms),
            Parameter('cleanup_delay_ms', value=cleanup_delay_ms),
            Parameter('status_period_ms', value=100)])
        self.fake.model.grid = grid_for_panels(self.panels_spec) \
            if self.panels_spec is not None else grid_for_panels([(PANEL[0], PANEL[1], self.survey_depth)])
        self.ssnode.fake.responder = self._respond
        self.ssnode.fake.reject_requests = reject
        self.probe = Node('fk_test_ss_probe')
        self.states, self.layouts, self.results, self.cleanups = [], [], [], []
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.probe.create_subscription(AutoState, '/fk/auto/state', self.states.append, qos)
        self.probe.create_subscription(Layout, '/fk/auto/layout', self.layouts.append, qos)
        self.probe.create_subscription(PanelResults, '/fk/auto/results', self.results.append, qos)
        self.probe.create_subscription(
            CleanupDone, '/ss/locate/cleanup_done', self.cleanups.append,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.auto_cmd = self.probe.create_client(AutoCommand, '/fk/auto/command')
        self._cleanup_pub = self.probe.create_publisher(
            CleanupDone, '/ss/locate/cleanup_done',
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._stop = False
        self.execs = []
        for node, ex in ((self.runner, SingleThreadedExecutor()),
                         (self.fake, SingleThreadedExecutor()),
                         (self.probe, SingleThreadedExecutor()),
                         (self.ssnode, MultiThreadedExecutor())):
            ex.add_node(node)
            t = threading.Thread(target=self._spin, args=(ex,), daemon=True)
            t.start()
            self.execs.append((ex, t))

    def _spin(self, ex):
        while not self._stop:
            try:
                ex.spin_once(timeout_sec=0.02)
            except Exception as e:   # 試験の道具: 死なずに記録する
                self.errors.append(e)

    def _respond(self, req):
        def pose():
            m = self.fake.model
            return core.Pose(m.x, m.y, m.yaw)
        if self.panels_spec is not None:
            panels = [(wx, wy, math.pi, 1.0, wd) for (wx, wy, wd) in self.panels_spec]
            return scene_lug_responder(pose, panels, max_distance_m=10.0)(req)
        is_recheck = req.azimuth_span_rad < 2 * math.pi - 1e-6
        depth = self.recheck_depth if (is_recheck and self.recheck_depth is not None) \
            else self.survey_depth
        panels = [(PANEL[0], PANEL[1], math.pi, 1.0, depth)]
        return scene_lug_responder(pose, panels, max_distance_m=10.0)(req)

    @property
    def state(self):
        return self.states[-1] if self.states else None

    @property
    def phase(self):
        return self.states[-1].phase if self.states else None

    @property
    def gate_reason(self):
        return self.states[-1].gate_reason if self.states else None

    def command(self, name, ids=(), timeout_s=5.0):
        assert self.auto_cmd.wait_for_service(timeout_sec=timeout_s)
        req = AutoCommand.Request()
        req.command, req.panel_ids = name, list(ids)
        fut = self.auto_cmd.call_async(req)
        assert wait_until(fut.done, timeout_s), 'auto_runner が応答しない'
        return fut.result().accepted, fut.result().reject_reason

    def enter_auto(self):
        assert wait_until(self.fake.link_ok, 3.0)
        assert self.fake.do(self.fake.model.human_enter_auto)
        assert wait_until(lambda: self.state and self.state.th_mode == 'AUTO_MEASURE', 3.0)

    def to_select(self):
        self.enter_auto()
        begin(self)
        assert wait_until(lambda: len(ids_of(self)) == 1 and self.phase == 'SELECT', LONG_S), \
            self.state

    def publish_foreign_cleanup(self):
        m = CleanupDone()
        m.header.stamp = self.probe.get_clock().now().to_msg()
        m.goal_id = UUID(uuid=list(uuid.uuid4().bytes))
        m.reason = 'completed'
        m.lift_restored = True
        self._cleanup_pub.publish(m)

    def close(self):
        self._stop = True
        for ex, t in self.execs:
            t.join(timeout=2.0)
            ex.shutdown()
        for n in (self.runner, self.fake, self.probe, self.ssnode):
            n.destroy_node()


@pytest.fixture
def make_ss_harness(ros_context):
    made = []

    def make(**kw):
        h = SsHarness(**kw)
        made.append(h)
        return h
    yield make
    for h in made:
        h.close()


def test_layout_is_made_through_ros_ss_port(make_ss_harness):
    """配置図ができる（/fk/auto/layout に盤が出て、depth_measured が fake_ss の指定どおり）。"""
    h = make_ss_harness(survey_depth=0.6)
    h.to_select()
    panel = h.layouts[-1].panels[0]
    assert panel.depth_measured is True and panel.depth_m == pytest.approx(0.6)
    assert h.command('auto.start', ids=ids_of(h))[0]
    assert wait_until(lambda: h.phase == 'FINISH', LONG_S), h.state
    assert not h.errors


def test_fake_ss_rejection_gives_ss_rejected_and_does_not_stall(make_ss_harness):
    """fake_ss が依頼を断る → survey_reason が ss_rejected、止まらない（SELECT に出る）。"""
    h = make_ss_harness(reject=True)
    h.enter_auto()
    begin(h)
    assert wait_until(lambda: h.phase == 'SELECT', LONG_S), h.state
    assert wait_until(lambda: h.layouts and h.layouts[-1].survey_reason == 'ss_rejected', LONG_S), \
        h.layouts[-1] if h.layouts else None
    assert h.layouts[-1].survey_reason == 'ss_rejected'
    assert h.layouts[-1].panels == []
    assert not h.errors


def test_foreign_cleanup_done_does_not_finish_the_request(make_ss_harness):
    """自分が出していない goal_id の後片付けの完了を受けても、依頼は終わらない。"""
    h = make_ss_harness(result_delay_ms=2500)
    h.enter_auto()
    begin(h)
    assert wait_until(lambda: len(h.ssnode.fake.requests) >= 1, LONG_S)
    h.publish_foreign_cleanup()
    time.sleep(1.0)
    assert h.phase == 'SURVEY'      # 終わったことになっていない
    assert wait_until(lambda: h.phase == 'SELECT' and len(ids_of(h)) == 1, LONG_S), h.state
    assert len(ids_of(h)) == 1


@pytest.mark.parametrize('ver', ['5', '4'])
def test_ss_version_not_6_does_not_send_the_request(make_ss_harness, ver):
    """fake_ss の版が "6" でない → 依頼を出さない（gate_reason が state_unreadable）。"""
    h = make_ss_harness(ss_version=ver)
    h.enter_auto()
    begin(h)
    assert wait_until(lambda: h.phase == 'SURVEY' and h.gate_reason == 'state_unreadable',
                      LONG_S), h.state
    time.sleep(0.5)
    assert h.ssnode.fake.requests == []
    assert not h.errors


def test_panels_without_lugs_give_empty_layout_through_ros_ss_port(make_ss_harness):
    """ss が盤の矩形だけ返し金具を返さない場面では、配置図は空になる（矩形の道は無い）。"""
    import dataclasses as _dc
    h = make_ss_harness()
    base = h.ssnode.fake.responder

    def responder(req):
        return _dc.replace(base(req), lugs=())

    h.ssnode.fake.responder = responder
    h.enter_auto()
    begin(h)
    assert wait_until(lambda: h.phase == 'SELECT', LONG_S), h.state
    assert ids_of(h) == []
    assert not h.errors


def test_ros_ss_port_itself_discards_foreign_cleanup(make_ss_harness):
    """RosSsPort が他人の goal_id の後片付けの完了を捨てること（Runner の絞り込みとは別に）。"""
    from fk_auto.ros_ss import RosSsPort
    h = make_ss_harness(result_delay_ms=800)
    node = Node('fk_ros_ss_port_probe')
    port = RosSsPort(node)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    stop = False

    def spin():
        while not stop:
            ex.spin_once(timeout_sec=0.02)
    t = threading.Thread(target=spin, daemon=True)
    t.start()
    try:
        assert wait_until(lambda: port.status().state == 'IDLE', LONG_S), port.status()
        rid = port.request(-math.pi, 2 * math.pi, 0.0, 10.0, 2.35, 0.135, 0.025)
        assert rid and len(rid) == 32
        assert wait_until(lambda: len(h.ssnode.fake.requests) == 1, LONG_S)
        h.publish_foreign_cleanup()
        time.sleep(0.5)
        assert port.poll_cleanups() == []       # 他人の完了は溜めない
        got = []
        assert wait_until(lambda: (got.extend(port.poll_cleanups()), bool(got))[1], LONG_S)
        assert [c.request_id for c in got] == [rid]
    finally:
        stop = True
        t.join(timeout=2.0)
        ex.shutdown()
        node.destroy_node()


def test_request_carries_panel_dimensions_over_ros(make_ss_harness):
    """版 6: 設定の天面の高さと縁の寸法が、auto_runner の設定から ROS の依頼まで取り違えずに届く。"""
    h = make_ss_harness(runner_params=dict(top_height_default_m=2.2, lug_front_inset_m=0.2,
                                           lug_side_inset_m=0.04))
    h.enter_auto()
    begin(h)
    assert wait_until(lambda: len(h.ssnode.fake.requests) >= 1, LONG_S), h.state
    rec = h.ssnode.fake.requests[0]
    assert (rec.top_height_m, rec.lug_front_inset_m, rec.lug_side_inset_m) == \
        pytest.approx((2.2, 0.2, 0.04))


def test_survey_finish_cancels_ss_and_cleanup_arrives(make_ss_harness):
    """SURVEY 中に fake_ss が結果を返さない設定で auto.finish を出す。
    fake_ss が取り消しを受け、後片付けの完了が届いて、状態機械が止まらず先へ進む（IDLE）。"""
    h = make_ss_harness()
    h.ssnode.fake.never_result = True
    h.enter_auto()
    begin(h)
    assert wait_until(lambda: len(h.ssnode.fake.requests) >= 1 and h.phase == 'SURVEY', LONG_S), \
        h.state
    assert h.command('auto.finish')[0]
    assert wait_until(lambda: h.phase == 'IDLE', LONG_S), h.state
    assert h.ssnode.fake.cancels, 'fake_ss が取り消しを受けていない'
    assert wait_until(lambda: len(h.cleanups) >= 1, LONG_S), '後片付けの完了が届いていない'
    assert h.cleanups[-1].reason == 'canceled'
    assert not h.errors


class _FakeFuture:
    """受け付けの返事をテストが手で届ける偽の future。"""

    def __init__(self):
        self._result = None
        self._cbs = []

    def result(self):
        return self._result

    def add_done_callback(self, cb):
        self._cbs.append(cb)

    def complete(self, result):
        self._result = result
        for cb in list(self._cbs):
            cb(self)


class _FakeHandle:
    def __init__(self):
        self.accepted = True
        self.cancelled = False

    def cancel_goal_async(self):
        self.cancelled = True

    def get_result_async(self):
        return _FakeFuture()          # 結果はこの試験では届けない


class _FakeClient:
    def __init__(self):
        self.future = _FakeFuture()
        self.handle = _FakeHandle()

    def server_is_ready(self):
        return True

    def send_goal_async(self, goal, goal_uuid=None):
        return self.future


def test_ros_ss_port_cancels_when_goal_accepted_after_cancel_request():
    """受けてもらう前に cancel() し、そのあと受けてもらったら cancel_goal_async が呼ばれること。"""
    from fk_auto.ros_ss import RosSsPort
    port = object.__new__(RosSsPort)     # 偽の future・handle で十分なのでノードを作らない
    port._version, port._phase, port._status_ms = '6', 'IDLE', 12345.0
    port._results, port._cleanups = [], []
    port._issued, port._handles, port._pending_cancel = set(), {}, set()
    client = _FakeClient()
    port._client = client
    rid = port.request(-math.pi, 2 * math.pi, 0.0, 10.0, 2.35, 0.135, 0.025)
    assert rid
    port.cancel(rid)                     # まだ受けてもらっていない
    assert not client.handle.cancelled
    client.future.complete(client.handle)   # ss が受け付けた
    assert client.handle.cancelled, '受けてもらったときに取り消しが送られていない'


# --- RosSsPort の金具の写し（版 5。LugPoint → SsLug） ---------------------------------

class _FakeResultFuture(_FakeFuture):
    pass


class _FakeResultHandle(_FakeHandle):
    def __init__(self, result):
        super().__init__()
        self._rf = _FakeFuture()
        self._rf._result = result

    def get_result_async(self):
        return self._rf


def _port_with_result(result):
    from fk_auto.ros_ss import RosSsPort
    port = object.__new__(RosSsPort)
    port._version, port._phase, port._status_ms = '6', 'IDLE', 12345.0
    port._results, port._cleanups = [], []
    port._issued, port._handles, port._pending_cancel = set(), {}, set()
    client = _FakeClient()
    handle = _FakeResultHandle(result)
    client.handle = handle

    def send(goal, goal_uuid=None):
        f = _FakeFuture()
        f._result = handle
        return f
    client.send_goal_async = send
    port._client = client
    rid = port.request(-math.pi, 2 * math.pi, 0.0, 10.0, 2.35, 0.135, 0.025)
    assert rid
    # 受け付けの返事が届く（_on_goal_sent → get_result_async の callback が登録される）
    port._on_goal_sent(rid, _CompletedFuture(handle))
    # 結果を届ける
    wrapped = type('Wrapped', (), {'result': result})()
    port._on_result(rid, _CompletedFuture(wrapped))
    return port, rid


class _CompletedFuture:
    def __init__(self, result):
        self._result = result

    def result(self):
        return self._result


def _lug_result(reason, lugs):
    from ss_msgs.action import LocatePanels
    r = LocatePanels.Result()
    r.reason = reason
    r.cleanup_limit_s = 5.0
    r.lugs = lugs
    return r


def _lug(x, y, height=2.39, measured=False, conf=0.9, ring_yaw_rad=0.0,
         ring_yaw_known=False, ring_yaw_std_deg=0.0):
    from ss_msgs.msg import LugPoint
    m = LugPoint()
    m.x_m, m.y_m = x, y
    m.ring_height_m = height
    m.height_measured = measured
    m.confidence = conf
    m.ring_yaw_rad = ring_yaw_rad
    m.ring_yaw_known = ring_yaw_known
    m.ring_yaw_std_deg = ring_yaw_std_deg
    return m


def test_ros_ss_port_maps_lug_point_to_ss_lug_height_only_when_measured():
    """height_measured が偽なら高さ無し・真なら ring_height_m。確からしさは confidence。"""
    result = _lug_result('completed', [_lug(1.0, 0.5, 2.39, False, 0.8),
                                       _lug(2.0, 0.5, 2.50, True, 0.7)])
    port, rid = _port_with_result(result)
    got = port.poll_results()
    assert len(got) == 1 and got[0].request_id == rid
    assert [(l.x_m, l.y_m, l.height_m, l.conf) for l in got[0].lugs] == [
        (1.0, 0.5, None, 0.8), (2.0, 0.5, 2.50, 0.7)]


def test_ros_ss_port_maps_ring_yaw_only_when_known():
    """版 6: ring_yaw_known が真なら向きとばらつきを詰め、偽なら None（値が入っていても）。"""
    from fk_auto.ros_ss import SS_INTERFACE_VERSION
    assert SS_INTERFACE_VERSION == "6"
    result = _lug_result('completed', [
        _lug(1.0, 0.5, ring_yaw_rad=0.7, ring_yaw_known=True, ring_yaw_std_deg=3.0),
        _lug(2.0, 0.5, ring_yaw_rad=0.7, ring_yaw_known=False, ring_yaw_std_deg=3.0)])
    port, rid = _port_with_result(result)
    got = port.poll_results()
    assert len(got) == 1
    assert got[0].lugs[0].ring_yaw_rad == 0.7
    assert got[0].lugs[0].ring_yaw_std_deg == 3.0
    assert got[0].lugs[1].ring_yaw_rad is None
    assert got[0].lugs[1].ring_yaw_std_deg is None


def test_ros_ss_port_maps_lugs_from_timed_out_result():
    """時間切れの結果でも金具が渡る。"""
    result = _lug_result('timeout', [_lug(1.5, 0.1, 2.39, False, 0.9)])
    port, rid = _port_with_result(result)
    got = port.poll_results()
    assert len(got) == 1 and got[0].reason == 'timeout'
    assert len(got[0].lugs) == 1 and got[0].lugs[0].x_m == 1.5


def test_ros_ss_port_maps_lugs_from_canceled_result():
    """取り消しの結果でも金具が渡る。"""
    result = _lug_result('canceled', [_lug(1.5, 0.1, 2.39, True, 0.9)])
    port, rid = _port_with_result(result)
    got = port.poll_results()
    assert len(got) == 1 and got[0].reason == 'canceled'
    assert got[0].lugs[0].height_m == 2.39
