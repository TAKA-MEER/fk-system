"""結合試験の土台。auto_runner と fake_th を 1 つの pytest プロセスの中で別の実行器（別スレッド）に起こし、
ROS 2（DDS）で通す。ROS_DOMAIN_ID は 78（scripts/test.sh が 10 では回さない）。"""
import os
import sys
import threading
import time

# ホスト（素の python）で import できるようにする（fk_auto/test/conftest.py と同じ守り）。
# コンテナでは colcon の install 済みが入っているので、入れても同じ中身に当たる。
_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
for _p in (_SRC, os.path.join(os.path.dirname(_SRC), "fk_auto")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import pytest

import math

# ROS 2 の無いホスト（素の python）でも集めるだけはできるようにする。
# ROS の試験は HAVE_ROS が無いと各 fixture で skip になる（WP-PANEL-02）。
try:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    from fk_msgs.msg import AutoState, Layout, PanelResults
    from fk_msgs.srv import AutoCommand
    from fk_auto.auto_runner import AutoRunner
    from fk_sim.fake_th import FakeThNode
    from th_system_msgs.srv import MeasureCommand

    HAVE_ROS = True
except ImportError:
    HAVE_ROS = False

from fk_auto import core
from fk_auto.fakes import FakeLift, FakeSs, SsResponse, scene_lug_responder

# 試験は速く回すため、既定より短くする。待つ上限はここから計算する（固定 sleep にしない）
# stand_margin_m=0.5 は params.yaml と同じ（立ち位置は盤の面から 0.889 m。
# fake_th の発進前の確認 0.689 m の内側に止まらないため。WP-AUTO-17）
RUNNER_PARAMS = dict(heartbeat_period_ms=100, runner_stall_ms=300, runner_period_ms=50,
                     state_period_ms=200, th_status_stale_ms=300, panel_depth_min_m=0.3,
                     stand_margin_m=0.5, fk_web_port=0)
FAKE_PARAMS = dict(measure_link_timeout_ms=600, status_period_ms=50)
MARGIN_S = 1.5   # DDS の発見・スケジューラのゆらぎ用の余裕
ALLOWED_CMDS = {'meas.goal', 'meas.start', 'meas.reroute', 'meas.stop', 'meas.abort', 'meas.finish'}


def wait_until(cond, timeout_s, interval_s=0.02):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(interval_s)
    return bool(cond())


def begin(h, timeout_s=30.0):
    """auto.begin を、受け付けられるまで出し直す（SUT が th の状態を読むまで待つ）。
    fake_th が状態を 10 Hz の周期でしか出さないため、入った直後に出すと拒否される。"""
    assert wait_until(lambda: h.command('auto.begin')[0], timeout_s)


def ids_of(h):
    return [p.panel_id for p in h.layouts[-1].panels] if h.layouts else []


def _overrides(params):
    return [Parameter(k, value=v) for k, v in params.items()]


def body_rect(wx, wy, wyaw, pose, w=1.0, d=0.6, unmeasured=False):
    """世界の盤（地図の座標）を、th の位置を基準にした機体基準の矩形にする。
    ss は機体に向いていた辺を基準に返す（背面側から見れば背面が基準の辺）。
    奥行きが測れていない盤（unmeasured）は正面側では 0.86 m を返す。"""
    from fk_auto.fakes import facing_ss_rect
    p = core.Pose(pose[0], pose[1], pose[2])
    if unmeasured:
        fx, fy = math.cos(wyaw), math.sin(wyaw)
        if (pose[0] - wx) * fx + (pose[1] - wy) * fy > 0:
            return facing_ss_rect(wx, wy, wyaw, w, d, p, assumed_depth_m=0.86,
                                  depth_measured=False)
    return facing_ss_rect(wx, wy, wyaw, w, d, p)


def grid_for_panels(panels):
    """盤の矩形だけ塞いだ地図（[fk_auto/test/test_runner_world.py の World._make_grid と同じ）。"""
    w = h = 200
    res = 0.1
    ox, oy = -10.0, -10.0
    rects = []
    for spec in panels:
        wx, wy = spec[0], spec[1]
        hd = (spec[2] / 2.0) if len(spec) > 2 else 0.3
        rects.append((wx - hd, wy - 0.5 - 0.3, wx + hd, wy + 0.5 + 0.3))
    # 同じ金具の線（中心と奥行きが同じ盤が並ぶ）は列を 1 つの矩形として塞ぐ
    groups = {}
    for spec, r in zip(panels, rects):
        hd = (spec[2] / 2.0) if len(spec) > 2 else 0.3
        groups.setdefault((spec[0], hd), []).append(r)
    rects = [(min(r[0] for r in rs), min(r[1] for r in rs),
              max(r[2] for r in rs), max(r[3] for r in rs)) for rs in groups.values()]
    data = [0] * (w * h)
    for row in range(h):
        for col in range(w):
            cx, cy = ox + (col + 0.5) * res, oy + (row + 0.5) * res
            if any(x0 <= cx <= x1 and y0 <= cy <= y1 for (x0, y0, x1, y1) in rects):
                data[row * w + col] = 100
    return core.Grid(res, ox, oy, w, h, data)


class Harness:
    """auto_runner と fake_th を別の実行器（別スレッド）で回し、probe で /fk/auto/* を見る。

    ports=True: 昇降機（FakeLift）と ss（FakeSs。panels の盤を返す）を auto_runner に渡す。
    測定機構なしの道は設定の mechanism_bypass（既定 true）で入る（§2.3）。FakeLift の
    mechanism_attached は既定の True（本物の昇降部は「付いていない」を出さない）。
    ports=False: 口を渡さない（本番の起動と同じ）。
    実行器のスレッドは例外で死なない（記録して回り続ける）。break_step=True で step の前で例外を出す。
    """

    def __init__(self, fake_version='1', ports=False, panels=((3.0, 0.0), (3.0, 4.0)),
                 fake_params=None, runner_params=None, estimate_proxy=None,
                 arm=None, web_port=0):
        self.panels = list(panels)
        self.errors = []
        self.break_step = False        # pre_step の段階で例外を出す
        self.break_runner_step = False  # Runner.step 自身が例外を出す
        self.th_commands = []
        self.lift = self.ss = None
        self.arm = arm
        pre = []
        if ports:
            self.lift = FakeLift(mechanism_attached=True)
            self.ss = FakeSs(responder=self._respond)
            pre = [self.lift.advance, self.ss.advance, self._maybe_break]
        else:
            pre = [self._maybe_break]
        if self.arm is not None:
            pre.append(self.arm.advance)
        runner_params = dict(RUNNER_PARAMS, **(runner_params or {}))
        if web_port is not None:
            runner_params['fk_web_port'] = web_port
        self.runner = AutoRunner(lift=self.lift, ss=self.ss, arm_ctl=self.arm, pre_step=pre,
                                 estimate_proxy=estimate_proxy,
                                 parameter_overrides=_overrides(runner_params))
        fp = dict(FAKE_PARAMS, interface_version=fake_version, **(fake_params or {}))
        real_step = self.runner.runner.step

        def step(now_ms):
            if self.break_runner_step:
                raise RuntimeError('Runner.step が例外を出す（試験）')
            return real_step(now_ms)
        self.runner.runner.step = step
        self.fake = FakeThNode(parameter_overrides=_overrides(fp))
        self.fake.model.grid = grid_for_panels(self.panels)
        real_submit = self.fake.model.submit

        def logging_submit(cid, cmd, now, **kw):
            self.th_commands.append(cmd)
            return real_submit(cid, cmd, now, **kw)
        self.fake.model.submit = logging_submit
        self.probe = Node('fk_test_probe')
        self.states, self.layouts, self.results = [], [], []
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.probe.create_subscription(AutoState, '/fk/auto/state', self.states.append, qos)
        self.probe.create_subscription(Layout, '/fk/auto/layout', self.layouts.append, qos)
        self.probe.create_subscription(PanelResults, '/fk/auto/results', self.results.append, qos)
        self.cmd = self.probe.create_client(MeasureCommand, '/measure/command')
        self.auto_cmd = self.probe.create_client(AutoCommand, '/fk/auto/command')
        self._stop = False
        self._runner_dead = False
        self.execs = []
        for n in (self.runner, self.fake, self.probe):
            ex = SingleThreadedExecutor()
            ex.add_node(n)
            t = threading.Thread(target=self._spin, args=(ex, n is self.runner), daemon=True)
            t.start()
            self.execs.append((ex, t))

    def _spin(self, ex, is_runner=False):
        while not self._stop and not (is_runner and self._runner_dead):
            try:
                ex.spin_once(timeout_sec=0.02)
            except Exception as e:   # 試験の道具: 死なずに記録する
                self.errors.append(e)

    def restart_runner(self):
        """auto_runner を作り直す（fake_th は動かしたまま）。昇降機・ss の偽物も作り直す。"""
        old_ex, old_t = self.execs[0]
        self._runner_dead = True
        old_t.join(timeout=2.0)
        old_ex.shutdown()
        if self.runner._web is not None:
            self.runner._web.close()
        self.runner.destroy_node()
        self.lift = FakeLift(mechanism_attached=False)
        self.ss = FakeSs(responder=self._respond)
        pre = [self.lift.advance, self.ss.advance, self._maybe_break]
        self.runner = AutoRunner(lift=self.lift, ss=self.ss, pre_step=pre,
                                 parameter_overrides=_overrides(RUNNER_PARAMS))
        # estimate_proxy は渡されなかったときのスレッドの口は呼び出し側で片付ける（既定の口）
        self._runner_dead = False
        ex = SingleThreadedExecutor()
        ex.add_node(self.runner)
        t = threading.Thread(target=self._spin, args=(ex, True), daemon=True)
        t.start()
        self.execs[0] = (ex, t)
        return self.runner

    def _maybe_break(self, now_ms):
        if self.break_step:
            raise RuntimeError('step を止める（試験）')

    def _respond(self, req):
        def pose():
            m = self.fake.model
            return core.Pose(m.x, m.y, m.yaw)
        panels = [(wx, wy, math.pi, 1.0, 0.6) for (wx, wy) in self.panels]
        return scene_lug_responder(pose, panels, max_distance_m=10.0)(req)

    @property
    def state(self):
        return self.states[-1] if self.states else None

    @property
    def gate_reason(self):
        return self.states[-1].gate_reason if self.states else None

    @property
    def phase(self):
        return self.states[-1].phase if self.states else None

    def command(self, name, ids=(), arm_confirmed=False, timeout_s=5.0):
        """/fk/auto/command を呼ぶ。応答 (accepted, reject_reason)。"""
        assert self.auto_cmd.wait_for_service(timeout_sec=timeout_s)
        req = AutoCommand.Request()
        req.command, req.panel_ids, req.arm_confirmed = name, list(ids), arm_confirmed
        fut = self.auto_cmd.call_async(req)
        assert wait_until(fut.done, timeout_s), 'auto_runner が応答しない'
        return fut.result().accepted, fut.result().reject_reason

    def send_command(self, command_id='t1', command='meas.start', timeout_s=5.0):
        assert self.cmd.wait_for_service(timeout_sec=timeout_s)
        req = MeasureCommand.Request()
        req.command_id = command_id
        req.command = command
        fut = self.cmd.call_async(req)
        assert wait_until(fut.done, timeout_s), 'fake_th が応答しない'
        return fut.result()

    def enter_auto(self):
        """人が自律測定に入る（fake_th）。auto_runner が AUTO_MEASURE を読むまで待つ。"""
        assert wait_until(self.fake.link_ok, MARGIN_S + 1.0)
        assert self.fake.do(self.fake.model.human_enter_auto)
        assert wait_until(lambda: self.state and self.state.th_mode == 'AUTO_MEASURE', MARGIN_S)

    def close(self):
        self._stop = True
        if self.runner._web is not None:
            self.runner._web.close()
        for ex, t in self.execs:
            t.join(timeout=2.0)
            ex.shutdown()
        for n in (self.runner, self.fake, self.probe):
            n.destroy_node()
        if getattr(self.runner, '_estimate_proxy', None) is not None:
            try:
                self.runner._estimate_proxy.shutdown()
            except Exception:
                pass


@pytest.fixture(scope='session', autouse=True)
def ros_context():
    if not HAVE_ROS:
        yield
        return
    assert os.environ.get('ROS_DOMAIN_ID') not in (None, '10'), 'ROS_DOMAIN_ID が実機(10)か未設定'
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def harness():
    if not HAVE_ROS:
        pytest.skip('ROS 2 が無いホスト（コンテナで回す）')
    h = Harness()
    yield h
    h.close()


@pytest.fixture
def make_harness():
    if not HAVE_ROS:
        pytest.skip('ROS 2 が無いホスト（コンテナで回す）')
    made = []

    def make(**kw):
        h = Harness(**kw)
        made.append(h)
        return h
    yield make
    for h in made:
        h.close()


@pytest.fixture
def harness_v2():
    if not HAVE_ROS:
        pytest.skip('ROS 2 が無いホスト（コンテナで回す）')
    h = Harness(fake_version='2')
    yield h
    h.close()
