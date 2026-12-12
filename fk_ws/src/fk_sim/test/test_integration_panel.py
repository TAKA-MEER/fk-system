"""WP-PANEL-02 結合試験: 偽の th（fake_th）・hve の偽の昇降部・偽物のアームの制御器（fake_arm）を相手に
auto_runner（mechanism_bypass: false）を起こして、1 面の盤を 5 点測って DONE にする。

hve の偽物（tools/fake_lift_server.py）の置き場は /root/hve-system（fk_ws/docker-compose.yml の
読み取り専用マウント）。無い環境では skip する。
天井はカメラの偽物の代わりに `ceiling_sensor: true` の接続から NO_ECHO を送る
（昇降部の上昇の判定を深くにしない。hve protocol-modules §2.3）。
"""
import importlib.util
import json
import math
import os
import socket
import subprocess
import sys
import threading
import time

import pytest

try:
    import conftest as _conftest
except ImportError:
    _conftest = None

HAVE_ROS = bool(_conftest is not None and _conftest.HAVE_ROS)

FAKE_CANDIDATES = [
    os.environ.get("FAKE_LIFT_SERVER", ""),
    "/root/hve-system/tools/fake_lift_server.py",
]
FAKE_PATH = next((p for p in FAKE_CANDIDATES if p and os.path.exists(p)), None)

if HAVE_ROS:
    from conftest import (MARGIN_S, RUNNER_PARAMS, begin, grid_for_panels, wait_until)
    from fk_auto.auto_runner import AutoRunner
    from fk_auto.fakes import FakeSs, scene_lug_responder
    from fk_auto.ws_arm import WsArmPort
    from fk_auto.ws_lift import WsLiftPort, _WsConnection
    from fk_msgs.msg import AutoState, Layout, PanelResults
    from fk_msgs.srv import AutoCommand
    from fk_sim.fake_arm import FakeArmConfig, FakeArmModel
    from fk_sim.fake_th import FakeThNode
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

needs_lift = pytest.mark.skipif(
    not HAVE_ROS or FAKE_PATH is None or importlib.util.find_spec("aiohttp") is None,
    reason="ROS 2・hve の偽の昇降部・aiohttp の無い環境")

LONG_S = 90.0


def _free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


class FakeLiftServer:
    def __init__(self):
        self.port = _free_port()
        self.proc = subprocess.Popen(
            [sys.executable, FAKE_PATH, "--port", str(self.port)],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            if self.proc.poll() is not None:
                raise RuntimeError("fake lift server exited early")
            try:
                with socket.create_connection(("127.0.0.1", self.port), timeout=0.2):
                    pass
                return
            except OSError:
                time.sleep(0.05)
        self.stop()
        raise RuntimeError("fake lift server did not start")

    def stop(self):
        self.proc.terminate()
        try:
            self.proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.proc.kill()


class CeilingReporter:
    """天井を NO_ECHO で送る接続（camera の偽物の代わり。hve protocol-modules §2.3）。"""

    def __init__(self, port):
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._run, args=(port,), daemon=True)

    def _run(self, port):
        while not self._stop.is_set():
            conn = None
            try:
                conn = _WsConnection("127.0.0.1", port, "/ws/module")
                conn.send_text(json.dumps(
                    {"t": "hello", "name": "hvc", "role": "control",
                     "operator": "auto", "ceiling_sensor": True, "fw": "fake-0.1.0"}))
                while not self._stop.is_set():
                    conn.poll_text()
                    conn.send_text(json.dumps(
                        {"t": "ceiling", "status": "NO_ECHO", "age_ms": 0}))
                    time.sleep(0.1)
            except Exception:
                time.sleep(0.05)
            finally:
                if conn is not None:
                    conn.close()

    def start(self):
        self._t.start()
        return self

    def stop(self):
        self._stop.set()


def _overrides(params):
    return [Parameter(k, value=v) for k, v in params.items()]


def _respond_factory(fake, panels):
    from fk_auto import core

    def respond(req):
        def pose():
            m = fake.model
            return core.Pose(m.x, m.y, m.yaw)
        rects = [(wx, wy, math.pi, 1.0, 0.6) for (wx, wy) in panels]
        return scene_lug_responder(pose, rects, max_distance_m=10.0)(req)
    return respond


class PanelHarness:
    """fake_th + fake lift + fake arm + auto_runner（mechanism_bypass: false）。"""

    def __init__(self, cover_count=0, panels=((3.0, 0.0),), covers=None,
                 pose_from_fake=False):
        from fk_sim import fake_arm as _fa

        self.lift = FakeLiftServer()
        self.ceiling = CeilingReporter(self.lift.port).start()
        self.pc_port = _free_port()
        cfg = FakeArmConfig(move_s=0.2, phase_s=0.1, lower_mm=100.0,
                            cover_count=cover_count, pc_port=self.pc_port,
                            lift_host="127.0.0.1", lift_port=self.lift.port,
                            pose_source="gazebo" if covers else "none",
                            covers=list(covers or []))
        self.arm_model = FakeArmModel(cfg)
        self._arm_stop = threading.Event()
        self._arm_thread = threading.Thread(
            target=_fa.run_server, args=(self.arm_model, cfg), daemon=True)
        self._arm_thread.start()
        self._wait_port(self.pc_port)

        self.panels = list(panels)
        self.fake = FakeThNode(parameter_overrides=_overrides(
            dict(measure_link_timeout_ms=600, status_period_ms=50,
                 interface_version="1", nav_time_ms=300)))
        if pose_from_fake:
            # 偽の腕の位置の取り手に fake_th の機体の位置を差し込む（Gazebo の代わり）。
            self.arm_model.pose_provider = lambda: (
                self.fake.model.x, self.fake.model.y, self.fake.model.yaw)
        self.ss = FakeSs(responder=_respond_factory(self.fake, self.panels))
        self._pre = [self.ss.advance]
        params = dict(RUNNER_PARAMS, mechanism_bypass=False, fk_web_port=0)
        self.runner = AutoRunner(
            lift=WsLiftPort(host="127.0.0.1", port=self.lift.port, cmd_period_ms=100,
                            state_stale_ms=500, lower_speed_mmps=100,
                            goto_speed_mmps=40),
            ss=self.ss,
            arm_ctl=WsArmPort(host="127.0.0.1", port=self.pc_port,
                              state_stale_ms=1000),
            pre_step=self._pre,
            parameter_overrides=_overrides(params))
        self.fake.model.grid = grid_for_panels(self.panels)
        self.probe = Node("fk_panel_probe")
        self.states, self.layouts, self.results = [], [], []
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.probe.create_subscription(AutoState, "/fk/auto/state", self.states.append, qos)
        self.probe.create_subscription(Layout, "/fk/auto/layout", self.layouts.append, qos)
        self.probe.create_subscription(PanelResults, "/fk/auto/results", self.results.append, qos)
        self.auto_cmd = self.probe.create_client(AutoCommand, "/fk/auto/command")
        self.errors = []
        self._stop = False
        self.execs = []
        for node in (self.runner, self.fake, self.probe):
            ex = SingleThreadedExecutor()
            ex.add_node(node)
            t = threading.Thread(target=self._spin, args=(ex,), daemon=True)
            t.start()
            self.execs.append((ex, t))

    def _spin(self, ex):
        while not self._stop:
            try:
                ex.spin_once(timeout_sec=0.02)
            except Exception as e:  # 試験の道具: 死なずに記録する
                self.errors.append(e)

    @staticmethod
    def _wait_port(port):
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            try:
                with socket.create_connection(("127.0.0.1", port), timeout=0.2):
                    return
            except OSError:
                time.sleep(0.05)
        raise RuntimeError(f"fake_arm port {port} did not open")

    @property
    def state(self):
        return self.states[-1] if self.states else None

    @property
    def phase(self):
        return self.states[-1].phase if self.states else None

    def command(self, name, ids=(), timeout_s=5.0):
        assert self.auto_cmd.wait_for_service(timeout_sec=timeout_s)
        req = AutoCommand.Request()
        req.command, req.panel_ids, req.arm_confirmed = name, list(ids), False
        fut = self.auto_cmd.call_async(req)
        assert wait_until(fut.done, timeout_s), "auto_runner が応答しない"
        return fut.result().accepted, fut.result().reject_reason

    def enter_auto(self):
        assert wait_until(self.fake.link_ok, MARGIN_S + 1.0)
        assert self.fake.do(self.fake.model.human_enter_auto)
        assert wait_until(lambda: self.state and self.state.th_mode == "AUTO_MEASURE", MARGIN_S)

    def begin(self):
        assert wait_until(lambda: self.command("auto.begin")[0], 30.0)

    def ids(self):
        return [p.panel_id for p in self.layouts[-1].panels] if self.layouts else []

    def close(self):
        self._stop = True
        try:
            self.runner._lift_port.close()
        except Exception:
            pass
        try:
            self.runner._arm_ctl.close()
        except Exception:
            pass
        for ex, t in self.execs:
            t.join(timeout=2.0)
            ex.shutdown()
        for n in (self.runner, self.fake, self.probe):
            n.destroy_node()
        self.ceiling.stop()
        # fake_arm のサーバは aiohttp の run_app が回しているので、プロセス側で止めるため
        # この試験ではスレッドのままにする（アイドルで polling は止まらないため、終了時に
        # プロセスが終わる。pytest が終わればスレッドも消える）。
        self.lift.stop()


def _result_rows(h):
    if not h.results:
        return []
    return [(r.panel_id, r.result, r.reason) for r in h.results[-1].results]


@pytest.fixture
def panel_harness():
    h = PanelHarness(cover_count=0, panels=((3.0, 0.0),))
    yield h
    h.close()


@pytest.fixture
def panel_harness_cover():
    h = PanelHarness(cover_count=1, panels=((3.0, 0.0),))
    yield h
    h.close()


def _to_select(h):
    h.enter_auto()
    h.begin()
    assert wait_until(lambda: len(h.ids()) == 1 and h.phase == "SELECT", LONG_S)


@needs_lift
def test_panel_five_points_done(panel_harness):
    """1 面を 5 点測って DONE（points が理由に載る）。"""
    h = panel_harness
    _to_select(h)
    assert h.command("auto.start", ids=h.ids())[0]
    assert wait_until(lambda: h.phase == "FINISH", LONG_S), h.state
    rows = _result_rows(h)
    assert rows and rows[0][1] == "DONE", rows
    reason = rows[0][2]
    for name in ("center", "near_left", "near_right", "far_left", "far_right"):
        assert f"{name}=done" in reason, reason
    assert h.arm_model._cover_seen == 5, h.arm_model._cover_seen
    assert not h.errors


@needs_lift
def test_panel_cover_at_corner_point_remeasured_done():
    """架空のカバーが四隅の near_left の点にかかる場面: COVER_BACK で下がって done。

    手計算: 盤は (3.0, 0.0)・幅 1.0・奥行き 0.6・front_yaw=π（ss の矩形の向き）。
    近い面の中央は (3.0-0.3, 0)=(2.7, 0)、n=(-1, 0)、幅の向き w=(0, -1)。
    near_left は s=-0.1（内側 100 mm）・t=-0.4 なので (2.8, 0.4)。その点に
    中心を置いた 0.08 角の架空のカバーを置く。偽の腕の位置は fake_th の
    機体の位置（真の位置の代わり）を差し込む。
    """
    cover = {"x": 2.8, "y": 0.4, "yaw": math.pi, "w": 0.08, "d": 0.08, "top": 2.5}
    h = PanelHarness(cover_count=0, panels=((3.0, 0.0),), covers=[cover],
                     pose_from_fake=True)
    try:
        _to_select(h)
        assert h.command("auto.start", ids=h.ids())[0]
        assert wait_until(lambda: h.phase == "FINISH", LONG_S), h.state
        rows = _result_rows(h)
        assert rows and rows[0][1] == "DONE", rows
        assert "near_left=done" in rows[0][2], rows  # cover のあと下げて測り直し done
        # 最初の点（center）のあと near_left で cover が1回以上あった分の measure がある。
        assert h.arm_model._cover_seen >= 6, h.arm_model._cover_seen
        assert any("cover=0" in line for line in h.arm_model.cover_judge_logs), \
            h.arm_model.cover_judge_logs
        assert not h.errors
    finally:
        h.close()


@needs_lift
def test_panel_cover_first_point_remeasured_done(panel_harness_cover):
    """fake_arm_cover_count=1: 最初の点は cover の流れ（下げて測り直す）を通って done。"""
    h = panel_harness_cover
    _to_select(h)
    assert h.command("auto.start", ids=h.ids())[0]
    assert wait_until(lambda: h.phase == "FINISH", LONG_S), h.state
    rows = _result_rows(h)
    assert rows and rows[0][1] == "DONE", rows
    reason = rows[0][2]
    assert "center=done" in reason, reason  # cover のあとに測り直して done
    # 最初の点の分だけ多く measure を受けている
    assert h.arm_model._cover_seen == 6, h.arm_model._cover_seen
    assert not h.errors
