"""WP-AUTO-19 結合試験: fake_th の /measure/status の blocked_reason が auto_runner の
RosThPort を経て状態機械へ移る。

auto_runner（本物の ss の口 RosSsPort）＋ fake_th ＋ fake_ss を ROS 2 で通す。
fake_th の departure_check_m は既定（0.689 m）。立ち位置は盤の面から 0.889 m
（stand_margin_m=0.5）で、着く所の円に盤のマスが入らない。
"""
import pytest

from conftest import begin, wait_until
from test_integration_ss import SsHarness, ids_of
from fk_auto.core import Grid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from th_system_msgs.msg import MeasureStatus

LONG_S = 30.0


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


def result_rows(h):
    return [(r.panel_id, r.result, r.reason, r.side)
            for r in h.results[-1].results] if h.results else []


def _subscribe_status(h):
    msgs = []
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    h.probe.create_subscription(MeasureStatus, '/measure/status', msgs.append, qos)
    return msgs


def test_blocked_reason_moves_from_measure_status_to_runner(make_ss_harness):
    """正面の立ち位置への発進の向きに物: /measure/status に corner_obstacle が出て、
    状態機械は再計算として数え、reroute_max で no_path になる。"""
    h = make_ss_harness(panels=[(3.0, 0.0, 2.0)], fake_params=dict(nav_time_ms=300),
                        runner_params=dict(reroute_max=1, blocked_wait_s=0.5))
    statuses = _subscribe_status(h)
    h.fake.do(lambda: setattr(h.fake.model, 'corner_direction_obstacle', True))
    h.enter_auto()
    begin(h)
    assert wait_until(lambda: len(ids_of(h)) == 1 and h.phase == 'SELECT', LONG_S), h.state
    assert h.command('auto.start', ids=ids_of(h))[0]
    assert wait_until(lambda: h.phase == 'FINISH', LONG_S), h.state
    assert wait_until(lambda: result_rows(h) == [
        ('P001', 'SKIPPED', 'no_path', 'front'),
    ], LONG_S), result_rows(h)
    reasons = {m.blocked_reason for m in statuses if m.blocked}
    assert 'corner_obstacle' in reasons, reasons
    assert not h.errors


def test_goal_obstacle_moves_from_measure_status_and_skips_stand(make_ss_harness):
    """着く所の円に物: /measure/status に goal_obstacle が出て、立ち位置は stand_blocked で飛ぶ。"""
    h = make_ss_harness(panels=[(3.0, 0.0, 2.0)], fake_params=dict(nav_time_ms=300))
    statuses = _subscribe_status(h)
    # 正面の立ち位置 (1.111,0) の 0.689 m の円に入る塞がったマス（発進位置からは遠い）
    g = h.fake.model.grid
    data = list(g.data)
    for row in range(g.height):
        for col in range(g.width):
            cx = g.origin_x + (col + 0.5) * g.resolution
            cy = g.origin_y + (row + 0.5) * g.resolution
            if abs(cx - 1.45) < 0.1 and abs(cy - 0.45) < 0.1:
                data[row * g.width + col] = 100
    h.fake.model.grid = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                             g.origin_yaw)
    h.enter_auto()
    begin(h)
    assert wait_until(lambda: len(ids_of(h)) == 1 and h.phase == 'SELECT', LONG_S), h.state
    assert h.command('auto.start', ids=ids_of(h))[0]
    assert wait_until(lambda: h.phase == 'FINISH', LONG_S), h.state
    assert wait_until(lambda: result_rows(h) == [
        ('P001', 'SKIPPED', 'stand_blocked', 'front'),
    ], LONG_S), result_rows(h)
    reasons = {m.blocked_reason for m in statuses if m.blocked}
    assert 'goal_obstacle' in reasons, reasons
    assert not h.errors
