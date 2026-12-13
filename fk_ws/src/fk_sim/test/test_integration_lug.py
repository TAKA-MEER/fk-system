"""WP-AUTO-12 結合試験: 奥の金具を隠す偽の ss 相手に、
背中合わせの深い盤を選ぶと、正面側のあと背面側を回り、配置図の盤の depth_measured が真になる。

偽の th・偽の昇降機・偽の ss（FakeSs）を ROS 2 で通す。地図には盤の矩形だけ塞がっている。
"""
import math

import pytest

from conftest import Harness, begin, wait_until
from fk_auto import core
from fk_auto.core import Grid
from fk_auto.fakes import scene_lug_responder

LONG_S = 60.0
PANEL = [(3.0, 0.0, math.pi, 1.2, 2.0)]     # 背中合わせの深い盤（奥行き 2.0 m）


def make_grid():
    w = h = 100
    res = 0.1
    ox, oy = -5.0, -5.0
    data = [0] * (w * h)
    for row in range(h):
        for col in range(w):
            cx, cy = ox + (col + 0.5) * res, oy + (row + 0.5) * res
            if 2.0 <= cx <= 4.0 and -0.6 <= cy <= 0.6:
                data[row * w + col] = 100
    return Grid(res, ox, oy, w, h, data)


@pytest.fixture
def harness(ros_context):
    try:
        from conftest import HAVE_ROS
    except ImportError:
        HAVE_ROS = False
    if not HAVE_ROS:
        pytest.skip("ROS 2 が無い環境（コンテナで回す）")
    def pose():
        m = h.fake.model
        return core.Pose(m.x, m.y, m.yaw)
    h = Harness(ports=True, runner_params=dict())
    h.ss.responder = scene_lug_responder(pose, PANEL, hide_back=True)
    h.fake.model.grid = make_grid()
    yield h
    h.close()


def test_lug_deep_panel_back_after_front(harness):
    h = harness
    h.enter_auto()
    begin(h)
    assert wait_until(lambda: h.phase == 'SELECT', LONG_S), h.state
    panels = h.layouts[-1].panels
    assert len(panels) == 1
    assert panels[0].depth_measured is False      # 正面側の金具だけ
    assert panels[0].lugs == 2
    assert h.command('auto.start', ids=[panels[0].panel_id])[0]
    assert wait_until(lambda: h.phase == 'FINISH', LONG_S), h.state
    rows = [(r.panel_id, r.result, r.reason, r.side) for r in h.results[-1].results]
    assert rows == [
        ('P001', 'SKIPPED', 'no_mechanism', 'front'),
        ('P001', 'SKIPPED', 'no_mechanism', 'back'),
    ], rows
    panels = h.layouts[-1].panels
    assert len(panels) == 1
    assert panels[0].depth_measured is True       # 背面側で奥の金具が見えた
    assert panels[0].lugs == 4
    assert abs(panels[0].depth_m - 2.0) < 0.15
    assert not h.errors


def test_lug_inset_params_reach_core(make_harness):
    # WP-AUTO-37: params.yaml の値（前 0.135・横 0.025）ではなく上書きした値が
    # auto_runner の読み込みを通って Params に届くこと（既定値で置き換えない）。
    h = make_harness(ports=False, runner_params=dict(lug_front_inset_m=0.2, lug_side_inset_m=0.04))
    assert h.runner._cp.lug_front_inset_m == pytest.approx(0.2)
    assert h.runner._cp.lug_side_inset_m == pytest.approx(0.04)
