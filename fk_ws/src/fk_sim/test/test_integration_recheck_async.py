"""WP-AUTO-28 結合試験: 推定が 2 s かかっても /measure/heartbeat が途切れない。

推定を 2 s かかるものに差し替えた口を auto_runner に渡す（本物の auto_runner ノードを通す）。
偽の th が受けた生存確認の間隔を見る（probe で購読した時刻）。
"""
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import pytest

try:
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
except ModuleNotFoundError:
    pytest.skip("ROS 2 (rclpy) が無い環境", allow_module_level=True)

from conftest import Harness, begin, wait_until
from th_system_msgs.msg import MeasureHeartbeat

LONG_S = 60.0
SLOW_S = 2.0


class SlowEstimateProxy:
    """推定を SLOW_S かかるものにする口（作業スレッドで回す）。"""

    def __init__(self, delay_s=SLOW_S):
        self.delay_s = delay_s
        self._executor = ThreadPoolExecutor(max_workers=1)
        self.submitted = 0

    def submit(self, fn):
        self.submitted += 1

        def work():
            time.sleep(self.delay_s)
            return fn()
        return self._executor.submit(work)

    def poll(self, handle):
        if not handle.done():
            return (False, None)
        try:
            return (True, handle.result())
        except Exception as e:      # noqa: BLE001
            return (True, e)

    def shutdown(self):
        self._executor.shutdown(wait=False, cancel_futures=True)


@pytest.fixture
def harness(ros_context):
    h = Harness(ports=True, panels=((3.0, 0.0),),
                estimate_proxy=SlowEstimateProxy())
    yield h
    h.close()


def test_slow_estimate_does_not_break_heartbeat(harness):
    h = harness
    beats = []
    qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.VOLATILE)
    h.probe.create_subscription(MeasureHeartbeat, '/measure/heartbeat',
                               lambda m: beats.append(time.monotonic()), qos)
    h.enter_auto()
    begin(h)
    assert wait_until(lambda: h.phase == 'SELECT', LONG_S), h.state
    panels = h.layouts[-1].panels
    assert len(panels) == 1
    assert h.command('auto.start', ids=[panels[0].panel_id])[0]
    # 推定が頼まれる（盤前の作り直し）まで待つ
    assert wait_until(lambda: h.runner._estimate_proxy.submitted >= 1, LONG_S)
    t0 = time.monotonic()
    assert wait_until(lambda: h.phase == 'FINISH', LONG_S), h.state
    assert not h.errors
    # 2 s かかる推定の間も生存確認が出続けた（0.5 s 以上途切れない）
    window = [t for t in beats if t >= t0]
    assert len(window) >= 4, window
    gaps = [b - a for a, b in zip(window, window[1:])]
    assert max(gaps, default=0.0) < 0.5, gaps
    rows = [(r.panel_id, r.result, r.reason, r.side) for r in h.results[-1].results]
    assert rows[0] == ('P001', 'SKIPPED', 'no_mechanism', 'front'), rows
