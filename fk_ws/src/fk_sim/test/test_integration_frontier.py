"""WP-AUTO-16 結合試験: 背面側の立ち位置が地図の外の場面で、中継を経て背面側にたどり着く。

auto_runner（本物の ss の口 RosSsPort）＋ fake_th ＋ fake_ss を ROS 2 で通す。
fake_th の地図は x>=4.05 が分からない（-1）。機体が x>3.5 まで来たら地図が広がって空きになる。
"""
import pytest

from conftest import begin, wait_until
from test_integration_ss import SsHarness, ids_of
from fk_auto.core import Grid

LONG_S = 30.0


def _unknown_beyond(h, x_from=4.05):
    g = h.fake.model.grid
    data = list(g.data)
    for row in range(g.height):
        for col in range(g.width):
            if g.origin_x + (col + 0.5) * g.resolution >= x_from:
                data[row * g.width + col] = -1
    h.fake.model.grid = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                             g.origin_yaw)


def _expand_beyond(h, x_from=4.05, when_x=3.5):
    def fn(model):
        if model.x <= when_x:
            return
        g = model.grid
        data = list(g.data)
        for row in range(g.height):
            for col in range(g.width):
                if g.origin_x + (col + 0.5) * g.resolution >= x_from:
                    data[row * g.width + col] = 0
        model.grid = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                          g.origin_yaw)
    h.fake.model.expand_fn = fn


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


def test_back_stand_outside_map_reached_via_waypoint(make_ss_harness):
    h = make_ss_harness(panels=[(3.0, 0.0, 2.0)], fake_params=dict(nav_time_ms=300))
    _unknown_beyond(h)
    _expand_beyond(h)
    h.enter_auto()
    begin(h)
    assert wait_until(lambda: len(ids_of(h)) == 1 and h.phase == 'SELECT', LONG_S), h.state
    assert h.command('auto.start', ids=ids_of(h))[0]
    assert wait_until(lambda: h.phase == 'FINISH', LONG_S), h.state
    assert wait_until(lambda: result_rows(h) == [
        ('P001', 'SKIPPED', 'no_mechanism', 'front'),
        ('P001', 'SKIPPED', 'no_mechanism', 'back'),
    ], LONG_S), result_rows(h)
    kinds = [s.goal_kind for s in h.states]
    assert 'waypoint' in kinds and 'stand' in kinds
    assert kinds.index('waypoint') < kinds.index('stand', kinds.index('waypoint'))
    # 中継に着いたときに ss へ依頼しない: 後片付けの完了は調査＋正面側＋背面側の 3 回だけ
    assert len(h.cleanups) == 3, len(h.cleanups)
    assert not h.errors
