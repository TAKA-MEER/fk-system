"""WP-AUTO-16 結合試験: 背面側の立ち位置が地図の外の場面で、中継を経て背面側にたどり着く。

auto_runner（本物の ss の口 RosSsPort）＋ fake_th ＋ fake_ss を ROS 2 で通す。
fake_th の地図は x>=4.05 が分からない（-1）。機体が x>3.5 まで来たら地図が広がって空きになる。
"""
import pytest

from conftest import begin, wait_until
from test_integration_ss import SsHarness, ids_of
from fk_auto.core import Grid

# WP-AUTO-34: 列の端の裏側の点（分からないマス）へ出すと、偽の th では path_unknown で
# 止まり、見回し（8 s）・再計算の待ちを経て次の候補へ進むため、30 s では足りない。
LONG_S = 120.0


def _unknown_beyond(h, x_from=4.05):
    g = h.fake.model.grid
    data = list(g.data)
    for row in range(g.height):
        for col in range(g.width):
            if g.origin_x + (col + 0.5) * g.resolution >= x_from:
                data[row * g.width + col] = -1
    h.fake.model.grid = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                             g.origin_yaw)


def _wall_and_unknown_east(h):
    """x=4.15 の壁（y=2.0..3.5 の幅 1.5 m の切れ目だけ通る）と、その東の分からない所。
    壁は背面側の立ち位置（4.889,0）から th の着く所の確認（0.689 m）の外に置く
    （WP-AUTO-19 で偽の th が goal_obstacle を出すようになり、壁が円に入ると止まる）。
    地図の縁のマスは塞がったマスにする。"""
    g = h.fake.model.grid
    data = list(g.data)
    for row in range(g.height):
        for col in range(g.width):
            cx = g.origin_x + (col + 0.5) * g.resolution
            cy = g.origin_y + (row + 0.5) * g.resolution
            if cx > 4.2:
                data[row * g.width + col] = -1
            if 4.1 <= cx < 4.2 and not (2.0 <= cy < 3.5):
                data[row * g.width + col] = 100
            if 4.1 <= cx < 4.2 and (2.0 <= cy < 3.5):
                data[row * g.width + col] = -1
    for col in range(g.width):
        data[col] = 100
        data[(g.height - 1) * g.width + col] = 100
    for row in range(g.height):
        data[row * g.width] = 100
        data[row * g.width + g.width - 1] = 100
    h.fake.model.grid = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                             g.origin_yaw)


def _expand_east(h):
    def fn(model):
        if not (model.x > 3.0 and model.y > 2.0):
            return
        g = model.grid
        data = list(g.data)
        for row in range(g.height):
            for col in range(g.width):
                if g.origin_x + (col + 0.5) * g.resolution > 4.2:
                    data[row * g.width + col] = 0
        model.grid = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                          g.origin_yaw)
    h.fake.model.expand_fn = fn


def _expand_beyond(h, x_from=4.05, when_x=3.0):
    # WP-AUTO-18 から中継は境から 0.95 m 以上離れて止まるので、境の手前で地図が広がる。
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


def test_view_waypoint_through_1_5m_gap_expands_map_and_exits_to_back_stand(make_ss_harness):
    """WP-AUTO-17 結合: 幅 1.5 m の切れ目の向こうに背面側の立ち位置がある場面で、
    切れ目の中に止まらず見通しの候補で地図を広げてから向こうへ抜ける。
    fake_th の発進前の確認（0.689 m・既定）が corner_obstacle で断る場面は起きない。
    stand_margin_m=0.5（立ち位置は盤の面から 0.889 m）で回す。"""
    h = make_ss_harness(panels=[(3.0, 0.0, 2.0)], fake_params=dict(nav_time_ms=300),
                        runner_params=dict(stand_margin_m=0.5))
    _wall_and_unknown_east(h)
    _expand_east(h)
    h.enter_auto()
    begin(h)
    assert wait_until(lambda: len(ids_of(h)) == 1 and h.phase == 'SELECT', LONG_S), h.state
    assert h.command('auto.start', ids=ids_of(h))[0]
    assert wait_until(lambda: h.phase == 'FINISH', LONG_S), h.state
    assert wait_until(lambda: result_rows(h) == [
        ('P001', 'SKIPPED', 'no_mechanism', 'front'),
        ('P001', 'SKIPPED', 'no_mechanism', 'back'),
    ], LONG_S), result_rows(h)
    # th が corner_obstacle で断った形跡は無い（AutoState の th_reject_reason が立たない）
    assert not any(s.th_reject_reason == 'corner_obstacle' for s in h.states), [
        s.th_reject_reason for s in h.states if s.th_reject_reason]
    kinds = [s.goal_kind for s in h.states]
    assert 'waypoint' in kinds and 'stand' in kinds
    assert not h.errors
