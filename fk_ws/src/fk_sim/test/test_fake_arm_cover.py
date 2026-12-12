"""カバーを場所で判定する偽物（WP-PANEL-13）のホストで走る試験。

純関数の期待は手で計算した座標で書き、判定の関数を通して期待を作らない。
- カバーの `yaw` は盤の `front_yaw` と同じ取り方: `w` の向きは yaw に直交する
  盤の幅の向き `(-sin yaw, cos yaw)`、`d` の向きは奥行きの向き `(-cos yaw, -sin yaw)`。
- 場面はすべて試験の中で合成した架空の値。
"""
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import inspect  # noqa: E402
import threading  # noqa: E402
import time  # noqa: E402

import pytest  # noqa: E402
from test_fake_arm_unit import Drive, _goto_arrived  # noqa: E402

from fk_sim import fake_arm  # noqa: E402
from fk_sim.fake_arm import (  # noqa: E402
    POSE_MAX_AGE_S, FakeArmConfig, FakeArmModel, attach_gazebo_pose_provider,
    build_config, load_covers, tip_cover_hit, tip_position,
)

COVER = {"x": 0.0, "y": 0.0, "yaw": 0.0, "w": 0.4, "d": 0.4, "top": 2.5}
R = 0.02


def _hit_at(tx, ty, covers=(COVER,), r=R):
    # 機体 yaw=0・tip_forward=1.0 なら先は (pose_x + 1.0, pose_y)。先を (tx, ty) に置く。
    return tip_cover_hit((tx - 1.0, ty, 0.0), 1.0, r, list(covers))


# --- 純関数 ---------------------------------------------------------------

def test_tip_position_yaw90_goes_plus_y():
    # yaw=90° なら先は +y へ出る（cos/sin の入れ替えを捕まえる）。
    x, y = tip_position((0.0, 0.0, math.pi / 2), 1.5)
    assert x == pytest.approx(0.0, abs=1e-9)
    assert y == pytest.approx(1.5)


def test_tip_forward_direction_for_hit():
    # yaw=90° の機体で先は (0, 1.5)。そこにカバーがあればかかる。
    cover = {**COVER, "x": 0.0, "y": 1.6}
    hit, idx = tip_cover_hit((0.0, 0.0, math.pi / 2), 1.5, R, [cover])
    assert hit is True and idx == 0
    # yaw=0 なら先は (1.5, 0)。
    cover2 = {**COVER, "x": 1.6, "y": 0.0}
    hit, idx = tip_cover_hit((0.0, 0.0, 0.0), 1.5, R, [cover2])
    assert hit is True and idx == 0


def test_inside_and_outside():
    assert _hit_at(0.1, -0.1) == (True, 0)      # 矩形の中
    assert _hit_at(1.0, 0.0) == (False, None)   # 遠く外
    assert _hit_at(0.0, 0.3) == (False, None)   # 辺から 0.1 外（r=0.02 では届かない）


def test_edge_within_radius_and_beyond():
    # 矩形の辺 x=0.2（d の向き）から r 以内はかかり、r を越えるとかからない。
    assert _hit_at(0.215, 0.0) == (True, 0)
    assert _hit_at(0.23, 0.0) == (False, None)


def test_corner_rounded_not_axis_only():
    # 角の外側: 各軸では half+r の内でも、角からの距離が r を越えればかからない。
    # (0.215, 0.215): du=dv=0.015、hypot=0.0212 > 0.02。
    assert _hit_at(0.215, 0.215) == (False, None)
    # 角から r 以内ならかかる: (0.21, 0.21) は du=dv=0.01、hypot=0.0141 <= 0.02。
    assert _hit_at(0.21, 0.21) == (True, 0)


def test_rotated_rectangle_yaw30():
    # yaw=30°、w=0.2（幅の向き u=(-sin30, cos30)=(-0.5, 0.866)）、
    # d=0.6（奥行きの向き v=(-cos30, -sin30)=(-0.866, -0.5)）。
    cover = {"x": 0.0, "y": 0.0, "yaw": math.pi / 6, "w": 0.2, "d": 0.6, "top": 2.5}
    # v の向きへ 0.28（d の半分 0.3 の内）: (-0.2425, -0.14)。回転を無視すると
    # 幅の軸で 0.04 外れて r を越え、かからないと誤判定する点。
    assert _hit_at(-0.242487, -0.14, covers=(cover,)) == (True, 0)
    # u の向きへ 0.20（w の半分 0.1 から 0.1 外）: (-0.1, 0.1732) はかからない。
    assert _hit_at(-0.1, 0.173205, covers=(cover,)) == (False, None)


def test_second_cover_index():
    covers = [{**COVER, "x": 5.0}, COVER]
    assert _hit_at(0.0, 0.0, covers=covers) == (True, 1)


def test_load_covers_from_scene_dir_json(tmp_path):
    scene_dir = tmp_path / "gen"
    scene_dir.mkdir()
    (scene_dir / "scene.json").write_text(json.dumps({"panels": [
        {"id": "P001", "covers": [{**COVER, "x": 1.0}]},
        {"id": "P002"}]}), encoding="utf-8")
    covers = load_covers(str(scene_dir))
    assert len(covers) == 1
    assert covers[0]["x"] == 1.0 and covers[0]["panel_id"] == "P001"
    assert load_covers("") == []


# --- 配線（偽の位置の取り手） ----------------------------------------------

def _cfg(**kw):
    base = dict(move_s=0.2, phase_s=0.1, lower_mm=100.0, cover_count=0,
                tip_forward_m=1.0, tip_radius_m=0.02, pose_source="gazebo",
                covers=[{**COVER, "x": 1.0, "w": 0.2, "d": 0.2}])
    base.update(kw)
    return FakeArmConfig(**base)


def _drive(provider, **kw):
    # 取り手は裏スレッドが周期に呼ぶ（attach で回し始める）。measure の処理は
    # その最新値を読むだけなので、ここでは裏スレッドに1回呼ばせて最新値を持たせる。
    model = FakeArmModel(_cfg(**kw))
    calls = []

    def counting():
        calls.append(1)
        return provider() if callable(provider) else provider

    model.pose_provider = counting
    if model.cfg.pose_source == "gazebo":
        attach_gazebo_pose_provider(model, model.cfg)
        deadline = time.monotonic() + 5.0
        while not calls and time.monotonic() < deadline:
            time.sleep(0.005)
        if provider is not None:
            while model.latest_pose() is None and time.monotonic() < deadline:
                time.sleep(0.005)
    return Drive(model), calls


def _finish_cover(d):
    d.settle(1.0)
    assert d.m.meas_phase == "raise_back" and d.m._pending_result == "cover"
    goto_msg = d.m.lift_resend(d.t)
    d.height = d.state()["meas"]["start_height_mm"]
    d.goto = _goto_arrived(goto_msg["press"], goto_msg["target_mm"])
    d.tick(2)
    d.goto = None
    assert d.m.meas_result == "cover"


def _finish_done(d):
    # measure を受けたあとを done まで進める（run_measure_to_done の後半の写し）。
    for _ in range(600):
        if d.m.meas_phase != "lower":
            break
        d.height = max(0.0, d.height - 5.0)
        d.tick()
    for _ in range(600):
        if d.m.meas_phase == "raise_back":
            break
        d.tick()
    assert d.m.meas_phase == "raise_back"
    goto_msg = d.m.lift_resend(d.t)
    d.height = d.state()["meas"]["start_height_mm"]
    d.goto = _goto_arrived(goto_msg["press"], goto_msg["target_mm"])
    d.tick(2)
    d.goto = None
    assert d.m.meas_result == "done"


def test_judge_does_not_call_slow_provider_synchronously():
    # 遅い取り手（2秒）を差し込んでも、measure の処理はすぐ返る（時間で縛る）。
    # 同期に呼ぶ形に戻すとこの試験の時間が 2 秒以上になって赤くなる。
    started = threading.Event()

    def slow():
        started.set()
        time.sleep(2.0)
        return (0.0, 0.0, 0.0)

    model = FakeArmModel(_cfg())
    model.pose_provider = slow
    attach_gazebo_pose_provider(model, model.cfg)
    assert started.wait(5.0), "裏スレッドが取り手を呼んでいない"
    d = Drive(model)
    d.goto_deploy()
    t0 = time.monotonic()
    d.measure(1)
    elapsed = time.monotonic() - t0
    assert elapsed < 0.5, f"measure の処理が {elapsed:.2f}s かかった（同期に取っている）"
    assert d.m.meas_phase == "lower"
    _finish_done(d)  # 最新値がまだ無いのでかからない扱いで done


def test_judge_stale_latest_pose_is_unavailable():
    # かかる位置の最新値でも、古ければ「位置が取れない」と同じ扱い（done・警告1回）。
    model = FakeArmModel(_cfg())
    model.set_latest_pose((0.0, 0.0, 0.0), at=time.monotonic() - (POSE_MAX_AGE_S + 1.0))
    d = Drive(model)
    d.goto_deploy()
    d.run_measure_to_done(1)
    assert d.m.meas_result == "done"
    assert len(model.pose_warnings) == 1


def test_judge_fresh_latest_pose_hits_cover():
    # 新しい最新値ならかかる判定になる（取り手は無くても最新値だけで決まる）。
    model = FakeArmModel(_cfg())
    model.set_latest_pose((0.0, 0.0, 0.0))
    d = Drive(model)
    d.goto_deploy()
    d.measure(1)
    _finish_cover(d)
    assert "cover=0" in model.cover_judge_logs[-1]


def test_wiring_hit_position_is_cover():
    # 位置 (0,0,0)・先へ 1.0 m → 先 (1, 0) にカバーがあるので cover。
    d, calls = _drive((0.0, 0.0, 0.0))
    assert calls, "裏スレッドが位置の取り手を呼んでいない"
    d.goto_deploy()
    d.measure(1)
    _finish_cover(d)
    assert d.m.cover_judge_logs and "cover=0" in d.m.cover_judge_logs[-1]


def test_wiring_miss_position_is_done():
    # 先 (6, 5) はどのカバーにもかからないので done。
    d, calls = _drive((5.0, 5.0, 0.0))
    d.goto_deploy()
    d.run_measure_to_done(1)
    assert d.m.meas_result == "done"
    assert "なし" in d.m.cover_judge_logs[-1]


def test_wiring_no_pose_is_done_and_warns_once():
    # 位置が取れないときは done とし、2 回 measure しても警告は 1 回だけ。
    d, _calls = _drive(None)
    d.goto_deploy()
    d.run_measure_to_done(1)
    assert d.m.meas_result == "done"
    d.run_measure_to_done(2)
    assert d.m.meas_result == "done"
    assert len(d.m.pose_warnings) == 1


def test_wiring_cover_count_or_geometry():
    # --cover-count 1 とかからない位置: 最初だけ cover、次は done（どちらか片方でよい）。
    d, _calls = _drive((5.0, 5.0, 0.0), cover_count=1)
    d.goto_deploy()
    d.measure(1)
    _finish_cover(d)
    d.run_measure_to_done(2)
    assert d.m.meas_result == "done"


def test_build_config_reads_covers_from_scene_dir_arg_and_env(tmp_path, monkeypatch):
    # 架空の scene.json を書き、手で決めた covers が引数でも環境変数でも読まれることを確かめる。
    c1 = {"x": 1.0, "y": 2.0, "yaw": 0.3, "w": 0.4, "d": 0.2, "top": 2.5}
    c2 = {"x": -1.5, "y": 0.5, "yaw": -0.2, "w": 0.1, "d": 0.3, "top": 2.35}
    expected = [{**c1, "panel_id": "P9"}, {**c2, "panel_id": "P2"}]
    scene_dir = tmp_path / "gen"
    scene_dir.mkdir()
    (scene_dir / "scene.json").write_text(json.dumps({"panels": [
        {"id": "P9", "covers": [c1]},
        {"id": "P2", "covers": [c2]},
        {"id": "P3"}]}), encoding="utf-8")
    cfg = build_config(["--scene-dir", str(scene_dir)])
    assert cfg.scene_dir == str(scene_dir)
    assert cfg.covers == expected
    monkeypatch.setenv("FAKE_ARM_SCENE_DIR", str(scene_dir))
    cfg_env = build_config([])
    assert cfg_env.scene_dir == str(scene_dir)
    assert cfg_env.covers == expected


class _FakeGazeboProvider:
    def get(self):
        return (1.0, 2.0, 0.5)


def _counting_factory(made):
    def factory():
        made.append(1)
        return _FakeGazeboProvider()
    return factory


def test_attach_provider_gazebo_installs_when_absent():
    # gazebo で取り手が無ければ差し替えた工場の取り手が入り、呼べる形になる。
    model = FakeArmModel(_cfg(pose_source="gazebo"))
    assert model.pose_provider is None
    made = []
    installed = attach_gazebo_pose_provider(model, model.cfg, _counting_factory(made))
    assert made == [1]
    assert installed is model.pose_provider
    assert model.pose_provider() == (1.0, 2.0, 0.5)


def test_attach_provider_keeps_existing_and_skips_factory():
    # 既に入っていれば変えず、工場も呼ばない。
    model = FakeArmModel(_cfg(pose_source="gazebo"))
    existing = lambda: (9.0, 9.0, 9.0)  # noqa: E731
    model.pose_provider = existing
    made = []
    result = attach_gazebo_pose_provider(model, model.cfg, _counting_factory(made))
    assert result is existing
    assert model.pose_provider is existing
    assert made == []


def test_attach_provider_none_never_installs():
    # none なら取り手が無くても入れない。既にある取り手は消さない。
    model = FakeArmModel(_cfg(pose_source="none"))
    made = []
    assert attach_gazebo_pose_provider(model, model.cfg, _counting_factory(made)) is None
    assert model.pose_provider is None
    assert made == []
    existing = lambda: (9.0, 9.0, 9.0)  # noqa: E731
    model.pose_provider = existing
    assert attach_gazebo_pose_provider(model, model.cfg, _counting_factory(made)) is existing
    assert model.pose_provider is existing
    assert made == []


def test_run_server_calls_attach_helper():
    # 呼ぶ側の配線: run_server が実際に helper を呼ぶ形であること（呼び出しを消す変異を捕まえる）。
    assert "attach_gazebo_pose_provider(model, cfg)" in inspect.getsource(fake_arm.run_server)


def test_wiring_pose_source_none_never_calls_provider():
    # pose_source=none なら位置の取り手を呼ばず、かかる位置でも done。
    d, calls = _drive((0.0, 0.0, 0.0), pose_source="none")
    d.goto_deploy()
    d.run_measure_to_done(1)
    assert d.m.meas_result == "done"
    assert calls == []
    assert d.m.cover_judge_logs == []
