"""`fk_sim.sim_render` の純関数の試験（ROS 2・ソケット・pyrender なし）。

ホストでも回る（`fk_sim.sim_render` は標準ライブラリだけを先に読む）。
天井の距離の符号・単位、観察の `state` の読み取り、四元数からヨー、
`/frame` が 1 枚返せるかの判定を縛る。
"""

import json
import math
import os
import sys

import random
import statistics

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from fk_sim.sim_render import (  # noqa: E402
    RenderErrorConfig,
    SimRender,
    StateStore,
    camera_with_render_bias,
    perturb_height_yaw_pitch,
    render_error_from_params,
    ceiling_distance_mm,
    ceiling_height_from_scene,
    ceiling_payload,
    frame_ready,
    observe_hello,
    parse_camera_state,
    parse_lift_state,
    pose_from_gazebo,
    render_frame,
    yaw_from_quaternion,
)


# --- 天井の距離 ----------------------------------------------------------

def test_ceiling_distance_sign_and_unit():
    """距離 = 天井 −（昇降機 ＋ カメラの高さ ＋ 距離計の差）。mm に直す。"""
    # public_room: 天井 4.0 m、昇降機 0.8 m、ss の camera_height_offset 1.82 m
    mm = ceiling_distance_mm(4.0, 0.8, 1.82, 0.0)
    assert mm == pytest.approx(1380.0)
    # 距離計の差を足す（カメラの高さより上にある距離計は天井に近づく）
    assert ceiling_distance_mm(4.0, 0.8, 1.82, 0.1) == pytest.approx(1280.0)
    # 昇降機を上げると距離はその分だけ短くなる
    assert ceiling_distance_mm(4.0, 1.3, 1.82, 0.0) == pytest.approx(880.0)


def test_ceiling_distance_can_be_negative():
    """天井を越えた（カメラが天井の上）ときも負の値をそのまま返す（下限を付けない）。"""
    assert ceiling_distance_mm(2.0, 0.8, 1.82, 0.0) == pytest.approx(-620.0)


def test_ceiling_payload_measured():
    assert ceiling_payload(1380.0) == {"status": "MEASURED", "mm": 1380, "steady": True}
    # 四捨五入して整数 mm にする
    assert ceiling_payload(1380.4)["mm"] == 1380
    assert ceiling_payload(1380.6)["mm"] == 1381


def test_ceiling_payload_too_near_when_negative():
    """負の距離は hve の裏口が受け付けないので TOO_NEAR に直す（mm は送らない）。"""
    payload = ceiling_payload(-0.1)
    assert payload == {"status": "TOO_NEAR", "steady": True}
    assert "mm" not in payload


def test_ceiling_height_from_scene(tmp_path):
    scene_dir = tmp_path / "scene"
    scene_dir.mkdir()
    (scene_dir / "scene.json").write_text(
        json.dumps({"room": {"ceiling_h": 4.0}}), encoding="utf-8")
    assert ceiling_height_from_scene(str(scene_dir)) == pytest.approx(4.0)


# --- 観察の state の読み取り ---------------------------------------------

def test_observe_hello_shape():
    hello = observe_hello()
    assert hello["t"] == "hello"
    assert hello["role"] == "observe"
    assert hello["operator"] == "auto"
    assert hello["name"] == "sim-render"


def test_parse_camera_state():
    msg = {"t": "state", "pitch_deg": -5.0, "yaw_deg": 30.0, "yaw_zeroed": True}
    assert parse_camera_state(msg) == {
        "yaw_deg": 30.0, "pitch_deg": -5.0, "yaw_zeroed": True}


def test_parse_camera_state_yaw_unknown_before_zero():
    """原点の前はヨーが null で来る（描画に使えない向きとして残る）。"""
    msg = {"t": "state", "pitch_deg": 0.0, "yaw_deg": None, "yaw_zeroed": False}
    parsed = parse_camera_state(msg)
    assert parsed["yaw_deg"] is None
    assert parsed["yaw_zeroed"] is False


def test_parse_camera_state_rejects_non_state_and_bad_types():
    assert parse_camera_state({"t": "hello"}) is None
    assert parse_camera_state("state") is None
    # 真偽値は数値として読まない（rclpy や JSON の読み違いを拾う）
    parsed = parse_camera_state({"t": "state", "yaw_deg": True, "pitch_deg": "3"})
    assert parsed["yaw_deg"] is None
    assert parsed["pitch_deg"] is None
    assert parsed["yaw_zeroed"] is False


def test_parse_lift_state():
    assert parse_lift_state({"t": "state", "height_mm": 800}) == 800.0
    assert parse_lift_state({"t": "state", "height_mm": 1234.5}) == 1234.5
    assert parse_lift_state({"t": "state"}) is None
    assert parse_lift_state({"t": "hello", "height_mm": 800}) is None
    assert parse_lift_state({"t": "state", "height_mm": True}) is None


# --- Gazebo の四元数からヨー ---------------------------------------------

def test_yaw_from_quaternion_identity_and_quarter_turn():
    assert yaw_from_quaternion(0.0, 0.0, 0.0, 1.0) == pytest.approx(0.0)
    s = math.sin(math.pi / 4.0)
    c = math.cos(math.pi / 4.0)
    assert yaw_from_quaternion(0.0, 0.0, s, c) == pytest.approx(math.pi / 2.0)
    assert yaw_from_quaternion(0.0, 0.0, -s, c) == pytest.approx(-math.pi / 2.0)
    # 180 度回転
    assert abs(yaw_from_quaternion(0.0, 0.0, 1.0, 0.0)) == pytest.approx(math.pi)


class _Vec:
    def __init__(self, **kw):
        self.__dict__.update(kw)


def test_pose_from_gazebo():
    s = math.sin(0.3)
    c = math.cos(0.3)
    resp = _Vec(pose=_Vec(position=_Vec(x=6.0, y=2.5, z=0.0),
                          orientation=_Vec(x=0.0, y=0.0, z=s, w=c)))
    x, y, yaw = pose_from_gazebo(resp)
    assert (x, y) == (6.0, 2.5)
    assert yaw == pytest.approx(0.6)


def test_pose_from_gazebo_bad_response():
    assert pose_from_gazebo(None) is None
    assert pose_from_gazebo(_Vec()) is None
    resp = _Vec(pose=_Vec(position=_Vec(x="6", y=2.5), orientation=_Vec(x=0, y=0, z=0, w=1)))
    assert pose_from_gazebo(resp) is None


# --- /frame が 1 枚返せるか ------------------------------------------------

def test_frame_ready():
    cam = {"yaw_deg": 10.0, "pitch_deg": 0.0, "yaw_zeroed": True}
    assert frame_ready(cam, 800.0, (6.0, 2.5, 1.57)) is True
    assert frame_ready(None, 800.0, (6.0, 2.5, 1.57)) is False
    assert frame_ready({"yaw_deg": None, "pitch_deg": 0.0}, 800.0, (6.0, 2.5, 1.57)) is False
    assert frame_ready({"yaw_deg": 10.0, "pitch_deg": None}, 800.0, (6.0, 2.5, 1.57)) is False
    assert frame_ready(cam, None, (6.0, 2.5, 1.57)) is False
    assert frame_ready(cam, 800.0, None) is False


def test_render_frame_passes_observed_values():
    """呼び出し側: 観察で読んだ向き・高さ・位置をそのまま描画に渡す。"""
    store = StateStore()
    store.set_cam({"yaw_deg": 25.0, "pitch_deg": -10.0, "yaw_zeroed": True})
    store.set_lift(1300.0)
    store.set_pose(1.0, 2.0, 0.7)
    seen = {}

    def render_fn(**kwargs):
        seen.update(kwargs)
        return b"jpeg"

    assert render_frame(store, render_fn) == b"jpeg"
    assert seen == {"x": 1.0, "y": 2.0, "yaw": 0.7, "height_m": 1.3,
                    "cam_yaw_deg": 25.0, "cam_pitch_deg": -10.0}


# --- 描画の誤差（WP-SIM-18） ---------------------------------------------


class _CountingRng:
    """乱数を引いた回数を数える代役（0 のときに引かないことを確かめる）。"""

    def __init__(self):
        self.calls = []

    def gauss(self, mu, sigma):
        self.calls.append((mu, sigma))
        return 0.0


def _camera():
    """合成した camera の辞書（numpy の欄を含む本物と同じ形）。"""
    import numpy as np

    return {
        "K": np.array([[1000.0, 0.0, 640.0], [0.0, 1000.0, 360.0], [0.0, 0.0, 1.0]]),
        "dist": np.zeros(5),
        "mount_x_m": 0.1, "mount_y_m": -0.2, "forward_offset_m": 0.085,
        "optical_offset_m": 0.08, "height_offset_m": 1.8,
        "pitch_offset_rad": 0.2, "yaw_offset_rad": -0.1, "roll_rad": 0.05,
    }


def _assert_camera_equal(a, b):
    import numpy as np

    assert set(a) == set(b)
    for key in a:
        if isinstance(a[key], np.ndarray):
            assert np.array_equal(a[key], b[key]), key
        else:
            assert a[key] == b[key], key


def test_render_error_default_is_zero_and_draws_no_randomness():
    """既定（全部 0）: 高さ・向き・camera の辞書が入力と完全に同じで、乱数を引かない。"""
    cfg = RenderErrorConfig()
    assert cfg.is_zero and not cfg.has_error
    rng = _CountingRng()
    drawn = perturb_height_yaw_pitch(1300.0, 25.0, -10.0, cfg, rng=rng)
    assert drawn == (1300.0, 25.0, -10.0)
    assert rng.calls == []
    cam = _camera()
    out = camera_with_render_bias(cam, cfg)
    assert out is not cam
    _assert_camera_equal(out, cam)


def test_render_error_from_params_names_and_defaults():
    cfg = render_error_from_params({})
    assert cfg == RenderErrorConfig()
    cfg = render_error_from_params({
        "render_lift_bias_mm": 30, "render_cam_pitch_bias_deg": 1.5,
        "render_err_seed": 7, "unrelated": 9})
    assert cfg.render_lift_bias_mm == 30.0
    assert cfg.render_cam_pitch_bias_deg == 1.5
    assert cfg.render_err_seed == 7
    assert cfg.has_error
    # 種だけでは誤差にならない
    assert render_error_from_params({"render_err_seed": 7}).is_zero


def test_perturb_height_bias_and_orientation_noise_only_draw_when_nonzero():
    """偏り: 高さ +30 mm がそのとおり足される。ばらつき 0 の欄は乱数を引かない。"""
    rng = _CountingRng()
    cfg = RenderErrorConfig(render_lift_bias_mm=30.0)
    assert perturb_height_yaw_pitch(1300.0, 25.0, -10.0, cfg, rng=rng) == (1330.0, 25.0, -10.0)
    assert rng.calls == []
    # ヨーのばらつきだけあるときはヨー 1 回だけ引く（代役は 0.0 を返す）
    cfg = RenderErrorConfig(render_cam_yaw_noise_deg=2.0)
    assert perturb_height_yaw_pitch(1300.0, 25.0, -10.0, cfg, rng=rng)[1] == 25.0
    assert rng.calls == [(0.0, 2.0)]


def test_camera_bias_adds_degrees_converted_per_field_only():
    """固定のずれ: roll・pitch・yaw の度が対応する欄にだけラジアンで足され、元は変わらない。"""
    cam = _camera()
    before = dict(cam)
    cfg = RenderErrorConfig(render_cam_pitch_bias_deg=2.0,
                            render_cam_yaw_bias_deg=3.0,
                            render_cam_roll_bias_deg=-1.0)
    out = camera_with_render_bias(cam, cfg)
    assert out["pitch_offset_rad"] == pytest.approx(before["pitch_offset_rad"] + math.radians(2.0))
    assert out["yaw_offset_rad"] == pytest.approx(before["yaw_offset_rad"] + math.radians(3.0))
    assert out["roll_rad"] == pytest.approx(before["roll_rad"] + math.radians(-1.0))
    # ほかの欄は写しのまま
    for key in before:
        if key not in ("pitch_offset_rad", "yaw_offset_rad", "roll_rad"):
            import numpy as np
            if isinstance(before[key], np.ndarray):
                assert np.array_equal(out[key], before[key]), key
            else:
                assert out[key] == before[key], key
    _assert_camera_equal(cam, before)


def test_perturb_noise_same_seed_same_sequence_and_sigma():
    """ばらつき: 同じ種で同じ並び・違う種で違う並び・標準偏差がおおよそ指定どおり。"""
    cfg = RenderErrorConfig(render_lift_noise_mm=10.0, render_cam_yaw_noise_deg=1.0,
                            render_cam_pitch_noise_deg=0.5, render_err_seed=42)

    def draws(seed):
        rng = random.Random(seed)
        c = RenderErrorConfig(render_lift_noise_mm=10.0, render_cam_yaw_noise_deg=1.0,
                              render_cam_pitch_noise_deg=0.5, render_err_seed=seed)
        return [perturb_height_yaw_pitch(1000.0, 0.0, 0.0, c, rng=rng) for _ in range(20)]

    assert draws(42) == draws(42)
    assert draws(42) != draws(43)
    rng = random.Random(42)
    heights = [perturb_height_yaw_pitch(1000.0, 0.0, 0.0, cfg, rng=rng)[0]
               for _ in range(1000)]
    assert statistics.pstdev(heights) == pytest.approx(10.0, rel=0.15)
    assert statistics.fmean(heights) == pytest.approx(1000.0, abs=1.5)


# --- 配線: render_frame / SimRender.render_once ---------------------------


def _ready_store():
    store = StateStore()
    store.set_cam({"yaw_deg": 25.0, "pitch_deg": -10.0, "yaw_zeroed": True})
    store.set_lift(1300.0)
    store.set_pose(1.0, 2.0, 0.7)
    return store


def test_render_frame_applies_error_and_logs_one_line_per_frame():
    """配線: 渡る高さ・向きが誤差の関数を通った値で、ログが 1 枚 1 行。"""
    seen, logs = {}, []
    cfg = RenderErrorConfig(render_lift_bias_mm=30.0, render_cam_yaw_noise_deg=2.0,
                            render_cam_pitch_noise_deg=1.0, render_err_seed=3)

    def render_fn(**kwargs):
        seen.update(kwargs)
        return b"jpeg"

    rng = random.Random(3)
    assert render_frame(_ready_store(), render_fn, err_cfg=cfg, err_rng=rng,
                        log_fn=logs.append) == b"jpeg"
    exp_rng = random.Random(3)  # 引く順は高さ（0 なので引かない）・ヨー・ピッチ
    exp_yaw = 25.0 + exp_rng.gauss(0.0, 2.0)
    exp_pitch = -10.0 + exp_rng.gauss(0.0, 1.0)
    assert seen == {"x": 1.0, "y": 2.0, "yaw": 0.7, "height_m": 1.33,
                    "cam_yaw_deg": exp_yaw, "cam_pitch_deg": exp_pitch}
    assert len(logs) == 1
    assert "height_mm 1300.0->1330.0" in logs[0]
    assert "diff +30" in logs[0]


def test_render_frame_zero_error_no_log_and_same_values():
    seen, logs = {}, []

    def render_fn(**kwargs):
        seen.update(kwargs)
        return b"jpeg"

    assert render_frame(_ready_store(), render_fn, err_cfg=RenderErrorConfig(),
                        err_rng=_CountingRng(), log_fn=logs.append) == b"jpeg"
    assert seen == {"x": 1.0, "y": 2.0, "yaw": 0.7, "height_m": 1.3,
                    "cam_yaw_deg": 25.0, "cam_pitch_deg": -10.0}
    assert logs == []


def test_sim_render_render_once_wires_params_to_render_and_log():
    """呼び出し側: SimRender のパラメータが render_once を通って描画器とログに届く。"""
    logs = []

    class _Logger:
        def info(self, msg):
            logs.append(msg)

        def warn(self, msg):
            raise AssertionError(msg)

    class _FakeRenderer:
        def __init__(self):
            self.seen = {}

        def render(self, **kwargs):
            self.seen.update(kwargs)
            return b"jpeg"

    core = SimRender({"render_lift_bias_mm": 30.0, "render_err_seed": 5}, logger=_Logger())
    core.store = _ready_store()
    fake = _FakeRenderer()
    core._renderer = fake
    assert core.render_once() == b"jpeg"
    assert fake.seen["height_m"] == pytest.approx(1.33)
    assert fake.seen["cam_yaw_deg"] == 25.0
    assert len(logs) == 1 and "height_mm" in logs[0]
    # 2 枚目も 1 行（毎回 1 行。0 なら 0 行は上の試験）
    assert core.render_once() == b"jpeg"
    assert len(logs) == 2


def test_sim_render_render_fn_passes_biased_camera_to_renderer(monkeypatch):
    """呼び出し側: _render_fn が固定のずれを足した camera の写しを Renderer へ渡す。

    `fk_sim.render.core` の Renderer と load_ss_camera を差し替え、渡った camera の
    pitch_offset_rad・yaw_offset_rad・roll_rad が「ss の値＋手で計算したずれ
    （度→ラジアン）」になっていることを確かめる。全部 0 のときは ss の値と == 。
    """
    from fk_sim.render import core as render_core

    ss_camera = {
        "K": (1482.80, 0.0, 638.13),
        "pitch_offset_rad": 0.2,
        "yaw_offset_rad": -0.1,
        "roll_rad": 0.05,
        "height_offset_m": 1.80,
    }
    captured = {}

    class _FakeRenderer:
        def __init__(self, scene_dir, camera=None):
            captured["scene_dir"] = scene_dir
            captured["camera"] = camera

        def render(self, **kwargs):
            return b"jpeg"

    monkeypatch.setattr(render_core, "Renderer", _FakeRenderer)
    monkeypatch.setattr(render_core, "load_ss_camera", lambda: ss_camera)

    core = SimRender({
        "scene_dir": "scene",
        "render_cam_pitch_bias_deg": 2.0,
        "render_cam_yaw_bias_deg": -3.0,
        "render_cam_roll_bias_deg": 1.5,
    })
    assert core._render_fn(x=0.0, y=0.0, yaw=0.0, height_m=1.3,
                           cam_yaw_deg=0.0, cam_pitch_deg=0.0) == b"jpeg"
    camera = captured["camera"]
    assert captured["scene_dir"] == "scene"
    assert camera["pitch_offset_rad"] == pytest.approx(0.2 + math.radians(2.0))
    assert camera["yaw_offset_rad"] == pytest.approx(-0.1 + math.radians(-3.0))
    assert camera["roll_rad"] == pytest.approx(0.05 + math.radians(1.5))
    # 写しであり、元の ss の辞書は変わっていない
    assert camera is not ss_camera
    assert ss_camera["pitch_offset_rad"] == 0.2
    assert ss_camera["yaw_offset_rad"] == -0.1
    assert ss_camera["roll_rad"] == 0.05

    # 全部 0 なら、渡る camera は ss の値とそのまま ==
    captured.clear()
    core_zero = SimRender({"scene_dir": "scene"})
    assert core_zero._render_fn(x=0.0, y=0.0, yaw=0.0, height_m=1.3,
                                cam_yaw_deg=0.0, cam_pitch_deg=0.0) == b"jpeg"
    assert captured["camera"] == ss_camera


def test_render_frame_not_ready_returns_none_without_rendering():
    store = StateStore()
    called = []

    def render_fn(**kwargs):
        called.append(kwargs)
        return b"jpeg"

    assert render_frame(store, render_fn) is None
    assert called == []
    # 向きだけ読めて高さが無いときも描かない
    store.set_cam({"yaw_deg": 0.0, "pitch_deg": 0.0, "yaw_zeroed": True})
    store.set_pose(0.0, 0.0, 0.0)
    assert render_frame(store, render_fn) is None
    assert called == []
