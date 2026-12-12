"""描画の芯の純関数（光源の姿勢・ぼかし）の試験。pyrender なしでホストでも回る。

描画の誤差（WP-SIM-18）の符号の試験もここに置く: ss の `world_to_camera_T` で
既知のワールドの点を投影し、像の上下左右どちらへ動くかを手で決めた言葉と比べる。
"""
import math

import numpy as np
import pytest

from fk_sim.render import core
from fk_sim.sim_render import RenderErrorConfig, camera_with_render_bias  # noqa: E402


@pytest.mark.parametrize("direction", [(0.15, 0.3, -1.0), (-0.5, 0.6, -0.4), (0.0, 1.0, 0.0), (0.0, 0.0, -1.0)])
def test_directional_light_pose_points_along_direction(direction):
    pose = core.directional_light_pose(direction)
    R = pose[:3, :3]
    # pyrender の方向光源は局所 -Z へ進む
    d = np.asarray(direction, float) / np.linalg.norm(direction)
    assert np.allclose(-R[:, 2], d)
    assert np.allclose(R.T @ R, np.eye(3), atol=1e-9)
    assert np.linalg.det(R) == pytest.approx(1.0)
    assert np.allclose(pose[:3, 3], 0.0) and np.allclose(pose[3], [0, 0, 0, 1])


def test_key_light_comes_from_above():
    # 主光源は上から下へ（天面が明るく、正面が暗くなる向き）
    d = np.asarray(core.KEY_DIRECTION, float)
    d /= np.linalg.norm(d)
    assert d[2] < -0.9


def test_gaussian_blur_zero_sigma_is_identity():
    img = np.random.default_rng(0).uniform(0, 255, (20, 30, 3))
    assert core.gaussian_blur(img, 0.0) is img


def test_gaussian_blur_keeps_flat_image_and_spreads_impulse():
    flat = np.full((15, 17, 3), 123.0)
    assert np.allclose(core.gaussian_blur(flat, 0.8), 123.0)
    imp = np.zeros((31, 31, 1))
    imp[15, 15, 0] = 1000.0
    out = core.gaussian_blur(imp, 1.5)[..., 0]
    assert out.sum() == pytest.approx(1000.0, rel=1e-6)
    assert out[15, 15] < 1000.0 * 0.2           # 中心から広がる
    assert out[15, 16] == pytest.approx(out[16, 15])  # 縦横で同じ
    # 広がりの標準偏差が sigma に近い（行の周辺分布で見る）
    row = out.sum(axis=0)
    x = np.arange(31) - 15
    std = np.sqrt((row * x ** 2).sum() / row.sum())
    assert std == pytest.approx(1.5, rel=0.05)


# --- 誤差の符号（WP-SIM-18） ------------------------------------------------
# 期待の向きは `world_to_camera_T` を通さずに決めた言葉で書く:
#   - 取り付けの pitch のずれが正（ss の定義では見下ろしを強くする）→ 同じ物は像の上へ動く
#   - 取り付けの yaw のずれが正（ss の定義では左を向く）→ 正面の物は像の右へ動く
#   - roll が正（ss の定義どおり「カメラの右が下へ回る」）→ 右の物は左の物より上へ写る
#   - 描く高さを上げる → 床の点は像の下へ動く
# 機体は原点で向き 0（前方 = +x）、カメラの高さは 1.3 m、物は前方 3 m。

_FX = 1000.0


def _sign_camera():
    return {
        "K": np.array([[_FX, 0.0, 640.0], [0.0, _FX, 360.0], [0.0, 0.0, 1.0]]),
        "dist": np.zeros(5),
        "mount_x_m": 0.0, "mount_y_m": 0.0, "forward_offset_m": 0.0,
        "optical_offset_m": 0.0, "height_offset_m": 0.0,
        "pitch_offset_rad": 0.0, "yaw_offset_rad": 0.0, "roll_rad": 0.0,
    }


def _project(camera, point, height_m=1.3):
    T = core.world_to_camera_T(0.0, 0.0, 0.0, height_m, 0.0, 0.0, camera=camera)
    Xc = T @ np.array([point[0], point[1], point[2], 1.0])
    assert Xc[2] > 0
    return np.array([_FX * Xc[0] / Xc[2] + 640.0, _FX * Xc[1] / Xc[2] + 360.0])


def _ss_geometry_or_skip():
    # ss の geometry は world_to_camera_T が読む。読めなければこの節は回らない
    # （環境が無いだけで、誤差の純関数の試験は test_sim_render_pure.py 側で回る）。
    try:
        core._load_ss_geometry()
    except Exception as exc:
        pytest.skip(f"ss-system（SS_REPO）が読めない: {exc}")


def test_sign_pitch_bias_moves_point_up():
    """pitch の固定のずれ +2°（見下ろしを強くする）→ 正面の物は像の上へ動く（v が減る）。"""
    _ss_geometry_or_skip()
    base = _sign_camera()
    biased = camera_with_render_bias(
        base, RenderErrorConfig(render_cam_pitch_bias_deg=2.0))
    point = (3.0, 0.0, 1.3)
    assert _project(base, point)[1] == pytest.approx(360.0)
    moved = _project(biased, point)
    assert moved[1] < 360.0 - 10.0, f"ピッチ正で上がらない: {moved}"
    assert abs(moved[0] - 640.0) < 1.0


def test_sign_yaw_bias_moves_point_right():
    """yaw の固定のずれ +2°（左を向く）→ 正面の物は像の右へ動く（u が増える）。"""
    _ss_geometry_or_skip()
    base = _sign_camera()
    biased = camera_with_render_bias(
        base, RenderErrorConfig(render_cam_yaw_bias_deg=2.0))
    point = (3.0, 0.0, 1.3)
    moved = _project(biased, point)
    assert moved[0] > 640.0 + 10.0, f"ヨー正で右へ動かない: {moved}"
    assert abs(moved[1] - 360.0) < 1.0


def test_sign_roll_bias_right_point_goes_up():
    """roll の固定のずれ +2°（カメラの右が下へ回る）→ 右の物は上、左の物は下へ写る。"""
    _ss_geometry_or_skip()
    base = _sign_camera()
    biased = camera_with_render_bias(
        base, RenderErrorConfig(render_cam_roll_bias_deg=2.0))
    # 前方 +x のとき右は -y、左は +y
    right = _project(biased, (3.0, -0.5, 1.3))
    left = _project(biased, (3.0, 0.5, 1.3))
    assert right[1] < 360.0 - 3.0, f"右の物が上がっていない: {right}"
    assert left[1] > 360.0 + 3.0, f"左の物が下がっていない: {left}"


def test_sign_higher_drawn_height_moves_floor_point_down():
    """描く高さを上げる（+30 mm の偏り）→ 床の点は像の下へ動く（v が増える）。"""
    _ss_geometry_or_skip()
    from fk_sim.sim_render import perturb_height_yaw_pitch

    base = _sign_camera()
    cfg = RenderErrorConfig(render_lift_bias_mm=30.0)
    drawn_mm, _yaw, _pitch = perturb_height_yaw_pitch(1300.0, 0.0, 0.0, cfg)
    floor = (3.0, 0.0, 0.0)
    nominal = _project(base, floor, height_m=1.3)
    raised = _project(base, floor, height_m=float(drawn_mm) / 1000.0)
    assert raised[1] > nominal[1] + 3.0, f"高さ上げで床が下へ動かない: {nominal} -> {raised}"
