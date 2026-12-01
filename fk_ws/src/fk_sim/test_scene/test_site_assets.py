"""WP-SIM-12 の試験（壁の線分・金具の点の列・.glb の差し込みと照合・sim_up.sh の出力先）。

合成の記述・.glb は試験の中で作る（.glb の書き手は下の write_glb。期待値は
照合の実装から作らない）。
"""
import json
import math
import os
import subprocess
import struct
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

from fk_sim import scene
from fk_sim.scene import guard, model, start_pose
from fk_sim.scene.world import build_world

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # fk_ws/src/fk_sim
SIM_DIR = os.path.join(os.path.dirname(os.path.dirname(ROOT)), "sim")  # fk_ws/sim
PUBLIC_ROOM = os.path.join(ROOT, "scenes", "public_room.yaml")


def wall_scene(**over):
    data = {
        "visibility": "public", "name": "wall_room",
        "room": {"size_x": 10.0, "size_y": 8.0, "ceiling_h": 4.0,
                 "walls": [
                     {"from": [0.0, 0.0], "to": [10.0, 0.0]},          # 南の壁（既定の厚さ・高さ）
                     {"from": [5.0, 0.0], "to": [5.0, 6.0], "thickness": 0.2, "height": 3.0, "label": "仕切り"},
                     {"from": [7.0, 6.0], "to": [10.0, 8.0], "thickness": 0.1, "height": 2.5},  # 斜め
                 ]},
        "panels": [
            {"id": "P001", "center": [2.5, 4.0], "front_yaw": -1.5707963267948966,
             "width": 1.0, "depth": 1.0, "height": 2.35},
            {"id": "P002", "center": [7.5, 4.0], "front_yaw": -1.5707963267948966,
             "width": 1.0, "depth": 1.0, "height": 2.35},
        ],
        "obstacles": [],
        "lights": [{"type": "point", "position": [5.0, 4.0, 3.5], "energy": 1.0}],
    }
    data.update(over)
    return data


# --- .glb の書き手（標準ライブラリ。試験用） ---

def write_glb(path, nodes, meshes):
    """最小の .glb を書く。nodes は glTF の nodes の並び、meshes は
    メッシュごとに {"verts": 頂点（ノードローカルの [x, y, z]）, "indices": [..]（任意）,
    "mode": 4（任意）} の並び。"""
    bin_data = b""
    accessors, views = [], []
    mesh_objs = []
    for m in meshes:
        verts = m["verts"]
        flat = [c for v in verts for c in v]
        blob = struct.pack("<%df" % len(flat), *flat)
        views.append({"buffer": 0, "byteOffset": len(bin_data), "byteLength": len(blob)})
        bin_data += blob
        accessors.append({"bufferView": len(views) - 1, "componentType": 5126,
                          "count": len(verts), "type": "VEC3"})
        prim = {"attributes": {"POSITION": len(accessors) - 1}, "mode": m.get("mode", 4)}
        if m.get("indices") is not None:
            blob = struct.pack("<%dH" % len(m["indices"]), *m["indices"])
            views.append({"buffer": 0, "byteOffset": len(bin_data), "byteLength": len(blob)})
            bin_data += blob
            accessors.append({"bufferView": len(views) - 1, "componentType": 5123,
                              "count": len(m["indices"]), "type": "SCALAR"})
            prim["indices"] = len(accessors) - 1
        mesh_objs.append({"primitives": [prim]})
    gltf = {"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}],
            "nodes": nodes, "meshes": mesh_objs, "accessors": accessors,
            "bufferViews": views, "buffers": [{"byteLength": len(bin_data)}]}
    j = json.dumps(gltf).encode("utf-8")
    j += b" " * ((4 - len(j) % 4) % 4)
    bin_data += b"\x00" * ((4 - len(bin_data) % 4) % 4)
    out = b"glTF" + struct.pack("<II", 2, 12 + 8 + len(j) + 8 + len(bin_data))
    out += struct.pack("<I4s", len(j), b"JSON") + j
    out += struct.pack("<I4s", len(bin_data), b"BIN\x00") + bin_data
    with open(path, "wb") as f:
        f.write(out)


def _box_mesh(panel, dx=0.0, dz=0.0, drop_lug=None, top=True):
    """盤の箱（頂点は四隅の 8 個）と金具の頂点を作る（ワールド座標）。

    盤は front_yaw=-π/2（θ=0）で独立計算する。top=False だと天面の板を抜く
    （底面と側面だけ。金具の座の頂点は天面の高さに残る）。"""
    cx, cy = panel["center"]
    w, d, h = panel["width"], panel["depth"], panel["height"]
    hw, hd = w / 2, d / 2
    bottom = [(cx - hw, cy - hd, 0.0), (cx + hw, cy - hd, 0.0),
              (cx + hw, cy + hd, 0.0), (cx - hw, cy + hd, 0.0)]
    topc = [(x + dx, y, h + dz) for x, y, _ in bottom]
    verts = bottom + topc
    idx = [0, 1, 2, 0, 2, 3]  # 底面
    for i in range(4):  # 側面
        j = (i + 1) % 4
        idx += [i, j, j + 4, i, j + 4, i + 4]
    if top:
        idx += [4, 5, 6, 4, 6, 7]  # 天面（z = h + dz）
    for i, (lx, ly) in enumerate(((-0.43, -0.43), (0.43, -0.43), (-0.43, 0.43), (0.43, 0.43))):
        if drop_lug == i:
            continue
        verts.append((cx + lx + dx, cy + ly, h + 0.05 + dz))
    return {"verts": verts, "indices": idx}


def _panel_glb_vertices(panel, dx=0.0, dz=0.0, drop_lug=None):
    return _box_mesh(panel, dx, dz, drop_lug)["verts"]


def glb_scene(tmp_path, glb_bytes_name="asset.glb", dx=0.0, dz=0.0, drop_lug=None):
    """assets を持つ記述と .glb を作る。front_yaw=-π/2 の単盤。"""
    panel = {"id": "P001", "center": [5.0, 5.0], "front_yaw": -1.5707963267948966,
             "width": 1.0, "depth": 1.0, "height": 2.35,
             "lugs": [[4.57, 4.57, 2.4], [5.43, 4.57, 2.4],
                      [4.57, 5.43, 2.4], [5.43, 5.43, 2.4]]}
    mesh = _box_mesh(panel, dx, dz, drop_lug)
    glb_path = os.path.join(str(tmp_path), glb_bytes_name)
    write_glb(glb_path, [{"mesh": 0}], [mesh])
    data = {"visibility": "public", "name": "glb_room",
            "room": {"size_x": 10.0, "size_y": 8.0, "ceiling_h": 4.0},
            "panels": [panel],
            "assets": [{"glb": glb_bytes_name}],
            "lights": []}
    scene_path = os.path.join(str(tmp_path), "t.yaml")
    with open(scene_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(data, f, allow_unicode=True)
    return scene_path, glb_path


def fake_configs(tmp_path):
    ss_repo = os.path.join(str(tmp_path), "ss")
    cfg = os.path.join(ss_repo, "ss_ws", "src", "ss_locator", "config")
    os.makedirs(cfg)
    with open(os.path.join(cfg, "locator.yaml"), "w", encoding="utf-8") as f:
        yaml.safe_dump({"locator_node": {"ros__parameters": {
            "max_distance_default_m": 5.0, "scan_camera_height_m": 3.1}}}, f)
    nav2 = os.path.join(str(tmp_path), "nav2.yaml")
    with open(nav2, "w", encoding="utf-8") as f:
        yaml.safe_dump({"bt_navigator": {"ros__parameters": {"robot_radius": 0.36}}}, f)
    return ss_repo, nav2


# --- 1. walls があると四方の壁が出ない／無いと今どおり ---

def _models(world_xml):
    root = ET.fromstring(world_xml)
    return {m.get("name"): m for m in root.find("world").findall("model")}


def _size_pose(m):
    size = [float(v) for v in m.find("link/visual/geometry/box/size").text.split()]
    pose = [float(v) for v in m.find("pose").text.split()]
    return size, pose


def test_walls_replace_four_walls():
    scene_data = model.validate_scene(wall_scene())
    models = _models(build_world(scene_data))
    # 四方の壁の名前は無い。線分の箱 wall_0..2 だけ。
    for name in ("wall_south", "wall_north", "wall_west", "wall_east"):
        assert name not in models
    assert [n for n in models if n.startswith("wall_")] == ["wall_0", "wall_1", "wall_2"]
    # wall_0: (0,0)-(10,0) の長さ 10・既定の厚さ 0.15・高さ 4.0
    size, pose = _size_pose(models["wall_0"])
    assert size == [10.0, 0.15, 4.0]
    assert pose[:3] == [5.0, 0.0, 2.0]
    assert pose[5] == pytest.approx(0.0, abs=1e-9)
    # wall_1: (5,0)-(5,6) の長さ 6・厚さ 0.2・高さ 3.0。向きは +Y 方向
    size, pose = _size_pose(models["wall_1"])
    assert size == [6.0, 0.2, 3.0]
    assert pose[:3] == [5.0, 3.0, 1.5]
    assert pose[5] == pytest.approx(math.pi / 2, abs=1e-5)
    # wall_2: 斜め (7,6)-(10,8)。長さ sqrt(9+4)、向き atan2(2,3)
    size, pose = _size_pose(models["wall_2"])
    assert size == [pytest.approx(math.sqrt(13)), 0.1, 2.5]
    assert pose[:3] == [8.5, 7.0, 1.25]
    assert pose[5] == pytest.approx(math.atan2(2.0, 3.0), abs=1e-5)


def test_no_walls_keeps_four_walls():
    data = wall_scene()
    del data["room"]["walls"]
    scene_data = model.validate_scene(data)
    models = _models(build_world(scene_data))
    for name in ("wall_south", "wall_north", "wall_west", "wall_east"):
        assert name in models


def test_bad_walls_raise():
    for walls, match in (
            ([{"from": [1.0, 1.0], "to": [1.0, 1.0]}], "長さが 0"),
            ([{"from": [0.0, 0.0], "to": [1.0, 0.0], "thickness": 0.0}], "thickness"),
            ([{"from": [0.0, 0.0], "to": [1.0, 0.0], "height": -1.0}], "height")):
        data = wall_scene()
        data["room"]["walls"] = walls
        with pytest.raises(model.SceneError, match=match):
            model.validate_scene(data)


# --- 2. lugs の点の列 ---

def _local_to_world_independent(panel, lx, ly):
    th = panel["front_yaw"] + math.pi / 2
    c, s = math.cos(th), math.sin(th)
    cx, cy = panel["center"]
    return [cx + c * lx - s * ly, cy + s * lx + c * ly]


@pytest.mark.parametrize("front_yaw", [0.0, math.pi / 2, math.pi, 0.7])
def test_lug_points_quadrants_name_corners(front_yaw):
    panel = {"id": "P001", "center": [5.0, 5.0], "front_yaw": front_yaw,
             "width": 1.0, "depth": 0.8, "height": 2.35}
    local = {"FL": (-0.43, -0.33), "FR": (0.43, -0.33),
             "BL": (-0.43, 0.33), "BR": (0.43, 0.33)}
    points = {}
    for corner, (lx, ly) in local.items():
        x, y = _local_to_world_independent(panel, lx, ly)
        points[corner] = [x, y, 2.40]
    # 順番を入れ替えて渡しても象限から名前が付くこと。
    ordered = [points[c] for c in ("BR", "FL", "FR", "BL")]
    data = {"visibility": "public", "name": "t",
            "room": {"size_x": 10.0, "size_y": 8.0, "ceiling_h": 4.0},
            "panels": [dict(panel, lugs=ordered)], "lights": []}
    scene_data = model.validate_scene(data)
    lugs = model.lug_positions(scene_data["panels"][0])
    assert set(lugs) == {"FL", "FR", "BL", "BR"}
    for corner in local:
        assert lugs[corner]["ring_center"] == pytest.approx(points[corner], abs=1e-9)
        assert lugs[corner]["base"] == pytest.approx(
            [points[corner][0], points[corner][1], 2.35], abs=1e-9)


def _lug_scene(points):
    return {"visibility": "public", "name": "t",
            "room": {"size_x": 10.0, "size_y": 8.0, "ceiling_h": 4.0},
            "panels": [{"id": "P001", "center": [5.0, 5.0], "front_yaw": -1.5707963267948966,
                        "width": 1.0, "depth": 1.0, "height": 2.35, "lugs": points}],
            "lights": []}


def test_lug_points_bad_raise():
    good = [[4.57, 4.57, 2.40], [5.43, 4.57, 2.40], [4.57, 5.43, 2.40], [5.43, 5.43, 2.40]]
    # 3 個
    with pytest.raises(model.SceneError, match="ちょうど 4 個"):
        model.validate_scene(_lug_scene(good[:3]))
    # 象限の重複（前左に 2 個・後右が無い）
    dup = [good[0], [4.60, 4.60, 2.40], good[1], good[2]]
    with pytest.raises(model.SceneError, match="象限"):
        model.validate_scene(_lug_scene(dup))
    # 前後を取り違えたもの: 2 個を前右へ移す（象限重複として止まる）
    swapped = [good[0], good[1], good[2], [5.43, 4.57, 2.40]]
    with pytest.raises(model.SceneError, match="象限"):
        model.validate_scene(_lug_scene(swapped))
    # 天面の外（余裕 0.02 の外）
    outside = [[4.51, 4.57], [5.43, 4.57], [4.57, 5.43], [5.43, 5.43]]
    with pytest.raises(model.SceneError, match="天面"):
        model.validate_scene(_lug_scene([[x, y, 2.40] for x, y in outside]))
    # 高さの外（高い・低い）
    for z in (2.34, 2.51):
        high = [list(p) for p in good]
        high[0][2] = z
        with pytest.raises(model.SceneError, match="z"):
            model.validate_scene(_lug_scene(high))


def test_label_is_kept_for_panels_obstacles_and_walls():
    data = wall_scene()
    data["panels"][0]["label"] = "架空の名札"
    data["obstacles"] = [{"center": [5.0, 6.5], "size": [0.5, 0.5, 0.4], "yaw": 0.0,
                          "label": "架空の物"}]
    scene_data = model.validate_scene(data)
    assert scene_data["panels"][0]["label"] == "架空の名札"
    assert scene_data["obstacles"][0]["label"] == "架空の物"
    assert scene_data["room"]["walls"][1]["label"] == "仕切り"


# --- 3. 機体の置き場 ---

def test_start_pose_avoids_wall_boxes_and_walls_block():
    # 機体は壁の箱（x=5 の仕切り。厚さ 0.2・高さ 3.0）に当たらない所だけ。
    scene_data = model.validate_scene(wall_scene())
    robot = start_pose.choose_start_pose(scene_data, 5.0, 3.1, 0.36)
    x, y = robot["pose"][:2]
    # 仕切りの箱（中心 (5,3)・長さ 6・厚さ 0.2）の矩形までの距離（独立計算）。
    dx = max(abs(x - 5.0) - 0.1, 0.0)
    dy = max(abs(y - 3.0) - 3.0, 0.0)
    assert math.hypot(dx, dy) >= 0.56 - 1e-9, robot["pose"]
    # 壁の向こうの盤は見える盤に数えない。壁を消すと盤が選べる方に変わる。
    # 仕切り（x=5・高さ 3.0）はカメラ (4.5, 2.0, z=3.1) から盤 P002（x=7.5）の
    # 線分を切る（x=5 を切る点の z は約 3.00 未満）。
    visible, hidden = start_pose.visible_panels_at(scene_data, 4.5, 2.0, 5.0, 3.1)
    assert "P002" not in visible
    assert {"id": "P002", "reason": "blocked"} in hidden
    no_wall = wall_scene()
    del no_wall["room"]["walls"]
    scene_no_wall = model.validate_scene(no_wall)
    visible2, _ = start_pose.visible_panels_at(scene_no_wall, 4.5, 2.0, 5.0, 3.1)
    assert "P002" in visible2


def test_start_pose_with_walls_uses_floor_edges_not_wall_inset():
    # 壁の線分があるとき、床の縁（x=0）から半径分離れた所が置ける。
    data = {"visibility": "public", "name": "t",
            "room": {"size_x": 10.0, "size_y": 8.0, "ceiling_h": 4.0,
                     "walls": [{"from": [0.0, 0.0], "to": [10.0, 0.0]}]},
            "panels": [{"id": "P001", "center": [1.0, 4.0], "front_yaw": -1.5707963267948966,
                        "width": 1.0, "depth": 1.0, "height": 2.35}],
            "obstacles": [], "lights": []}
    scene_data = model.validate_scene(data)
    robot = start_pose.choose_start_pose(scene_data, 5.0, 3.1, 0.36)
    assert robot["visible_panels"] == ["P001"]
    # 置き場は壁の線分（y=0）に半径（0.56）だけ離れる（床の縁基準）。
    assert robot["pose"][1] >= 0.56 - 1e-9


def test_public_room_pose_unchanged_without_walls(tmp_path):
    """`walls` が無い記述では選ばれる置き場が今と同じ（回帰）。"""
    ss_repo, nav2 = fake_configs(tmp_path)
    scene_data = model.load_scene(PUBLIC_ROOM)
    robot = start_pose.resolve_robot(scene_data, ss_repo, nav2)
    assert robot["pose"][:2] == [5.0, 5.25]
    assert robot["pose"][2] == pytest.approx(math.atan2(1.14, 0.2))
    assert robot["visible_panels"] == ["P001", "P002", "P003", "P004"]
    assert robot["hidden_panels"] == []


# --- 4. 照合と差し込み ---

def test_glb_matching_copies_same_bytes(tmp_path, monkeypatch):
    monkeypatch.delenv("BLENDER", raising=False)
    scene_path, glb_path = glb_scene(tmp_path)
    ss_repo, nav2 = fake_configs(tmp_path)
    out = os.path.join(str(tmp_path), "o")
    got_out, blender_time = scene.build_scene(scene_path, out_dir=out,
                                              ss_repo=ss_repo, nav2_params=nav2)
    assert blender_time is None  # Blender を使わない
    with open(glb_path, "rb") as f:
        src = f.read()
    with open(os.path.join(got_out, "scene.glb"), "rb") as f:
        assert f.read() == src
    assert os.path.isfile(os.path.join(got_out, "world.world"))
    assert os.path.isfile(os.path.join(got_out, "scene.json"))


@pytest.mark.parametrize("kwargs,match", [
    ({"dx": 0.1}, "P001"),          # 盤を 0.1 m ずらした .glb
    ({"drop_lug": 0}, "P001"),      # 金具を 1 個消した .glb
    ({"dz": 0.05}, "P001"),         # 高さを変えた .glb
])
def test_glb_mismatch_stops_and_writes_nothing(tmp_path, monkeypatch, kwargs, match):
    monkeypatch.delenv("BLENDER", raising=False)
    scene_path, _ = glb_scene(tmp_path, **kwargs)
    ss_repo, nav2 = fake_configs(tmp_path)
    out = os.path.join(str(tmp_path), "o")
    with pytest.raises(model.SceneError, match=match):
        scene.build_scene(scene_path, out_dir=out, ss_repo=ss_repo, nav2_params=nav2)
    assert not os.path.exists(out), "止めたら何も書いてはいけない"


def test_glb_box_with_only_corners_passes(tmp_path, monkeypatch):
    """素の箱（頂点は四隅だけ）でも天面の三角形が点を覆えば通る。"""
    monkeypatch.delenv("BLENDER", raising=False)
    scene_path, _ = glb_scene(tmp_path)  # 箱の頂点は四隅の 8 個（内側の頂点は無い）
    ss_repo, nav2 = fake_configs(tmp_path)
    out = os.path.join(str(tmp_path), "o")
    got_out, _ = scene.build_scene(scene_path, out_dir=out, ss_repo=ss_repo, nav2_params=nav2)
    assert os.path.isfile(os.path.join(got_out, "scene.glb"))


def test_glb_top_removed_but_seats_remain_fails(tmp_path, monkeypatch):
    """天面の板を抜き金具の座（天面の高さの頂点）だけが残っても止まること。

    旧実装（内側に高さの頂点があるか）はこれを通してしまう。"""
    monkeypatch.delenv("BLENDER", raising=False)
    panel = {"id": "P001", "center": [5.0, 5.0], "front_yaw": -1.5707963267948966,
             "width": 1.0, "depth": 1.0, "height": 2.35,
             "lugs": [[4.57, 4.57, 2.4], [5.43, 4.57, 2.4],
                      [4.57, 5.43, 2.4], [5.43, 5.43, 2.4]]}
    mesh = _box_mesh(panel, top=False)
    # 金具の座（base）の頂点を高さちょうどに足す（旧実装なら通る頂点）。
    mesh["verts"] += [(4.57, 4.57, 2.35), (5.43, 4.57, 2.35),
                      (4.57, 5.43, 2.35), (5.43, 5.43, 2.35)]
    glb_path = os.path.join(str(tmp_path), "notop.glb")
    write_glb(glb_path, [{"mesh": 0}], [mesh])
    data = {"visibility": "public", "name": "glb_room",
            "room": {"size_x": 10.0, "size_y": 8.0, "ceiling_h": 4.0},
            "panels": [panel], "assets": [{"glb": "notop.glb"}], "lights": []}
    scene_path = os.path.join(str(tmp_path), "t.yaml")
    with open(scene_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(data, f)
    ss_repo, nav2 = fake_configs(tmp_path)
    out = os.path.join(str(tmp_path), "o")
    with pytest.raises(model.SceneError, match="P001"):
        scene.build_scene(scene_path, out_dir=out, ss_repo=ss_repo, nav2_params=nav2)
    assert not os.path.exists(out)


def test_glb_top_triangle_not_covering_points_fails(tmp_path, monkeypatch):
    """天面高さの三角形でも、サンプル点を覆わなければ止まること。

    「覆うか」の判定を常に真にする変異で赤になる例（三角形はあるが
    天面の点のどれも覆っていない）。"""
    monkeypatch.delenv("BLENDER", raising=False)
    panel = {"id": "P001", "center": [5.0, 5.0], "front_yaw": -1.5707963267948966,
             "width": 1.0, "depth": 1.0, "height": 2.35,
             "lugs": [[4.57, 4.57, 2.4], [5.43, 4.57, 2.4],
                      [4.57, 5.43, 2.4], [5.43, 5.43, 2.4]]}
    mesh = _box_mesh(panel, top=False)
    # 天面の高さで、サンプル点（y=4.75/5.0/5.25 の 5 点）のどれも覆わない小さな三角形
    mesh["verts"] += [(5.2, 4.5, 2.35), (5.5, 4.5, 2.35), (5.5, 4.6, 2.35)]
    base_idx = len(mesh["verts"]) - 3
    mesh["indices"] += [base_idx, base_idx + 1, base_idx + 2]
    # 金具の頂点
    mesh["verts"] += [(4.57, 4.57, 2.4), (5.43, 4.57, 2.4),
                      (4.57, 5.43, 2.4), (5.43, 5.43, 2.4)]
    glb_path = os.path.join(str(tmp_path), "smalltop.glb")
    write_glb(glb_path, [{"mesh": 0}], [mesh])
    data = {"visibility": "public", "name": "glb_room",
            "room": {"size_x": 10.0, "size_y": 8.0, "ceiling_h": 4.0},
            "panels": [panel], "assets": [{"glb": "smalltop.glb"}], "lights": []}
    scene_path = os.path.join(str(tmp_path), "t.yaml")
    with open(scene_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(data, f)
    ss_repo, nav2 = fake_configs(tmp_path)
    out = os.path.join(str(tmp_path), "o")
    with pytest.raises(model.SceneError, match="P001"):
        scene.build_scene(scene_path, out_dir=out, ss_repo=ss_repo, nav2_params=nav2)
    assert not os.path.exists(out)


def test_glb_non_triangle_mode_fails(tmp_path):
    mesh = _box_mesh({"id": "P001", "center": [5.0, 5.0], "front_yaw": 0.0,
                      "width": 1.0, "depth": 1.0, "height": 2.35}, top=True)
    mesh = dict(mesh, mode=1)  # LINES
    glb_path = os.path.join(str(tmp_path), "lines.glb")
    write_glb(glb_path, [{"mesh": 0}], [mesh])
    scene_data = model.validate_scene({
        "visibility": "public", "name": "t",
        "room": {"size_x": 10.0, "size_y": 8.0, "ceiling_h": 4.0},
        "panels": [{"id": "P001", "center": [5.0, 5.0], "front_yaw": 0.0,
                    "width": 1.0, "depth": 1.0, "height": 2.35}], "lights": []})
    from fk_sim.scene import glbcheck
    with pytest.raises(model.SceneError, match="TRIANGLES"):
        glbcheck.check_glb(scene_data, glb_path)


def test_glb_hierarchy_transform_is_applied(tmp_path):
    """親の平行移動・回転・拡大を通した頂点で合うこと。"""
    panel = {"id": "P001", "center": [5.0, 5.0], "front_yaw": -1.5707963267948966,
             "width": 1.0, "depth": 1.0, "height": 2.35,
             "lugs": [[4.57, 4.57, 2.4], [5.43, 4.57, 2.4],
                      [4.57, 5.43, 2.4], [5.43, 5.43, 2.4]]}
    mesh = _box_mesh(panel)
    # 親: 1.25 倍拡大 → z 軸 90° 回転 → (1, 1) へ平行移動。子のローカルは逆変換で入れる。
    # 逆変換: p_local = (1/1.25) * Rz(-90) * (p_world - (1,1,0))
    def inv(p):
        dx, dy, dz = p[0] - 1.0, p[1] - 1.0, p[2]
        return [dy / 1.25, -dx / 1.25, dz / 1.25]
    local_mesh = {"verts": [inv(v) for v in mesh["verts"]], "indices": mesh["indices"]}
    glb_path = os.path.join(str(tmp_path), "h.glb")
    nodes = [{"children": [1], "translation": [1.0, 1.0, 0.0],
              "rotation": [0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4)],
              "scale": [1.25, 1.25, 1.25]},
             {"mesh": 0}]
    write_glb(glb_path, nodes, [local_mesh])
    scene_data = model.validate_scene({
        "visibility": "public", "name": "t",
        "room": {"size_x": 10.0, "size_y": 8.0, "ceiling_h": 4.0},
        "panels": [panel], "lights": []})
    from fk_sim.scene import glbcheck
    glbcheck.check_glb(scene_data, glb_path)  # 通ること


def test_walls_floor_edge_inclusive_vs_inset():
    """walls があるときは床の縁で判定する。無いときは wall_t/2 の内側。"""
    def data(with_walls):
        room = {"size_x": 10.0, "size_y": 8.0, "ceiling_h": 4.0}
        if with_walls:
            room["walls"] = [{"from": [0.0, 0.0], "to": [10.0, 0.0]}]
        return {"visibility": "public", "name": "t", "room": room,
                "panels": [{"id": "P001", "center": [5.0, 7.5], "front_yaw": -1.5707963267948966,
                            "width": 1.0, "depth": 1.0, "height": 2.35}],
                "obstacles": [], "lights": []}
    # 盤の角が床の縁（y = size_y）に接する。walls があるときは通る。
    model.validate_scene(data(True))
    # walls が無いときは wall_t/2 の内側で判定するので止まる。
    with pytest.raises(model.SceneError, match="壁の外"):
        model.validate_scene(data(False))
    # walls があっても床の外へ 1 mm 出る盤・障害物は止まる。
    outside = data(True)
    outside["panels"][0]["center"] = [5.0, 7.501]
    with pytest.raises(model.SceneError, match="壁の外"):
        model.validate_scene(outside)
    outside_ob = data(True)
    outside_ob["obstacles"] = [{"center": [5.0, 7.751], "size": [0.5, 0.5, 0.4], "yaw": 0.0}]
    with pytest.raises(model.SceneError, match="壁の外"):
        model.validate_scene(outside_ob)


def test_assets_validation_errors(tmp_path):
    # ファイルが無い
    data = {"visibility": "public", "name": "t",
            "room": {"size_x": 10.0, "size_y": 8.0, "ceiling_h": 4.0},
            "panels": [{"id": "P001", "center": [5.0, 5.0], "front_yaw": 0.0,
                        "width": 1.0, "depth": 1.0}],
            "assets": [{"glb": "nope.glb"}], "lights": []}
    scene_path = os.path.join(str(tmp_path), "t.yaml")
    with open(scene_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(data, f)
    with pytest.raises(model.SceneError, match="nope.glb"):
        model.load_scene(scene_path)
    # 2 個
    data["assets"] = [{"glb": "a.glb"}, {"glb": "b.glb"}]
    with open(scene_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(data, f)
    with pytest.raises(model.SceneError, match="0 個か 1 個"):
        model.load_scene(scene_path)


def test_assets_stored_as_absolute_path(tmp_path):
    scene_path, glb_path = glb_scene(tmp_path)
    scene_data = model.load_scene(scene_path)
    assert scene_data["assets"] == [{"glb": os.path.realpath(glb_path)}]


def test_sim_up_passes_nav2_params_env(tmp_path, monkeypatch):
    """sim_up.sh が FK_SIM_NAV2_PARAMS を渡すこと（WP-SIM-12）。

    既定は記述のあるリポジトリの中を探すので、記述が外にあると見つからない。"""
    if not os.path.isfile(os.path.join(SIM_DIR, "sim_up.sh")):
        pytest.skip("fk_ws/sim がコンテナに無い（ホストで回す試験）")
    with open(os.path.join(SIM_DIR, "sim_up.sh"), encoding="utf-8") as f:
        text = f.read()
    assert "FK_SIM_NAV2_PARAMS" in text
    assert "nav2_params_sim.yaml" in text
    assert "${FK_SIM_NAV2_PARAMS:-" in text  # 呼ぶ側の設定を優先する

    # 実際に sim_up.sh と同じ env の渡し方で、外の site の記述を生成できること。
    ss_repo, nav2 = fake_configs(tmp_path)
    panel = {"id": "P001", "center": [5.0, 5.0], "front_yaw": -1.5707963267948966,
             "width": 1.0, "depth": 1.0, "height": 2.35,
             "lugs": [[4.57, 4.57, 2.4], [5.43, 4.57, 2.4],
                      [4.57, 5.43, 2.4], [5.43, 5.43, 2.4]]}
    write_glb(os.path.join(str(tmp_path), "asset.glb"), [{"mesh": 0}],
              [_box_mesh(panel)])
    data = {"visibility": "site", "name": "outside_room",
            "room": {"size_x": 10.0, "size_y": 8.0, "ceiling_h": 4.0,
                     "walls": [{"from": [0.0, 0.0], "to": [10.0, 0.0]}]},
            "panels": [panel], "assets": [{"glb": "asset.glb"}], "lights": []}
    scene_path = os.path.join(str(tmp_path), "t.yaml")
    with open(scene_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(data, f)
    out = os.path.join(str(tmp_path), "o")
    # nav2 の場所を渡さないと、外の記述では既定が見つからない。
    monkeypatch.delenv("FK_SIM_NAV2_PARAMS", raising=False)
    monkeypatch.delenv("SS_REPO", raising=False)
    with pytest.raises(start_pose.StartPoseError):
        scene.build_scene(scene_path, out_dir=out)
    # sim_up.sh の渡し方（env）で生成できる。
    monkeypatch.setenv("SS_REPO", ss_repo)
    monkeypatch.setenv("FK_SIM_NAV2_PARAMS", nav2)
    monkeypatch.delenv("BLENDER", raising=False)
    got_out, _ = scene.build_scene(scene_path, out_dir=out)
    assert os.path.isfile(os.path.join(got_out, "scene.glb"))
    assert os.path.isfile(os.path.join(got_out, "scene.json"))


# --- 5. sim_up.sh の出力先の決め方 ---

def _resolve(scene_yaml, fk_repo, env_extra=None):
    env = {**os.environ, **(env_extra or {})}
    env.pop("SCENE_OUT_DIR", None)
    if env_extra and "SCENE_OUT_DIR" in env_extra:
        env["SCENE_OUT_DIR"] = env_extra["SCENE_OUT_DIR"]
    proc = subprocess.run(
        [sys.executable, os.path.join(SIM_DIR, "resolve_scene.py"), scene_yaml, fk_repo],
        capture_output=True, text=True, env=env)
    assert proc.returncode == 0, proc.stderr
    out = {}
    for line in proc.stdout.splitlines():
        k, _, v = line.partition("=")
        out.setdefault(k, []).append(v)
    return out


def test_resolve_out_dir_rules(tmp_path):
    if not os.path.isfile(os.path.join(SIM_DIR, "resolve_scene.py")):
        pytest.skip("fk_ws/sim がコンテナに無い（ホストで回す試験）")
    fk_repo = os.path.join(str(tmp_path), "repo")
    os.makedirs(fk_repo)
    sub = os.path.join(str(tmp_path), "site")
    os.makedirs(sub)
    # public は sim_out/scenes/<name>
    pub_yaml = os.path.join(str(tmp_path), "pub.yaml")
    with open(pub_yaml, "w", encoding="utf-8") as f:
        yaml.safe_dump({"visibility": "public", "name": "pub_room"}, f)
    got = _resolve(pub_yaml, fk_repo)
    assert got["name"] == ["pub_room"]
    assert got["out_dir"] == [os.path.realpath(os.path.join(fk_repo, "sim_out", "scenes", "pub_room"))]
    # site は <記述のあるフォルダ>/out/<name>
    site_yaml = os.path.join(sub, "site.yaml")
    with open(site_yaml, "w", encoding="utf-8") as f:
        yaml.safe_dump({"visibility": "site", "name": "site_room",
                        "assets": [{"glb": "a.glb"}]}, f)
    got = _resolve(site_yaml, fk_repo)
    assert got["out_dir"] == [os.path.realpath(os.path.join(sub, "out", "site_room"))]
    assert got["asset"] == [os.path.realpath(os.path.join(sub, "a.glb"))]
    # SCENE_OUT_DIR があればそこ
    override = os.path.join(str(tmp_path), "elsewhere")
    got = _resolve(site_yaml, fk_repo, {"SCENE_OUT_DIR": override})
    assert got["out_dir"] == [os.path.realpath(override)]
    # public の記述パスを渡しても同じ
    got = _resolve(PUBLIC_ROOM, fk_repo)
    assert got["name"] == ["public_room"]
    assert got["out_dir"] == [os.path.realpath(os.path.join(fk_repo, "sim_out", "scenes", "public_room"))]
