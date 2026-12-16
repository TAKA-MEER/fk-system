"""シーンの記述（YAML）の読み込み・検査と、盤の幾何（天面・吊り金具）。

記述の形（Gazebo のワールド座標。単位は m・rad）:

    visibility: public | site      # site は本リポジトリの中へ書けない（guard）
    name: public_room              # 出力先 sim_out/scenes/<name>/ の名前
    room:
      size_x: 12.0                 # 部屋の内法。部屋は x in [0, size_x], y in [0, size_y]
      size_y: 8.0
      ceiling_h: 4.0               # 天井の高さ
      wall_h: 4.0                  # 壁の高さ（既定は ceiling_h）
      wall_t: 0.15                 # 壁の厚さ（既定 0.15）
      floor_color: [0.6, 0.6, 0.6] # RGB（既定は下の既定値）
      wall_color: [0.8, 0.8, 0.8]
      walls:                       # 任意。壁の線分の列。あれば四方の壁の代わりにする
        - from: [x, y]             # 壁の始点（ワールド座標）
          to: [x, y]               # 壁の終点
          thickness: 0.15          # 省略時は wall_t
          height: 4.0              # 省略時は wall_h
          label: "..."             # 省略可
    panels:                        # 1 面以上
      - id: P001                   # 省略時は P001 から自動
        center: [x, y]             # 盤底面中心（床上）
        front_yaw: 0.0             # 正面（扉のある側）の向き。正面の外向き法線の yaw
        width: 0.8                 # 幅（左右）と奥行き
        depth: 0.8
        height: 2.35               # 高さ（既定 2.35 m）
        label: "No.1"              # 名札の文字（広報版は架空の文字だけ）
        lugs: four                 # four（四隅）| none | 点の列 [[x, y, z], ...]。既定は four
                                   # 点の列はちょうど 4 個で、盤ローカルで前左・前右・後左・後右の
                                   # 象限に 1 個ずつ（x・y は金具の座の中心、z はリングの中心の高さ）
        covers:                    # 任意。排気口のカバーの天板の長方形の一覧（偽の腕の判定に使う）
          - x: 1.0                 # 中心（ワールド座標）
            y: 2.0
            yaw: 0.0               # 盤の front_yaw と同じ取り方（正面の外向き法線の yaw）
            w: 0.3                 # 幅（盤の幅の向き。yaw の向きに直交する）
            d: 0.2                 # 奥行きの向き（yaw の向き）
            top: 2.5               # 天板の高さ
    obstacles:                     # 箱。床に置く
      - center: [x, y]
        size: [sx, sy, sz]
        yaw: 0.0                   # 省略時は 0
    robot:                         # 省略可。無ければ生成器が選ぶ（start_pose）
      pose: [x, y, yaw]            # 機体の置き場
    lights:                        # 照明（描画サービスの既定の強さに使う）
      - type: point                # point | sun | ambient
        position: [x, y, z]        # point のとき必須
        energy: 1.0                # 省略時は 1.0
    assets:                      # 任意。手作り Blender の .glb の差し込み先（0 個か 1 個）
      - glb: scene.glb           # 記述のファイルからの相対パス。あれば scene.glb はこれを写す

盤の向きの決まり（試作の生成器 gen_scene.py と同じ）:
ローカル座標は +X が幅、+Y が背面、+Z が上。正面はローカル -Y 側。
front_yaw を φ、ローカル座標の回転を θ とすると θ = φ + π/2。
ローカル点 (lx, ly) のワールド位置は
  center + (cosθ*lx - sinθ*ly, sinθ*lx + cosθ*ly)。

吊り金具は天面の四隅に inset 0.07 m ずつ内側へ置く（試作の生成器は
0.05〜0.085 m の乱数。生成物は再現可能にするため固定値にした）。
リングの中心は天面から EB_RING_Z_M たけ上（下の EB_* 参照）。
"""

import math
import os

import yaml

# 盤・吊り金具の寸法の出典: lifting-lug-pose の src/blender/gen_scene.py
# （コミット 9265d2d）の先頭の定数と eyebolt_mesh。読むだけで写さない。
PANEL_H = 2.35                    # 盤の高さの既定（gen_scene.py PANEL_H）
HB = 0.10                         # チャンネルベースの高さ（gen_scene.py HB）
ROOF_T = 0.025                    # 天板の厚さ（gen_scene.py ROOF_T）
EB_RING_OD, EB_RING_ID, EB_RING_T = 0.0723, 0.0395, 0.0159  # JIS B 1168 M20 実測
EB_HOLE_Z, EB_TOP_Z = 0.0164, 0.073                          # 座面〜穴下端・リング頂部
EB_SEAT_D, EB_NECK_D = 0.0349, 0.0308                        # 座・下端の径
EB_SEAT_H = 0.015                                            # 座の高さ

# リング中心の天面からの高さ（eyebolt_mesh の zc。scale は 1 とする）
EB_RING_Z_M = (EB_HOLE_Z + EB_RING_ID / 2 + EB_TOP_Z - EB_RING_OD / 2) / 2

LUG_INSET_M = 0.07                 # 金具を四隅から内側へ入れる量（試作は乱数 0.05〜0.085）
LUG_CORNERS = ("FL", "FR", "BL", "BR")  # gen_scene.py CORNERS と同じ順

EPS = 1e-9


class SceneError(ValueError):
    """記述の誤り（欠けた欄・盤の重なり・壁の外など）。分かる言葉で出す。"""


def _is_num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def _req(mapping, key, where):
    if not isinstance(mapping, dict) or key not in mapping:
        raise SceneError(f"{where} に欄 '{key}' がありません")
    return mapping[key]


def _num(value, where):
    if not _is_num(value):
        raise SceneError(f"{where} は数でなければいけません（'{value}'）")
    return float(value)


def _vec2(value, where):
    if not (isinstance(value, (list, tuple)) and len(value) == 2
            and all(_is_num(v) for v in value)):
        raise SceneError(f"{where} は [x, y] の数 2 つでなければいけません（'{value}'）")
    return [float(value[0]), float(value[1])]


def _vec3(value, where):
    if not (isinstance(value, (list, tuple)) and len(value) == 3
            and all(_is_num(v) for v in value)):
        raise SceneError(f"{where} は [x, y, z] の数 3 つでなければいけません（'{value}'）")
    return [float(value[0]), float(value[1]), float(value[2])]


def _color(value, where):
    c = _vec3(value, where)
    if any(v < 0.0 or v > 1.0 for v in c):
        raise SceneError(f"{where} は 0〜1 の RGB でなければいけません（'{value}'）")
    return c


def load_scene(path):
    """YAML を読んで検査済みの dict を返す。誤りは SceneError。"""
    try:
        with open(path, encoding="utf-8") as f:
            raw = yaml.safe_load(f)
    except (OSError, yaml.YAMLError) as e:
        raise SceneError(f"記述 '{path}' を読めません: {e}") from e
    return validate_scene(raw, str(path), os.path.dirname(os.path.abspath(path)))


def validate_scene(raw, where="記述", base_dir=None):
    """生の dict を検査して既定値を入れた dict を返す。"""
    if not isinstance(raw, dict):
        raise SceneError(f"{where} は YAML の辞書でなければいけません")
    scene = {}
    visibility = _req(raw, "visibility", where)
    if visibility not in ("public", "site"):
        raise SceneError(f"{where} の visibility は public か site でなければいけません（'{visibility}'）")
    scene["visibility"] = visibility
    name = _req(raw, "name", where)
    if not isinstance(name, str) or not name:
        raise SceneError(f"{where} の name は空でない文字でなければいけません")
    scene["name"] = name

    room_raw = _req(raw, "room", where)
    room = {}
    room["size_x"] = _num(_req(room_raw, "size_x", "room"), "room.size_x")
    room["size_y"] = _num(_req(room_raw, "size_y", "room"), "room.size_y")
    room["ceiling_h"] = _num(_req(room_raw, "ceiling_h", "room"), "room.ceiling_h")
    room["wall_h"] = _num(raw.get("room", {}).get("wall_h", room["ceiling_h"]), "room.wall_h")
    room["wall_t"] = _num(raw.get("room", {}).get("wall_t", 0.15), "room.wall_t")
    room["floor_color"] = _color(raw.get("room", {}).get("floor_color", [0.55, 0.55, 0.55]),
                                 "room.floor_color")
    room["wall_color"] = _color(raw.get("room", {}).get("wall_color", [0.8, 0.8, 0.78]),
                                "room.wall_color")
    for k in ("size_x", "size_y", "ceiling_h", "wall_h", "wall_t"):
        if room[k] <= 0:
            raise SceneError(f"room.{k} は正の数でなければいけません（{room[k]}）")
    walls_raw = room_raw.get("walls", [])
    if walls_raw is None:
        walls_raw = []
    if not isinstance(walls_raw, list):
        raise SceneError("room.walls は一覧でなければいけません")
    walls = []
    for i, wraw in enumerate(walls_raw):
        w = f"room.walls[{i}]"
        if not isinstance(wraw, dict):
            raise SceneError(f"{w} は辞書でなければいけません")
        frm = _vec2(_req(wraw, "from", w), f"{w}.from")
        to = _vec2(_req(wraw, "to", w), f"{w}.to")
        thickness = _num(wraw.get("thickness", room["wall_t"]), f"{w}.thickness")
        height = _num(wraw.get("height", room["wall_h"]), f"{w}.height")
        if math.hypot(to[0] - frm[0], to[1] - frm[1]) <= EPS:
            raise SceneError(f"{w} の長さが 0 です（from と to が同じ点）")
        if thickness <= 0:
            raise SceneError(f"{w}.thickness は正の数でなければいけません（{thickness}）")
        if height <= 0:
            raise SceneError(f"{w}.height は正の数でなければいけません（{height}）")
        walls.append({"from": frm, "to": to, "thickness": thickness,
                      "height": height, "label": str(wraw.get("label", ""))})
    room["walls"] = walls
    scene["room"] = room

    panels_raw = _req(raw, "panels", where)
    if not isinstance(panels_raw, list) or not panels_raw:
        raise SceneError("panels は盤を 1 面以上持たなければいけません")
    panels = []
    seen_ids = set()
    for i, p in enumerate(panels_raw):
        w = f"panels[{i}]"
        if not isinstance(p, dict):
            raise SceneError(f"{w} は辞書でなければいけません")
        panel = {}
        pid = p.get("id", f"P{i + 1:03d}")
        if not isinstance(pid, str) or not pid:
            raise SceneError(f"{w}.id は空でない文字でなければいけません")
        if pid in seen_ids:
            raise SceneError(f"盤の id '{pid}' が重なっています")
        seen_ids.add(pid)
        panel["id"] = pid
        panel["center"] = _vec2(_req(p, "center", w), f"{w}.center")
        panel["front_yaw"] = _num(_req(p, "front_yaw", w), f"{w}.front_yaw")
        panel["width"] = _num(_req(p, "width", w), f"{w}.width")
        panel["depth"] = _num(_req(p, "depth", w), f"{w}.depth")
        panel["height"] = _num(p.get("height", PANEL_H), f"{w}.height")
        panel["label"] = str(p.get("label", ""))
        lugs_raw = p.get("lugs", "four")
        if lugs_raw in ("four", "none"):
            panel["lugs"] = lugs_raw
        else:
            panel["lugs"] = _validate_lug_points(lugs_raw, panel, w)
        if panel["width"] <= 0 or panel["depth"] <= 0 or panel["height"] <= 0:
            raise SceneError(f"{w} の width・depth・height は正の数でなければいけません")
        panel["covers"] = _validate_covers(p.get("covers", []), w)
        panels.append(panel)
    scene["panels"] = panels

    obstacles_raw = raw.get("obstacles", [])
    if not isinstance(obstacles_raw, list):
        raise SceneError("obstacles は一覧でなければいけません")
    obstacles = []
    for i, o in enumerate(obstacles_raw):
        w = f"obstacles[{i}]"
        if not isinstance(o, dict):
            raise SceneError(f"{w} は辞書でなければいけません")
        ob = {"center": _vec2(_req(o, "center", w), f"{w}.center"),
              "size": _vec3(_req(o, "size", w), f"{w}.size"),
              "yaw": _num(o.get("yaw", 0.0), f"{w}.yaw"),
              "label": str(o.get("label", f"obstacle_{i}"))}
        if any(s <= 0 for s in ob["size"]):
            raise SceneError(f"{w}.size は正の数でなければいけません")
        obstacles.append(ob)
    scene["obstacles"] = obstacles

    if "robot" not in raw or raw["robot"] is None:
        scene["robot"] = None  # 書くのは build_scene の置き場の決定で埋める
    else:
        robot_raw = raw["robot"]
        pose = _req(robot_raw, "pose", "robot")
        if not (isinstance(pose, (list, tuple)) and len(pose) == 3 and all(_is_num(v) for v in pose)):
            raise SceneError("robot.pose は [x, y, yaw] の数 3 つでなければいけません")
        scene["robot"] = {"pose": [float(v) for v in pose]}

    lights_raw = _req(raw, "lights", where)
    if not isinstance(lights_raw, list):
        raise SceneError("lights は一覧でなければいけません")
    lights = []
    for i, li in enumerate(lights_raw):
        w = f"lights[{i}]"
        if not isinstance(li, dict):
            raise SceneError(f"{w} は辞書でなければいけません")
        ltype = li.get("type", "point")
        if ltype not in ("point", "sun", "ambient"):
            raise SceneError(f"{w}.type は point・sun・ambient のどれかでなければいけません（'{ltype}'）")
        light = {"type": ltype, "energy": _num(li.get("energy", 1.0), f"{w}.energy")}
        if ltype == "point":
            light["position"] = _vec3(_req(li, "position", w), f"{w}.position")
        lights.append(light)
    scene["lights"] = lights

    assets_raw = raw.get("assets", []) or []
    if not isinstance(assets_raw, list):
        raise SceneError("assets は一覧でなければいけません")
    if len(assets_raw) > 1:
        raise SceneError("assets は 0 個か 1 個でなければいけません")
    assets = []
    for i, araw in enumerate(assets_raw):
        w = f"assets[{i}]"
        if not isinstance(araw, dict):
            raise SceneError(f"{w} は辞書でなければいけません")
        glb_rel = araw.get("glb")
        if not isinstance(glb_rel, str) or not glb_rel:
            raise SceneError(f"{w}.glb は空でない文字でなければいけません")
        base = base_dir if base_dir is not None else os.getcwd()
        glb_abs = os.path.realpath(os.path.join(base, glb_rel))
        if not os.path.isfile(glb_abs):
            raise SceneError(f"{w}.glb '{glb_rel}' のファイルがありません（解決したパス: {glb_abs}）")
        assets.append({"glb": glb_abs})
    scene["assets"] = assets
    _check_geometry(scene)
    return scene


LUG_POINT_MARGIN_M = 0.02        # 点の列の x・y が天面の矩形の内側に寄せる余裕
LUG_POINT_MAX_ABOVE_TOP_M = 0.15  # 点の z が天面から最大でこれだけ上まで


def world_to_local(panel, wx, wy):
    """ワールド (x, y) を盤ローカル (lx, ly) にする（local_to_world の逆）。"""
    th = panel_yaw(panel)
    c, s = math.cos(th), math.sin(th)
    dx, dy = wx - panel["center"][0], wy - panel["center"][1]
    return (c * dx + s * dy, -s * dx + c * dy)


def _validate_lug_points(points, panel, where):
    """金具の点の列（ワールド [x, y, z] 4 個）を検査してそのまま返す。

    点は盤ローカルで前左・前右・後左・後右の象限に 1 個ずつ。x・y は天面の
    矩形の中（余裕 0.02 m）、z は height 以上 height + 0.15 以下。
    """
    if not isinstance(points, list) or len(points) != 4:
        raise SceneError(f"{where}.lugs の点の列はちょうど 4 個でなければいけません（'{points}'）")
    w_half, d_half, h = panel["width"] / 2, panel["depth"] / 2, panel["height"]
    corners = []
    validated = []
    for i, pt in enumerate(points):
        pw = f"{where}.lugs[{i}]"
        p3 = _vec3(pt, pw)
        lx, ly = world_to_local(panel, p3[0], p3[1])
        if abs(lx) > w_half - LUG_POINT_MARGIN_M + 1e-9 or abs(ly) > d_half - LUG_POINT_MARGIN_M + 1e-9:
            raise SceneError(
                f"{pw} ({p3}) が天面の矩形の外（余裕 {LUG_POINT_MARGIN_M} m を入れた範囲外）です")
        if p3[2] < h - 1e-9 or p3[2] > h + LUG_POINT_MAX_ABOVE_TOP_M + 1e-9:
            raise SceneError(
                f"{pw} の z ({p3[2]}) は height（{h}）以上 height + {LUG_POINT_MAX_ABOVE_TOP_M} 以下でなければいけません")
        if abs(lx) <= 1e-9 or abs(ly) <= 1e-9:
            raise SceneError(
                f"{pw} ({p3}) が象限の境（盤の中心を通る縦線・横線の上）にあります")
        corner = ("F" if ly < 0 else "B") + ("L" if lx < 0 else "R")
        corner = {"FL": "FL", "FR": "FR", "BL": "BL", "BR": "BR"}[corner]
        if corner in corners:
            raise SceneError(
                f"{where}.lugs の象限 {corner} に点が重なっています（前左・前右・後左・後右に 1 個ずつ必要です）")
        corners.append(corner)
        validated.append(p3)
    if set(corners) != set(LUG_CORNERS):
        raise SceneError(
            f"{where}.lugs の点の列は前左・前右・後左・後右の象限に 1 個ずつ必要です（付いた角: {corners}）")
    return validated


def _validate_covers(covers_raw, where):
    """盤の `covers`（排気口のカバーの天板の長方形の一覧）を検査して返す。

    各カバーは x・y・yaw・w・d・top（すべて数）。大きさ w・d は正でなければ
    いけない。欄が無ければ空の一覧（今までの記述はそのまま読める）。
    """
    if covers_raw is None:
        covers_raw = []
    if not isinstance(covers_raw, list):
        raise SceneError(f"{where}.covers は一覧でなければいけません")
    covers = []
    for i, craw in enumerate(covers_raw):
        cw = f"{where}.covers[{i}]"
        if not isinstance(craw, dict):
            raise SceneError(f"{cw} は辞書でなければいけません")
        cover = {k: _num(_req(craw, k, cw), f"{cw}.{k}")
                 for k in ("x", "y", "yaw", "w", "d", "top")}
        if cover["w"] <= 0 or cover["d"] <= 0:
            raise SceneError(f"{cw} の w・d は正の数でなければいけません")
        if cover["top"] < 0:
            raise SceneError(f"{cw}.top は負の数でなければいけません")
        covers.append(cover)
    return covers


def all_covers(scene):
    """シーンのすべての盤のカバーを 1 つの一覧にする（盤の id を `panel_id` に足す）。"""
    out = []
    for panel in scene["panels"]:
        for cover in panel.get("covers", []):
            out.append({**cover, "panel_id": panel["id"]})
    return out


def panel_yaw(panel):
    """ローカル座標の回転 θ。front_yaw を φ とすると θ = φ + π/2（モジュールの docstring）。"""
    return panel["front_yaw"] + math.pi / 2


def local_to_world(panel, lx, ly):
    """盤ローカルの (lx, ly) をワールド (x, y) にする。"""
    th = panel_yaw(panel)
    c, s = math.cos(th), math.sin(th)
    cx, cy = panel["center"]
    return (cx + c * lx - s * ly, cy + s * lx + c * ly)


def top_corners(panel):
    """天面の四隅（ワールド [x, y, z]）。順は FL・FR・BL・BR（gen_scene.py と同じ）。"""
    w, d, h = panel["width"], panel["depth"], panel["height"]
    local = {"FL": (-w / 2, -d / 2), "FR": (w / 2, -d / 2),
             "BL": (-w / 2, d / 2), "BR": (w / 2, d / 2)}
    out = {}
    for corner in LUG_CORNERS:
        x, y = local_to_world(panel, *local[corner])
        out[corner] = [x, y, h]
    return out


def lug_positions(panel):
    """吊り金具の位置（ワールド [x, y, z] の base と ring_center）。lugs=none なら空。

    lugs が点の列のときは、象限から今の角の名前（FL・FR・BL・BR）を付け、
    base は座の中心の x・y と盤の高さ、ring_center は与えた点そのまま。
    """
    if panel["lugs"] == "none":
        return {}
    if isinstance(panel["lugs"], list):
        out = {}
        for p3 in panel["lugs"]:
            lx, ly = world_to_local(panel, p3[0], p3[1])
            corner = ("FL" if lx < 0 and ly < 0 else "FR" if lx > 0 and ly < 0
                      else "BL" if lx < 0 else "BR")
            out[corner] = {"base": [p3[0], p3[1], panel["height"]],
                           "ring_center": list(p3)}
        return out
    w, d, h = panel["width"], panel["depth"], panel["height"]
    inset = LUG_INSET_M
    local = {"FL": (-w / 2 + inset, -d / 2 + inset), "FR": (w / 2 - inset, -d / 2 + inset),
             "BL": (-w / 2 + inset, d / 2 - inset), "BR": (w / 2 - inset, d / 2 - inset)}
    out = {}
    for corner in LUG_CORNERS:
        x, y = local_to_world(panel, *local[corner])
        out[corner] = {"base": [x, y, h],
                       "ring_center": [x, y, h + EB_RING_Z_M]}
    return out


def panel_corners_xy(panel):
    w, d = panel["width"], panel["depth"]
    return [local_to_world(panel, lx, ly)
            for lx, ly in ((-w / 2, -d / 2), (w / 2, -d / 2), (w / 2, d / 2), (-w / 2, d / 2))]


def obstacle_corners_xy(ob):
    cx, cy = ob["center"]
    sx, sy = ob["size"][0], ob["size"][1]
    c, s = math.cos(ob["yaw"]), math.sin(ob["yaw"])
    return [(cx + c * lx - s * ly, cy + s * lx + c * ly)
            for lx, ly in ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2))]


def _inside_room(pt, room, what):
    # 壁の線分（room.walls）があるときは床の範囲で判定する。無いときは壁が
    # 部屋の境界を中心に厚さ wall_t で置かれるので、内側の面は wall_t/2 入った所。
    inset = 0.0 if room.get("walls") else room.get("wall_t", 0.0) / 2
    x, y = pt
    if (x < inset - EPS or x > room["size_x"] - inset + EPS
            or y < inset - EPS or y > room["size_y"] - inset + EPS):
        raise SceneError(f"{what} が壁の外に出ています（x={x:.3f}, y={y:.3f}）")


def _rects_overlap(a, b):
    """2 つの回転矩形（四隅の列）が重なるか。分離軸定理で確かめる。"""
    axes = []
    for rect in (a, b):
        for i in (0, 1):
            x1, y1 = rect[i]
            x2, y2 = rect[(i + 1) % 4]
            ex, ey = x2 - x1, y2 - y1
            axes.append((-ey, ex))
    for ax, ay in axes:
        norm = math.hypot(ax, ay)
        if norm < EPS:
            continue
        ax, ay = ax / norm, ay / norm
        pa = [ax * x + ay * y for x, y in a]
        pb = [ax * x + ay * y for x, y in b]
        if max(pa) <= min(pb) + EPS or max(pb) <= min(pa) + EPS:
            return False  # テーブルが接するだけは重なりとはしない（連盤は面で接する）
    return True


def _check_geometry(scene):
    room = scene["room"]
    for panel in scene["panels"]:
        corners = panel_corners_xy(panel)
        for pt in corners:
            _inside_room(pt, room, f"盤 {panel['id']}")
        if panel["height"] > room["ceiling_h"] + EPS:
            raise SceneError(f"盤 {panel['id']} の高さが天井（{room['ceiling_h']} m）を超えています")
    for ob in scene["obstacles"]:
        for pt in obstacle_corners_xy(ob):
            _inside_room(pt, room, f"障害物 '{ob['label']}'")
    if scene.get("robot") is not None:
        rx, ry = scene["robot"]["pose"][0], scene["robot"]["pose"][1]
        _inside_room((rx, ry), room, "機体")
    panels = scene["panels"]
    for i in range(len(panels)):
        for j in range(i + 1, len(panels)):
            a, b = panels[i], panels[j]
            if _rects_overlap(panel_corners_xy(a), panel_corners_xy(b)):
                raise SceneError(f"盤 {a['id']} と盤 {b['id']} が重なっています")
    for panel in panels:
        pc = panel_corners_xy(panel)
        for ob in scene["obstacles"]:
            if min(panel["height"], ob["size"][2]) <= EPS:
                continue
            if _rects_overlap(pc, obstacle_corners_xy(ob)):
                raise SceneError(f"盤 {panel['id']} と障害物 '{ob['label']}' が重なっています")
