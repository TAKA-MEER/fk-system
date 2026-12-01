# -*- coding: utf-8 -*-
"""シーンの記述から描画用の形（scene.glb）を Blender バッチで作る。

使い方: blender -b -P build_scene.py -- --scene <記述.yaml> --out <出力先>
  [--lug-rgb R,G,B] [--lug-rough 値] [--lug-metallic 値] [--blend scene.blend]
scene.glb と、書き出し前に吐いたオブジェクトごとの外接箱
(blender_objects.json) を出力先に書く。外接箱と scene.json の比べは
生成器側（fk_sim.scene.answers.compare_blender_objects）がする。

Blender の Python には yaml が無い（Blender 4.2 で確認）ので、yaml が
読めないときは生成器が先に書いた scene.json を使う（同じ記述から作ったもの）。
作るもの: 床・壁・天井・盤（ベース・本体・天板・名札・吊り金具）・障害物・機体。
色は基本色だけ（FK-E1 で手続き的な材質が落ちたため）。

盤の寸法・向きの決まりは fk_sim.scene.model と同じ：ローカル +Y が背面、
正面はローカル -Y 側。front_yaw を φ とするとローカルの回転は θ = φ + π/2。
"""

import bpy
import json
import math
import os
import sys

EB_RING_OD, EB_RING_ID = 0.0723, 0.0395
EB_SEAT_D, EB_SEAT_H = 0.0349, 0.015
EB_RING_Z = (0.0164 + 0.0395 / 2 + 0.073 - 0.0723 / 2) / 2  # fk_sim.scene.model と同じ式
HB, ROOF_T = 0.10, 0.025
LUG_INSET = 0.07
# 色（線形の基本色）。実物の盤（明るいアイボリー）と吊り金具（亜鉛めっきの銀灰色）の
# 写真に、描画サービスの光源の既定で合わせた（2026-11-26）。world.py の盤の色も同じ値。
PANEL_RGB = (0.88, 0.86, 0.78)
LUG_RGB = (0.72, 0.72, 0.66)
CORNERS = ("FL", "FR", "BL", "BR")


def parse_args():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    import argparse
    p = argparse.ArgumentParser()
    p.add_argument("--scene", required=True)
    p.add_argument("--out", required=True)
    # 吊り金具（lug）の見た目だけを変える上書き（WP-SIM-11 の切り分け A 用）。既定は LUG_RGB。
    p.add_argument("--lug-rgb", default="0.72,0.72,0.66", help="金具の基本色 R,G,B")
    p.add_argument("--lug-rough", type=float, default=0.4, help="金具の粗さ")
    p.add_argument("--lug-metallic", type=float, default=0.0, help="金具のメタリック")
    # Cycles で描くための .blend 保存先（無ければ保存しない）。
    p.add_argument("--blend", default=None, help="保存する .blend のパス（任意）")
    return p.parse_args(argv)


def _robot_from_answer(out_dir):
    with open(os.path.join(out_dir, "scene.json"), encoding="utf-8") as f:
        return json.load(f)["robot"]


def load_description(scene_path, out_dir):
    """yaml があれば YAML、無ければ生成器の scene.json から描く用の情報を作る。"""
    try:
        import yaml
        with open(scene_path, encoding="utf-8") as f:
            raw = yaml.safe_load(f)
        return {
            "name": raw["name"], "room": raw["room"],
            "panels": [{"id": p.get("id", f"P{i + 1:03d}"), "center": p["center"],
                        "front_yaw": p["front_yaw"], "width": p["width"], "depth": p["depth"],
                        "height": p.get("height", 2.35), "label": p.get("label", ""),
                        "lugs": p.get("lugs", "four")} for i, p in enumerate(raw["panels"])],
            "obstacles": raw.get("obstacles", []),
            "robot": raw.get("robot") or _robot_from_answer(out_dir),
        }
    except ImportError:
        with open(os.path.join(out_dir, "scene.json"), encoding="utf-8") as f:
            ans = json.load(f)
        print("[build_scene] yaml が無いので scene.json から描きます:", scene_path)
        return {
            "name": ans["name"], "room": ans["room"],
            "panels": [{"id": p["id"], "center": p["center"], "front_yaw": p["front_yaw"],
                        "width": p["width"], "depth": p["depth"], "height": p["height"],
                        "label": p.get("label", ""),
                        "lugs": ([lug["ring_center"] for lug in p["lugs"].values()]
                                 if p.get("lugs") else "none")}
                       for p in ans["panels"]],
            "obstacles": ans["obstacles"], "robot": ans["robot"],
        }


def panel_yaw(panel):
    return panel["front_yaw"] + math.pi / 2


def local_to_world(panel, lx, ly):
    th = panel_yaw(panel)
    c, s = math.cos(th), math.sin(th)
    cx, cy = panel["center"]
    return (cx + c * lx - s * ly, cy + s * lx + c * ly)


def clear_scene():
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete()


def make_material(name, rgb, rough=0.6, metallic=0.0):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes["Principled BSDF"]
    bsdf.inputs["Base Color"].default_value = (rgb[0], rgb[1], rgb[2], 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = rough
    return mat


def add_box(name, size, loc, rot_z, mat):
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=loc, rotation=(0, 0, rot_z))
    obj = bpy.context.active_object
    obj.name = name
    obj.dimensions = size
    if mat is not None:
        obj.data.materials.append(mat)
    return obj


def add_eyebolt(name, loc, rot_z, mat):
    """簡易のアイボルト（座＋リング）。原点が座面の中心。"""
    R = (EB_RING_OD + EB_RING_ID) / 4
    a = (EB_RING_OD - EB_RING_ID) / 4
    bpy.ops.mesh.primitive_torus_add(major_radius=R, minor_radius=a,
                                     major_segments=48, minor_segments=12,
                                     location=(0, 0, EB_RING_Z), rotation=(math.pi / 2, 0, 0))
    ring = bpy.context.active_object
    bpy.ops.mesh.primitive_cylinder_add(radius=EB_SEAT_D / 2, depth=EB_SEAT_H,
                                        vertices=24, location=(0, 0, EB_SEAT_H / 2))
    seat = bpy.context.active_object
    bpy.ops.object.select_all(action="DESELECT")
    ring.select_set(True)
    seat.select_set(True)
    bpy.context.view_layer.objects.active = ring
    # 結合前に各オブジェクトの変形をメッシュへ焼き込む（結合で位置がずれるのを防ぐ）
    for obj in (ring, seat):
        bpy.context.view_layer.objects.active = obj
        bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    bpy.context.view_layer.objects.active = ring
    bpy.ops.object.join()
    obj = bpy.context.active_object
    obj.name = name
    obj.location = loc
    obj.rotation_euler = (0, 0, rot_z)
    obj.data.materials.append(mat)
    return obj


def bounding_boxes():
    bpy.context.view_layer.update()
    out = {}
    for obj in bpy.data.objects:
        if obj.type != "MESH":
            continue
        corners = [obj.matrix_world @ __import__("mathutils").Vector(c)
                   for c in obj.bound_box]
        out[obj.name] = {
            "min": [min(c[i] for c in corners) for i in range(3)],
            "max": [max(c[i] for c in corners) for i in range(3)],
            # 金具（アイボルト）はリング面の水平方向（局所 x）が盤の中心を向く決まりで、
            # ss が盤の広がる側をこの向きで決める。配置の回転を書き出す（確かめ用）。
            "rotation_euler": [float(v) for v in obj.rotation_euler],
        }
    return out


def build(desc, lug_rgb=LUG_RGB, lug_rough=0.4, lug_metallic=0.0):
    room = desc["room"]
    lx, ly = float(room["size_x"]), float(room["size_y"])
    wall_h = float(room.get("wall_h", room["ceiling_h"]))
    wall_t = float(room.get("wall_t", 0.15))
    ceiling = float(room["ceiling_h"])
    floor_mat = make_material("floor", room.get("floor_color", [0.55, 0.55, 0.55]))
    wall_mat = make_material("wall", room.get("wall_color", [0.8, 0.8, 0.78]))
    panel_mat = make_material("panel", list(PANEL_RGB))
    lug_mat = make_material("lug", list(lug_rgb), rough=lug_rough, metallic=lug_metallic)
    obstacle_mat = make_material("obstacle", [0.4, 0.5, 0.6])
    plate_mat = make_material("plate", [0.9, 0.9, 0.88])
    robot_mat = make_material("robot", [0.3, 0.35, 0.4])

    add_box("floor", [lx, ly, 0.1], [lx / 2, ly / 2, -0.05], 0.0, floor_mat)
    add_box("wall_south", [lx, wall_t, wall_h], [lx / 2, 0.0, wall_h / 2], 0.0, wall_mat)
    add_box("wall_north", [lx, wall_t, wall_h], [lx / 2, ly, wall_h / 2], 0.0, wall_mat)
    add_box("wall_west", [wall_t, ly, wall_h], [0.0, ly / 2, wall_h / 2], 0.0, wall_mat)
    add_box("wall_east", [wall_t, ly, wall_h], [lx, ly / 2, wall_h / 2], 0.0, wall_mat)
    add_box("ceiling", [lx, ly, 0.1], [lx / 2, ly / 2, ceiling + 0.05], 0.0, wall_mat)

    for panel in desc["panels"]:
        pid = panel["id"]
        w, d, h = panel["width"], panel["depth"], panel["height"]
        cx, cy = panel["center"]
        th = panel_yaw(panel)
        w_in = w - 0.002
        body_h = h - HB - ROOF_T
        add_box(f"panel_{pid}_body", [w_in, d, body_h], [cx, cy, HB + body_h / 2], th, panel_mat)
        add_box(f"panel_{pid}_roof", [w_in, d + 0.012, ROOF_T], [cx, cy, h - ROOF_T / 2], th, panel_mat)
        # 名札は 1 mm の薄板（厚いと上面が上からの光で破線のように光り、金具と見誤られる）
        add_box(f"panel_{pid}_plate", [min(0.34, w_in - 0.1), 0.001, 0.075],
                list(local_to_world(panel, 0, -d / 2 - 0.0005)) + [h - 0.2], th, plate_mat)
        label = panel.get("label", "")
        if label:
            try:
                wx, wy = local_to_world(panel, 0, -d / 2 - 0.006)
                bpy.ops.object.text_add(location=[wx, wy, h - 0.2], rotation=(math.pi / 2, 0, th))
                text = bpy.context.active_object
                text.name = f"panel_{pid}_label"
                text.data.body = label
                text.data.size = 0.05
                text.data.align_x = "CENTER"
                text.data.align_y = "CENTER"
                text.data.materials.append(plate_mat)
                bpy.ops.object.convert(target="MESH")
            except Exception as e:  # 文字体が無い等は名札だけでもよい（描画用の形）
                print(f"[build_scene] 名札の文字を作れませんでした（{e}）。名札だけにします")
        if panel.get("lugs", "four") == "four":
            local = {"FL": (-w / 2 + LUG_INSET, -d / 2 + LUG_INSET),
                     "FR": (w / 2 - LUG_INSET, -d / 2 + LUG_INSET),
                     "BL": (-w / 2 + LUG_INSET, d / 2 - LUG_INSET),
                     "BR": (w / 2 - LUG_INSET, d / 2 - LUG_INSET)}
            for corner in CORNERS:
                x, y = local_to_world(panel, *local[corner])
                # リング面の水平方向（リングの局所 x）は盤の中心を向く（ss がこの向きで
                # 盤の広がる側を決める）。出典: 試作 gen_scene.py 675 行目（9265d2d）。
                ring_yaw = math.atan2(cy - y, cx - x)
                add_eyebolt(f"lug_{pid}_{corner}", [x, y, h], ring_yaw, lug_mat)
        elif isinstance(panel.get("lugs"), (list, tuple)):
            # 金具の点の列（ワールド [x, y, z]。z はリングの中心の高さ）。
            for p3 in panel["lugs"]:
                px, py, pz = float(p3[0]), float(p3[1]), float(p3[2])
                th = panel_yaw(panel)
                dx, dy = px - cx, py - cy
                lx, ly = math.cos(th) * dx + math.sin(th) * dy, -math.sin(th) * dx + math.cos(th) * dy
                corner = ("FL" if lx < 0 and ly < 0 else "FR" if lx > 0 and ly < 0
                          else "BL" if lx < 0 else "BR")
                ring_yaw = math.atan2(cy - py, cx - px)
                # 座は天面（高さ h）に置く（scene.json の base は [座の x・y, h]）。
                add_eyebolt(f"lug_{pid}_{corner}", [px, py, h], ring_yaw, lug_mat)

    for i, ob in enumerate(desc["obstacles"]):
        cx, cy = ob["center"]
        add_box(f"obstacle_{i}", list(ob["size"]), [cx, cy, ob["size"][2] / 2],
                ob.get("yaw", 0.0), obstacle_mat)

    rx, ry, ryaw = desc["robot"]["pose"]
    add_box("robot", [0.55, 0.55, 0.4], [rx, ry, 0.2], ryaw, robot_mat)


def main():
    args = parse_args()
    out = os.path.abspath(args.out)
    os.makedirs(out, exist_ok=True)
    desc = load_description(args.scene, out)
    lug_rgb = tuple(float(v) for v in args.lug_rgb.split(","))
    if len(lug_rgb) != 3:
        raise SystemExit("--lug-rgb は R,G,B の 3 つ")
    clear_scene()
    build(desc, lug_rgb=lug_rgb, lug_rough=args.lug_rough, lug_metallic=args.lug_metallic)
    boxes = bounding_boxes()
    with open(os.path.join(out, "blender_objects.json"), "w", encoding="utf-8") as f:
        json.dump(boxes, f, ensure_ascii=False, indent=1)
    bpy.ops.object.select_all(action="DESELECT")
    for obj in bpy.data.objects:
        if obj.type == "MESH":
            obj.select_set(True)
    bpy.ops.export_scene.gltf(
        filepath=os.path.join(out, "scene.glb"),
        export_format="GLB", use_selection=True, export_yup=False, export_apply=True)
    print(f"[build_scene] {out} オブジェクト {len(boxes)} 個")
    if args.blend:
        bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(args.blend))
        print(f"[build_scene] .blend を保存しました: {os.path.abspath(args.blend)}")


if __name__ == "__main__":
    main()
