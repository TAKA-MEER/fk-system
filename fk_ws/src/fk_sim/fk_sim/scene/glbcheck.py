"""assets の `.glb` と記述の照合（標準ライブラリだけ。trimesh・numpy は使わない）。

GLB（glTF 2.0 のバイナリ形）のヘッダ・JSON・BIN を読み、ノードの階層
（`matrix` と `translation`・`rotation`・`scale`）を掛けて、メッシュの各
プリミティブの `POSITION`（float32）をワールド座標へ移す。座標は Z が上
（Blender で `export_yup=False` で書き出したもの。`blender/build_scene.py` と同じ）。

照合（`check_glb`）。盤ごとに:
  - 天面の矩形の中の点（中心と、中心から幅・奥行きの ±1/4 ずらした 4 点の
    計 5 点）について、3 頂点すべて高さ `height ± 0.01` にあり、xy でその点を
    覆う三角形が 1 つ以上あること（天面そのものを確かめる。金具の座など
    天面以外の頂点だけでは通さない）
  - 吊り金具ごとに、`ring_center` から 0.05 m 以内に頂点があること

どちらかが合わなければ、盤の id と内容で分かる言葉を付けて `SceneError`。
圧縮（Draco など）・外部バッファは対象外で、来たら分かる言葉で止める。
"""

import json
import math
import struct

from . import model

TOP_TOL_M = 0.01      # 天面の高さの許し
LUG_TOL_M = 0.05      # 金具の点（ring_center）からの距離の許し
_GRID_CELL_M = 0.5    # 頂点・三角形を盤へ振り分ける格子の幅（速さ用）

# 行優先の 4x4 行列（内部表現）。glTF の `matrix` は列優先なので読み替えで変換する。
_IDENTITY = ((1.0, 0.0, 0.0, 0.0), (0.0, 1.0, 0.0, 0.0),
             (0.0, 0.0, 1.0, 0.0), (0.0, 0.0, 0.0, 1.0))


def _mat_mul(a, b):
    """行列の積 a * b（b を先に、a を後に掛ける）。"""
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4))
                 for i in range(4))


def _node_matrix(node, where):
    """ノードのローカル変換（`matrix` があればそれ、無ければ TRS から作る）。"""
    if "matrix" in node:
        m = node["matrix"]
        if not (isinstance(m, list) and len(m) == 16
                and all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in m)):
            raise model.SceneError(f"{where} の matrix は数 16 個でなければいけません（'{m}'）")
        m = [float(v) for v in m]
        # 列優先 -> 行優先
        return tuple(tuple(m[j * 4 + i] for j in range(4)) for i in range(4))
    t = node.get("translation", [0.0, 0.0, 0.0])
    r = node.get("rotation", [0.0, 0.0, 0.0, 1.0])
    s = node.get("scale", [1.0, 1.0, 1.0])
    for name, value, n in (("translation", t, 3), ("rotation", r, 4), ("scale", s, 3)):
        if not (isinstance(value, (list, tuple)) and len(value) == n
                and all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in value)):
            raise model.SceneError(f"{where} の {name} は数 {n} 個でなければいけません（'{value}'）")
    x, y, z, w = (float(v) for v in r)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-12:
        raise model.SceneError(f"{where} の rotation の長さが 0 です")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    rot = ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
           (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
           (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))
    sx, sy, sz = (float(v) for v in s)
    tx, ty, tz = (float(v) for v in t)
    return ((rot[0][0] * sx, rot[0][1] * sy, rot[0][2] * sz, tx),
            (rot[1][0] * sx, rot[1][1] * sy, rot[1][2] * sz, ty),
            (rot[2][0] * sx, rot[2][1] * sy, rot[2][2] * sz, tz),
            (0.0, 0.0, 0.0, 1.0))


def _read_glb(glb_path):
    """GLB を読んで (gltf の辞書, BIN の bytes) を返す。圧縮等はここで止める。"""
    try:
        with open(glb_path, "rb") as f:
            data = f.read()
    except OSError as e:
        raise model.SceneError(f".glb '{glb_path}' を読めません: {e}") from e
    if len(data) < 12 or data[:4] != b"glTF":
        raise model.SceneError(f".glb '{glb_path}' は glTF ではありません")
    version, _total = struct.unpack_from("<II", data, 4)
    if version != 2:
        raise model.SceneError(f".glb '{glb_path}' のバージョンは {version} で、対象は 2 です")
    json_bytes = bin_bytes = None
    pos = 12
    while pos + 8 <= len(data):
        chunk_len, chunk_type = struct.unpack_from("<I4s", data, pos)
        chunk = data[pos + 8:pos + 8 + chunk_len]
        if len(chunk) != chunk_len:
            raise model.SceneError(f".glb '{glb_path}' のチャンクが途中で切れています")
        if chunk_type == b"JSON":
            json_bytes = chunk
        elif chunk_type == b"BIN\x00":
            bin_bytes = chunk
        pos += 8 + chunk_len
    if json_bytes is None:
        raise model.SceneError(f".glb '{glb_path}' に JSON チャンクがありません")
    try:
        gltf = json.loads(json_bytes.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as e:
        raise model.SceneError(f".glb '{glb_path}' の JSON を読めません: {e}") from e
    for key in ("extensionsUsed", "extensionsRequired"):
        exts = gltf.get(key) or []
        if "KHR_draco_mesh_compression" in exts:
            raise model.SceneError(
                f".glb '{glb_path}' は Draco 圧縮（{key}）を使っていますが、対象外です")
    for mi, mesh in enumerate(gltf.get("meshes") or []):
        for pi, prim in enumerate(mesh.get("primitives") or []):
            if "KHR_draco_mesh_compression" in (prim.get("extensions") or {}):
                raise model.SceneError(
                    f".glb '{glb_path}' の mesh {mi} の primitive {pi} は Draco 圧縮で、対象外です")
    buffers = gltf.get("buffers") or []
    if not buffers:
        raise model.SceneError(f".glb '{glb_path}' にバッファがありません")
    if "uri" in buffers[0]:
        raise model.SceneError(
            f".glb '{glb_path}' は外部バッファを使っていますが、対象外です（1 つの .glb だけ）")
    if bin_bytes is None:
        raise model.SceneError(f".glb '{glb_path}' に BIN チャンクがありません")
    return gltf, bin_bytes


def _accessor(gltf, accessor_index, where):
    accessors = gltf.get("accessors") or []
    if not (0 <= accessor_index < len(accessors)):
        raise model.SceneError(f"{where} の accessor {accessor_index} がありません")
    return accessors[accessor_index]


def _accessor_offset(gltf, accessor, bin_bytes, where, elem_bytes):
    """accessor の (BIN の開始位置, 元素数) を返す。範囲外は止める。"""
    views = gltf.get("bufferViews") or []
    view_index = accessor.get("bufferView")
    if view_index is None or not (0 <= view_index < len(views)):
        raise model.SceneError(f"{where} には bufferView がありません（対象外）")
    view = views[view_index]
    count = accessor.get("count")
    if not isinstance(count, int) or count < 0:
        raise model.SceneError(f"{where} の count が数ではありません")
    offset = view.get("byteOffset", 0) + accessor.get("byteOffset", 0)
    byte_length = count * elem_bytes
    if offset + byte_length > len(bin_bytes):
        raise model.SceneError(f"{where} が BIN の範囲を超えています")
    return offset, count


def _positions_accessor(gltf, bin_bytes, accessor_index, where):
    """POSITION の accessor から float の並び（x, y, z の繰り返し）を返す。"""
    accessor = _accessor(gltf, accessor_index, where)
    if accessor.get("componentType") != 5126 or accessor.get("type") != "VEC3":
        raise model.SceneError(
            f"{where} の POSITION は float32 の VEC3 でなければいけません"
            f"（componentType={accessor.get('componentType')}, type={accessor.get('type')}）")
    offset, count = _accessor_offset(gltf, accessor, bin_bytes, where, 12)
    return struct.unpack_from(f"<{count * 3}f", bin_bytes, offset)


def _indices_accessor(gltf, bin_bytes, accessor_index, where):
    """indices の accessor から整数の並びを返す（uint8/16/32 対応）。"""
    accessor = _accessor(gltf, accessor_index, where)
    if accessor.get("type") != "SCALAR":
        raise model.SceneError(
            f"{where} の indices は SCALAR でなければいけません（type={accessor.get('type')}）")
    formats = {5121: ("B", 1), 5123: ("H", 2), 5125: ("I", 4)}
    if accessor.get("componentType") not in formats:
        raise model.SceneError(
            f"{where} の indices は uint8/16/32 でなければいけません"
            f"（componentType={accessor.get('componentType')}）")
    fmt, elem = formats[accessor["componentType"]]
    offset, count = _accessor_offset(gltf, accessor, bin_bytes, where, elem)
    return struct.unpack_from(f"<{count}{fmt}", bin_bytes, offset)


def _world_geometry(gltf, bin_bytes, glb_path):
    """ノードの階層を掛けて、(頂点の並び, 三角形の並び) をワールド座標で返す。

    三角形は頂点座標の 3 つ組。読み方はプリミティブごとに: `indices` があれば
    その順で 3 つずつ、無ければ頂点の並び順で 3 つずつ。`mode` が TRIANGLES
    （4 または省略）以外は止める。
    """
    scenes = gltf.get("scenes") or []
    nodes = gltf.get("nodes") or []
    meshes = gltf.get("meshes") or []
    if not scenes or not isinstance(nodes, list) or not nodes:
        raise model.SceneError(f".glb '{glb_path}' にはシーン（ルートのノード）がありません")
    roots = scenes[0].get("nodes") or []
    vertices = []
    triangles = []
    stack = [(i, _IDENTITY) for i in roots]
    while stack:
        index, parent = stack.pop()
        if not (0 <= index < len(nodes)):
            raise model.SceneError(f".glb '{glb_path}' の node {index} がありません")
        node = nodes[index]
        world = _mat_mul(parent, _node_matrix(node, f".glb '{glb_path}' の node {index}"))
        mesh_index = node.get("mesh")
        if mesh_index is not None:
            if not (0 <= mesh_index < len(meshes)):
                raise model.SceneError(f".glb '{glb_path}' の node {index} の mesh {mesh_index} がありません")
            for prim in meshes[mesh_index].get("primitives") or []:
                where = f".glb '{glb_path}' の node {index}"
                mode = prim.get("mode", 4)
                if mode != 4:
                    raise model.SceneError(
                        f"{where} の mode は TRIANGLES（4）でなければいけません（mode={mode}）")
                attrs = prim.get("attributes") or {}
                if "POSITION" not in attrs:
                    raise model.SceneError(f"{where} のプリミティブに POSITION がありません")
                xyz = _positions_accessor(gltf, bin_bytes, attrs["POSITION"], where)
                (a, b, c, tx), (d, e, f_, ty), (g, h, i_, tz) = world[0], world[1], world[2]
                base = len(vertices)
                for k in range(0, len(xyz), 3):
                    x, y, z = xyz[k], xyz[k + 1], xyz[k + 2]
                    vertices.append((a * x + b * y + c * z + tx,
                                     d * x + e * y + f_ * z + ty,
                                     g * x + h * y + i_ * z + tz))
                nverts = len(vertices) - base
                if "indices" in prim:
                    order = _indices_accessor(gltf, bin_bytes, prim["indices"], where)
                    if len(order) % 3 != 0:
                        raise model.SceneError(
                            f"{where} の indices の数は 3 の倍数でなければいけません（{len(order)}）")
                    for k in range(0, len(order), 3):
                        tri = []
                        for vi in order[k:k + 3]:
                            if not (0 <= vi < nverts):
                                raise model.SceneError(
                                    f"{where} の indices に頂点の範囲外（{vi}）があります")
                            tri.append(vertices[base + vi])
                        triangles.append(tuple(tri))
                else:
                    if nverts % 3 != 0:
                        raise model.SceneError(
                            f"{where} の頂点の数は 3 の倍数でなければいけません（{nverts}）")
                    for k in range(0, nverts, 3):
                        triangles.append((vertices[base + k], vertices[base + k + 1],
                                          vertices[base + k + 2]))
        for child in node.get("children") or []:
            stack.append((child, world))
    return vertices, triangles


def _covers_xy(tri, x, y):
    """点 (x, y) が三角形（xy）の内側にあるか（辺の上も含む）。"""
    (x0, y0, _), (x1, y1, _), (x2, y2, _) = tri
    den = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
    if abs(den) < 1e-12:
        return False  # 退化した三角形は xy の面積が無い
    a = ((y1 - y2) * (x - x2) + (x2 - x1) * (y - y2)) / den
    b = ((y2 - y0) * (x - x2) + (x0 - x2) * (y - y2)) / den
    c = 1.0 - a - b
    return a >= -1e-9 and b >= -1e-9 and c >= -1e-9


def check_glb(scene, glb_path):
    """assets の `.glb` と記述が合うか確かめる。食い違えば SceneError。

    `scene` は検査済みの dict（`model.load_scene` の戻り値）。盤ごとに:
      - 天面の点（中心と中心から幅・奥行きの ±1/4 の計 5 点）を、それぞれ
        3 頂点すべて高さ `height ± 0.01` にあり xy で覆う三角形が 1 つ以上あること
      - 金具ごとに `ring_center` から 0.05 m 以内に頂点があること
    どちらのどちらが合わないか、盤の id と内容で出す。
    """
    gltf, bin_bytes = _read_glb(glb_path)
    vertices, triangles = _world_geometry(gltf, bin_bytes, glb_path)

    panels = scene["panels"]
    # 頂点・三角形を盤ごとの範囲に先に振り分けるための格子（速さ）。
    grid = {}
    panel_boxes = []
    sample_points = []
    for idx, panel in enumerate(panels):
        w, d, h = panel["width"], panel["depth"], panel["height"]
        corners = [model.local_to_world(panel, lx, ly)
                   for lx, ly in ((-w / 2, -d / 2), (w / 2, -d / 2),
                                  (w / 2, d / 2), (-w / 2, d / 2))]
        xs = [c[0] for c in corners]
        ys = [c[1] for c in corners]
        rings = [lug["ring_center"] for lug in model.lug_positions(panel).values()]
        zmax = max([h + TOP_TOL_M] + [r[2] + LUG_TOL_M for r in rings])
        box = (min(xs) - LUG_TOL_M, min(ys) - LUG_TOL_M, h - TOP_TOL_M - LUG_TOL_M,
               max(xs) + LUG_TOL_M, max(ys) + LUG_TOL_M, zmax)
        panel_boxes.append(box)
        sample_points.append([model.local_to_world(panel, lx, ly) for lx, ly in
                              ((0.0, 0.0), (w / 4, 0.0), (-w / 4, 0.0),
                               (0.0, d / 4), (0.0, -d / 4))])
        ix0, ix1 = int(math.floor(box[0] / _GRID_CELL_M)), int(math.floor(box[3] / _GRID_CELL_M))
        iy0, iy1 = int(math.floor(box[1] / _GRID_CELL_M)), int(math.floor(box[4] / _GRID_CELL_M))
        for ix in range(ix0, ix1 + 1):
            for iy in range(iy0, iy1 + 1):
                grid.setdefault((ix, iy), []).append(idx)

    lug_positions_list = [model.lug_positions(p) for p in panels]
    lugs_left = [set(lp) for lp in lug_positions_list]
    nearest_z = [None] * len(panels)  # 近くで見つかった最も近い高さ（失敗の診断用）
    lug_tol2 = LUG_TOL_M * LUG_TOL_M
    for x, y, z in vertices:
        candidates = grid.get((int(math.floor(x / _GRID_CELL_M)),
                               int(math.floor(y / _GRID_CELL_M))))
        if not candidates:
            continue
        for idx in candidates:
            panel = panels[idx]
            x0, y0, z0, x1, y1, z1 = panel_boxes[idx]
            if x < x0 or x > x1 or y < y0 or y > y1 or z < z0 or z > z1:
                continue
            h = panel["height"]
            dz = abs(z - h)
            if nearest_z[idx] is None or dz < nearest_z[idx][0]:
                nearest_z[idx] = (dz, z)
            if lugs_left[idx]:
                for corner in list(lugs_left[idx]):
                    rc = lug_positions_list[idx][corner]["ring_center"]
                    if (x - rc[0]) ** 2 + (y - rc[1]) ** 2 + (z - rc[2]) ** 2 <= lug_tol2:
                        lugs_left[idx].discard(corner)

    # 天面の覆い: 三角形を盤ごとの範囲へ振り分ける（外接箱と格子）。
    tri_grid = {}
    tri_boxes = []
    for ti, tri in enumerate(triangles):
        txs = [p[0] for p in tri]
        tys = [p[1] for p in tri]
        tri_boxes.append((min(txs), min(tys), max(txs), max(tys)))
        ix0, ix1 = int(math.floor(min(txs) / _GRID_CELL_M)), int(math.floor(max(txs) / _GRID_CELL_M))
        iy0, iy1 = int(math.floor(min(tys) / _GRID_CELL_M)), int(math.floor(max(tys) / _GRID_CELL_M))
        for ix in range(ix0, ix1 + 1):
            for iy in range(iy0, iy1 + 1):
                tri_grid.setdefault((ix, iy), []).append(ti)
    covered = [set() for _ in panels]
    for idx, panel in enumerate(panels):
        x0, y0, _, x1, y1, _ = panel_boxes[idx]
        h = panel["height"]
        ix0, ix1 = int(math.floor(x0 / _GRID_CELL_M)), int(math.floor(x1 / _GRID_CELL_M))
        iy0, iy1 = int(math.floor(y0 / _GRID_CELL_M)), int(math.floor(y1 / _GRID_CELL_M))
        seen = set()
        for ix in range(ix0, ix1 + 1):
            for iy in range(iy0, iy1 + 1):
                for ti in tri_grid.get((ix, iy), ()):
                    if ti in seen:
                        continue
                    seen.add(ti)
                    tri = triangles[ti]
                    if any(abs(p[2] - h) > TOP_TOL_M for p in tri):
                        continue
                    bx0, by0, bx1, by1 = tri_boxes[ti]
                    if bx1 < x0 or bx0 > x1 or by1 < y0 or by0 > y1:
                        continue
                    for si, (sx, sy) in enumerate(sample_points[idx]):
                        if si not in covered[idx] and _covers_xy(tri, sx, sy):
                            covered[idx].add(si)

    problems = []
    for idx, panel in enumerate(panels):
        h = panel["height"]
        for si, (sx, sy) in enumerate(sample_points[idx]):
            if si not in covered[idx]:
                if nearest_z[idx] is not None:
                    hint = f"近くで最も近い高さは {nearest_z[idx][1]:.3f} m です"
                else:
                    hint = "近くの頂点もありません"
                problems.append(
                    f"盤 {panel['id']}: 天面の点 [{sx:.3f}, {sy:.3f}] を覆う高さ {h}±{TOP_TOL_M} の"
                    f"三角形がありません（{hint}）")
        for corner in sorted(lugs_left[idx]):
            rc = lug_positions_list[idx][corner]["ring_center"]
            problems.append(
                f"盤 {panel['id']}: 金具 {corner}（ring_center [{rc[0]:.3f}, {rc[1]:.3f}, {rc[2]:.3f}]）の"
                f"{LUG_TOL_M} m 以内に頂点がありません")
    if problems:
        raise model.SceneError(
            f"assets の .glb '{glb_path}' と記述が合いません:\n- " + "\n- ".join(problems))
