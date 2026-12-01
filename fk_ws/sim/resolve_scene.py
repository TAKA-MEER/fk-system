"""sim_up.sh の道具: 記述のパスから名前と出力先を決める（WP-SIM-12）。

使い方: python3 resolve_scene.py <記述.yaml> <fk リポジトリの直下>
出すもの（標準出力。1 行に 1 つ）:
  name=<記述の name>
  visibility=<public|site>
  out_dir=<出力先の絶対パス>
  asset=<assets の .glb の絶対パス>  （無ければ出さない）

出力先の決め方:
  - 環境変数 SCENE_OUT_DIR があればそこ（相対パスは今の作業フォルダ基準）
  - 無ければ visibility: public は <fk 直下>/sim_out/scenes/<name>/
  - visibility: site は <記述のあるフォルダ>/out/<name>/（リポジトリの外）

`sim_up.sh` から呼ばれる。os path の処理だけなので、リポジトリの外から
打っても cwd に頼らない（REPO 直下は引数で渡す）。
"""

import os
import sys

import yaml


def main(argv):
    if len(argv) != 3:
        print("使う方: resolve_scene.py <記述.yaml> <fk リポジトリの直下>", file=sys.stderr)
        return 2
    scene_path, fk_repo = argv[1], argv[2]
    try:
        with open(scene_path, encoding="utf-8") as f:
            raw = yaml.safe_load(f)
    except (OSError, yaml.YAMLError) as e:
        print(f"ERROR: 記述 '{scene_path}' を読めません: {e}", file=sys.stderr)
        return 1
    if not isinstance(raw, dict):
        print(f"ERROR: 記述 '{scene_path}' は YAML の辞書でなければいけません", file=sys.stderr)
        return 1
    name = raw.get("name")
    if not isinstance(name, str) or not name:
        print(f"ERROR: 記述 '{scene_path}' の name が空でない文字ではありません", file=sys.stderr)
        return 1
    visibility = raw.get("visibility", "public")
    if visibility not in ("public", "site"):
        print(f"ERROR: 記述 '{scene_path}' の visibility は public か site でなければいけません"
              f"（'{visibility}'）", file=sys.stderr)
        return 1
    override = os.environ.get("SCENE_OUT_DIR")
    if override:
        out_dir = os.path.realpath(override)
    elif visibility == "public":
        out_dir = os.path.realpath(os.path.join(fk_repo, "sim_out", "scenes", name))
    else:
        base = os.path.dirname(os.path.realpath(scene_path))
        out_dir = os.path.realpath(os.path.join(base, "out", name))
    print(f"name={name}")
    print(f"visibility={visibility}")
    print(f"out_dir={out_dir}")
    assets = raw.get("assets") or []
    if isinstance(assets, list):
        for entry in assets:
            if isinstance(entry, dict) and isinstance(entry.get("glb"), str):
                rel = entry["glb"]
                ap = rel if os.path.isabs(rel) else os.path.realpath(
                    os.path.join(os.path.dirname(os.path.realpath(scene_path)), rel))
                print(f"asset={ap}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
