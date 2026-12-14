#!/usr/bin/env bash
# シミュレーション一式を起こす（WP-SIM-04。DetailedDesign-sim.md §6・段 2）。
#
# 使い方:
#   bash fk_ws/sim/sim_up.sh [シーン名]     （既定 public_room）
#   シーンは fk_ws/src/fk_sim/scenes/<名前>.yaml から探す
#   bash fk_ws/sim/sim_up.sh <記述のパス>    （.yaml で終わるとき。名前は記述から読む）
#
# 起きるもの:
#   - compose の sim_th（th の Gazebo。像 fk-sim-stack/th:latest）
#   - compose の sim_hve（hve の偽物と描画サービス。像 fk-sim:latest）
#   - compose の sim_fk（本システム auto_runner。像 fk_ws-fk_robot:latest）
#   - ss（ss-system の scripts/ss.sh start。コンテナ名 ss-system）
# 止めるのは `sim_down.sh`（自分が起こしたものだけ）。
#
# 環境変数（すべて任意）:
#   TH_REPO   th-system の置き場（既定 ../th-system。import_th_sim.sh へ渡す）
#   SS_REPO   ss-system の置き場（既定 ../ss-system）
#   HVE_REPO  hve-system の置き場（既定 ../hve-system）
#   BLENDER   シーン生成に使う Blender の実行ファイル（生成するのに要る。記述に assets の .glb があるときは要らない）
#   SCENE_OUT_DIR  生成物の出力先（あればそこ。無ければ public は sim_out/scenes/<名前>/、
#               site は <記述のあるフォルダ>/out/<名前>/）
#   FK_SIM_ARM  1 のとき腕ありの選び（WP-PANEL-02）。sim_fk の中で偽物のアームの制御器
#               （fk_sim.fake_arm）を起こして auto_runner の mechanism_bypass を false にする。
#               既定（0）は腕なし・mechanism_bypass: true のまま。FAKE_ARM_PC_PORT・
#               FAKE_ARM_MOVE_S・FAKE_ARM_PHASE_S・FAKE_ARM_LOWER_MM・FAKE_ARM_COVER_COUNT も
#               compose へ渡す（既定は docker-compose.yml のとおり）
#   RENDER_*    描画の誤差（WP-SIM-18。RENDER_LIFT_BIAS_MM など 8 つ。既定 0 = 誤差なし）
#               FAKE_ARM_COVER_GEOM（既定 1。WP-PANEL-13）: 1 のとき、シーンの記述に
#               covers があれば偽の腕は機体の真の位置からカバーを場所で判定する（gazebo）。
#               0 で今までどおり（回数の選びだけ）。FAKE_ARM_TIP_FORWARD_M・
#               FAKE_ARM_TIP_RADIUS_M（既定 1.76・0.02）も compose へ渡す。
#
# 前提: パイプされていないこと（docker が使えること）。ROS_DOMAIN_ID は 78 固定。
set -euo pipefail

SCENE_ARG="${1:-public_room}"

SIM_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FK_REPO="$(cd "$SIM_DIR/../.." && pwd)"
FK_WS="$FK_REPO/fk_ws"
# .yaml で終わるときは記述のパスとして受ける（現場再現版）。名前は記述から読む。
case "$SCENE_ARG" in
  *.yaml) SCENE_YAML="$SCENE_ARG" ;;
  *) SCENE_YAML="$FK_WS/src/fk_sim/scenes/$SCENE_ARG.yaml" ;;
esac

export ROS_DOMAIN_ID=78

# Windows（Git Bash・Docker Desktop）向けの shim・既定は、その環境のときだけ入れる。
# Ubuntu では入れない（Docker Desktop のパス変換の問題が無いため）。
IS_WINDOWS=0
case "$(uname -s 2>/dev/null)" in
  MINGW*|MSYS*) IS_WINDOWS=1 ;;
esac
if [ "$IS_WINDOWS" = "0" ] && [ -e "/c/Program Files/Docker/Docker/resources/bin/docker.exe" ]; then
  IS_WINDOWS=1
fi
# python を呼ぶ箇所は Ubuntu では python3（あるほうを使う）
if command -v python3 >/dev/null 2>&1; then PYTHON_BIN=python3; else PYTHON_BIN=python; fi

TH_REPO="${TH_REPO:-$FK_REPO/../th-system}"
SS_REPO="${SS_REPO:-$FK_REPO/../ss-system}"
HVE_REPO="${HVE_REPO:-$FK_REPO/../hve-system}"
export TH_REPO SS_REPO HVE_REPO  # 生成器も読む（ss の locator・th の nav2。WP-SIM-06）
# 生成器が th の nav2 の設定を読む場所。既定は記述のあるリポジトリの中を探すので、
# 記述が本リポジトリの外にあると見つからない（呼ぶ側が既に設定していれば優先）。
export FK_SIM_NAV2_PARAMS="${FK_SIM_NAV2_PARAMS:-$SIM_DIR/th_src/src/th_bringup/config/nav2_params_sim.yaml}"  # 生成器も読む（WP-SIM-06・WP-SIM-12）

if [ ! -f "$SCENE_YAML" ]; then
  echo "ERROR: シーンがありません: $SCENE_YAML" >&2
  exit 1
fi

# 名前・出力先・assets の .glb を決める（resolve_scene.py。決め方はそこの docstring）。
RESOLVE_OUT="$("$PYTHON_BIN" "$SIM_DIR/resolve_scene.py" "$SCENE_YAML" "$FK_REPO")"
SCENE_NAME="$(printf '%s\n' "$RESOLVE_OUT" | sed -n 's/^name=//p')"
OUT_DIR="$(printf '%s\n' "$RESOLVE_OUT" | sed -n 's/^out_dir=//p')"
ASSET_GLB="$(printf '%s\n' "$RESOLVE_OUT" | sed -n 's/^asset=//p')"
if [ -z "$SCENE_NAME" ] || [ -z "$OUT_DIR" ]; then
  echo "ERROR: 記述から名前・出力先を決められませんでした: $SCENE_YAML" >&2
  exit 1
fi

# --- 1. th の取り出し（th_repo のコミットから。静的ファイル） --------------------
# 生成器が th の nav2_params_sim.yaml（th_src、import_th_sim.sh の出力）を読むので、
# シーン生成より先に取り出しておく（WP-SIM-06、DetailedDesign-sim.md §3.1）。
echo "== th の取り出し（$TH_REPO）=="
TH_REPO="$TH_REPO" bash "$SIM_DIR/import_th_sim.sh"

# --- 2. シーンの生成（world.world・scene.glb・scene.json） ----------------------
echo "== scene 生成（$SCENE_NAME）=="
BLENDER="${BLENDER:-}"
if [ -z "$BLENDER" ] && [ "$IS_WINDOWS" = "1" ] && [ -f "C:/Program Files/Blender Foundation/Blender 4.2/blender.exe" ]; then
  BLENDER="C:/Program Files/Blender Foundation/Blender 4.2/blender.exe"
fi
# Ubuntu: 公式 Linux 版（4.2）を ~/.local/opt/ に置いたときの既定
if [ -z "$BLENDER" ] && [ "$IS_WINDOWS" = "0" ] && [ -x "$HOME/.local/opt/blender-4.2.2-linux-x64/blender" ]; then
  BLENDER="$HOME/.local/opt/blender-4.2.2-linux-x64/blender"
fi
# 作り直しは、記述だけでなく assets の .glb も新しければ行う。
NEED_BUILD=0
if [ ! -f "$OUT_DIR/scene.json" ]; then
  NEED_BUILD=1
elif [ "$SCENE_YAML" -nt "$OUT_DIR/scene.json" ]; then
  NEED_BUILD=1
elif [ -n "$ASSET_GLB" ] && [ -f "$ASSET_GLB" ] && [ "$ASSET_GLB" -nt "$OUT_DIR/scene.json" ]; then
  NEED_BUILD=1
fi
if [ "$NEED_BUILD" = "1" ]; then
  # assets の .glb があるときは Blender 無しで写せる（生成器が照合してから写す）。
  if [ -z "$BLENDER" ] && [ -z "$ASSET_GLB" ]; then
    echo "ERROR: Blender がありません（環境変数 BLENDER を設定して）" >&2
    exit 1
  fi
  (cd "$FK_REPO" && PYTHONPATH=fk_ws/src/fk_sim BLENDER="$BLENDER" \
    "$PYTHON_BIN" -m fk_sim.scene build "$SCENE_YAML" --out "$OUT_DIR")
else
  echo "生成物が残っています（$OUT_DIR。如しき色は再生成しない）"
fi

"$PYTHON_BIN" - "$OUT_DIR" "$FK_REPO" <<'PY'
import json, os, sys
scene_dir, fk_repo = sys.argv[1], sys.argv[2]
scene_file = os.path.join(scene_dir, "scene.json").replace("\\", "/")
pose = json.load(open(scene_file, encoding="utf-8"))["robot"]["pose"]
os.makedirs(os.path.join(fk_repo, ".briefs/tmp"), exist_ok=True)
open(os.path.join(fk_repo, ".briefs/tmp/robot_pose.env"), "w", encoding="utf-8").write("ROBOT_X=" + str(pose[0]) + "\nROBOT_Y=" + str(pose[1]) + "\nROBOT_YAW=" + str(pose[2]) + "\n")
print("robot pose (scene.json):", pose)
PY
# shellcheck disable=SC1091
. "$FK_REPO/.briefs/tmp/robot_pose.env"
export ROBOT_X ROBOT_Y ROBOT_YAW

# --- 3. ss のコンテナが既存なら、その場で止めて報告する（止めない） -------------
if [ -n "$(docker ps -q --filter 'name=^ss-system$' 2>/dev/null)" ]; then
  echo "ERROR: コンテナ ss-system が既に動いています。ほかの人の作業かもしれないので止めていません。" >&2
  echo "終わってからこのスクリプトを回し直してください。" >&2
  exit 1
fi

# --- 4. compose で sim_th・sim_hve・sim_fk を起こす -------------------------------------
export WORLD_SRC="$OUT_DIR/world.world"
export SCENE_DIR_SRC="$OUT_DIR"
export FK_REPO FK_WS HVE_REPO SS_REPO

# FK_SIM_ARM を渡す（compose の sim_fk の環境変数で読む。腕ありの選び WP-PANEL-02）
FK_SIM_ARM="${FK_SIM_ARM:-0}"
FAKE_ARM_PC_PORT="${FAKE_ARM_PC_PORT:-}"
FAKE_ARM_MOVE_S="${FAKE_ARM_MOVE_S:-}"
FAKE_ARM_PHASE_S="${FAKE_ARM_PHASE_S:-}"
FAKE_ARM_LOWER_MM="${FAKE_ARM_LOWER_MM:-}"
FAKE_ARM_COVER_COUNT="${FAKE_ARM_COVER_COUNT:-}"
export FK_SIM_ARM FAKE_ARM_PC_PORT FAKE_ARM_MOVE_S FAKE_ARM_PHASE_S FAKE_ARM_LOWER_MM FAKE_ARM_COVER_COUNT
# 描画の誤差を渡す（WP-SIM-18。既定 0）
RENDER_LIFT_BIAS_MM="${RENDER_LIFT_BIAS_MM:-}"
RENDER_LIFT_NOISE_MM="${RENDER_LIFT_NOISE_MM:-}"
RENDER_CAM_PITCH_BIAS_DEG="${RENDER_CAM_PITCH_BIAS_DEG:-}"
RENDER_CAM_YAW_BIAS_DEG="${RENDER_CAM_YAW_BIAS_DEG:-}"
RENDER_CAM_ROLL_BIAS_DEG="${RENDER_CAM_ROLL_BIAS_DEG:-}"
RENDER_CAM_PITCH_NOISE_DEG="${RENDER_CAM_PITCH_NOISE_DEG:-}"
RENDER_CAM_YAW_NOISE_DEG="${RENDER_CAM_YAW_NOISE_DEG:-}"
RENDER_ERR_SEED="${RENDER_ERR_SEED:-}"
export RENDER_LIFT_BIAS_MM RENDER_LIFT_NOISE_MM RENDER_CAM_PITCH_BIAS_DEG RENDER_CAM_YAW_BIAS_DEG RENDER_CAM_ROLL_BIAS_DEG RENDER_CAM_PITCH_NOISE_DEG RENDER_CAM_YAW_NOISE_DEG RENDER_ERR_SEED
FAKE_ARM_COVER_GEOM="${FAKE_ARM_COVER_GEOM:-}"
FAKE_ARM_TIP_FORWARD_M="${FAKE_ARM_TIP_FORWARD_M:-}"
FAKE_ARM_TIP_RADIUS_M="${FAKE_ARM_TIP_RADIUS_M:-}"
export FK_SIM_ARM FAKE_ARM_PC_PORT FAKE_ARM_MOVE_S FAKE_ARM_PHASE_S FAKE_ARM_LOWER_MM FAKE_ARM_COVER_COUNT FAKE_ARM_COVER_GEOM FAKE_ARM_TIP_FORWARD_M FAKE_ARM_TIP_RADIUS_M
echo "== compose で sim_th・sim_hve・sim_fk を起こす =="
echo "注意: th の像（fk-sim-stack/th:latest）のビルドは時間がかかります（初回）"
if [ "$FK_SIM_ARM" = "1" ]; then
  echo "腕ありの選び（FK_SIM_ARM=1）: sim_fk の中で偽物のアームの制御器を起こし、mechanism_bypass: false にします"
fi
docker compose -p fk-sim-stack -f "$SIM_DIR/docker-compose.yml" up -d

# --- 5. th と hve の準備を待つ ----------------------------------------------------
echo "== Gazebo の待ち（/set_entity_state まで）=="
docker exec sim_th bash -c '
  source /opt/ros/humble/setup.bash && source /root/th_ws/install/setup.bash &&
  export ROS_DOMAIN_ID=78 &&
  for i in $(seq 1 60); do
    if ros2 service list 2>/dev/null | grep -q set_entity_state; then exit 0; fi
    sleep 1
  done
  echo "Gazebo の set_entity_state が 60 秒で出ませんでした" >&2; exit 1'

echo "== hve の偽物（18000・18080）と描画の絵（18100）の待ち =="
docker exec sim_hve bash -c '
  for port in 18000 18080 18100; do
    for i in $(seq 1 30); do
      if (exec 3<>/dev/tcp/127.0.0.1/$port) 2>/dev/null; then exec 3>&- 3<&-; break; fi
      sleep 1
    done
  done'

# --- 6. ss を起こす（ss の起動の作りを写さない） ---------------------------------
echo "== ss を起こす（$SS_REPO/scripts/ss.sh start）=="
# ss を起こす（ss の起動の作りを写さない）。
# Git Bash の /c/... パスを docker Desktop が読めないため、
# MSYS_NO_PATHCONV=1 で docker を呼ぶ shim を PATH に入れる。
# shim は止める時に不要になるが、他に影響させるものは無い（パスにだけ入る）。
if [ "$IS_WINDOWS" = "1" ]; then
mkdir -p "$FK_REPO/.briefs/tmp/docker_shim"
cat > "$FK_REPO/.briefs/tmp/docker_shim/docker" <<'SHIM'
#!/usr/bin/env bash
MSYS_NO_PATHCONV=1 exec "/c/Program Files/Docker/Docker/resources/bin/docker.exe" "$@"
SHIM
chmod +x "$FK_REPO/.briefs/tmp/docker_shim/docker"
export PATH="$FK_REPO/.briefs/tmp/docker_shim:$PATH"
fi

# ss の像は古いモデルの可能性があり（websockets が無い等）、
# ss の Dockerfile から作り直す（ss のリポジトリは読み取り専用なので、書くのは像だけ）。
# ss.sh は像が無ければ作るが、あるものは古いままで使ってしまうため先に確認する。
if ! docker run --rm ss-system:dev python3 -c 'import websockets' >/dev/null 2>&1; then
  echo "ss の像（ss-system:dev）は古い可能性が高いので、ss の Dockerfile から作り直します"
  docker build -t ss-system:dev -f "$SS_REPO/docker/Dockerfile" "$SS_REPO"
fi

bash "$SS_REPO/scripts/ss.sh" start --camera-host 127.0.0.1:18000 --lift-host 127.0.0.1:18080

# --- 7. 記録を残す（sim_down.sh が読む） ------------------------------------------
mkdir -p "$FK_REPO/.briefs/tmp"
cat > "$FK_REPO/.briefs/tmp/sim_stack.env" <<EOF
SCENE_NAME=$SCENE_NAME
OUT_DIR=$OUT_DIR
SS_REPO=$SS_REPO
FK_REPO=$FK_REPO
HVE_REPO=$HVE_REPO
FK_WS=$FK_WS
SCENE_DIR=$SCENE_DIR_SRC
SCENE_DIR_SRC=$SCENE_DIR_SRC
WORLD_SRC=$WORLD_SRC
ROBOT_X=$ROBOT_X
ROBOT_Y=$ROBOT_Y
ROBOT_YAW=$ROBOT_YAW
EOF

echo
echo "一式が起きました。確認:"
echo "  docker ps --filter name=sim_th      # gzserver が動いていること"
echo "  docker exec sim_th ros2 service list | grep get_entity_state"
echo "  ss は、コンテナ名 $SS_REPO の ss.sh status で IDLE を見る"
echo "止める: bash fk_ws/sim/sim_down.sh"
