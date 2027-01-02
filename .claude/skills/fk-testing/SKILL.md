---
name: fk-testing
description: fk-system の試験・ビルド・シミュレーションの回し方（fk_ws の Docker・colcon・pytest、アームのファームの pio、sim_up.sh）と、ROS 2・Docker・Windows・worktree での癖。試験を回す、像を作り直す、sim を起こす、ROS 2 のノードやパラメータを書く、受け入れ検査をする前に読む。
---

# 試験・ビルド・シミュレーション

名前と置き場は `docs/plan/detailed/DetailedDesign-names.md` §6・§7。

## コマンド

**リポジトリ直下**から。

```bash
# th・ss の型を fk_ws/th_ref・ss_ref のコミットから取り出す（ホストで。th は UDP プロファイルも。ref を変えたら回し直す）
bash fk_ws/scripts/import_th.sh
bash fk_ws/scripts/import_ss.sh

# コンテナの中で colcon build ＋ 全試験（ROS_DOMAIN_ID=78。10 だと test.sh が止める）
cd fk_ws && docker compose build && docker compose run --rm -e ROS_DOMAIN_ID=78 fk_robot bash scripts/test.sh

# 純関数だけならホストで（数秒）
python3 -B -m pytest -p no:cacheprovider -p no:anyio fk_ws/src/fk_auto/test

# アームの制御器のファーム（判定の試験 / ビルド）
pio test -d firmware/arm -e native
pio run  -d firmware/arm -e esp32dev
```

- `docker compose run --rm` は毎回 `colcon build` からやり直す（約 50 秒）。初回の `docker compose build` は約 5 分。
- 結合試験（`fk_ws/src/fk_sim/test/`）は `auto_runner` と `fake_th` を 1 つの pytest の中で起こす。本物の th は相手にしていない。
- `-p no:anyio` が要るのは、`~/.local` の anyio のプラグインが apt の古い pytest と合わず、`No module named '_pytest.scope'` で落ちるため。

## Docker

- **`docker-compose.yml` は `fk_ws/` にある。**リポジトリ直下から打つと `no configuration file provided` で落ちる。
- **`docker compose build` が `network.host` の許可（`additional privileges requested`）を求めて像を作らずに終わる**（Docker Desktop の更新後。`COMPOSE_BAKE=false` でも同じ）。`test.sh` は `src` をマウントしてビルドし直すので、Dockerfile を変えていなければ古い像のままで正しく回る。変えたときは `docker build` で直接作る。

## ROS 2

- **`set -u` のまま `source /opt/ros/humble/setup.bash` すると `AMENT_TRACE_SETUP_FILES: unbound variable` で落ちる。**`set +u` で囲む。
- **rclpy の `declare_parameter` は既定値の型で決まり、params ファイルの整数と小数を変換しない**（既定値 `[]` は `BYTE_ARRAY`）。params.yaml の値の型をノードの宣言に揃える。
- `ros2 node list` は古いことがある（`--no-daemon` でも取りこぼす）。一覧に出ないだけで死んだと判断しない。
- `ros2 launch` の親だけを止めると子ノードが残る。ノードを `kill -9` で落とし続けると DDS の発見が壊れる。
- **試験のドメインは 78。**th の実機が動いている間に同じ `ROS_DOMAIN_ID` で回すと混線する。

## シミュレーション

手順は `fk_ws/sim/README.md`。

- **th の像（`fk-sim-stack/th:latest`）は `sim_up.sh` が作り直さない。**`th_sim_ref` を上げたら `fk_ws/sim` で `docker build -t fk-sim-stack/th:latest -f th_Dockerfile .` を回す（古い像だと `measure_link`・`venue_navigator` が無く、`/measure/status` の出し手が 0 になる）。DeepAI の worktree で作った像は本体には残らない。
- **PC が重いと th の Nav2 が立ち上がりきらず、全部の盤が `no_path` になる。**`Managed nodes are active` が出なければ、確認を始めずに起こし直す。
- **Windows で `sim_up.sh` が終了コード 49（出力は「Python」だけ）で落ちる**のは、`python3` が Microsoft Store のスタブに当たるため。本物の Python へ渡す `python3` のラッパーを PATH の先頭に置く。

## worktree

- gitignore 済みのもの（`.venv/`・`.briefs/`・取り込んだ `th_system_msgs`・`ss_msgs` など）は無い。`.briefs/tmp/` を作り、`import_th.sh`・`import_ss.sh` を回し直す。**リポジトリの外の worktree からは `TH_REPO`・`SS_REPO` に絶対パスを渡す。**
