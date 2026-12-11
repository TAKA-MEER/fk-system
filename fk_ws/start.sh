#!/usr/bin/env bash
# ============================================================
# start.sh — 本システム（auto_runner）を実機で起こす
#
# 手順: docs/使い方.md「起こし方」
#
# th-system と同じ PC のホストで `cd fk_ws && ./start.sh`。
# コンテナ fk_robot の中で colcon build → ros2 launch fk_bringup fk.launch.py。
# 終わるときは Ctrl-C（launch に INT が届き、子ノードごと止まる）。
# 強制終了のシグナルや名前での一括停止は使わない（CLAUDE.md「環境の癖」）。
# th_robot コンテナには触らない。
# ============================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$SCRIPT_DIR"

# ── 設定（環境変数で上書きできる） ──────────────────────────
FK_DOMAIN_ID="${FK_DOMAIN_ID:-10}"     # 実機は 10（th と同じ）
FK_WEB_PORT=8091                        # 表示用。変えるのは config/params.yaml の fk_web_port
CONTAINER=fk_robot

info() { echo "[start.sh] $*"; }
err()  { echo "[start.sh] エラー: $*" >&2; }

usage() {
    cat <<EOF
使い方: ./start.sh [--help]
  本システム（auto_runner）をコンテナ ${CONTAINER} の中で起こす。Ctrl-C で止める。
  環境変数 FK_DOMAIN_ID で ROS_DOMAIN_ID を変えられる（既定 10 = 実機）。
EOF
}
case "${1:-}" in
    -h|--help) usage; exit 0 ;;
    "") ;;
    *) err "知らない引数: $1"; usage; exit 2 ;;
esac

# ── 1. 取り込んだ th・ss の型が ref と同じコミットか（scripts/test.sh と同じ確かめ）
for kind in th ss; do
    if [ ! -f "${kind}_import/${kind}_ref" ] || \
       [ "$(tr -d '[:space:]' < "${kind}_import/${kind}_ref")" != "$(tr -d '[:space:]' < "${kind}_ref")" ]; then
        err "${kind}_import が ${kind}_ref と違う（または無い）。先に bash fk_ws/scripts/import_${kind}.sh を回して"
        exit 1
    fi
done

# ── 2. 二重起動を防ぐ
if docker ps -a --format '{{.Names}}' | grep -qx "$CONTAINER"; then
    if docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
        err "コンテナ ${CONTAINER} がもう動いている（別のターミナルで起こしていないか確かめて）"
    else
        err "止まったコンテナ ${CONTAINER} が残っている。中身を確かめてから docker rm ${CONTAINER} で消して"
    fi
    exit 1
fi

# ── 3. 像が無ければ作る
if ! docker image inspect fk_ws-fk_robot >/dev/null 2>&1; then
    info "コンテナの像が無いので作る（初回は約 5 分）"
    docker compose build
fi

# ── 4. 昇降部・アームの制御器の名前をホストで引く
# コンテナの中では .local（mDNS）の名前を引けないので、ホストで引いたアドレスを
# コンテナの /etc/hosts に書く（2026-12-11。引けないと昇降部にも腕にも繋がらない）
FK_HOSTS=""
for name in $(sed -n 's/^ *\(lift_host\|arm_ctl_host\): *"\?\([^"]*\)"\?.*/\2/p' src/fk_bringup/config/params.yaml); do
    ip="$(getent ahostsv4 "$name" 2>/dev/null | awk 'NR==1{print $1}')"
    if [ -n "$ip" ]; then
        info "${name} → ${ip}"
        FK_HOSTS+="${ip} ${name}"$'\n'
    else
        err "${name} の名前を引けない（電源・無線を確かめて。繋がらないまま起こす）"
    fi
done

# ── 5. 起こす
ip_list="$(hostname -I 2>/dev/null | tr ' ' '\n' | grep -v '^$' || true)"
info "ROS_DOMAIN_ID=${FK_DOMAIN_ID}。ビルド（約 50 秒）のあと auto_runner を起こす"
info "お立会試験の仮の画面: http://<この PC の IP>:${FK_WEB_PORT}/"
for ip in $ip_list; do info "  http://${ip}:${FK_WEB_PORT}/"; done
info "止めるときは Ctrl-C"

# コンテナの中の PID 1 は bash。信号の受け手が無いと INT・TERM を無視するので、
# ビルドの間は trap で受けて抜ける（PID 1 が抜けるとコンテナごと止まる）。
# ビルドのあとは exec で ros2 launch が PID 1 になり、INT で子ノードごと止める。
INNER='
set -eo pipefail
trap "exit 130" INT TERM
printf "%s" "$FK_HOSTS" >> /etc/hosts
source /opt/ros/humble/setup.bash
cd /root/fk_ws
colcon build &
wait $!
source install/setup.bash
exec ros2 launch fk_bringup fk.launch.py
'
RUN=(docker compose run --rm --name "$CONTAINER" -e ROS_DOMAIN_ID="$FK_DOMAIN_ID" -e FK_HOSTS="$FK_HOSTS")

if [ -t 0 ]; then
    # 端末から: Ctrl-C は端末を通ってコンテナの中に届く
    exec "${RUN[@]}" fk_robot bash -c "$INNER"
fi

# 端末なし（ログに流すなど）: compose は INT をコンテナへ渡さないので、自分で送る
STOP_WAIT=30
stop_container() {
    trap '' INT TERM
    info "止める（コンテナに INT を送り、最大 ${STOP_WAIT} 秒待つ）"
    docker kill -s INT "$CONTAINER" >/dev/null 2>&1 || true
    for _ in $(seq 1 "$STOP_WAIT"); do
        docker ps --format '{{.Names}}' | grep -qx "$CONTAINER" || break
        sleep 1
    done
    if docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
        err "${STOP_WAIT} 秒で止まらなかったので docker stop で止める"
        docker stop -t 5 "$CONTAINER" >/dev/null || true
    fi
}
"${RUN[@]}" -T fk_robot bash -c "$INNER" &
run_pid=$!
trap 'stop_container' INT TERM
rc=0
wait "$run_pid" || rc=$?
# trap で wait が戻ったときは、compose が抜けるまで待つ
wait "$run_pid" 2>/dev/null || true
exit "$rc"
