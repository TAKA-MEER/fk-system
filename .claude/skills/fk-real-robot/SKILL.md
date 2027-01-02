---
name: fk-real-robot
description: fk-system の実機（アームの制御器の ESP32・昇降機・th と同じ PC での通信）を触るときの注意。アームの制御器に USB でつなぐ、昇降機を動かすコードを書く・試す、th のトピックを別コンテナから受ける前に読む。
---

# 実機

操作手順は `docs/使い方.md`、今回確かめることは `docs/試験項目.md`。

## アームの制御器

- **USB シリアルを開くと ESP32 が再起動する**（pyserial で開く前に `dtr`・`rts` を False にしても）。`FAULT` も消えて `BOOT` からになる。動かしている最中や、止まった理由を見たいときに開かない。

## 昇降機

- **上げてよいのは盤前の測定だけ**（お立会試験の仮の流れと、自律測定の 5 点測定。`docs/plan/spec/Spec-arm.md` §2・§5。5 点測定は `mechanism_bypass: false` のときだけ動く）。本システム（`ceiling_sensor: false`）の上昇は、昇降部がカメラモジュールの距離計の天井で判定する。カメラモジュールが繋がっていない・値が古いと `CEILING_STALE` で拒まれる（hve `WP-LIFT-13`。配線済み・実機未確認）。
- **自分の `goto` の結果かは `by` と `press` で見分ける。**`state.goto` は最後の `goto` を残すので、ほかの人の結果と取り違える（WP-ARM-05 で起きた）。

## th-system との通信

- **同じ PC の別コンテナから th のトピックを購読すると、一覧には出るのに 0 件しか届かない。**th 側の IPC が private で、FastDDS が共有メモリで送るため。受ける側を UDP だけにする（th `th_ws/scripts/vibe_measure/fastdds_udp.xml` を `FASTRTPS_DEFAULT_PROFILES_FILE` で渡す）。
