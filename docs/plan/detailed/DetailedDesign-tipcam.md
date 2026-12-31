# 詳細設計 — 先端のカメラ（試し撮り）

正は [Spec-arm.md](../spec/Spec-arm.md) §9・[Spec-open.md](../spec/Spec-open.md) `FK-V8`。
**いまは試し撮りのファームだけ**（2026-12-31 初版）。画像認識・本システムとのつなぎ・腕への取り付けは、試し撮りの結果で方針が確定してから書く。

## 1. 構成

| 項目 | 決めたこと |
| --- | --- |
| 基板 | Freenove ESP32-WROVER CAM（OV2640・PSRAM）。腕の制御器とは別の基板 |
| 置き場 | `firmware/tipcam/`（PlatformIO・Arduino。`espressif32@7.0.1`）。ピンとカメラの初期化は動作確認用コード（`../esp32cam-test`。編集しない）から移す |
| つなぎ方 | `th-rpi-ap` に STA。mDNS `fk-tipcam.local`。認証情報は `include/secrets.h`（gitignore。`secrets.h.example` を置く） |
| 配信 | HTTP 80 だけ。**動画の配信は作らない**（撮影とフレームバッファを取り合うため） |

## 2. 撮影

- **起動は UXGA（1600×1200）・JPEG 品質 10・バッファ 2 枚（PSRAM）。**JPEG のバッファは起動時の解像度で確保されるので、大きい方で起動して下げる。PSRAM が無ければ起動を失敗とする（小さい画像で黙って続けない）。
- **`GET /capture` は、依頼を受けたあとに撮り始めたフレームだけを返す。**`fb->timestamp`（フレームの始まり。起動からの時間）が受けた時刻より前のフレームは捨てる。`TIPCAM_FRESH_TRY_MAX`（8）回で得られなければ 503 を返し、古い画像を返さない。
- 応答に `Cache-Control: no-store` と、`X-Frame-Width`・`X-Frame-Height`・`X-Frame-Age-Ms`（依頼を受けてからフレームの始まりまで）を付ける。
- `GET /control?framesize=svga|uxga`・`GET /control?quality=4..63`。ほかの値は 400。
- `GET /status`: 解像度・品質・RSSI・ヒープ・PSRAM・起動からの時間。
- `GET /`: 1 枚の画面。約 1 秒ごとに `/capture` を読み直す「連続」（オフにできる）、等倍の表示（ピントの確認）、「保存」（今の画像を時刻つきの名前で）。

## 3. 試験

- 判定（フレームを使うか捨てるか・上限・`/control` の値の読み取り）は `lib/tipcam_core/`（Arduino に依存しない）に置き、`pio test -d firmware/tipcam -e native` で試験する。
- `pio run -d firmware/tipcam -e tipcam` が通ること。

## 4. 作業パケット

| パケット | 中身 | 先に要るもの |
| --- | --- | --- |
| **WP-TIPCAM-01** | §1〜§3 と、`docs/使い方.md` の「先端カメラの試し撮り」（書き込み・つなぎ方・画面・保存） | — |
