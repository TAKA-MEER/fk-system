# 詳細設計書 — fk-system

[仕様書](../spec/Spec.md) を実装できる形に落とす。読み方は [README.md](README.md)。

> ここは設計方針と、領域をまたぐ決まりだけを置く。中身は領域ごとのファイル（[README.md](README.md) §2）にある。

---

## 1. 設計方針

| ID | 方針 |
| --- | --- |
| **`DD-1`** | **名前を発明する余地をゼロにする。**必要な名前が無いと分かったら、実装する前に [-names.md](DetailedDesign-names.md) へ行を足す |
| **`DD-2`** | **判定ロジックはハードウェア・通信から切り離した純関数にする。**ホストで試験できるようにし、呼び出し側の配線は別の試験で縛る（th-system `follow_planner_core.py` と同じ二層構造） |
| **`DD-3`** | **裸の数値を書かない。**値には出どころ（実測・先方・逆算・暫定）を付ける |

## 2. 全体構成

全体をまとめた図はまだ無い。領域をまたいで決まったものだけ置く。
**自律測定の移動は [-auto.md](DetailedDesign-auto.md)**（2026-11-11 確定）。**自律測定の盤前の作業（5 点測定）は [-panel.md](DetailedDesign-panel.md)**（2026-12-09 初版）。

| 項目 | 決まり | 出どころ |
| --- | --- | --- |
| 置き場所と th-system との通り道 | th-system と同じ PC の別コンテナ。通り道・DDS の設定・型の取り込み・版の照合は th [DetailedDesign-measure.md](../../../../th-system/docs/plan/detailed/DetailedDesign-measure.md) §1 のとおり | `FK-A2`（2026-11-04 ユーザー決定）・th `e31580c` |
| 画面の「走行」（発進） | **機能側を通して th へ送る。画面から th へ直接送らない**（昇降機が下端にいることを確かめてから送るのは機能側。[Spec-auto.md](../spec/Spec-auto.md) §5） | 2026-11-04 ユーザー決定 |
| 画面のヘッダーと異常ウィンドウ | th の画面と同じ状態・異常を購読する。**理由の表示文の表は th のリポジトリから取り込み、写さない。**足りなければ th と相談する | 2026-11-04 ユーザー承認（th DetailedDesign-measure.md §4・§7） |
| 腕が振れる範囲（th へ問い合わせるときに渡す領域） | 回ったあとの機体の向き（th の決まりで機体基準・x 前・y 左）で**前に伸びる長方形**。x は 0〜2.0 m、y は −0.275〜+0.275 m。th は機体の内側（0.55 m 角）を見ない（th DetailedDesign-measure.md §3.5） | 長さ **2.0 m（2026-12-07 ユーザー決定）**（腕は伸縮せず、起こしたとき機体の中心から測定器まで 1760 mm で固定〈2026-11-14 ユーザー決定〉。その先に余裕をとる。それまでは 1.76 m、その前は 1.0 m）。幅 0.55 m: **暫定**（腕の幅と昇降機の取り付け位置が未定なので、機体の幅いっぱいにとる）。余裕: **暫定 0** |

## 3. 段階と作業パケット

作業パケットは領域ごとのファイルにある（[-auto.md](DetailedDesign-auto.md) §7・[-arm.md](DetailedDesign-arm.md) §10・[-witness.md](DetailedDesign-witness.md) §7・[-panel.md](DetailedDesign-panel.md)・[-sim.md](DetailedDesign-sim.md)）。
番号は `WP-<領域>-<番号>`。**各段階の終わりに必ず「動くもの」が残る**ように切る。一覧と状態は [ImplementationPlan.md](../ImplementationPlan.md) §4・§6 に置く。
