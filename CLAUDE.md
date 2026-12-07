# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## このリポジトリは何か

**配電盤上部を確認するロボットに測定機能（膜厚・板厚）を加えるソフトウェア**（2026-10-30 ユーザー決定）。
中身の正本は [Spec.md](docs/plan/spec/Spec.md)。ここにはコードを書くときに外せない要点だけ置く。

- **目的は、危険な脚立での作業を無くすために人の代わりに測定を行うこと。示すのは測定器を押し当てる能力**（人が使う測定器をそのまま取り付けられるようにする。本物を使う予定は今のところなく、測定値には関与しない。2026-11-09 ユーザー）。
- 走行系（th-system `../th-system`）・昇降機とカメラ（hve-system `../hve-system`）を組み合わせて使う。画像認識は別リポジトリの ss-system（`../ss-system`）に**欲しい情報を渡し、その情報を得るためのカメラの操作は ss-system が行う**（`FD-10`）。
  **本システムは人の代わりに操作の判断の一部を行う**（目的地・経路再計算の指示は本システム、経路計画・走行制御・停止は th-system）。
- 測定は測定器を**垂直に押し当てる**（まず天面）。測定器は**モックアップ**（概形と接触の検知だけ。値は「値を保存しました」で済ませる）。
  **製品に触れるのは測定器だけ。**測定機構は昇降機に取り付いて一緒に上下する。**腕は伸縮せず（機体の中心から測定器まで 1760 mm で固定）、前後も左右もクローラで合わせる**（2026-11-14 ユーザー決定。腕を起こすドラムは昇降機の上部にあり、アームの制御器が動かす）。
  機構の設計は未定で構成機器は変わりうるので、**機器名に依存したコード・試験を書かない**（案は [arm.md](docs/plan/arm.md)）。
- 測定モードは**お立会試験中の測定**（盤前で「測定」ボタン → 天面中央 1 点）と**自律測定**（配置図から盤を選ぶ → 自律移動 → 四隅＋中央の 5 点）。測る点は画像から推定する。
  **自律測定は準備なしで、起動のたびに地図を作り直す**（th-system の試験場内の動作とはほとんど別物。`FD-13`）。
- 画面は走行系の画面が主で、そこからカメラ・本システムへ移る（全体に関わる判断）。本システムの画面は**別のポートだが th-system の中にいるような操作性**で、いつでも抜けられる。
- **動かす PC は th-system と同じ PC（ノートパソコン・Ubuntu 22.04・GPU なし）で、th-system と同じ構成で作る。Docker コンテナやポートなどは分ける**（2026-11-01・2026-11-04 ユーザー決定）。
- 残りは未定（[Spec-open.md](docs/plan/spec/Spec-open.md) §2）。**推測で埋めない**（推測は次のセッションで別の推測になる）。

**2026-10-30 に、開発体制を th-system と同じにして立ち上げた**（文書の役割分担・herdr／orca ＋ codex／opencode による実装・受け入れ検査・git 運用）。
手法は th-system が最も進んでいるので、**体制の改定は th-system の `CLAUDE.md`・`ImplementationPlan.md` §2 を手本にして取り込む**（自動では入らない）。

## 作業開始前のルール

**実装作業に入る前に必ず `git status` を確認し、作業前から存在する未コミットの変更がないか調べること。**

- 未コミットの変更があれば、着手前にユーザーへ提示して扱いを確認する（先にコミットするか、そのまま残すか）。ユーザーが別のターミナルや別セッションで進行中の作業であることが多い。
- 勝手にコミットも破棄もしない。確認せずに作業を始めると、こちらの変更と混ざって切り分けられなくなる。
- コミット時は自分が変更したファイルだけをステージする。`git add -A` / `git add .` は作業前からあった変更を巻き込むため使わない。
- この環境では `git add -p` が使えない（対話的フラグ非対応）ため、1つのファイルに複数の関心事の変更を混ぜると後からコミットを分割できない。無関係な変更を同じファイルに同時に入れないよう作業順序を組む。

## 方針変更時のルール

**完成形（最終的なシステム像・挙動・要件）の正本は `docs/plan/spec/` である**（索引は [spec/README.md](docs/plan/spec/README.md) §1.2）。

**挙動・安全設計・他システムとの関係・アーキテクチャ全般について、ユーザーから方針変更の指示があった場合は、コードを修正する前に必ず `docs/plan/spec/` の該当箇所を更新すること。** コード修正はその後に行う。spec とコードの内容に矛盾が生じた場合は、ユーザーに確認しどちらが正か明確にしてから作業を進める。

**spec に書くのは挙動の水準だけ**（`spec/README.md` §1.1）。ノード名・トピック名・ファイル構成・ピン番号・アルゴリズムは持ち込まない。それらは `docs/plan/detailed/`（どう実装するか）と `docs/architecture.md`（現状どうなっているか。実装が始まったら作る）の役割。

| 文書 | 役割 |
| --- | --- |
| `docs/plan/spec/` | **完成形の正本。**何が・どう振る舞うべきか |
| `docs/plan/detailed/` | 詳細設計。ノード名・トピック名・ピン・作業パケット |
| `docs/architecture.md` | 現状実装の保守・拡張ガイド(as-built)。**実装開始時に作る**。spec と食い違う場合は spec 側を優先して実装を追いつかせる |
| `docs/plan/ImplementationPlan.md` | **実装の進め方と進み具合。**何を・どの順で・誰が・どう管理するか（下記「実装作業の進め方」） |
| `docs/plan/EXCEPTION-LEDGER.md` | デモ特例で省略・バイパスしたままの事項。コードの `WAIVER(demo):` タグと対。**未クローズが何かはこれが唯一の正** |

`docs/plan/` のうち `spec/` と `detailed/` **以外**は未確定の検討メモで、spec を上書きしない。書き方のルール（本体は結論と表だけにして一目で読める分量を保ち、根拠・詳細は `<テーマ>-<側面>.md` に分ける）は `docs/plan/README.md` に定義してある。plan 配下を編集する前に必ず読むこと。

### 関連システム（th-system・hve-system・ss-system）との境界

- **本システムは th-system・hve-system に指示を出し、情報を取る。走行の指示は本システムが出し、hve-system は走行を指示する権限を持たない**（2026-10-30 ユーザー決定。`FD-2`）。
  **本システムは th-system に対して人と同等の権限を持つ**（2026-11-01 ユーザー決定。`FD-12`）。
  hve-system の不変ルール `HD-1`（th-system と独立・連動なし）は**変えない**。走行と昇降を組み合わせる判断は本システムに置き、**hve-system と th-system を直接つなぐ設計を持ち込まない。**
  **走行系への指示と返る状態は th-system [Spec-measure.md](../th-system/docs/plan/spec/Spec-measure.md) §3 のとおり。その具体（名前・形）は th-system が書き、本システムが確かめる。こちらで th 側の名前を発明しない**（2026-11-04 ユーザー決定。書かれたものは th [DetailedDesign-measure.md](../th-system/docs/plan/detailed/DetailedDesign-measure.md)。同日に確かめた）。**昇降部の口の名前と形も hve-system が書き、本システムが確かめる**（2026-11-05 hve のユーザー決定。案は hve `DetailedDesign-protocol-modules.md`。hve の実装が入るまで案の名前で実装しない）。画像認識の残りは未定（[Spec-open.md](docs/plan/spec/Spec-open.md) `FK-A1`）。**走行と昇降の排他は、自律測定については [Spec-auto.md](docs/plan/spec/Spec-auto.md) §3〜§5 のとおり**（2026-11-04。下端でなければ動かない・下端から離れたら「停止」・ss-system の後片付けが終わるまで動かさない）。**これに沿わない形で両方を動かす実装を入れない**（ss-system が昇降させる場合も同じ）。**お立会試験は、昇降機を測定を始める前の高さへ戻してから「測定を終えた」を返す**（[Spec.md](docs/plan/spec/Spec.md) §1.1.1）。
- **画像認識は ss-system（別リポジトリ `../ss-system`）に置き、本システムはそこへ欲しい情報を渡す。その情報を得るためのカメラの操作は ss-system に任せる**（2026-10-31 ユーザー決定。`FD-9`・`FD-10`）。
  **ss-system に渡すのは方向の範囲、返るのはその範囲の盤の位置（ローカル座標系。LiDAR の地図は考慮しない）。測る点は本システムが決める**（2026-11-01 ユーザー決定）。
  **ss-system の仕様は本システムの設計が決めるが、ss-system は汎用的になるよう意識する**（本システム専用の都合を持ち込まない。盤の位置を返すだけの機能として、ほかのシステムからも要求される）。
- **昇降機は本システムと ss-system の両方が動かす**（ss-system はカメラの位置合わせ、本システムは測定機構。2026-10-31 ユーザー決定。`FD-11`）。
  **ss-system が動かしている間は本システムから動かさない。気をつけるのは本システムで、ss-system 側の配慮に頼らない。**
  **移動の前に昇降機を下げるのも本システム。ss-system の後片付け（元の高さに戻す）を当てにせず、要れば自分で下げる**（`FD-14`）。
- **相手側に要る変更は [Spec-open.md](docs/plan/spec/Spec-open.md) §1.2 に申し送りとして貯める。**
- **相手のリポジトリは本システムから直接編集しない（ユーザーの指示があるときを除く）。本システムの実装管理担当が、相手の実装管理担当へ指示として送る**（2026-10-31 ユーザー決定。手順は [ImplementationPlan.md](docs/plan/ImplementationPlan.md) §2.4）。
  **相手側では毎回、ユーザーが指示を確認して続行承認を出してから進む**（2026-11-01 ユーザー決定）。
  **ss-system だけは、ss-system の実装が始まるまで本システムの実装管理担当が直接書いてよい**（2026-11-01 ユーザー許可）。書いたら ss-system の決定の記録に、誰が記録したかを残す。
  直接触るときは、そのリポジトリの `CLAUDE.md` に従う（作業前の `git status`・自分のファイルだけステージ）。
- 読むのは自由。**写さずにリンクする**（写しは先方が直ったときに古いまま残る）。

## 実装作業の進め方

**正本は [docs/plan/ImplementationPlan.md](docs/plan/ImplementationPlan.md) §2。着手前に読む。**
ここには要点だけ書く。

- **「実装して」と言われたら自分でコードを書かない。**ブリーフを実装エージェントに渡して投げる
  （手順・落とし穴は ImplementationPlan §2.1）。体数は固定しない。
  **投げる先の優先順は codex → DeepAI（無制限の無料モデル `deepai/muse-ember`。スキル `deepai-code-dispatch`）→ opencode → Sonnet のサブエージェント（`Agent` の `model: sonnet`。worktree は自分で切って渡す）**（2026-11-18 ユーザー決定。上が枠切れ・使えないときに次へ。ImplementationPlan §2.1）。**DeepAI が繋がっていないときは、opencode に落とす前にユーザーに `/mcp` で繋いでもらう**（2026-12-04 ユーザー決定。opencode は枠が狭く作業をしきれない）。
  codex は無料プランの 30 日枠で、使い切ると約 1 か月戻らない（**th-system・hve-system・ss-system と枠を共有する**）。codex は `CLAUDE.md` ではなく `AGENTS.md` を読む（中身は「CLAUDE.md を読め」だけ）。
  **窓口は herdr と orca の 2 つ。いま開いている方を環境変数で見分けて使う**:
  `TERM_PROGRAM=Orca`／`ORCA_TERMINAL_HANDLE` があれば orca（`orca worktree create --setup skip --agent codex`。枠切れなら `--agent opencode`）、
  `HERDR_PANE_ID`／`HERDR_ENV` があれば herdr（`ImplementAgent` タブ・`herdr pane split`）。
- **何をやるかは ImplementationPlan §6。**先頭から取る。
  **取る前に `git log --merges` と突き合わせ、マージ・実機確認・台帳の変更のたびに計画書を更新する**（§2.3「計画書を都度更新する」）。
- **検証は必ず自分でやる**（§2.2）。**実装エージェントの「テストが緑」報告は信用しない。**
  テストを自分で回し、変異チェックを 1〜2 件は自分で再実行する。
- **エージェントの試験が「本番の経路」を縛っているかを、自分の変異で確かめる。**純関数の試験が固くても、
  **呼び出し側の数行**（停止・ウォッチドッグ・リミットの判定を実際に効かせている箇所）は別に縛る。
  th-system ではソースの文字列検査だけの試験が、中核の安全性を壊す変異を素通しした実績がある。
- **git は自分が持つ**（§2.3）。ブランチを切る・`main` へマージ・`push`・掃除は実装管理担当の責任で、
  エージェントは自分の作業ブランチにコミットするところまで。マージは `--no-ff`、**squash しない**。

## 実機マニュアルの保守ルール（実機が動き始めたら適用）

`docs/使い方.md` は**実装を知らない試験担当者が実機を動かすための常設マニュアル**、
`docs/試験項目.md` は**その都度書き換える「今回何を確かめるか」**。どちらも実機で動かす段階になったら作る。

- **実機の挙動・操作手順・画面の文言・パラメータの既定値・確認コマンドを変えたら、
  同じコミットで `docs/使い方.md` も直すこと。** 古いマニュアルは無いより悪い。
- `docs/使い方.md` に「今日は何を試すか」を書かない。それは `docs/試験項目.md` の役割。
- `docs/試験項目.md` に動かし方を書かない。`docs/使い方.md` の該当節へリンクする。
- **マージして「配線済み・実機未確認」になったものは、マージ直後に `docs/試験項目.md` の貯め置きの節へ 1 行足す**（th-system 2026-10-06 ユーザー決定に揃えた）。試験ごとの書き換えでも消さずに引き継ぎ、試験日を組むときに取り込む。

## このファイル自体の保守ルール

- 作業中に判明したこのプロジェクト固有の環境の癖・落とし穴（コマンドの意外な挙動、ツールの制約など）は、ユーザーに確認せず「環境の癖」セクションに追記してよい。
- **CLAUDE.md を更新するたびに、ファイル全体を読み直し、陳腐化した記述・重複・冗長な説明がないか見直すこと。** コンテキストを圧迫しないよう、価値の下がった記述は削除するか簡潔にまとめる。肥大化を優先して情報を積み増すだけにしない。
- 「アーキテクチャ」の節は無い（`docs/architecture.md` を作るときに考える）。

## ビルドとテスト

2026-11-11（WP-AUTO-01・02）から。名前と置き場は [DetailedDesign-names.md](docs/plan/detailed/DetailedDesign-names.md) §6・§7。

```bash
# th の型と UDP プロファイルを fk_ws/th_ref のコミットから取り出す（ホストで。th_ref を変えたら回し直す）
bash fk_ws/scripts/import_th.sh

# ss の型を fk_ws/ss_ref のコミットから取り出す（ホストで。ss_ref を変えたら回し直す）
bash fk_ws/scripts/import_ss.sh

# コンテナの中で colcon build ＋ 全試験（fk_ws/ から。ROS_DOMAIN_ID=78。10 だと test.sh が止める）
cd fk_ws && docker compose build && docker compose run --rm -e ROS_DOMAIN_ID=78 fk_robot bash scripts/test.sh

# 純関数だけならホストで（数秒）
python3 -B -m pytest -p no:cacheprovider -p no:anyio fk_ws/src/fk_auto/test
```

- `docker compose run --rm` は毎回 `colcon build` からやり直す（`build`・`install` はコンテナの中。約 50 秒）。初回の `docker compose build` は約 5 分
- 結合試験（`fk_ws/src/fk_sim/test/`）は `auto_runner` と `fake_th` を 1 つの pytest の中で起こして ROS 2 で通す。**本物の th とは th の 8-g の受け手が入ってから**

## 環境の癖・注意点

th-system・hve-system で踏んだもののうち、同じ道具（herdr／orca ＋ codex／opencode）を使う限りここでも踏むものだけを移した。
ROS 2・Docker の癖は 2026-11-11 に th-system から拾った（下）。アームの制御器のファームが決まったら、その道具の癖を両リポジトリの `CLAUDE.md` から拾って足す。

- **opencode は「完了」を報告してもコミットしていないことがある**（th-system 2026-09-20）。**完了報告を受けたら、まず `git log main..HEAD` と `git status` を見る。**
- **opencode に送る文に `!` を入れない。**`!` を打った時点で入力欄がシェルモードに切り替わり、依頼文がそのままコマンドとして実行される（`!=` も同じ。th-system 2026-10-07）。「でない」と言葉で書く。**`opencode --continue` は worktree ごとではなく全体で最後のセッションを開く**ので、止めたエージェントを戻すときは `opencode session list` で ID を見て `opencode --session <ID>` にする。
- **opencode の `/tmp` 許可プロンプトは、拒否し続けてはいけない。**変異チェックのバックアップと**復元**が両方 `/tmp` 経由だと、拒否すると復元だけ失敗して**変異が入ったままのファイルが残る**。一時ファイルは `.briefs/tmp/` を使わせ、それでも出たら「Allow always」で通し、**あとで作業ツリーを自分で確認する**。
- **opencode の無料枠（OpenCode Zen の Free）は、パケット数件で尽きて「Free limit reached」・12 時間待ちになる**（hve-system 2026-10-07）。尽きたら `orca terminal close` で止める（放置すると 12 時間後に勝手に再開し、引き継いだ作業とぶつかる）。**既定のモデルが提供終了になると、ブリーフを送っても何もせず止まる**（画面に「has been deprecated」）。`opencode models opencode` で使えるものを見て、`opencode -m opencode/<モデル>` で起動し直す。
- **エージェントが作業中の worktree で、自分の変異チェック（ファイルを壊して `cp` で戻す）を回さない。**戻すときに、そのあいだにエージェントが入れた修正をバックアップで上書きして消す（th-system 2026-10-01）。エージェントを待機させてから回すか、検証用に別の worktree を切る。
- **orca で作った worktree には gitignore 済みのもの（`.venv/`・`.briefs/` 等）が無い。**試験の環境は worktree 内で作り直す（または本体側の環境で worktree を指して回す）。`.briefs/tmp/` も作る。
- **orca で opencode の許可プロンプト（Allow once / Allow always / Reject）に答えるには、`orca terminal send --text $'\e[C'`（右矢印 1 回で Allow always）→ `--text $'\r'` → 確認画面で もう一度 `$'\r'`**（hve-system 2026-10-15）。`--enter` 付きの文字は入らない。
- **orca の新しいターミナル（`worktree create`・`terminal create`・`split`）が `connected: false` のまま opencode が起動しないことがある**（hve-system 2026-10-15。opencode の自動更新の直後）。Orca を起動し直したら直った。`orca worktree rm` はすぐには消えず、`git worktree list` に少し残る（`git worktree prune` で片付く）。
- **opencode の質問画面（選択肢つきの確認）は、ペインが低いと入力欄が画面外に出て、`herdr agent prompt` の文字が入らない**（hve-system 2026-09-28）。`herdr pane zoom <pane> --on` で広げ、`herdr pane read --source visible` で入力欄を確かめてから `herdr pane send-text` → `herdr pane send-keys <pane> Enter` で答える。終わったら `--off` で戻す。
- **既に opencode が動いているペインに `herdr agent start` を打たない。**`start` はシェルプロンプト待ちを期待するため、動作中のセッションに文字列を打ち込んで壊す。`herdr agent rename` だけで登録する。
- **別セッションへの `SendMessage` は、相手の許可モードがこちらと違うと相手側で保留になり、相手のユーザーが承認するまで届かない**（2026-11-01。orca で起動した th・hve は bypass だった）。保留の通知が来たら再送せず、ユーザーに相手のターミナルでの承認を頼む（ImplementationPlan §2.4）。
- **以下は th-system `CLAUDE.md` から、同じ道具（ROS 2 Humble・Docker compose・rclpy）なら踏むものを拾った**（2026-11-11）。
  - **`docker-compose.yml` は `fk_ws/` にある。**リポジトリ直下から `docker compose` を打つと `no configuration file provided` で落ちる。
  - **`set -u` のまま `source /opt/ros/humble/setup.bash` すると `AMENT_TRACE_SETUP_FILES: unbound variable` で落ちる**（`set +u` で囲む。`test.sh` はそうしてある）。
  - **`th_robot` コンテナはユーザーが実機作業中のことがある。**触らない。試験は本システムのコンテナで、ドメインを分けて回す。
  - **rclpy の `declare_parameter` は既定値の型で決まり、params ファイルの整数と小数を変換しない**（既定値 `[]` は `BYTE_ARRAY` になる）。params.yaml の値の型をノードの宣言に揃える。
  - `ros2 node list` はデーモンのキャッシュで古いことがある（`--no-daemon` でも取りこぼす）。一覧に出ないだけで死んだと判断しない。`pkill -TERM -f "ros2 launch ..."` は launch の親しか殺さず、子ノードが残る。ノードを `kill -9` で落とし続けると DDS の発見が壊れる。
- **ホストの pytest は、`~/.local` に入った anyio のプラグインが apt の古い pytest と合わず、起動の時点で `No module named '_pytest.scope'` で落ちる**（2026-11-11）。ホストで回すときは `python3 -B -m pytest -p no:cacheprovider -p no:anyio` にする。
- **Windows で `fk_ws/sim/sim_up.sh` を回すと、`python3` が Microsoft Store のスタブに当たり、終了コード 49（出力は「Python」だけ）で落ちる**（2026-11-26）。本物の Python へ渡す `python3` のラッパーを PATH の先頭に置いて回す。
- **Docker Desktop の更新後、`docker compose build` が `network.host` の許可（`additional privileges requested`）を求めて像を作らずに終わる**（2026-12-04。`COMPOSE_BAKE=false` でも同じ）。`test.sh` は `src` をマウントして `colcon build` し直すので、Dockerfile を変えていなければ古い像のままで試験は正しく回る。Dockerfile を変えたときは `docker build` で直接作る。
- **sim の th の Nav2 は PC が重いと立ち上がりきらず（`Managed nodes are active` が出ない）、そのまま確認を回すと全部の盤が `no_path` になる**（2026-12-04）。起動待ちで出なければ確認を始めずに起こし直す。
- **sim の th の像（`fk-sim-stack/th:latest`）は `sim_up.sh` が作り直さない。**`th_sim_ref` を上げたら、`fk_ws/sim` で `docker build -t fk-sim-stack/th:latest -f th_Dockerfile .` を自分で回す（2026-11-26、古い像のまま起こして `measure_link`・`venue_navigator` が無く、`/measure/status` の出し手が 0 だった）。DeepAI の worktree で作った像は本体には残らない。
- **`pkill -f <パターン>` は自分のシェルを殺すことがある**（パターンが自分のコマンドラインにマッチする。docker の中でもホストでも）。PID 指定で止める。
- **本システム（`ceiling_sensor: false`）の上昇は、昇降部がカメラモジュールの距離計の天井で判定し、カメラモジュールが繋がっていない・値が古いと `CEILING_STALE` で拒む**（hve `WP-LIFT-13`。配線済み・実機未確認）。**本システムが昇降機を上げるのは、お立会試験の仮の流れ（[Spec-arm.md](docs/plan/spec/Spec-arm.md) §5）だけ**にする（2026-12-06）。`state.goto` は最後の `goto` を `by`・`press` つきで残すので、**自分の `goto` の結果かは `by` と `press` で見分ける**（WP-ARM-05 で取り違えた）。
- **アームの制御器の USB シリアルを開くと ESP32 が再起動する**（pyserial で開く前に `dtr`・`rts` を False にしても。2026-12-07）。`FAULT` も消えて `BOOT` からになるので、動かしている最中や止めた理由を見たいときに開かない。
- **th-system と同じ PC の別コンテナから th のトピックを購読すると、一覧には出るのに 0 件しか届かない**（th-system 2026-10-26。th 側の IPC が private で、FastDDS が共有メモリで送るため）。受ける側を UDP だけにする（th `th_ws/scripts/vibe_measure/fastdds_udp.xml` を `FASTRTPS_DEFAULT_PROFILES_FILE` で渡す）。**th の実機が動いている間に試験を回すと、同じ `ROS_DOMAIN_ID` で混線する**（th-system 2026-09-23）。試験はドメインを分ける（本システムは 78）。
