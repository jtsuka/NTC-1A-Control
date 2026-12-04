# 仕様書 ローカル Web サーバー(入力サーバー v2.4)と夜間取り込み

作成日 2026-12-04 / DB の仕様は `仕様書_データベース(mydb).md` を参照

---

## 1. 目的と全体像

N船舶製番(台帳)と担当者別スケジュール Excel を**読み取り専用**で見て、担当者が案件ごとの入力(6 項目・スケジュール行)を Web で行えるようにする。**Excel には何も書き戻さない**(「Web シートへ書く案」は却下済み。入力は Web サーバー側(ファイル+DB)にだけ保存する)。

```mermaid
flowchart LR
  subgraph NIGHT["夜間 00:20 夜間更新タスク"]
    N["N船舶製番 コピー"] --> R["Run-ShipDemoNightly.ps1"]
    E["担当Excel 4本 コピー"] --> R
    R --> P["personal.json と 仕事量.html と 伏せ版.xlsx"]
    R --> PJ["projects.json 金額なし"]
  end
  P -->|公開| SH["共有フォルダ 企画室 塚田Work"]
  PJ --> IS
  P -->|"01:05 自動取込 Import-PersonalToDb"| DB[("PostgreSQL mydb")]
  subgraph PC["DLD1404"]
    IS["入力サーバー 8780<br/>Start-InputServer.ps1"] <--> DB
    IS --> H["history.jsonl 正本"]
  end
  U["担当者のブラウザ<br/>dld1404:8780"] <--> IS
  IS -->|通知メール| OL["Outlook 塚田と宗野"]
```

## 2. 構成

| 項目 | 内容 |
|---|---|
| 実装 | PowerShell 5.1 の HttpListener(追加ソフト不要)。Python は使わない |
| 本番の場所 | `C:\HPDB\InputServer\`(VERSION.txt = InputServer 2.4) |
| 起動 | タスク `入力サーバー`(起動時+ログオン時)→ `Run-InputServer.ps1`(非表示ラッパー)→ `Start-InputServer.ps1`。落ちたら再起動。`data\STOP` ファイルがあるとラッパーが終了コード 10 で止まる |
| 待受 | ポート 8780(urlacl+ファイアウォール許可済み)。アドレス: http://dld1404:8780/ |
| DB 接続 | `tools\NpgsqlClient.ps1`、pgpass.conf、ポート 5433。ラッパーの `Ensure-Pg` が DB 停止時に自動起動 |
| 試作・試験 | `E:\Users\塚田淳一\AI_TEST\入力サーバー試作\`(試行は 8790/8791。本番 8780 には触らない) |
| 旧版バックアップ | `_backup_20261204_1030_v1.3`、`_1121_v2.1`、`_1141_v2.2`、`_1150_v2.3` |

### 2-1. ファイル
- `Start-InputServer.ps1`(約 840 行): サーバー本体
- `Run-InputServer.ps1`: 起動ラッパー(DB 起動確認+サーバー起動+再起動)
- `web\`: home.html(トップ)/ person.html(担当ページ)/ case.html(案件ページ)/ ledger.html(一覧)/ log.html(履歴・通知設定)/ index.html(簡易入力)
- `data\`: history.jsonl(入力の正本)、projects.json(+.good)、notify.json / notify_state.json / notify.log、current.json、server.log、run.log、backup\

## 3. 画面(URL)

| URL | 内容 |
|---|---|
| `/` | トップ(ハブ)。「全体の仕事量」「N船舶製番の一覧」「履歴・通知」と、担当名のボタン(案件数・初期入力待ち・納期超過) |
| `/workload` | 全体の仕事量(夜間更新が作る `船舶製番_仕事量.html`)。「トップへ戻る」バーを差し込んで表示 |
| `/ledger` | N船舶製番の一覧(台帳+Web 入力を合わせて表示、絞り込み・検索) |
| `/p/<担当名>` | 担当ページ。自分の案件の一覧と入力の入口 |
| `/c/<製番>` | 案件ページ(6 項目+スケジュール行)。`?add=1` で「行追加」から開始 |
| `/log` | 入力履歴・ひとこと・通知の設定(塚田・宗野向け) |
| `/simple` | 簡易入力画面(旧来の 6 項目) |

各ページ左上の「トップ」で戻れる。

## 4. API

共通: 変更系(POST)は `X-Requested-With: input-ui` ヘッダー必須。

| パス | メソッド | 内容 |
|---|---|---|
| `/api/health` / `/api/db-health` | GET | 生存確認 / DB 接続確認 |
| `/api/projects` | GET | 案件リスト・状態の選択肢・大中小・管理者 |
| `/api/ledger` | GET | 一覧用(台帳+入力+スケジュール件数) |
| `/api/person` | GET | 担当ページ用 |
| `/api/case`, `/api/case-ref` | GET | 案件ページ用(手配日を含む)/ 参考情報 |
| `/api/tasks` | GET / POST | スケジュール行の取得・追加・更新・削除(版が違うと 409) |
| `/api/vocab` | GET / POST | 候補語の取得 / 追加・非表示(管理者 塚田・宗野のみ) |
| `/api/save` | POST | 6 項目の保存(history.jsonl+DB。版が違うと 409) |
| `/api/inputs`, `/api/history-all` | GET | 現在値 / 全履歴 |
| `/api/feedback-list` | GET | ひとこと一覧 |
| `/api/notify` | GET / POST | 通知設定 |

## 5. 入力の動き

1. 6 項目(状態・開始・終了・大中小・完了日・備考 200 字)は `/api/save` で保存。
   - 正本 `data\history.jsonl` に**追記** → DB `input_history` に書込(失敗してもサーバーは続行し、`Db-Reconcile` で後から追い付く)。
   - 版番号(ver)で競合検出。他の人が先に更新していれば 409。
2. スケジュール行は `/api/tasks`。DB の `tasks` / `task_history` のみ(DB 停止時は保存不可のメッセージ)。
3. 候補(プルダウン)= 担当 Excel の実績(5 回以上使われた語・数量は 20 以上の数値)+ `vocab`(hidden を除く)− hidden。
4. 保存後、新しい「内容」「発注先」は `vocab` に自動登録(Register-NewWords)。
5. 発注先の空白・全角空白は "_" に統一(候補・保存・管理者追加すべて)。
6. 金額は扱わない(画面に注意書きあり)。

## 6. 夜間のオリジナル Excel データ取り込み

### 6-1. 夜間更新(タスク `船舶デモ_夜間更新_0020`、毎日 00:20)
`C:\HPDB\ShipDemoNightly\Run-ShipDemoNightly.ps1`

| 段階 | 内容 |
|---|---|
| 入力 | N船舶製番.xlsm(コピー)と 4 担当の Excel(コピー)。**元ファイルは開かず、コピーを読む** |
| 1/4 | `read_personal.py --no-nippo` で担当 Excel の Task シートを読み、`_personal\personal.json` を作成 |
| 2〜4/4 | `build_*.py` で仕事量ページ・検索ページ・伏せ版台帳(金額列なし)を作成 |
| 公開 | 共有 `\\192.168.0.35\disk\企画室\塚田Work` へ公開。入力サーバーの `projects.json`(伏せ版台帳から `make_projects.py` で生成、金額なし)もここ |
| 失敗時 | メール通知。`last_result.json` に結果 |

N船舶製番の読み取り元: シート PJT(テーブル PJT_skd 約 9,800 行 × 41 列。キー PJT_No.=16 列目、担当=18、担当 2=19)。金額列は存在するが**取り込まない**。

### 6-2. DB への取り込み(`試行\Import-PersonalToDb.ps1` / `tools\import_personal.py`)
- `personal.json` を `excel_import_batch`(1 回 1 行)+ `excel_tasks`(15,989 行)へ。`made`(データ作成時刻)が UQ のため**同じデータは二重に取り込まれない**。
- `projects`(台帳の写し 206 行)は projects.json を元に更新。
- **2026-12-04 12:38 に自動化済み**: タスク `DB取込_夜間更新後`(毎日 01:05。夜間更新の締切 01:00 の後)が `C:\HPDB\InputServer\Import-PersonalToDb.ps1` を実行。夜間更新のスクリプトには触れていない(夜間が失敗しても、取り込みは前回のデータで「何もしません」になるだけ)。結果は `C:\HPDB\InputServer\data\import.log`。取り込みは 14 世代保持。
- `projects` は入力サーバー自身が projects.json の更新を 5 分ごとに見て DB へ同期する(取り込みタスクの対象外)。

### 6-3. 夜間更新と入力サーバーの独立性
夜間更新はトップページのリンク追加後も従来どおり動く(テンプレートは「N船舶製番の一覧 →」リンクを追加したのみ。バックアップあり)。入力サーバーが止まっていても夜間更新は成功する。

## 7. 通知とバックアップ

| 項目 | 内容 |
|---|---|
| 通知(`data\notify.json`) | 有効、60 分間隔、宛先 塚田・宗野、静穏時間 20:00〜07:00、日報 08:00、ひとこと本文は載せない。baseUrl = http://dld1404:8780/ |
| 入力のバックアップ | `Daily-Backup`: 共有の BackupShare に日付フォルダーで保存、**30 日より古いものは削除** |
| DB のバックアップ | `Backup-PgTest.ps1`(日次 7 / 週次 4 / 月次 12 世代)。タスク化・別場所への複製は未確認 |

## 8. 安全策

- Host ヘッダー・IP 許可リスト(192.168.0.*)。ローカル(127.0.0.1)以外の外部公開なし。
- 変更系は `X-Requested-With: input-ui` 必須。管理操作は管理者名(塚田・宗野)のみ。
- 履歴は追記のみ(DB は app_rw でも UPDATE/DELETE 不可)。
- 競合は版番号で検出(409)。DB 停止時は history.jsonl のみで 6 項目入力を継続。
- パスワード類は secrets に分離し、ログ・文書に出さない。

## 9. 運用

| 操作 | 方法 |
|---|---|
| 状態確認 | http://dld1404:8780/api/health、`Get-ScheduledTask 入力サーバー` |
| 再起動 | `data\STOP` を置いてラッパーを止め、`Start-ScheduledTask 入力サーバー` |
| ログ | `data\server.log`、`data\run.log`、`data\notify.log` |
| 更新 | 試作フォルダーで試験 → バックアップ(`_backup_日付`)→ 本番へコピー。本番変更はユーザーの明示指示で |

## 10. 既知の課題・未決事項

1. **2026-12-04 昼、11:50 の再起動後にラッパーが落ち(タスク結果 0xC000013A)、サーバーが孤立して再起動保護が効かなかった。12:28 に再起動して復旧。原因は不明。継続稼働を要確認。**
2. 夜間更新(12/04 00:20)は、`船舶製番_検索.html` を公開できず status = failed(ファイルがロックされていた)。仕事量.html・伏せ版.xlsx は公開済み。
3. DB 取り込みは自動化済み(01:05)。初回の夜間実行(12/05 01:05)の結果は未確認。projects.json の本番生成スケジュールは未確定。
4. 稼働が E: の USB SSD に依存。再起動後の DB 自動起動は実機の再起動試験が未実施。
5. Npgsql 4.1.13 は保守終了版。
6. 発注先の表記ゆれ(船舶製造 / 製造部 / 資材部 など)の統一は未実施。
7. 3F-RPA への移設は PostgreSQL+Npgsql DLL のみ(Python なし)の方針。実機未試験。
8. 本番の入力はまだ始まっていない(入力系の表は 0 行)。担当向け案内と聞き取り(宗野部長宛メール)待ち。
