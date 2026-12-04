# 仕様書 データベース(mydb)

作成日 2026-12-04 / 対象: 船舶機械部 スケジュール入力システムの PostgreSQL

関連ファイル(同じ docs フォルダー)
- `mydb_スキーマ全文.sql` … 表・索引・制約の SQL 全文
- `mydb_ER図.html` / `mydb_ER図.png` … ER 図(図版)
- 表の元定義: `..\sql\001_schema.sql`, `002_tasks.sql`, `003_vocab.sql`

---

## 1. 基本情報

| 項目 | 内容 |
|---|---|
| DBMS | PostgreSQL 17.12(zip 版・サービス未登録) |
| 置き場所 | E: ドライブ(USB 外付け SSD)の `E:\Users\塚田淳一\AI_TEST\PostgreSQL_Test\` |
| 稼働機 | DLD1404(Windows 11 Pro) |
| ポート / 待受 | 5433 / 127.0.0.1 のみ(他の PC からは直接つながらない) |
| 認証 | scram-sha-256。パスワードは `secrets\pgpass.conf`(`$env:PGPASSFILE`)に保管。**文書・メールに書かない** |
| DB 名 | mydb(サイズ約 12 MB) |
| クライアント | PowerShell 5.1 から Npgsql 4.1.13(`tools\NpgsqlClient.ps1`)。保守用に psql / Python(DLD1404 のみ) |
| 自動起動 | 入力サーバーの起動ラッパー(Run-InputServer.ps1)が `Ensure-Pg` で、止まっていれば `scripts\Start-PgTest.ps1` を実行して起動 |

### 1-1. ロール(権限)

| ロール | 用途 | 権限の要点 |
|---|---|---|
| postgres | 管理(通常は使わない) | スーパーユーザー |
| app_admin | 表の作成・保守・バックアップ | mydb の所有者 |
| app_rw | 入力サーバーが使う | 通常の表は読み書き。**履歴系(input_history, task_history, feedback)は追記のみ(UPDATE/DELETE 不可)** |
| app_ro | 参照専用(集計・確認用) | SELECT のみ |

---

## 2. ER 図

```mermaid
erDiagram
    excel_import_batch ||--o{ excel_tasks : "batch_id (FK・DBが保証)"
    projects ||--o{ input_history : "pjt (論理)"
    projects ||--o| project_state : "pjt (論理)"
    projects ||--o{ tasks : "pjt (論理)"
    projects ||--o{ excel_tasks : "pjt (論理)"
    tasks ||--o{ task_history : "task_id (論理)"

    projects {
        text pjt PK "製番(PJT_No.)"
        text name
        text owner "担当"
        date due "納期"
        date ordered "手配日"
        text lstat "台帳の状態"
        text office
        text ship
        text kind "区分"
        timestamptz first_seen
        timestamptz last_seen
        timestamptz closed_at
    }
    input_history {
        bigint id PK
        text pjt "UQ(pjt,ver)"
        int ver
        timestamptz at
        text user_name
        text ip
        text status
        date start_date
        date end_date
        text effort "大中小"
        date done_date
        text note "200字"
        jsonb chg
    }
    project_state {
        text pjt PK
        text state "none/drafting/confirmed"
        text confirmed_by
        timestamptz confirmed_at
    }
    tasks {
        bigint id PK
        text pjt "UQ(pjt,row_no)"
        int row_no
        text item
        text what "内容"
        text vendor "発注先"
        text qty
        text stat
        date start_date
        date end_date
        date ordered
        int ver
        text updated_by
        timestamptz updated_at
        boolean deleted
    }
    task_history {
        bigint id PK
        bigint task_id "UQ(task_id,ver)"
        text pjt
        int ver
        timestamptz at
        text user_name
        text action "create/update/delete"
        jsonb after
    }
    excel_import_batch {
        bigint batch_id PK
        timestamptz made "UQ"
        timestamptz imported_at
        int task_rows
        text note
    }
    excel_tasks {
        bigint batch_id PK
        int seq PK
        text src
        text pjt
        text pjt_name
        text pjt_stat
        text item
        text item2
        text what
        text who
        text vendor
        text qty
        text stat
        date start_date
        date end_date
        date ordered
    }
    feedback {
        bigint id PK
        timestamptz at
        text user_name
        text body
        text ip
    }
    vocab {
        text kind PK "what/vendor"
        text word PK
        text added_by
        timestamptz added_at
        boolean hidden
    }
    task_templates {
        text kind PK
        int seq PK
        text item
        text what
        int days
    }
    users {
        text name PK
        text role "member/admin"
        boolean active
        timestamptz created_at
    }
```

読み方
- 実線の「外部キー」は **excel_tasks.batch_id → excel_import_batch(ON DELETE CASCADE)の 1 本だけ**。
- それ以外の pjt / task_id による結び付きは**論理的なもの**(アプリが保証)。台帳の製番が消えても入力履歴が消えないよう、あえて外部キーにしていない。
- feedback / vocab / task_templates / users は他の表と結びつかない独立表。

---

## 3. 表の定義(全 10 表 + ビュー 1 + 試験用 1)

### 3-1. projects — 台帳(N船舶製番)の写し(206 行)
| 列 | 型 | 説明 |
|---|---|---|
| pjt | text **PK** | 製番(PJT_No.)。例 E26B0xxxxx |
| name | text | 件名 |
| owner | text | 担当 |
| due | date | 納期 |
| ordered | date | 手配日 |
| lstat | text | 台帳上の状態 |
| office / ship / kind | text | 営業所 / 船 / 区分 |
| first_seen / last_seen / closed_at | timestamptz | 初めて/最後に台帳で見た日時、消えた日時 |

更新元: 夜間更新が作る `projects.json`(伏せ版台帳から。**金額列は含まない**)。

### 3-2. input_history — 6 項目の入力履歴(追記のみ)
6 項目 = 状態・開始・終了・大中小・完了日・備考。
| 列 | 型 | 説明 |
|---|---|---|
| id | bigint **PK** | 連番 |
| pjt, ver | text, int **UQ** | 製番ごとの版番号(楽観ロック。食い違いは 409) |
| at | timestamptz | 入力日時 |
| user_name / ip | text | 入力者 / 端末 IP |
| status / effort / note | text | 状態 / 大中小(大・中・小)/ 備考(200 字) |
| start_date / end_date / done_date | date | 開始 / 終了 / 完了 |
| chg | jsonb | 変更した項目の記録 |

ビュー `input_current` = 製番ごとの最新版(現在値)。

### 3-3. project_state — 初期入力の状態
| 列 | 説明 |
|---|---|
| pjt **PK** | 製番 |
| state | `none`(未着手)/ `drafting`(入力中)/ `confirmed`(確定) |
| confirmed_by, confirmed_at | 確定者・日時 |

### 3-4. tasks — Web のスケジュール行(現在値)
| 列 | 説明 |
|---|---|
| id **PK** | 連番 |
| pjt, row_no **UQ** | 製番内の行番号 |
| item / what / vendor / qty / stat | 項目 / 内容 / 発注先 / 数量 / 状態 |
| start_date / end_date / ordered | 開始 / 終了 / 手配日 |
| ver / updated_by / updated_at | 版・更新者・更新日時(楽観ロック) |
| deleted | 論理削除フラグ |

### 3-5. task_history — スケジュール行の履歴(追記のみ)
id PK / task_id + ver UQ / pjt / at / user_name / action(create・update・delete)/ after(jsonb: 変更後の行)

### 3-6. excel_import_batch / excel_tasks — 担当 Excel の写し(夜間取り込み)
- excel_import_batch: 取り込み 1 回 = 1 行。batch_id PK、made(夜間更新データの作成時刻・**UQ=同じデータを二重に取り込まない**)、imported_at、task_rows、note。現在 1 回分。
- excel_tasks: 担当 Excel の Task シートの 1 行 = 1 行(現在 15,989 行)。PK は (batch_id, seq)。src(担当 Excel のどれか)、pjt、pjt_name、pjt_stat、item、item2、what、who、vendor、qty、stat、start_date、end_date、ordered。**読み取り専用の写し**で、Excel へは何も書き戻さない。

### 3-7. feedback — ひとこと(追記のみ)
id PK / at / user_name / body / ip。(at, user_name, body) が UQ(同じ内容の二重登録を防ぐ)。

### 3-8. vocab — 候補語(プルダウン)
| 列 | 説明 |
|---|---|
| kind **PK** | `what`(内容)/ `vendor`(発注先) |
| word **PK** | 候補語。**発注先の空白・全角空白は "_" に統一**(例 船舶_製造) |
| added_by / added_at | 追加者・日時 |
| hidden | true = 候補から除外(管理者のみ操作) |

### 3-9. task_templates / users(未使用・将来用)
- task_templates: 区分ごとのスケジュール雛形(kind, seq, item, what, days)。
- users: 利用者名簿(name, role=member/admin, active, created_at)。現在の管理者は 塚田・宗野(アプリ設定側)。

### 3-10. t_test — 接続試験用(業務に無関係)

---

## 4. 索引・制約

- 索引 20、制約 25(PK・UQ・CHECK・NOT NULL 等)。全文は `mydb_スキーマ全文.sql`。
- 外部キーは excel_tasks.batch_id → excel_import_batch のみ(CASCADE)。
- 主な UQ: input_history(pjt, ver)、tasks(pjt, row_no)、task_history(task_id, ver)、excel_import_batch(made)、feedback(at, user_name, body)。
- CHECK の例: effort ∈ {空,大,中,小}、ver ≧ 1、state ∈ {none,drafting,confirmed}、action ∈ {create,update,delete}、note の長さ ≦ 200。

## 5. 現在の件数(2026-12-04)

| 表 | 行数 |
|---|---|
| projects | 206 |
| excel_import_batch | 1 |
| excel_tasks | 15,989 |
| input_history / project_state / tasks / task_history | 0(本番入力はこれから) |
| vocab / feedback | 試験データのみ |

## 6. データの正本と書き込み方針(第 1 段階)

| データ | 正本 | DB の位置づけ |
|---|---|---|
| 6 項目の入力 | `history.jsonl`(追記専用ファイル) | 二重書き込み。DB 書込失敗はログに残し、`Db-Reconcile` で後から追い付く |
| tasks / task_history / project_state / vocab | **DB のみ** | 正本 |
| 台帳・担当 Excel | 各 Excel(**読み取り専用**) | projects / excel_tasks は写し。Excel へ書き戻さない |

DB が止まっても入力画面は history.jsonl で受け付ける(DB 依存の機能だけ縮退)。

## 7. バックアップ・復旧

- `scripts\Backup-PgTest.ps1`: pg_dump(カスタム形式)+ ロール(globals)。ダンプの目次を検査。世代は日次 7・週次(日曜)4・月次(1 日)12。`-CopyTo` で別の場所(NAS 等)に複製可。
- `scripts\Restore-PgTest.ps1`: 復旧。
- 起動 `Start-PgTest.ps1` / 停止 `Stop-PgTest.ps1` / 初期化 `Initialize-PgTest.ps1`。
- **注意**: 稼働が E: の USB SSD に依存。抜け・省電力切断に注意。バックアップを別の場所にも置くこと(未設定なら要対応)。

## 8. 運用上の注意と未決事項

- Npgsql 4.1.13 は保守終了版。PostgreSQL 17 への接続は動作確認済みだが、将来は更新を検討。
- 3F-RPA へ移す場合は PostgreSQL と Npgsql の DLL のみ(Python は入れない方針)。手順は `README_移行手順書.md`。
- 再起動後の自動起動は設定済みだが、**実際の再起動試験は未実施**。
- 夜間取り込み(Import-PersonalToDb.ps1)は 2026-12-04 に自動化済み(タスク `DB取込_夜間更新後`、毎日 01:05)。初回の夜間実行(12/05)の結果は未確認。
- 本番入力の開始前に、projects の更新方法(夜間に projects.json を作る)を確定する必要あり。
