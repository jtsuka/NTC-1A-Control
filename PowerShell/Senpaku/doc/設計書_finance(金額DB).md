# 設計書 金額の DB(finance)M1

作成日 2026-12-04 / 状態: 試験用 DB(`mydb_authtest`)に作成済み・自動試験 46 件合格。**本番 mydb には適用していない。実際の金額は一切入れていない(ダミーのみ・試験後に削除)。**

関連ファイル(`E:\Users\塚田淳一\AI_TEST\入力サーバー試作\認証試作\`)
- `sql\007_finance.sql` … 表・トリガー・ビュー・権限の SQL(何度流しても安全)
- `Setup-FinanceTest.ps1` … ロール `app_fin` の作成+SQL の適用
- `Test-Finance.ps1` … 自動試験(46 件)

## 1. 設計の原則

| 原則 | 具体策 |
|---|---|
| 金額は、金額専用の場所にだけ置く | 別スキーマ `finance`。既存の表(projects・tasks など)には**金額の列を足さない** |
| 見える人を DB で限る | 専用ロール `app_fin` だけが読み書きできる。`app_rw`(入力サーバー)・`app_ro`(参照)には**権限なし** |
| 誰が・いつ・何を変えたか必ず残す | 変更履歴をトリガーで自動記録(追記のみ)。**変更者のログイン ID がないと変更を拒否する** |
| 同時編集で上書きしない | 版(ver)を、更新のたびに DB が自動で進める |
| 台帳とずれない | 金額は、台帳の写し(`public.projects`)・Web の Task(`public.tasks`)に**外部キーでひもづく**(台帳にない製番には入れられない) |
| 計算値は保存しない | 仕入金額(=数×単価)・利益額・利益率は**ビュー**で計算する |

## 2. 全体図

```mermaid
erDiagram
    projects ||--o{ project_amount : "pjt (外部キー)"
    tasks ||--o| task_price : "task_id (外部キー)"
    amount_kind ||--o{ project_amount : "kind (外部キー)"
    project_amount ||--o{ amount_history : "トリガーが記録"
    task_price ||--o{ amount_history : "トリガーが記録"

    amount_kind {
        text code PK
        text level "project/task"
        text label "営業金額 など"
        text origin "input/derived/unknown"
    }
    project_amount {
        text pjt PK
        text kind PK
        numeric amount
        int ver
        text source "web/excel/dummy"
        text updated_by
        timestamptz updated_at
    }
    task_price {
        bigint task_id PK
        numeric qty
        numeric unit_purchase "仕入単価"
        numeric unit_internal "社内単価"
        numeric sales_cost "営業原価"
        numeric list_price "M定価"
        numeric purchase_rate "仕入掛け率"
        int ver
        text source
        text updated_by
    }
    amount_history {
        bigint id PK
        timestamptz at
        text user_id "変更したログインID"
        text action "insert/update/delete"
        text tbl
        jsonb before
        jsonb after
    }
```
(`projects`・`tasks` は既存の public スキーマの表。`projects`・`tasks` の側には、金額の列を足していない。)

## 3. 表の定義

### 3-1. finance.amount_kind(金額の種類・8 種類)
Excel の列名に対応する。`origin` は、Excel で「入力」しているのか「計算」しているのかを示す。**今は全て unknown(未確認)**。確認後に更新する(確認事項 §8)。

| code | 表示名 | 出どころ(Excel) |
|---|---|---|
| sales_amount | 営業金額 | N船舶製番 PJT・担当 PJT |
| purchase_amount | 仕入金額 | 同上 |
| internal_amount | 社内金額 | 担当 PJT |
| eval_amount | 評価金額 | 担当 PJT |
| sales_cost | 営業原価 | 同上 |
| purchase_cost | 仕入原価 | 同上 |
| internal_cost | 社内原価 | 担当 PJT |
| eval_cost | 評価原価 | 担当 PJT |

### 3-2. finance.project_amount(案件ごとの金額)
- 主キー `(pjt, kind)` = 案件×種類で 1 行。金額 `numeric(15,2)`(桁あふれは拒否)。
- `pjt` は `public.projects` への外部キー(削除は制限)。`kind` は種類マスタへの外部キー(level が 'project' のものだけ)。
- `ver`(版)・`updated_by`・`updated_at` は更新のたびに自動で進む。`source` = web / excel / dummy(出所。仮運用の突き合わせで使う)。

### 3-3. finance.task_price(Task ごとの単価)
- 主キー `task_id`(`public.tasks` への外部キー)。**単価のある Task は消せない**(外部キーで保護)。
- 仕入単価・社内単価・営業原価・M 定価・仕入掛け率(0〜10)・数量(0 以上)。数量は、単価の計算に使う数値としてここに持つ(`tasks.qty` は文字列のため)。

### 3-4. finance.amount_history(変更履歴・追記のみ)
- 変更のたびに、**トリガー**が `user_id`(ログイン ID)・操作・変更前・変更後(JSON)を記録する。
- `app_fin` は**読むだけ**。更新・削除・直接の追加は、権限で拒否される(試験済み)。

### 3-5. ビュー(計算値)
| ビュー | 内容 |
|---|---|
| finance.v_task_amount | Task ごと: 仕入金額 = 数 × 仕入単価、社内金額 = 数 × 社内単価 |
| finance.v_project_summary | 案件ごと: 営業金額・仕入金額・社内金額・評価金額、**利益額 = 営業金額 − 仕入金額、利益率 = 利益額 ÷ 営業金額**(Excel の「集計」と同じ式)、Task の仕入金額の合計(突き合わせ用) |

## 4. 権限

| ロール | finance | public(既存の表) |
|---|---|---|
| app_fin(金額専用) | 金額の表: 読み書き / 履歴: 読むだけ / ビュー: 読む | 台帳・Task を**読む**(外部キーと一覧に必要)。操作記録(audit_log)に**追記**。**users(パスワードのハッシュ)・入力履歴・再設定コードは読めない** |
| app_rw(入力サーバー) | **なし**(スキーマにも入れない) | 従来どおり |
| app_ro(参照) | **なし** | 従来どおり |
| app_admin(所有者・保守) | 所有者(バックアップ・保守) | 従来どおり |

**注意**: app_admin は所有者なので、金額を読める。DB のバックアップ(app_admin の pg_dump)には、金額が**含まれる**(試験で確認)。→ M4 で、バックアップの暗号化と保管先の制限が必須。

## 5. API からの使い方(M3 で作る)

金額の API は、別の入口(`/fin/...`)で、**金額専用の接続(app_fin)**を使う。変更するときは、同じトランザクションで変更者を渡す。

```sql
BEGIN;
SELECT set_config('finance.user', 'morimoto', true);   -- ログインID(セッションから取る。画面の入力ではない)
UPDATE finance.project_amount SET amount = 1200000, updated_by = 'morimoto' WHERE pjt = '…' AND kind = 'sales_amount' AND ver = 1;  -- 版が違えば 0 行 → 409
COMMIT;
```
- 変更者を渡さないと、DB が拒否する(28000)。
- 閲覧も、`audit_log` に `fin-view` として記録する(M3)。

## 6. 試験(46 件・すべて合格)

| 分類 | 内容 |
|---|---|
| 権限 | app_rw・app_ro は、金額の表・ビューを読めず、入れられない(14 件)。app_fin は users・入力履歴・再設定コードを読めない |
| 履歴 | 変更者 ID なしは拒否。insert・update(変更前後)・delete が記録される。履歴は書き換え・削除・直接追加ができない |
| 制約 | 未登録の種類・台帳にない製番・桁あふれ・不正な出所・重複・掛け率の範囲外・負の数量を拒否 |
| 計算 | 仕入金額(5,000)・社内金額(6,000)・利益額(500,000)・利益率(0.4167)・Task 合計が正しい |
| 保護 | 単価のある Task は消せない。app_fin は操作記録に追記のみ。バックアップに finance が含まれる |

## 7. 作っていないもの(後の段階)

| 項目 | 理由 |
|---|---|
| 見積・発注・注文書・日報の表 | 要件(様式・使い方)が未確定。M5 より後 |
| Excel の金額のスナップショット(突き合わせ用) | 仮運用(M5)で、実際の金額を比べるときに作る |
| 行ごとの権限(担当本人だけ見える等) | 現在の方針は「部員全員が見える」。API 側で判定する(M2)。DB の行レベルセキュリティは、必要になったら検討 |
| `origin`(入力/計算)の確定 | Excel の確認が必要(§8) |

## 8. 確認したいこと

1. **金額のうち、Excel で入力している項目と、計算している項目**(営業金額・仕入金額・各原価)。たとえば、案件の仕入金額が Task の仕入金額の合計なら、案件の金額は保存せず、ビューで計算するほうがよい。
2. **金額を変更できる人**(担当本人のみ / 部員全員 / 管理者のみ)。M2 で必要。
3. 金額の単位(円の整数か、小数があるか)。いまは小数 2 桁まで持てる。

## 9. 作り直し・戻し方

- 試験用 DB の作り直し: `Setup-AuthTestDb.ps1 -Recreate`(mydb をコピーし、認証と finance を作り直す)。
- finance だけ消す: `DROP SCHEMA finance CASCADE;`(試験用 DB のみ。本番には作っていない)。
- ロール `app_fin` は、クラスター共通のロール(mydb には権限なし)。パスワードは `secrets\pgpass.conf` にあり、文書・メールには書かない。
