# TC106 Decisions and Corrections

**Purpose:** Preserve important conclusions and, especially, corrections so an AI or developer does not reintroduce superseded interpretations.

## 2026-12-02 — GUI v4.0 を実機に載せた結果、ログの時刻ジャンプ(rxlog v3.6.1)

### 決定(塚田さん、2026-12-02)
1. GUI に利用者モード(既定)と保守モードを置き、`--maint` または MENU で切り替える(通信とログは止めない)。
2. EXIT は廃止し、MENU に「再起動」「電源断(SHUTDOWN)」を置く。どちらも、ログを閉じてから OS コマンドを呼ぶ。
3. 日本語フォントは `Pi/install_jp_font.sh` で入れる。無ければ英語表記になる。段階1の送信は CH1 のみ(CH2 は「未接続(デモ)」)。

### 実機で確認できたこと(Pi Zero 2 W、2026-12-02、CONFIRMED)
- pull 後、`v4.0.0-beta` が起動し、画面の日本語、利用者/保守の両モード、RESET と SENS ADJ の確認ダイアログ(15 秒の自動キャンセル)を確認(写真)。
- MENU の「再起動」: 旧ログが `NOTE,REBOOT` → `STOP` で終わり、新ログに `PREV_LOG_NO_STOP` が出ない。
  一方、SSH からの `sudo reboot` では STOP が残らず、新ログに `PREV_LOG_NO_STOP` が出た(検出機能の動作確認にもなった)。
- MENU の「電源断」: 旧ログが `NOTE,SHUTDOWN` → `STOP` で終わり、電源投入後の新ログに `PREV_LOG_NO_STOP` が出ない。
  `systemctl poweroff` はユーザー `ntc` の権限で通った(UNRESOLVED E1 を閉じる)。
- 保守モードの `TENS ADC` は受信フレーム(例 `00 00 00 02 10 7F`)から 0x10×10+0x02=162 と一致(DERIVED)。
  `COUNT` は実機の弾み車を手で回したときの戻り値(塚田さんの説明)。RESET 後の挙動は未確認。

### 訂正: ログの時刻が途中で飛ぶ(旧: wall_time は信頼できる / 新: RTC 無しでは NTP 後に飛ぶ)
- 旧解釈: ログの `wall_time` は実時間。
- 新しい証拠: 電源断後の新ログで、`STATUS`(mono 0.823 s、wall 20:14:56.261)の次の `SUMMARY`(mono 60.036 s)が wall 20:17:36.709。
  mono は 59.2 s しか進んでいないのに、wall は約 160 s 進んだ。差は約 +101 s(DERIVED)。`uptime -s` は 20:16:05 で、START(20:14:55)より後。
  電源断(20:14:23)から START まで約 32 s で、GUI の起動までの時間と一致する。
  同日の結果は `timedatectl` の `RTC time: n/a`、`System clock synchronized: yes`。
- 訂正後の結論: RTC の無い Pi は、起動直後は前回の電源断の時刻付近から数え、NTP が合うと時刻が飛ぶ(DERIVED)。
  同じ現象は 2026-11-28 の tailscale `time-jumped` の件と整合する。ネットワークの無い現場では飛ばずに、ずれたまま残る可能性が高い。
  ログのファイル名(`rxlog_YYYYMMDD_HHMMSS`)も、起動時の時刻で付くため、古い日付になりうる。
- これが「ログが残らなかった」の原因かは UNRESOLVED(HYPOTHESIS: 日付違いのファイル名で見つけにくい)。
- 対応(rxlog v3.6.1): 時刻が 1 秒以上飛んだら `NOTE CLOCK_STEP +101.2s ...` を残す。START 行に `time_sync=yes/no/n/a`、
  SUMMARY/STOP に `clock_steps=N`(1 回以上のとき)。時間差の解析には `mono_s` を使う。根本対策の RTC モジュールは UNRESOLVED E7。

### 追記(同日夜): v3.6.1 と再起動後の画面(CONFIRMED)
- rxlog v3.6.1 を実機に載せた(PR #13、main = `2047bac`)。START 行に `time_sync=no`、約 67 秒後に `NOTE CLOCK_STEP +12.7s ... time_sync=yes`、
  以降の SUMMARY に `clock_steps=1`。電源断のときは +101 s、再起動のときは +12.7 s で、差は電源が切れていた時間の長さ(DERIVED)。
- 再起動後の画面(写真): `CH1 RX OK`、`時刻 同期`、保守モードで `TENS ADC 1023`(ADC の最大値。センサー状態は UNRESOLVED)。マウスカーソルが見える(E8)。
- GUI v4.0.1-beta: E8(カーソル非表示)と E9(音声ドライバを dummy)。実機確認は UNRESOLVED。
- GUI v4.0.2-beta(2026-12-03、塚田さんの指示): E11 = 利用者モードに「最後の操作」の行を追加。実機確認は UNRESOLVED。
- 利用者マニュアルと保守作業者マニュアルを作成した(Claude の Docs、2026-12-02)。内容はこのリポジトリの docs と GUI のコードに合わせてある。
  実機で挙動が分かったら、docs と同時にマニュアルも更新する。

### 残る未確定
E2〜E7、E10(`TC106_UNRESOLVED.md` の Priority E)。E8/E9 は v4.0.1 の実機確認待ち。

---

## 2026-11-28 — Wi-Fi: "second 2.4 GHz access point" was the same router

### Previous interpretation

The WIFI SETUP list showed `IODATA-1a4714-2G` stronger than the connected SSID, so another
2.4 GHz access point in the house (possible interference, possible better connection target)
was suspected during the session.

### New evidence

`nmcli` BSSID listing: all entries share the address prefix and differ only in the last byte;
the operator states the router (Buffalo WSR-5400XE6) was given the old I-O DATA SSID for
compatibility. The router's wireless settings page confirmed a migrated-settings SSID.

### Corrected conclusion

All visible SSIDs (including the hidden one) come from one router; there is no second access
point and no sign of a crowded channel. The interference hypothesis is withdrawn. The old
SSID was disabled by the operator on 2026-11-28; the router then re-selected its 2.4 GHz
channel (9 → 5, channel setting is "auto"), so channel fixing is not a priority. The list's dBm
in WIFI SETUP is an approximation from percent; WIFI SCAN's value is the one to compare.

### Remaining unresolved

Day-long stability (`UNRESOLVED.md` D8); whether height or channel contributed more to the
6-7 dB gain.

---

## 2026-11-28 — Pi GUI documentation gap, and what the GUI line has decided

### Previous incomplete state

`TC106-Doc/CURRENT_SYSTEM_STATUS.md` §1 listed Pi GUI v2.4 / Pi communication v1.3.4 as the
only Pi software, and nothing under `docs/` mentioned the GUI beta line, although the tree
already holds v2.6 and v3.6-v3.9.

### Evidence

- Git tree (`main` @ `9085370`, branch `claude/gui-v3-9-wifi-setup`): GUI v2.6, v3.6 (two
  files), v3.7, v3.8, v3.9; serial/log modules v3.6-beta.
- Bench Pi launcher `/home/ntc/start_ntc_gui.sh` starts `ntc_pygame_ui_v3_7_beta.py`
  (operator-supplied shell output, 2026-11-25 / 26).

### Recorded decisions (none changes the Direction-A/B protocol path)

1. **Label:** the GUI shows **TENS ADC**, not "ACTUAL TENSION" (decided 2026-11-23, v3.6
   design document §5). It is a 0..1023 ADC count; do not add a gf unit before calibration.
   Do not reintroduce the old label.
2. **Operator-support features** requested by the operator, all outside the control path:
   REBOOT (Pi only, behind a confirmation dialog), WIFI SCAN (read-only), WIFI SETUP (writes
   only a NetworkManager profile; password never logged). Keep them that way.
3. **Wi-Fi conclusion for the bench Pi:** the earlier drops are attributed mainly to weak
   signal (-77 dBm, `tx failed` 5099 → -41 dBm, 0 after moving) — DERIVED, not final.

### Deviation noticed, not decided

The v3.6 plan said the Pi serial / log / GUI modules bump together. v3.7-v3.9 bumped the GUI
only. Two different `ntc_pygame_ui_v3_6_beta.py` files exist. Both are listed as open items
(`TC106_UNRESOLVED.md` D1, D2); do not assume either was settled.

### Affected documents

`TC106-Doc/CURRENT_SYSTEM_STATUS.md` (§1 Pi rows, new §7), `docs/TC106_UNRESOLVED.md`
(Priority D), `docs/AI_PROJECT_CONTEXT.md` (pointer).

---

## 2026-09-09 — Direction-B topology correction

### Previous incorrect/insufficient interpretation

“Direction-B is one shared return line” was interpreted too broadly, leading to the possibility that Main CH1 and CH2 might not have independent physical receive paths.

### Evidence

- Main Controller PC-1348 circuit diagram shows separate `ch1糸長入力` and `ch2糸長入力` receive circuits/PIC paths.
- Main ASM has independent `rx_ch1` / `Data_110bps_1` and `rx_ch2` / `Data_110bps_2` receive processing.
- Interface-board material has one `TC_TX_REP` return net for the board/group and note `RX CN4のみ結線`.

### Corrected decision

The two statements describe different hierarchy levels:

- CH1 and CH2 are physically independent at the Main Controller.
- Multiple TC106 units **within each CH group** share that group's Direction-B return bus.

Therefore:

```text
CH1 group shared return -> Main CH1 -> Data_110bps_1 -> windlen1_*
CH2 group shared return -> Main CH2 -> Data_110bps_2 -> windlen2_*
```

Do not say “Direction-B is globally one line across CH1 and CH2.”

### Still unresolved

Whether the actual machine physically contains two identical interface-board instances (CH1 and CH2) has not yet been directly verified. Treat this as a strong topology hypothesis pending physical/documentary confirmation.

---

## 2026-09-09 — Received-value display correction

### Superseded interpretation

“The old Main receives and stores actual values but does not use them in normal display.”

### New source finding

The dedicated `disp_ten` / `disp_len` mode setters are unreachable, so those dedicated modes remain dead. However, received wound-length change handling can set `ten_set` and call `Disp_set`; a normal executable display path exists and selects received wound-length data including `windlen2_0` under the relevant state.

### Corrected decision

Use this wording:

> Dedicated actual-tension/wound-length display modes are dead code, but a separate live path exists that can reflect received wound-length data on the 7-segment display.

Do not return to the blanket statement that the old Main never displayed received values.

---

## 2026-09-03 — `tx_enable` classification

Historical `tx_enable` gating was added during communication/noise investigation. It is not currently supported as original TC106 protocol behavior by the primary source hierarchy.

Decision: formal target is **Original Continuous Direction-B**. Keep `tx_enable`-gated behavior classified as experimental/test history unless primary evidence changes this conclusion.

---

## Decision-recording rule

For future corrections include:

1. old interpretation,
2. new evidence,
3. corrected decision,
4. remaining uncertainty,
5. affected implementation/test documents.

## 2026-11-28 — REBOOT: close the evidence log before the reboot command (v3.9.2)

旧解釈: REBOOT後はSIGTERMでGUIが正常終了し、CSVに `STOP` が残る。
新しい証拠: 実機v3.9.1で CSV は `NOTE,REBOOT` で終わり `STOP` なし。journalでは 18:13:22 に
logind が再起動を開始し同時に GUI のセッション(session-1.scope)を停止。`pkill -TERM` 単体では
`PORT close`+`STOP` が書かれる。
訂正後の結論: ハンドラは正常。再起動時はセッション停止が早く終了処理が間に合わない(DERIVED)。
→ 再起動コマンドの前に NOTE→logger.stop→os.sync→0.5 s 待つ(v3.9.2)。拒否時は新ログを開き REBOOT FAILED。
実機結果: v3.9.2 で旧CSVが `NOTE,REBOOT`→`STOP` で終わることを確認(PASS)。
残る未確定: OS がリブートを拒否した場合の実機挙動(擬似環境のみ確認)。

## 2026-11-28 — D7 Pi side: single GUI file name + build id (v3.9.3)

決定: GUI のファイル名は `Python/ntc_pygame_ui.py` の1本にし、動作中のリビジョンは `git describe --tags --always --dirty`
(画面左下・ウィンドウタイトル・ログ START 行の `build=`)で識別する。旧版 v3.6–v3.9.1 は `Python/OLD/gui/` へ移動(履歴は Git に残る)。
タグ規則: `gui-vX.Y.Z-beta`。`-dirty` が付けば未コミット変更あり。
制約: このセッションからはタグを push できない(プロキシが拒否)。タグは Pi か手元の Git から作る。
ESP32 側のバージョン報告は未着手(プロトコル変更を伴うため、仕様書→回帰試験の順)。
実機結果(2026-11-28): 画面左下・ログ START の `build=`・Pi 上の `git describe` が一致(`gui-v3.9.2-beta-2-g87265d4`、-dirty なし)。
Pi の `start_ntc_gui.sh` は `APP="ntc_pygame_ui.py"`。残る未確定: ESP32 側バージョン報告、他の版名ファイルの整理、起動スクリプトの Git 管理。


## 2026-11-28 — tailscale "rebind" at 19:39:00 は Wi-Fi 切替ではなく時計の飛び

旧解釈: 電源断の直前にネットワークが切り替わった可能性。
新しい証拠: 同じ行に `time jump detected (slept 10m28s)`、`rebind-reason=[time-jumped(10m28s)]`。wlan0 の IP は不変、wpa 切断の記録なし。
訂正後の結論: 原因は RTC 無しの Pi が NTP で時刻を進められたこと(DERIVED)。CSV 内の時間差は `mono_s` を使う。
残る未確定: 電源断2回の正確な時刻と原因(バッテリー操作か)、`vcgencmd get_throttled`。

## 2026-11-28 — ESP32 version report: draft spec only (no implementation)

決定: ESP32 ファームのバージョン報告は、Boot Magic の直後に1回だけ送る 12 バイトの VERSION フレーム案(A案)を
`docs/ESP32_VERSION_REPORT_SPEC.md` にドラフトとして記録。旧 Pi では `rx_legacy` として扱われ、テレメトリに影響しない(コードからの導出、DERIVED)。
実装はレビューと回帰計画(同ドキュメント §6)の合意後。残る未確定: バイト配置、ファームのタグ名、Arduino IDE でのビルド時埋め込み方法。

## 2026-11-28 — Pi 起動スクリプトを Git に記録

決定: `/home/ntc/start_ntc_gui.sh` を `Pi/start_ntc_gui.sh` として記録(Git は記録用、実際に動くのは Pi 上のファイル)。秘密情報なしを確認済み。
残る未確定: 起動時にこのスクリプトを呼ぶ仕組み(autostart / .bash_profile / systemd のどれか)。

## 2026-11-28 — Pi の起動経路を記録

事実(実機、CONFIRMED): getty@tty1 の override で ntc を自動ログイン → `~/.bash_profile` が「SSH でなく tty1 のとき」だけ `start_ntc_gui.sh` を実行 → GUI。
autostart / systemd の GUI ユニットは無い。コピーは `Pi/` 以下。残る未確定: GUI 終了時に getty が再ログインして再起動する挙動の実機確認(導出のみ)。

## 2026-12-06 — GUI v4.1.0 BETA(CH2 対応)のコード凍結と、クロスレビューの合意

決定: Pi 側の CH2 通信(PR #16、`7ee9a70`)を BETA として保全し、コードは凍結する。R01〜R11 の修正は、開発の再開時に行う。2 台目の ESP32 の製作と、実機統合の試験は、開発費 108,000 円の受領後に実施する(開発者の管理方針)。
旧解釈: Pi 側の CH2 対応は、擬似ポートのテスト PASS で、ほぼ完成。
新しい証拠: ChatGPT のクロスレビューと、Claude のコードでの再確認で、R02〜R07・R11 が CONFIRMED(コード)。E12 に、割り当て変更前の記述が残っていた。
訂正後の結論: GUI v4.1.0 BETA ― CH2 通信基盤実装済み・2 系統の実機統合は未検証。完成版や、現場運用の承認とは扱わない。詳細は `docs/TC106_CROSS_REVIEW_AGREEMENT_20261206.md`、残る点は `TC106_UNRESOLVED.md` の E12 / E13。
残る未確定: 実機の生ログの保存、原典 C・ASM・回路図・ESP32 コードとの再照合、CH2 の実機送受信(HYPOTHESIS)、マニュアルの逐条照合。

## 2026-12-07 — ESP32 設計根拠文書 v0.2.2 と引き渡し一式(ZIP 1〜4)の凍結(スケッチ本体は未凍結)

決定: `ESP32_S3_DESIGN_RATIONALE_v0.2.2.md`(SVG 5 枚を同梱)と、引き渡し一式(ZIP 1〜4、2026-12-07 版)を凍結する。ChatGPT との独立クロスレビューで合意済み(v0.2 → v0.2.1 → v0.2.2)。凍結後の変更は、版を上げて、このファイルに訂正として記録する。
凍結しないもの: ESP32 スケッチ本体(`NOT FROZEN`、`TC_POLL_DIAG_ENABLED=1`)。凍結の前に、この値を 0 にして、ビルド構成を確認する。
旧解釈: 設計根拠 v0.2 は、方向 A を「13 スロット」と一括りにし、GPIO と測定点を簡略化していた。
新しい証拠: ChatGPT のレビューと、Claude のコード・ASM・ネットリスト再照合。13 スロットは RESET/SEND のみで、SENS.ADJ は 11、定数送信(F6/FE)は 12。TP5 は `/TC_MCU_RX`(JP7 の手前)で、D3 の `/MCU_RX` とは別ネット。D10 は JP5 → R12 → Q2 のゲート。ASM 行は send_send 1257、send_sensadj 1367。
訂正後の結論: v0.2.2 を現時点の技術継承文書とする。recovery の「成功」は、ESP32 が波形を中止せずに送り終えたことで、TC106 側の確認は含まない。FreeRTOS の優先度・スタックは `PiUart` タスクの設定で、2 コアの必然性は未確認。LA 自己試験は、63 件実行・57 件成功・6 件スキップ・失敗 0。
残る未確定: `TC106_UNRESOLVED.md` と設計根拠 §11 の U-01〜U-14(中継基板 J1〜J8 の 5 番ピンの導通、CH2 最終構成、実 TC106 の周期、GPIO 番号のビルド定義での確認、生ログ .sr の保存など)。

## 2026-12-12 — ESP32 の無線診断・ロギング機能(追加の保守機能): 要求仕様 Draft v0.1.2 を作成、実装は開発費の受領後に再開

決定: 無線(Wi-Fi)の診断・ロギング機能の検討を、`docs/ESP32_WIRELESS_DIAG_REQUIREMENTS_v0.1.2_DRAFT.md` に記録した。ChatGPT との独立クロスレビューで、Phase 0 へ移行可・製品への採用は未承認(PASS)。**実装と試験は、開発費 108,000 円の受領後に再開する(開発者の管理方針)。** 再開時に最初にやること: Phase 0(SDK・タスク・メモリの調査)。
最上位の要求: 監視・記録機能の動作、停止、過負荷及び障害によって、既存の制御通信の品質を低下させてはならない。この要求を実測で満たせた場合に限り、製品へ採用する。
旧解釈: ESP32 は、Core 1 が制御、Core 0 が監視、と割り当てれば、制御と監視を完全に分離できる。
新しい証拠: 現行スケッチは、Core 0 が TC バス(優先度 5)、Core 1 が Pi UART(優先度 3)(CONFIRMED)。Wi-Fi 内部タスクは、Arduino 版では Core 0 が既定の可能性があり、優先度も 5 より高い可能性がある(HYPOTHESIS)。コア・キャッシュ・割り込み・電源は共有される。
訂正後の結論: 「完全に別系統」とは言わない。分離できるかは、Phase 0〜8 の実測で判断する。凍結した設計根拠 v0.2.2 とスケッチ本体は変更しない(実験用ブランチで検証する)。
残る未確定: `docs/ESP32_WIRELESS_DIAG_REQUIREMENTS_v0.1.2_DRAFT.md` の §9(U-W1〜U-W8)。特に、Arduino ESP32 Core のバージョン、Wi-Fi 内部タスクのコアと優先度、接続方式(Pi を AP にするか等)、ログの受信側(Pi・PC・LAN 内のサーバー)。
