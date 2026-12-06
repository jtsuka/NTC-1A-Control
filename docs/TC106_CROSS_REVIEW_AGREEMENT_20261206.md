# TC106代替機プロジェクト — クロスレビュー合意・開発凍結記録

- 日付：2026-12-06（JST）
- リポジトリ：[jtsuka/NTC-1A-Control](https://github.com/jtsuka/NTC-1A-Control)
- 対象：[PR #16 merge commit 7ee9a70](https://github.com/jtsuka/NTC-1A-Control/commit/7ee9a704e690a9b82c0d804e03b86b5461e095c9)、[マニュアル commit bef41f8](https://github.com/jtsuka/NTC-1A-Control/commit/bef41f896c43895bee098f73fc220bd43b3ca7b0)
- レビュー：ChatGPT、Claude（Claudeの再検証結果は開発者から提示された報告による）
- 状態：GUI v4.1.0 BETA／コード凍結／2系統実機統合未完了

## 1. 目的と合意の範囲

AI同士の一致を最終根拠としない。コード・原典C/ASM・回路図・実機計測を根拠とする。今回の合意はPi側実装の到達点、残存課題の分類、開発凍結と再開条件に関するものであり、製品完成や実機統合の承認ではない。

分類：CONFIRMED＝原典から直接確認できた事実、DERIVED＝原典からの論理的帰結、HYPOTHESIS＝未実証の仮説、UNRESOLVED＝証拠不足または未解決。コード上の確認と実機確認は区別する。

## 2. 現時点のゴールと達成状況

| 項目 | 判定・状態 |
|---|---|
| Pi側CH2通信基盤 | CONFIRMED（コード実装済み） |
| CH1従来通信モジュール、CH2 ChannelLink | CONFIRMED（コード） |
| 既定USB割当：CH1=1.1、CH2=1.2 | CONFIRMED（コード） |
| FTDI=1.1、Prolific=1.2の実機対応 | UNRESOLVED（生ログ未保存。実測報告あり） |
| CH2値をフレームのCH1欄に入れる | CONFIRMED（Piコード） |
| 2台目ESP32での受信・転送成立 | HYPOTHESIS |
| 独立受信処理の構成 | CONFIRMED（コード構造。実機同時動作は未確認） |
| 2系統の実機同時通信 | UNRESOLVED |
| Direction-Bの独立物理入力を前提とした2台構成 | DERIVED（前提付き）。原典再照合はUNRESOLVED |
| マニュアルの逐条照合・実機確認 | UNRESOLVED |
| tx_enable版の逆輸入の有無 | UNRESOLVED（全原典比較未完了） |

今回の到達点：Pi側CH2通信基盤の実装と擬似ポート検証を終えたBETA版を保全する。残存事項があるため、完成版または本番承認済みとは扱わない。

## 3. 検証証跡

- ChatGPTは7ee9a70の差分からコードをレビュー。Claudeは指摘をコードに戻って再確認したと報告。
- テスト新規9件、Pi側全体29件OKとの開発者提示報告。ChatGPTは独立再実行していない。2本の受信スレッドを同時に動かした試験ではない。
- USB受信実測はProlific 88バイト、FTDI 0バイトとの報告。生ログ未保存。受信バイト数だけでは物理ポート対応や有効フレーム受信を確定しない。
- マニュアル掲載画面は擬似データによるGUI描画であり、実機通信証跡ではない。

## 4. 合意した残存課題（E13）

| ID | 分類 | 内容 |
|---|---|---|
| R01 | DERIVED | 初回有効フレーム未受信時はWAITが継続する |
| R02 | CONFIRMED | LINK n/2はポートopen数でありTC106通信成立数ではない |
| R03 | CONFIRMED | connected_channelsはCH1を常に含み、CH2はopen時のみ含む |
| R04 | CONFIRMED | --port2ヘルプのUSB口1.1は誤記。正しくは1.2 |
| R05 | CONFIRMED | CH1用by-path欠落時の自動検出でCH2用ProlificをCH1として取り得る。実機再現未確認 |
| R06 | CONFIRMED | change_port2()がCH2_ALLOWEDを検査せず、--no-ch2を保守メニューから迂回し得る |
| R07 | CONFIRMED | value_slot引数は保持のみで送信処理に未使用 |
| R08 | DERIVED | CH2切断時、STATUSに未接続への遷移が記録されない |
| R09 | DERIVED | 両CH送信時に片側のみ成功し得る |
| R10 | HYPOTHESIS | 停止待ち最大0.3秒後に残存する旧スレッドとの競合 |
| R11 | CONFIRMED | test_split_frame_and_noiseは分割のみでノイズ未投入 |

分類はClaudeの差し替え案E13に合わせた。R05/R06のCONFIRMEDはコード経路についてであり、実機再現済みを意味しない。E12の旧記述（FTDIでCH2受信、CH1/CH2の口1.2/1.1）も修正対象。

## 5. 開発凍結と再開条件

- コードは凍結し、R01〜R11への対応は開発再開時に行う。
- 文書の修正と証跡の保全はコード凍結とは別に扱う。
- 2台目ESP32の製作および実機統合試験は開発費108,000円受領後に実施する（開発者の管理方針）。E12/E13は未解決のまま維持する。
- 凍結時点のコードを製造・現場運用の完成承認としない。

## 6. 再開時の優先確認

1. USB by-path、udev属性、実機CSVログの保存。
2. 原典C/ASM・回路図・現行ESP32およびtx_enable版の照合。Direction-Bを全システム1本とする解釈に戻さない。ただし物理基板数・割当は証拠で確定する。
3. CH1アダプタ欠落時の誤割当、--no-ch2迂回、CH別送出結果を確認・修正。
4. CH2 SEND/RESETの固定期待値バイト列試験、ノイズ再同期、2本の受信スレッドの同時動作、切断・再接続・停止競合を検証。
5. 2台目ESP32、Nanoエミュレータ、ロジックアナライザ、実機で双方向の通信と動作を確認。
6. マニュアル整合、実機結果、残課題を再評価し、証拠のある項目のみ閉鎖する。

## 7. GitHub反映状況（2026-12-06 確認時点）

main上の最新コミット取得結果はbef41f8。以下の文書を直接確認した。

| ファイル | 確認結果 |
|---|---|
| [docs/TC106_UNRESOLVED.md](https://github.com/jtsuka/NTC-1A-Control/blob/main/docs/TC106_UNRESOLVED.md) | 旧E12残存、E13なし（blob dae640246519b1eb9b6581b6eb6d8f7eee4fa050） |
| [docs/TC106_DECISIONS.md](https://github.com/jtsuka/NTC-1A-Control/blob/main/docs/TC106_DECISIONS.md) | 12月6日の合意記録なし |
| [docs/TC106_BASELINE.md](https://github.com/jtsuka/NTC-1A-Control/blob/main/docs/TC106_BASELINE.md) | v4.1.0の今回の到達点の記録なし |
| [TC106-Doc/CURRENT_SYSTEM_STATUS.md](https://github.com/jtsuka/NTC-1A-Control/blob/main/TC106-Doc/CURRENT_SYSTEM_STATUS.md) | 今回の凍結方針の記録なし |

推奨配置：`docs/TC106_CROSS_REVIEW_AGREEMENT_20261206.md`。Claude作成の `E12_E13_replacement.md` を用いてUNRESOLVEDのE12を差し替え、E13を追加する。DECISIONSには本記録への参照を追記することを推奨する。BASELINEは未確認の技術事項を確定事項へ格上げしない。

この記録の作成時点ではGitHubへの書き込み・コミットは行っていない。またdocs全ファイルの網羅確認、原典回路図・C/ASM、ESP32全コード、マニュアル本文、実機生ログの再照合は完了していない。
