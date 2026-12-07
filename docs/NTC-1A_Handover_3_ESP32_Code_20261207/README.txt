NTC-1A 引き渡し 3/3 ESP32側コード  (2026-12-07)
元: GitHub jtsuka/NTC-1A-Control  main 864588c

★ 状態: 未凍結 (NOT FROZEN)。
  .ino の先頭に「コードレビュー待ち。実機での回帰試験と凍結条件の確認が
  済むまで、完成版として扱わない」と記載されている。完成版として扱わないこと。
  2026-09-07 版。2台目の ESP32 (CH2用) は未製作。
  診断版: TC_POLL_DIAG_ENABLED が 1 のまま(コメントは「製品の凍結では 0」)。
  USB出力は無効(C4_USB_DEBUG=0)。製品用のビルド設定は未確定。
  Pi の CH2 の欄は、このスケッチは使わない(CH1 の欄だけ)。

ESP32_production_build/ESP32_TC_Bridge_RTOS_Final_Silent_BootMagic_20260907/
  *.ino, tc_message.hpp, tc_packet_phase3.hpp  (3ファイルを同じフォルダで開く)
  ピン: Pi受信 D1(GPIO2)、Pi送信 D0(GPIO1)、TC受信 D3(GPIO4)、TC送信トリガ D10(GPIO9)
  Pi との UART 9600 bps。USBデバッグ出力は無効(Silent)。
  Pi → ESP32 のフレームは 文書ZIP の仕様書 §2.4。
  Boot Magic: DE AD BE EF 01 7F (起動直後に1回)

test_NanoEvery_emulator/  (製品ではない。TC106 の模擬)
  V2_8_Original250201 …… 原典(2025-02-01 版 TC106 C)に合わせた連続送信
  V2_8_Step4D_NonZeroE2E_20260901 …… 非ゼロ値の E2E 試験用

design_rationale/ESP32_S3_DESIGN_RATIONALE_v0.2.2.md  ← まずこれを読む
  設計の理由、BitBang の解説(波形図)、原典との対応、試験の実績、教訓、未解決事項。
  AI に読ませるときは、この文書 → 原典(TC-FW の ASM と C)→ スケッチ の順に渡す。

含まれないもの(未確認): Arduino IDE のボード設定、ライブラリの版、書き込み手順。
SHA256SUMS.txt: 全ファイルのハッシュ
