# ESP32-S3 設計根拠仕様書 v0.2 独立クロスレビュー

**対象:** `ESP32_S3_DESIGN_RATIONALE_v0.2.md`  
**基準:** `jtsuka/NTC-1A-Control` main `6372e173e88334efbc152a583982408ef3e69fa9`  
**実施日:** 2026-12-07  
**制約:** コード、GitHub、添付原本は変更していない。実機再試験は行っていない。

## 1. 結論と採用判断

**総合判断: 条件付き採用。** Claude の訂正 C-01～C-07の中心部分は原典と一致する。ただし、v0.2を正式な設計根拠文書として採用する前に、次の4点を修正すべきである。

1. **C-03:** F4（SENS.ADJ中断）は送信関数内には実装されるが、現行Piコマンド経路は常に `sendSensAdj(false)` を呼ぶため、**現行動作としては到達不能**と明記する。
2. **GPIO:** D3はネットリスト上、直接 `/TC_MCU_RX` ではない。`U1 D3`―`/MCU_RX`―`JP7`―`/TC_MCU_RX` である。D10側もジャンパと抵抗をまたぐ複数ネットとして表す。
3. **fault/recovery:** Core 0とCore 1に別々の状態がある。Core 0だけがfaultを所有するという要約は不正確で、origin A／origin Bの差を明記する。
4. **実績:** 593フレーム、421/420フレーム、Nano 594フレーム等は、リポジトリ内の報告書・集計値の存在までは確認できたが、raw `.sr` キャプチャが添付にもコミットにもない。**再導出済みのCONFIRMEDとは扱わない。**

上記修正後の推奨版は **v0.2.1**。C-01、C-02、C-05、C-06はそのまま採用可能。C-03、C-04、C-07は限定を追記して採用する。

## 2. 使用資料と可用性

### 2.1 添付資料

| 資料 | 可用性 | 完整性確認 |
|---|---|---|
| `ESP32_S3_DESIGN_RATIONALE_v0.2.md` | 参照可 | SHA-256 `f2ccf5df...41800e5`。2つのZIP内の同名版とも一致 |
| `NTC-1A_Handover_3_ESP32_Code_20261207.zip` | 展開・参照可 | `SHA256SUMS.txt` と主スケッチ等のハッシュ一致 |
| `NTC-1A_Handover_1_Documents_20261207.zip` | 展開・参照可 | `SHA256SUMS.txt` とPDF、MD、試験ログのハッシュ一致 |

添付の主スケッチは、Git属性を適用したblob計算でコミット `6372e17` の blob `11c595f070c859cf292be536a48140a960a02a3a` と一致した。

### 2.2 添付に不足し、指定コミットから補った原典

- `TC-FW/zhukongban.asm`
- `TC-FW/FW_TC106-1_v0.0_250201_UTF8_FROM_ORIGINAL.c`
- `KiCad/TC_Interface_Board/TC_Interface_Board.net`
- `KiCad/ESP32S3_Snifar_#2/ESP32S3_Snifar-#2-NetList-20261113-v2.3.net`
- `Python/NTC_1A_channel_link.py`
- `TC106-Doc/CURRENT_SYSTEM_STATUS.md`
- `TC106-Doc/TC106_DirectionB_Tension_Beta_v1_3_5_20261024.md`
- `Python/TC106_LA_Analyzer_v1.1/evidence/preflight_info_report.json`

### 2.3 最後まで欠落している資料

- 2026-09-28の実キャプチャ raw `.sr` とEvidence RESULT生ログ
- 2026-10-23の実TC106 raw `.sr`／2529-byte原ストリーム（原典文書自身が外部レビュー・パッケージ保管と記載）
- Nano 594フレームのrawキャプチャ（集計JSONとREADMEは存在）
- 2台目ESP32を含むCH1+CH2同時実機試験ログ
- XIAO ESP32-S3 Arduino board packageの `pins_arduino.h` またはビルド時のボード定義固定情報
- 中継基板現物のJ1～J8 pin 5導通記録、写真、実運用構成図
- 2コア対1コアの同条件比較試験

## 3. C-01～C-07の逐条レビュー

| ID | 判定 | 独立照合結果 | 根拠（ファイル:行） | 修正提案 | 採用判断 |
|---|---|---|---|---|---|
| C-01 | **CONFIRMED** | 方向Aはslot 0がSTART、slot 1～8が8回の `rrf`、slot 9がマーカー、13で折返し。方向Bはcase 1～7だけがデータ、8～16がガード、17で折返し。 | `TC-FW/zhukongban.asm:1194-1242`; `TC-FW/FW_TC106-1_v0.0_250201_UTF8_FROM_ORIGINAL.c:1211-1217,1296-1314,1319-1363` | 「値域7bit」と「伝送スロット8個」を明確に分ける現記述を維持。 | **採用** |
| C-02 | **CONFIRMED** | Mainは `tx_ch1=RC1`、`tx_ch2=RC0`、`rx_ch1=RC7`、`rx_ch2=RC6`。RESET/SENDは `rreg_1` と `rreg_2` を同時に別線へ送る。SENDは前半で `tens_ch1/tens_ch2`、後半で `tens_ch3/tens_ch4`。 | `zhukongban.asm:11-16,1111-1242,1257-1354`; 受信分岐 `:730,:842` | 「CH1線/CH2線」と、各線上の2つの論理値（ch1/ch3、ch2/ch4）を混同しない図を追加するとよい。 | **採用** |
| C-03 | **CONFIRMED（限定付き）** | ASMのRESET確認byteは `_mod_reset` によりF1/F9またはF5/FD。定数送信はF6/FE。ESP32はF1/F9、F3/FBを実装。F2/F4は関数内にあるが、現行タスクは `sendSensAdj(false)` 固定なのでF4はPi経路から到達不能。 | `zhukongban.asm:1129-1193,1423-1525`; 主スケッチ `:355-404,1427-1444` | 「F2は到達可能、F4はhelper内のみ・現行Piプロトコルから到達不能」に訂正。F5/FD・F6/FEは未実装。 | **修正後採用** |
| C-04 | **CONFIRMED（実装）／HYPOTHESIS（最終構成）** | RESETは `data[1..3]` と `data[4]`、SENDは `data[1]` のみ参照。後半CH2欄は参照されず、SENDの第2値は既定0。Piの `ChannelLink` は意図的に自己値をCH1欄へ入れ、CH2欄を0にするが、同ファイル自身が実機未確認のHYPOTHESISと明記。 | 主スケッチ `:1358-1365,1393-1400,1407-1424`; `Python/NTC_1A_channel_link.py:15-19,35-40,210-225` | 「ESP32がCH2欄を捨てる」より「現行コードは参照しない」が正確。2台目ESP32構成全体はDERIVEDではなくHYPOTHESISに統一。 | **修正後採用** |
| C-05 | **CONFIRMED（KiCad上）／UNRESOLVED（現物）** | `/TC_CMD_BUS` はJ1～J8 pin 4全部へ接続。`/TC_TX_REP` は `J1_CN1 pin 1` と `J4 pin 5` のみ。J1/J2/J3/J5～J8 pin 5は個別unconnectedネット。 | `KiCad/TC_Interface_Board/TC_Interface_Board.net:2658-2739,2899-2975` | 「CN4だけ」は必ず「このネットリスト上」と限定。最大8台・残り7台は下りのみという運用解釈はHYPOTHESISのまま維持。 | **採用** |
| C-06 | **CONFIRMED** | ヘッダは `STATUS: NOT FROZEN`。コメントはproduction freezeで0必須とする一方、`TC_POLL_DIAG_ENABLED` は1。 | 主スケッチ `:6,89-97` | ソース状態の事実として採用。実際に書き込まれたバイナリの設定・ハッシュとは区別する。 | **採用** |
| C-07 | **CONFIRMED（事実）／DERIVED（評価語）** | ISRは `micros()`、`digitalRead()`、ISR用critical section、リング格納、満杯時drop count。デコード自体は行わない。 | 主スケッチ `:212-232` | 「最小限」は評価語なので、「エッジ時刻・レベル記録と満杯カウントに限定」と事実で書く。 | **修正後採用** |

## 4. 重点項目の追加クロスレビュー

### 4.1 方向A／Bのスロット

- **CONFIRMED:** 方向Aは13slot/byte、データslotは8。ASMの `sublw d'8'` と8回のシフト、`sublw d'13'` が直接根拠。
- **CONFIRMED:** 方向Bは17slot/byte、データslotは7、guardは9。C原典の `case 1..7`、`case 8..16`、17でのカウンタリセットが直接根拠。
- **DERIVED:** 3.3ms公称なら方向Aは42.9ms/byte、方向Bは56.1ms/byte、6byteは336.6ms。
- **注意:** 方向Aの論理極性は、ASMのPORTC値、旧Mainの出力段、ESP32のQ2出力を同じ「High/Low」で表すと混乱する。API論理、MCU pin、バス電圧を分離して記述する方針は妥当。

### 4.2 CN4返送線

- **CONFIRMED:** C-05の結線記述は正しい。
- **REPORTED:** 「旧Mainは1 CHに中継基板1枚、ESP32も1台につき1枚」は荘田氏からの伝聞であり、現物・図面では未確認。v0.2のREPORTED分類は適切。
- **HYPOTHESIS:** 「CN4のTC106だけが返送し、他7台は下り命令だけを受ける」はネットリストと整合するが、運用意図までは証明しない。
- **UNRESOLVED:** 現物導通と実機構成。旧 `TC106_DECISIONS.md` の「グループ内共有返送」は、このネットリストとは両立しないため、古い解釈を根拠に昇格させない。

### 4.3 2Core／FreeRTOS

- **CONFIRMED:** `taskTcBus` はCore 0、priority 5、stack 4096。`taskPiUart` はCore 1、priority 3、stack 4096（主スケッチ `:975-978`）。
- **CONFIRMED:** Arduino `loop()` 自体は `vTaskDelay(portMAX_DELAY)` だけで、実処理はない（`:985-988`）。したがって「Pi UARTとloopをCore 1に置いて役割分担」は、実質的にはPi UART taskとTC bus taskの分離である。
- **DERIVED:** Core 0のループは `TcMainTx.poll()` を最初に呼び、Direction-B処理を200µs予算で打ち切る（`:1258-1328`）。時間制約をPi UART処理から分離する意図は実装とコメントから妥当。
- **HYPOTHESIS:** 2コアが単一コアより十分な余裕・障害分離を与える。
- **UNRESOLVED:** 2コアの必然性。単一コア比較、worst-case jitter、queue saturationを同条件で測定した記録はない。
- **修正提案:** 「ArduinoのloopはCore 1」を設計根拠の主要項目にせず、「PiUart taskをCore 1へ明示固定、loopは永久待機」と書く。Arduino core設定に依存するloopのcore番号は、ビルド環境の固定情報なしには独立確認できない。

### 4.4 Pi CH2欄

- **CONFIRMED:** ESP32はRESETのCH1欄とSENDのCH1値だけを使用する。CH2欄は読み出さない。
- **CONFIRMED:** Piの `ChannelLink` はCH2側の専用USBリンクでも自己値をパケットのCH1欄へ入れる。`value_slot` は保存されるだけで送信組立には使われない。
- **HYPOTHESIS:** 2台目ESP32がそのパケットを受け、CH2実機を正しく駆動する。コード同士は整合するが2台目ESP32未製作・実機未検証。
- **修正提案:** v0.2 §4.4の「自然に導ける(DERIVED)」を、少なくとも最終構成については **HYPOTHESIS** に下げる。Piコード自身も同じ分類を明記している。

### 4.5 fault／recovery

v0.2 §5.4の「Core 0はfaultをラッチしSAFEへ移る」は、origin Aだけを説明しており不十分。

- **CONFIRMED（Core 0 / origin A）:** 通常送信のoverrun/ABORTで `localFaultLatched=true`、`localSafeEnabled=true`、`gNonRecoveryAbortCount++`（主スケッチ `:1273-1305`）。
- **CONFIRMED（Core 1 mirror）:** Core 1はatomic counterの変化を見て `faultState=true` にする（`:1033-1041,1071-1096`）。
- **CONFIRMED（origin B）:** Core 1のlocal pendingも満杯でdropすると、Core 1だけが `faultState=true` にする（`:1177-1186`）。この時点でCore 0のlocal faultは立たない。
- **CONFIRMED（recovery gate）:** fault中、Core 1は未処理のrecoveryがないRESET 1件だけに `FLAG_RECOVERY_RESET` を付ける（`:1154-1175`; `tc_message.hpp:26`）。Core 0はそのRESETをSAFE/faultに関係なく実行する（`:1349-1378`）。
- **CONFIRMED（成功／失敗）:** 成功時はCore 0のlocal fault/safeを解除しdone counterを進め、Core 1もfault/pendingを解除する。失敗時はfaultを維持しpendingだけ解除する（`:1276-1296,1080-1095`）。
- **修正提案:** 「Core 0の物理送信fault」と「Core 1の受入れfault」を別状態として図示し、origin A/Bを明記する。単一のfault真偽値に見える現記述は避ける。

### 4.6 GPIOとネット

| 機能 | コード | KiCad上の経路 | 判定 |
|---|---|---|---|
| Pi→ESP RX | `D1`（コメントではGPIO2） | U1 pin 2―`/Pi_Tx_MCU`―TP7 | D1とネットはCONFIRMED。GPIO2別名はboard package原典欠落 |
| ESP→Pi TX | `D0`（コメントではGPIO1） | U1 pin 1―`/Pi_Rx_MCU`―TP6 | D0とネットはCONFIRMED。GPIO1別名は同上 |
| Direction-B RX | `D3`（コメントではGPIO4） | U1 pin 4―`/MCU_RX`―JP7―`/TC_MCU_RX`―TP5 | **v0.2表を修正** |
| Direction-A trigger | `D10`（コメントではGPIO9） | U1 pin 11―`/MCU_TX_TRIG`―JP5―別ネット―R12―`/MOS_GATE`―Q2 gate | **v0.2表を精密化** |

根拠: 主スケッチ `:102-106`; Board #2 v2.3 netlist `:3836-3895,3958-4016,4104-4138,4391-4406`。TP3がQ2 drain側、TP4がGNDであることもnetlist `:4140-4164,4235-4304` から確認した。

`D0/D1/D3/D10` と数値GPIOの対応は、多数のリポジトリ内コメントで一貫するが、同一情報の反復であり独立根拠ではない。正式なCONFIRMEDにするには、使用したSeeed XIAO ESP32-S3 board packageの版と `pins_arduino.h`、またはビルド生成物のpin mappingを保存する。

## 5. 実績・証跡の評価

| v0.2の主張 | 今回確認できたもの | 判定 | 採用時の書き方 |
|---|---|---|---|
| 原典C・ASM byte配置、2026-09-07 FORMAL PASS | 今回、原典からC-01～03の主要箇所を再照合 | **CONFIRMED（今回再導出した範囲）** | PASSラベルとは別に、確認した関数・行を列挙 |
| Stage5 + Step4D CLOSED | `CURRENT_SYSTEM_STATUS.md:148-150` の記録と現行統合コード | **CONFIRMED（記録・実装）**、実機量産承認ではない | 現行コードの状態と過去gate判断を分ける |
| Second Poll CLOSED、overrun delta 0 | `CURRENT_SYSTEM_STATUS.md:150` の記録。raw runログなし | **CONFIRMED（記録の存在）／UNRESOLVED（再計算）** | 「過去記録による」。Nano、各コマンド1回、全0を維持 |
| Evidence V1がCore 1を約76秒停止 | `TC_EvidenceV2_Spec_20260927.md:16-17` に76.143秒と原因記録 | **CONFIRMED（記録・機構）** | 76秒ではなく約76.143秒、USB未読時のblockingと記載 |
| 2026-09-28、593frames、sync miss 0 | `CURRENT_SYSTEM_STATUS.md:160-168` に記録。raw `.sr`なし | **CONFIRMED（記録）／UNRESOLVED（raw再解析）** | 「実キャプチャの過去解析記録」。今回再導出とは書かない |
| 2026-10-23、421frames、128/420→420/420 | `TC106_DirectionB_Tension_Beta_v1_3_5_20261024.md:38-46`。rawは外部保管（`:74-75`） | **CONFIRMED（記録・テスト仕様）／UNRESOLVED（raw再解析）** | offline parsingのみ、hardware E2E PASSではない |
| Nano 594frames、55.969～56.054ms、335.886～336.223ms | Analyzer README `:116-118` と `preflight_info_report.json:61-74` | **CONFIRMED（集計出力）／UNRESOLVED（raw再解析）** | 全payload 0、実TC106非0の代替ではない |
| 2026-12-07 Pi自動試験38件、LA 63件 | 添付生ログ: 9+11+8+6+4=38 OK、LA 63 OK/6 skip | **CONFIRMED（ソフトウェア試験ログ）** | Linux headless、Pi/ESP/TC106実機試験ではない |
| 2026-12-06 実機GUI起動・CH1 RX OK | Evidence PDFの記載のみ。生ログ未保存と自記 | **REPORTED** | 人による確認。CONFIRMED実機証跡へ昇格させない |

v0.2自身も2.3節で「593/421 framesとEvidence V1～V3は再導出していない」と認めている。この注意と§8の表を一体化し、§8だけを読んでも証跡レベルを誤認しない構造にするのが望ましい。

## 6. v0.2.1への具体的修正文案

### 6.1 C-03／SENS.ADJ

> 現行ESP32の送信helperはF2とF4を生成できる。ただし、現行Piコマンド処理は `sendSensAdj(false)` のみを呼ぶため、運用経路で到達可能なのはF2だけである。F4/BREAKはコード内に存在するが現行Piプロトコルから到達不能。F5/FDおよびF6/FEは未実装である。

### 6.2 CH2

> 現行ESP32はPiパケットのCH1欄だけを参照する。PiのCH2用 `ChannelLink` は、2台目ESP32へ送る自己チャンネル値を意図的にCH1欄へ格納する。コード間の約束は整合するが、2台目ESP32とCH2実機を用いた統合試験は未実施であり、最終構成はHYPOTHESISである。

### 6.3 fault/recovery

> fault状態は単一変数ではない。Core 0は物理送信のABORTを `localFaultLatched/localSafeEnabled` に保持し、Core 1は通知counterから対応する `faultState` を保持する。Core 1の受入れdrop（origin B）はCore 1側faultだけを直接立てる。fault中はCore 1が通常コマンドを拒否し、未処理のrecovery RESET 1件だけを通す。成功時に両側状態を収束・解除し、失敗時はfaultを維持する。

### 6.4 GPIO

> Direction-B RXの物理経路は `D3(GPIO4とするビルド設定)`―`/MCU_RX`―JP7―`/TC_MCU_RX`―クランプ/分圧である。Direction-Aは `D10(GPIO9とするビルド設定)`―`/MCU_TX_TRIG`―JP5―R12―`/MOS_GATE`―Q2である。数値GPIOの確定根拠として、使用したboard package版とpin alias定義を保存する。

### 6.5 実績

> 593/421/594フレームの数値は、リポジトリ内の過去解析記録・集計出力として確認した。rawキャプチャが本引き渡し資料と指定コミットに含まれないため、本レビューでは波形から再導出していない。したがって「記録の存在はCONFIRMED、rawからの再検証はUNRESOLVED」とする。

## 7. 最終採用一覧

| 項目 | 判断 |
|---|---|
| C-01 方向A=8 data slots、方向B=7 data slots | **採用** |
| C-02 Mainの送受信2線 | **採用** |
| C-03 F5/FD・F6/FE追記、F2/F4説明 | **F4到達不能を追記して採用** |
| C-04 ESP32がPi CH1欄のみ使用 | **採用** |
| C-04から導く2台目ESP32/CH2構成 | **HYPOTHESISへ統一して採用** |
| C-05 下り8ポート共有、返送J4/CN4のみ | **「このKiCad上」と限定して採用** |
| C-06 NOT FROZEN、診断1 | **採用** |
| C-07 ISRの事実記述 | **評価語を避けて採用** |
| 2Coreの必然性 | **UNRESOLVEDを維持** |
| fault/recoveryの現要約 | **二重状態・origin A/Bを追記後に採用** |
| GPIO表 | **ネット境界とalias根拠を修正後に採用** |
| 593/421/594等の過去実績 | **二次記録として採用。raw再導出済みとはしない** |

## 8. 変更していないもの

- ESP32、Pi、Nanoのコード
- GitHubリポジトリ、branch、commit、issue、PR
- KiCad、C、ASM、PDF、添付ZIP
- v0.2原本

