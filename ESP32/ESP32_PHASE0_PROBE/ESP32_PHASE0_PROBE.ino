// ESP32_PHASE0_PROBE  (XIAO ESP32-S3 / Arduino-ESP32)
// 目的: 無線診断機能の Phase 0 用。SDK・コア・メモリ・タスクの構成を、シリアルに出力する。
// 状態: 【未コンパイル・未実機確認】(2026-12-12 作成)。コンパイルが通るかは、まだ確認していない。
// 注意: 現行の制御スケッチ(ESP32_production_build)とは別のスケッチ。TC バス用のピンを使わない。
//       制御用の基板に書き込む場合は、TC 線と Pi の UART を外した状態で行う。
// 使い方: シリアルモニタ(115200)で、約 5 秒ごとの出力を、保存する。
//         PROBE_WIFI を 1 にすると、Wi-Fi を STA モードで起動する(接続はしない)。
//         0 → 1 の 2 回、出力を取り、タスクの差を比べる。

#define PROBE_WIFI 0   // 0: Wi-Fi なし(基準)  1: Wi-Fi を起動のみ(接続しない)

#include <Arduino.h>
#include <esp_heap_caps.h>
#include <esp_partition.h>
#if PROBE_WIFI
#include <WiFi.h>
#endif

static void printCfg(const char* name, long v) { Serial.printf("  %s = %ld\n", name, v); }

static void printStaticConfig() {
  Serial.println("[静的な設定(sdkconfig のマクロ。無いものは表示されない)]");
#ifdef CONFIG_ARDUINO_RUNNING_CORE
  printCfg("CONFIG_ARDUINO_RUNNING_CORE (loop() のコア)", CONFIG_ARDUINO_RUNNING_CORE);
#endif
#ifdef CONFIG_ARDUINO_EVENT_RUNNING_CORE
  printCfg("CONFIG_ARDUINO_EVENT_RUNNING_CORE (イベントタスク)", CONFIG_ARDUINO_EVENT_RUNNING_CORE);
#endif
#ifdef CONFIG_ESP_WIFI_TASK_CORE_ID
  printCfg("CONFIG_ESP_WIFI_TASK_CORE_ID", CONFIG_ESP_WIFI_TASK_CORE_ID);
#endif
#ifdef CONFIG_ESP32_WIFI_TASK_CORE_ID
  printCfg("CONFIG_ESP32_WIFI_TASK_CORE_ID", CONFIG_ESP32_WIFI_TASK_CORE_ID);
#endif
#ifdef CONFIG_ESP_WIFI_TASK_PINNED_TO_CORE_0
  Serial.println("  CONFIG_ESP_WIFI_TASK_PINNED_TO_CORE_0 = y");
#endif
#ifdef CONFIG_ESP_WIFI_TASK_PINNED_TO_CORE_1
  Serial.println("  CONFIG_ESP_WIFI_TASK_PINNED_TO_CORE_1 = y");
#endif
#ifdef CONFIG_LWIP_TCPIP_TASK_AFFINITY
  printCfg("CONFIG_LWIP_TCPIP_TASK_AFFINITY", CONFIG_LWIP_TCPIP_TASK_AFFINITY);
#endif
#ifdef CONFIG_LWIP_TCPIP_TASK_PRIO
  printCfg("CONFIG_LWIP_TCPIP_TASK_PRIO", CONFIG_LWIP_TCPIP_TASK_PRIO);
#endif
#ifdef CONFIG_ESP_MAIN_TASK_AFFINITY
  printCfg("CONFIG_ESP_MAIN_TASK_AFFINITY", CONFIG_ESP_MAIN_TASK_AFFINITY);
#endif
#ifdef CONFIG_FREERTOS_HZ
  printCfg("CONFIG_FREERTOS_HZ", CONFIG_FREERTOS_HZ);
#endif
#ifdef CONFIG_PM_ENABLE
  Serial.println("  CONFIG_PM_ENABLE = y (省電力機能が有効)");
#endif
}

static void printVersions() {
  Serial.println("[バージョン]");
#if defined(ESP_ARDUINO_VERSION_MAJOR)
  Serial.printf("  Arduino-ESP32 Core: %d.%d.%d\n", ESP_ARDUINO_VERSION_MAJOR,
                ESP_ARDUINO_VERSION_MINOR, ESP_ARDUINO_VERSION_PATCH);
#else
  Serial.println("  Arduino-ESP32 Core: (マクロなし。ボードマネージャで確認)");
#endif
  Serial.printf("  ESP-IDF(SDK): %s\n", ESP.getSdkVersion());
  Serial.printf("  チップ: %s rev %d, %d コア, CPU %u MHz\n", ESP.getChipModel(),
                ESP.getChipRevision(), ESP.getChipCores(), getCpuFrequencyMhz());
}

static void printMemory() {
  Serial.println("[メモリ]");
  Serial.printf("  ヒープ 空き=%u  最小空き=%u  最大連続=%u  総量=%u\n", ESP.getFreeHeap(),
                ESP.getMinFreeHeap(), ESP.getMaxAllocHeap(), ESP.getHeapSize());
  Serial.printf("  内蔵SRAM 空き=%u  最大連続=%u\n", heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
  Serial.printf("  PSRAM: %s  総量=%u  空き=%u\n", psramFound() ? "あり" : "なし",
                ESP.getPsramSize(), ESP.getFreePsram());
  Serial.printf("  Flash: %u バイト  スケッチ: %u  スケッチ用の空き: %u\n", ESP.getFlashChipSize(),
                ESP.getSketchSize(), ESP.getFreeSketchSpace());
}

static void printPartitions() {
  Serial.println("[パーティション]");
  esp_partition_iterator_t it = esp_partition_find(ESP_PARTITION_TYPE_ANY, ESP_PARTITION_SUBTYPE_ANY, NULL);
  while (it != NULL) {
    const esp_partition_t* p = esp_partition_get(it);
    Serial.printf("  %-10s type=%d sub=0x%02x addr=0x%06x size=%u\n", p->label, p->type, p->subtype,
                  (unsigned)p->address, (unsigned)p->size);
    it = esp_partition_next(it);
  }
  esp_partition_iterator_release(it);
}

static void printTasks() {
  Serial.println("[タスク一覧]  名前 / 状態(R=実行 B=待ち X=実行中 S=停止) / 優先度 / スタック残り / 番号");
#if (configUSE_TRACE_FACILITY == 1) && (configUSE_STATS_FORMATTING_FUNCTIONS == 1)
  static char buf[1536];
  vTaskList(buf);
  Serial.println(buf);
  Serial.println("  (コアの列が出ない場合は、コアが確認できない。静的な設定と、実機の挙動で補う)");
#else
  Serial.println("  この設定では vTaskList が使えない(configUSE_TRACE_FACILITY / STATS_FORMATTING)。");
#endif
  Serial.printf("  この loop() のタスクが動いているコア: %d  優先度: %u\n", xPortGetCoreID(),
                (unsigned)uxTaskPriorityGet(NULL));
}

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 4000) delay(10);
  Serial.println("\n===== ESP32_PHASE0_PROBE =====");
  Serial.printf("PROBE_WIFI = %d\n", PROBE_WIFI);
#if PROBE_WIFI
  WiFi.mode(WIFI_STA);   // 起動のみ。接続しない
  delay(1000);
#endif
  printVersions();
  printStaticConfig();
  printPartitions();
}

void loop() {
  Serial.printf("\n--- t=%lu ms ---\n", (unsigned long)millis());
  printMemory();
  printTasks();
  delay(5000);
}
