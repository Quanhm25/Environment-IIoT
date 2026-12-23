#pragma once
// Tất cả tham số của gateway ở một chỗ. SỬA CHÂN theo sơ đồ Autonomous_V1.

// ---- RS-485 (UART2) ----
#define RS485_RX_PIN     4   // RO của module MAX3485 phía ESP32
#define RS485_TX_PIN     5   // DI
#define RS485_DE_RE_PIN  18    // DE và /RE nối chung -> dùng làm RTS
#define RS485_BAUD       19200   // phải khớp RS485_BAUDRATE bên STM32 (8E1)

// ---- Modbus master ----
#define MB_UNIT_ID            1
#define MB_RESPONSE_TIMEOUT_MS 300
#define MB_INTERCHAR_GAP_MS    5      // hết frame khi im lặng quá mức này
#define MB_RETRIES             2
#define MB_POLL_PERIOD_MS      1000
#define MB_DIAG_PERIOD_MS      5000

// ---- Register map: PHẢI khớp STM32 regmap.h ----
#define REG_MEAS_START  0
#define REG_MEAS_WORDS  5     // temp, humidity, light, smoke, status
#define REG_DIAG_START  100
#define REG_DIAG_WORDS  6     // uptime hi/lo, crc err, frame err, reset cause, fw ver

// status bits (regmap.h)
#define ST_DHT_FAIL    (1u << 0)
#define ST_BH1750_FAIL (1u << 1)
#define ST_MQ2_WARMUP  (1u << 2)
#define ST_MQ2_RANGE   (1u << 3)
#define SMOKE_SATURATED 0xFFFF

// ---- Link state ----
#define LINK_OFFLINE_AFTER_FAILS 3   // số chu kỳ poll lỗi liên tiếp
#define LINK_ONLINE_AFTER_OKS    2

// ---- WiFi ----
#define WIFI_SSID     "P2005"
#define WIFI_PASSWORD "135797531"

// ---- MQTT Broker ----
#define MQTT_HOST "192.168.1.7"
#define MQTT_PORT 1883

#define MQTT_USER "telegraf"
#define MQTT_PASSWORD "abc54321"

#define MQTT_CLIENT_ID "IIoT_Gateway"

// ---- MQTT Topics ----
#define MQTT_TOPIC_TELEMETRY "iiot/gateway01/telemetry"
