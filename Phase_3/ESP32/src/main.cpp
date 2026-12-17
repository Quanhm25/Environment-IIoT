// Gateway ESP32 - bước 1: Modbus master đọc STM32 qua RS-485, in ra Serial.
// Bước 2 (sau khi bước này chạy sạch): WiFi + SNTP + MQTT/TLS lấy dữ liệu từ g_latest.

#include <Arduino.h>
#include "config.h"
#include "modbus_master.h"
#include "rs485.h"

// ---------- Mô hình dữ liệu ----------
struct Measurements {
  float    temperature_c;
  float    humidity_pct;
  uint16_t light_lux;
  uint16_t smoke_ppm;       // 0xFFFF = bão hoà
  uint16_t status;          // bit chất lượng từ STM32
  uint32_t uptime_s;        // uptime của STM32
  uint16_t crc_err, frame_err, reset_cause, fw_ver;
  uint32_t polled_ms;       // millis() của ESP32 lúc đọc xong
  bool     valid;
};

enum LinkState { LINK_ONLINE, LINK_DEGRADED, LINK_OFFLINE };

static Measurements      g_latest;
static LinkState         g_link = LINK_DEGRADED;
static SemaphoreHandle_t g_lock;

// Thống kê lỗi theo loại (timeout = dây/nguồn/ID; crc = nhiễu/baud; exception = map sai)
static uint32_t cnt_ok, cnt_timeout, cnt_crc, cnt_exc, cnt_other;

static const char *link_name(LinkState s) {
  return s == LINK_ONLINE ? "online" : (s == LINK_DEGRADED ? "degraded" : "offline");
}

// ---------- Một giao dịch có retry ----------
static mb_result_t read_regs(uint8_t fc, uint16_t start, uint16_t count, uint16_t *out) {
  uint8_t req[8], resp[64];
  size_t  req_len = mb_build_read(req, MB_UNIT_ID, fc, start, count);
  if (req_len == 0) return MB_BAD_LENGTH;

  mb_result_t r = MB_TIMEOUT;
  for (int attempt = 0; attempt <= MB_RETRIES; attempt++) {
    size_t n = 0;
    r = rs485_transact(req, req_len, resp, sizeof resp, &n,
                       mb_expected_read_len(count), MB_RESPONSE_TIMEOUT_MS);
    if (r == MB_OK) {
      uint8_t ex = 0;
      r = mb_parse_read(resp, n, MB_UNIT_ID, fc, count, out, &ex);
      if (r == MB_EXCEPTION) {                   // slave trả lời và từ chối: retry vô ích
        Serial.printf("[MB] exception 0x%02X (start=%u count=%u)\n", ex, start, count);
        break;
      }
    }
    if (r == MB_OK) break;
  }

  switch (r) {
    case MB_OK:        cnt_ok++;      break;
    case MB_TIMEOUT:   cnt_timeout++; break;
    case MB_BAD_CRC:   cnt_crc++;     break;
    case MB_EXCEPTION: cnt_exc++;     break;
    default:           cnt_other++;   break;
  }
  return r;
}

static void update_link(bool ok) {
  static int fails = 0, oks = 0;
  LinkState prev = g_link;
  if (ok) { oks++; fails = 0; if (oks >= LINK_ONLINE_AFTER_OKS) g_link = LINK_ONLINE; }
  else    { fails++; oks = 0; g_link = (fails >= LINK_OFFLINE_AFTER_FAILS) ? LINK_OFFLINE : LINK_DEGRADED; }
  if (g_link != prev) Serial.printf("[LINK] %s -> %s\n", link_name(prev), link_name(g_link));
}

// ---------- Task poll ----------
static void modbus_task(void *) {
  uint32_t last_diag = 0;
  TickType_t wake = xTaskGetTickCount();

  for (;;) {
    uint16_t m[REG_MEAS_WORDS];
    mb_result_t r = read_regs(0x04, REG_MEAS_START, REG_MEAS_WORDS, m);
    update_link(r == MB_OK);

    if (r == MB_OK) {
      Measurements s;
      xSemaphoreTake(g_lock, portMAX_DELAY);
      s = g_latest;                               // giữ diag cũ
      xSemaphoreGive(g_lock);

      s.temperature_c = (int16_t)m[0] / 10.0f;    // int16 có dấu
      s.humidity_pct  = m[1] / 10.0f;
      s.light_lux     = m[2];
      s.smoke_ppm     = m[3];
      s.status        = m[4];
      s.polled_ms     = millis();
      s.valid         = true;

      if (millis() - last_diag >= MB_DIAG_PERIOD_MS || last_diag == 0) {
        uint16_t d[REG_DIAG_WORDS];
        if (read_regs(0x04, REG_DIAG_START, REG_DIAG_WORDS, d) == MB_OK) {
          s.uptime_s    = ((uint32_t)d[0] << 16) | d[1];
          s.crc_err     = d[2];
          s.frame_err   = d[3];
          s.reset_cause = d[4];
          s.fw_ver      = d[5];
          last_diag = millis();
        }
      }

      xSemaphoreTake(g_lock, portMAX_DELAY);
      g_latest = s;
      xSemaphoreGive(g_lock);

      Serial.printf("[DATA] T=%.1fC H=%.1f%% L=%ulux smoke=%u%s status=0x%02X%s%s%s%s | up=%us crc=%u frm=%u rst=%u fw=0x%04X\n",
                    s.temperature_c, s.humidity_pct, s.light_lux, s.smoke_ppm,
                    s.smoke_ppm == SMOKE_SATURATED ? "(sat)" : "", s.status,
                    (s.status & ST_DHT_FAIL)    ? " DHT_FAIL"    : "",
                    (s.status & ST_BH1750_FAIL) ? " BH1750_FAIL" : "",
                    (s.status & ST_MQ2_WARMUP)  ? " MQ2_WARMUP"  : "",
                    (s.status & ST_MQ2_RANGE)   ? " MQ2_RANGE"   : "",
                    (unsigned)s.uptime_s, s.crc_err, s.frame_err, s.reset_cause, s.fw_ver);
    } else {
      Serial.printf("[MB] poll failed: %s | ok=%u to=%u crc=%u exc=%u other=%u\n",
                    mb_result_name(r), (unsigned)cnt_ok, (unsigned)cnt_timeout,
                    (unsigned)cnt_crc, (unsigned)cnt_exc, (unsigned)cnt_other);
    }

    vTaskDelayUntil(&wake, pdMS_TO_TICKS(MB_POLL_PERIOD_MS));
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);

  // Self-check: vector CRC từ đặc tả Modbus. Sai -> dừng, đừng đổ lỗi cho dây.
  const uint8_t v[] = {0x02, 0x07};
  if (mb_crc16(v, 2) != 0x1241) { Serial.println("CRC SELF-TEST FAILED"); for (;;) delay(1000); }

  g_lock = xSemaphoreCreateMutex();
  rs485_begin();
  xTaskCreatePinnedToCore(modbus_task, "modbus", 4096, nullptr, 5, nullptr, 1);
  Serial.println("gateway: modbus master started");
}

void loop() { vTaskDelay(pdMS_TO_TICKS(1000)); }
