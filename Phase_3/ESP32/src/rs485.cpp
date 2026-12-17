#include <Arduino.h>
#include "driver/uart.h"
#include "config.h"
#include "rs485.h"

static HardwareSerial &bus = Serial2;

void rs485_begin() {
  bus.setRxBufferSize(512);
  bus.begin(RS485_BAUD, SERIAL_8E1, RS485_RX_PIN, RS485_TX_PIN);
  // DE+/RE nối chung vào chân RTS: driver tự bật DE trước byte đầu và nhả SAU stop bit
  // cuối -> không phải tự canh timing như PA11 bên STM32.
  uart_set_pin(UART_NUM_2, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE,
               RS485_DE_RE_PIN, UART_PIN_NO_CHANGE);
  uart_set_mode(UART_NUM_2, UART_MODE_RS485_HALF_DUPLEX);
}

mb_result_t rs485_transact(const uint8_t *req, size_t req_len,
                           uint8_t *resp, size_t cap, size_t *resp_len,
                           size_t expected_len, uint32_t timeout_ms) {
  // Xả mọi thứ còn sót: response muộn của request trước sẽ bị đọc nhầm thành
  // response của request này.
  while (bus.available()) bus.read();

  bus.write(req, req_len);
  bus.flush();                       // chờ phát xong

  size_t   n = 0;
  uint32_t t_start = millis();
  uint32_t t_last_us = 0;

  for (;;) {
    while (bus.available() && n < cap) {
      uint8_t b = (uint8_t)bus.read();
      // Byte 0x00 rác ngay sau khi phát (glitch lúc đảo chiều DE). Unit id hợp lệ là 1..247
      // nên response không bao giờ bắt đầu bằng 0x00 -> bỏ, kẻo lệch frame và sai CRC.
      if (n == 0 && b == 0x00) continue;
      resp[n++] = b;
      t_last_us = micros();
    }

    if (n > 0) {
      if (n == expected_len) break;                                // đủ độ dài
      if (n == 5 && (resp[1] & 0x80)) break;                       // exception response
      if ((micros() - t_last_us) > (uint32_t)MB_INTERCHAR_GAP_MS * 1000u) break;  // hết frame
      if (n >= cap) break;
    } else if (millis() - t_start > timeout_ms) {
      *resp_len = 0;
      return MB_TIMEOUT;
    }
    vTaskDelay(1);
  }
  *resp_len = n;
  return MB_OK;
}
