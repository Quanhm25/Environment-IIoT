#include "modbus/modbus_rtu.h"
#include "modbus/regmap.h"
#include "drivers/rs485.h"

#define RX_CHUNK 32u

static modbus_slave_t slave;
static uint8_t rx_frame[MODBUS_MAX_ADU];
static uint8_t tx_frame[MODBUS_MAX_ADU];
static size_t  rx_len;
static bool    rx_overflow;

bool modbus_rtu_init(uint8_t unit_id) {
    if (unit_id < 1u || unit_id > 247u) return false;

    const modbus_handlers_t handlers = {
        .read_input    = regmap_read_input,
        .read_holding  = NULL,      /* chưa có holding register => ILLEGAL_FUNCTION */
        .write_holding = NULL,
        .ctx           = NULL,
    };
    modbus_slave_init(&slave, unit_id, &handlers);

    rx_len = 0;
    rx_overflow = false;
    return true;
}

void modbus_rtu_poll(void) {
    uint8_t chunk[RX_CHUNK];
    uint16_t n;

    /* 1. Gom byte từ ring buffer vào frame đang dựng */
    while ((n = RS485_Read(chunk, sizeof chunk)) > 0u) {
        for (uint16_t i = 0; i < n; i++) {
            if (rx_len < sizeof rx_frame) rx_frame[rx_len++] = chunk[i];
            else                          rx_overflow = true;
        }
    }

    /* 2. Frame chỉ kết thúc khi đường truyền im lặng đủ T3.5.
          Phải kiểm tra SAU khi đã gom byte (ISR ghi timestamp trước khi push). */
    if (RS485_SilenceUs() < RS485_T35_US) return;

    /* Gọi cả khi rx_len == 0, để cờ lỗi của một byte lẻ không dính sang frame sau */
    bool bad = RS485_Takeerror() || rx_overflow;
    if (rx_len == 0u) return;

    if (bad) {
        slave.counters.frame_errors++;      /* parity/framing/overrun/tràn: bỏ cả frame */
    } else {
        size_t r = modbus_slave_handle(&slave, rx_frame, rx_len, tx_frame, sizeof tx_frame);
        if (r > 0u) RS485_Send(tx_frame, (uint16_t)r);
    }

    rx_len = 0;
    rx_overflow = false;
}

const modbus_counters_t *modbus_rtu_counters(void) {
    return &slave.counters;
}
