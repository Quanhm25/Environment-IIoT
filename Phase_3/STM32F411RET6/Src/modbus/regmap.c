#include "modbus/regmap.h"
#include <string.h>

static uint16_t meas[REGMAP_MEAS_WORDS];
static uint16_t diag[REGMAP_DIAG_WORDS];

void regmap_init(void) {
    memset(meas, 0, sizeof meas);
    memset(diag, 0, sizeof diag);

    /* Trước lần publish đầu tiên: coi như chưa có dữ liệu hợp lệ */
    meas[REGMAP_IN_STATUS] = REGMAP_STATUS_DHT_FAIL |
                             REGMAP_STATUS_BH1750_FAIL |
                             REGMAP_STATUS_MQ2_WARMUP;
    diag[REGMAP_DIAG_FW - REGMAP_DIAG_START] = REGMAP_FW_VERSION;
}

void regmap_publish(const regmap_measurements_t *m) {
    if (m == NULL) return;
    meas[REGMAP_IN_TEMP]      = (uint16_t)m->temperature_x10;  /* master phải đọc là int16 */
    meas[REGMAP_IN_HUMIDITY]  = m->humidity_x10;
    meas[REGMAP_IN_LIGHT]     = m->light_lux;
    meas[REGMAP_IN_SMOKE_PPM] = m->smoke_ppm;
    meas[REGMAP_IN_STATUS]    = m->status;
}

void regmap_set_diagnostics(uint32_t uptime_s, uint16_t crc_errors, uint16_t frame_errors) {
    diag[REGMAP_DIAG_UPTIME_HI - REGMAP_DIAG_START] = (uint16_t)(uptime_s >> 16);
    diag[REGMAP_DIAG_UPTIME_LO - REGMAP_DIAG_START] = (uint16_t)(uptime_s & 0xFFFFu);
    diag[REGMAP_DIAG_CRC_ERR   - REGMAP_DIAG_START] = crc_errors;
    diag[REGMAP_DIAG_FRAME_ERR - REGMAP_DIAG_START] = frame_errors;
}

void regmap_set_reset_cause(regmap_reset_cause_t cause) {
    diag[REGMAP_DIAG_RESET - REGMAP_DIAG_START] = (uint16_t)cause;
}

static bool inside(uint16_t address, uint16_t count, uint16_t start, uint16_t words) {
    return (address >= start) &&
           ((uint32_t)address + count <= (uint32_t)start + words);
}

modbus_exception_t regmap_read_input(uint16_t address, uint16_t count,
                                     uint16_t *values, const void *ctx) {
    (void)ctx;
    if (values == NULL) return MODBUS_EX_SERVER_DEVICE_FAILURE;

    /* Một lần đọc phải nằm gọn trong một block; đọc vắt qua khoảng trống 5..99 bị từ chối */
    if (inside(address, count, REGMAP_MEAS_START, REGMAP_MEAS_WORDS)) {
        memcpy(values, &meas[address - REGMAP_MEAS_START], count * sizeof(uint16_t));
        return MODBUS_EX_NONE;
    }
    if (inside(address, count, REGMAP_DIAG_START, REGMAP_DIAG_WORDS)) {
        memcpy(values, &diag[address - REGMAP_DIAG_START], count * sizeof(uint16_t));
        return MODBUS_EX_NONE;
    }
    return MODBUS_EX_ILLEGAL_DATA_ADDRESS;
}
