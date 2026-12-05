#ifndef REGMAP_H
#define REGMAP_H

#include <stdbool.h>
#include <stdint.h>
#include "modbus/modbus_slave.h"

#define REGMAP_IN_TEMP 0
#define REGMAP_IN_HUMIDITY 1
#define REGMAP_IN_LIGHT 2
#define REGMAP_IN_SMOKE_PPM 3
#define REGMAP_IN_STATUS 4

#define REGMAP_MEAS_START 0
#define REGMAP_MEAS_WORDS 5

#define REGMAP_DIAG_START     100
#define REGMAP_DIAG_UPTIME_HI 100
#define REGMAP_DIAG_UPTIME_LO 101
#define REGMAP_DIAG_CRC_ERR   102
#define REGMAP_DIAG_FRAME_ERR 103
#define REGMAP_DIAG_RESET     104
#define REGMAP_DIAG_FW        105
#define REGMAP_DIAG_WORDS     6

#define REGMAP_FW_VERSION     0x0100

#define REGMAP_SMOKE_SATURATED 0xFFFF

#define REGMAP_STATUS_DHT_FAIL     (1 << 0)
#define REGMAP_STATUS_BH1750_FAIL  (1 << 1)
#define REGMAP_STATUS_MQ2_WARMUP   (1 << 2)
#define REGMAP_STATUS_MQ2_RANGE    (1 << 3)

typedef enum
{
    REGMAP_RESET_POWER_ON = 0,
    REGMAP_RESET_PIN = 1,
    REGMAP_RESET_SOFTWARE = 2,
    REGMAP_RESET_WATCHDOG = 3,
    REGMAP_RESET_BROWN_OUT = 4
} regmap_reset_cause_t;

typedef struct
{
    int16_t temperature_x10;
    uint16_t humidity_x10;
    uint16_t light_lux;
    uint16_t smoke_ppm;
    uint16_t status;
} regmap_measurements_t;

void regmap_init(void);
void regmap_publish(const regmap_measurements_t *measurements);
void regmap_set_diagnostics(uint32_t uptime_s, uint16_t crc_errors, uint16_t frame_errors);
void regmap_set_reset_cause(regmap_reset_cause_t cause);

modbus_exception_t regmap_read_input(uint16_t address, uint16_t count, uint16_t *values, const void *ctx);

#endif
