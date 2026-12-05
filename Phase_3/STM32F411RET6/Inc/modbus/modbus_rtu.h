#ifndef MODBUS_RTU_H
#define MODBUS_RTU_H

#include <stdbool.h>
#include <stdint.h>
#include "modbus/modbus_slave.h"

bool modbus_rtu_init(uint8_t unit_id);

void modbus_rtu_poll(void);

const modbus_counters_t *modbus_rtu_counters(void);

#endif
