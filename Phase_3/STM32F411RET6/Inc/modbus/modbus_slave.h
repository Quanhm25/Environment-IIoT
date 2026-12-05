#ifndef MODBUS_SLAVE_H
#define MODBUS_SLAVE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MODBUS_MAX_ADU 256
#define MODBUS_MIN_ADU 4
#define MODBUS_MAX_READ_REGISTERS 125
#define MODBUS_MAX_WRITE_REGISTERS 123
#define MODBUS_BROADCAST_ADDRESS 0

#define MODBUS_FC_READ_HOLDING_REGISTERS 0x03
#define MODBUS_FC_READ_INPUT_REGISTERS 0x04
#define MODBUS_FC_WRITE_SINGLE_REGISTER 0x06
#define MODBUS_FC_WRITE_MULTIPLE_REGISTERS 0x10
#define MODBUS_EXCEPTION_FLAG 0x80

typedef enum {
	MODBUS_EX_NONE = 0x00,
	MODBUS_EX_ILLEGAL_FUNCTION = 0x01,
	MODBUS_EX_ILLEGAL_DATA_ADDRESS = 0x02,
	MODBUS_EX_ILLEGAL_DATA_VALUE = 0x03,
	MODBUS_EX_SERVER_DEVICE_FAILURE = 0x04
} modbus_exception_t;

typedef modbus_exception_t (*modbus_read_fn) (uint16_t address, uint16_t count, uint16_t *values, const void *ctx);
typedef modbus_exception_t (*modbus_write_fn) (uint16_t address, uint16_t count, uint16_t *values, void *ctx);

typedef struct {
	modbus_read_fn read_input;
	modbus_read_fn read_holding;
	modbus_write_fn write_holding;

	void *ctx;
} modbus_handlers_t;

typedef struct {
	uint32_t requests;
	uint16_t crc_errors;
	uint16_t frame_errors;
	uint16_t exceptions;
} modbus_counters_t;

typedef struct {
	uint8_t unit_id;
	modbus_handlers_t handlers;
	modbus_counters_t counters;
} modbus_slave_t;

void modbus_slave_init(modbus_slave_t *slave, uint8_t unit_id, const modbus_handlers_t *handlers);

size_t modbus_slave_handle(modbus_slave_t *slave, const uint8_t *request, size_t request_length, uint8_t *response, size_t response_capacity);
void modbus_slave_clear_counters(modbus_slave_t *slave);

#endif
