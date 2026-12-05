#include "modbus/modbus_slave.h"
#include "modbus/modbus_crc.h"
#include <string.h>

#define READ_REQUEST_LEN 8
#define WRITE_SINGLE_LEN 8
#define WRITE_MULTI_HDR 7
#define WRITE_MULTI_MIN 11
#define ECHO_LEN 6

static uint16_t get_u16(const uint8_t *p) {
	return (uint16_t)((uint16_t)p[0]<<8 | (uint16_t)p[1]);
}

static void put_u16(uint8_t *p, uint16_t v) {
	p[0] = (uint8_t)(v>>8);
	p[1] = (uint8_t)(v & 0xFF);
}

static size_t append_crc(uint8_t *buf, size_t len) {
	uint16_t crc = modbus_crc16(buf, len);
	buf[len] = (uint8_t)(crc & 0xFF);
	buf[len + 1] = (uint8_t)(crc >> 8);
	return len + 2;
}

static bool crc_ok(const uint8_t *f, size_t len) {
	size_t n = len - 2;
	uint16_t rx = (uint16_t)((uint16_t)f[n] | (uint16_t)f[n+1] << 8);
	return rx == modbus_crc16(f, n);
}

static size_t build_exception(uint8_t *resp, uint8_t unit, uint8_t fc, modbus_exception_t ex) {
	resp[0] = unit;
	resp[1] = fc | MODBUS_EXCEPTION_FLAG;
	resp[2] = ex;
	return append_crc(resp, 3);
}

static modbus_exception_t handle_read(modbus_slave_t *s, uint8_t fc, const uint8_t *req, size_t req_len, uint8_t *resp, size_t *resp_len) {
	if(req_len != READ_REQUEST_LEN) return MODBUS_EX_ILLEGAL_DATA_VALUE;

	uint16_t start = get_u16(&req[2]);
	uint16_t count = get_u16(&req[4]);

	if(count == 0 || count > MODBUS_MAX_READ_REGISTERS) return MODBUS_EX_ILLEGAL_DATA_VALUE;
	if ((uint32_t)start + count > 0x10000) return MODBUS_EX_ILLEGAL_DATA_ADDRESS;

	modbus_read_fn read = (fc == MODBUS_FC_READ_INPUT_REGISTERS) ? s->handlers.read_input : s->handlers.read_holding;
	if(read == NULL) return MODBUS_EX_ILLEGAL_FUNCTION;

	uint16_t values[MODBUS_MAX_READ_REGISTERS];
	modbus_exception_t ex = read(start, count, values, s->handlers.ctx);
	if (ex != MODBUS_EX_NONE) return ex;

	resp[0] = s->unit_id;
	resp[1] = fc;
	resp[2] = count * 2;
	for(uint16_t i = 0; i < count; i++) {
		put_u16(&resp[3 + (size_t)i * 2], values[i]);
	}
	*resp_len = append_crc(resp, 3 + (size_t)count * 2);
	return MODBUS_EX_NONE;
}

static modbus_exception_t handle_write_single(modbus_slave_t *s, const uint8_t *req, size_t req_len, uint8_t *resp, size_t *resp_len) {
    if (req_len != WRITE_SINGLE_LEN) return MODBUS_EX_ILLEGAL_DATA_VALUE;
    if (s->handlers.write_holding == NULL) return MODBUS_EX_ILLEGAL_FUNCTION;

    uint16_t address = get_u16(&req[2]);
    uint16_t value   = get_u16(&req[4]);

    modbus_exception_t ex = s->handlers.write_holding(address, 1u, &value, s->handlers.ctx);
    if (ex != MODBUS_EX_NONE) return ex;

    memcpy(resp, req, ECHO_LEN);
    resp[0] = s->unit_id;
    *resp_len = append_crc(resp, ECHO_LEN);
    return MODBUS_EX_NONE;
}

static modbus_exception_t handle_write_multiple(modbus_slave_t *s, const uint8_t *req, size_t req_len, uint8_t *resp, size_t *resp_len) {
    if (req_len < WRITE_MULTI_MIN) return MODBUS_EX_ILLEGAL_DATA_VALUE;
    if (s->handlers.write_holding == NULL) return MODBUS_EX_ILLEGAL_FUNCTION;

    uint16_t start      = get_u16(&req[2]);
    uint16_t count      = get_u16(&req[4]);
    uint8_t  byte_count = req[6];

    if (count == 0u || count > MODBUS_MAX_WRITE_REGISTERS) return MODBUS_EX_ILLEGAL_DATA_VALUE;
    /* byte_count thừa so với count: lệch nhau là frame hỏng, không đoán */
    if ((uint16_t)byte_count != (uint16_t)(count * 2u))    return MODBUS_EX_ILLEGAL_DATA_VALUE;
    if (req_len != (size_t)WRITE_MULTI_HDR + byte_count + 2u) return MODBUS_EX_ILLEGAL_DATA_VALUE;
    if ((uint32_t)start + count > 0x10000u)                return MODBUS_EX_ILLEGAL_DATA_ADDRESS;

    uint16_t values[MODBUS_MAX_WRITE_REGISTERS];
    for (uint16_t i = 0; i < count; i++) {
        values[i] = get_u16(&req[WRITE_MULTI_HDR + (size_t)i * 2u]);
    }

    modbus_exception_t ex = s->handlers.write_holding(start, count, values, s->handlers.ctx);
    if (ex != MODBUS_EX_NONE) return ex;

    memcpy(resp, req, ECHO_LEN);          /* response: address + count, không có data */
    resp[0] = s->unit_id;
    *resp_len = append_crc(resp, ECHO_LEN);
    return MODBUS_EX_NONE;
}

void modbus_slave_init(modbus_slave_t *slave, uint8_t unit_id, const modbus_handlers_t *handlers) {
    if (slave == NULL || handlers == NULL) return;
    memset(slave, 0, sizeof(*slave));
    slave->unit_id  = unit_id;            /* hợp lệ: 1..247 */
    slave->handlers = *handlers;
}

void modbus_slave_clear_counters(modbus_slave_t *slave) {
    if (slave == NULL) return;
    memset(&slave->counters, 0, sizeof(slave->counters));
}

size_t modbus_slave_handle(modbus_slave_t *slave, const uint8_t *request, size_t request_length,
                           uint8_t *response, size_t response_capacity) {
    if (slave == NULL || request == NULL || response == NULL) return 0;
    if (response_capacity < MODBUS_MAX_ADU) return 0;

    if (request_length < MODBUS_MIN_ADU || request_length > MODBUS_MAX_ADU) {
        slave->counters.frame_errors++;
        return 0;
    }
    if (!crc_ok(request, request_length)) {    /* CRC kiểm trước mọi thứ, kể cả address */
        slave->counters.crc_errors++;
        return 0;                              /* frame hỏng: im lặng, master sẽ timeout */
    }

    uint8_t address = request[0];
    bool broadcast  = (address == MODBUS_BROADCAST_ADDRESS);
    if (address != slave->unit_id && !broadcast) return 0;   /* không phải của mình */

    uint8_t fc = request[1];
    size_t resp_len = 0;
    modbus_exception_t ex;

    switch (fc) {
    case MODBUS_FC_READ_HOLDING_REGISTERS:
    case MODBUS_FC_READ_INPUT_REGISTERS:
        if (broadcast) return 0;               /* broadcast read không có chỗ để trả lời */
        ex = handle_read(slave, fc, request, request_length, response, &resp_len);
        break;
    case MODBUS_FC_WRITE_SINGLE_REGISTER:
        ex = handle_write_single(slave, request, request_length, response, &resp_len);
        break;
    case MODBUS_FC_WRITE_MULTIPLE_REGISTERS:
        ex = handle_write_multiple(slave, request, request_length, response, &resp_len);
        break;
    default:
        ex = MODBUS_EX_ILLEGAL_FUNCTION;
        break;
    }

    slave->counters.requests++;

    if (broadcast) return 0;                   /* broadcast write: thực hiện nhưng không trả lời */

    if (ex != MODBUS_EX_NONE) {
        slave->counters.exceptions++;
        resp_len = build_exception(response, slave->unit_id, fc, ex);
    }
    return resp_len;
}
