#pragma once
#include <stddef.h>
#include <stdint.h>

typedef enum {
  MB_OK = 0,
  MB_TIMEOUT,
  MB_SHORT_FRAME,
  MB_BAD_CRC,
  MB_WRONG_UNIT,
  MB_WRONG_FUNCTION,
  MB_BAD_LENGTH,
  MB_EXCEPTION
} mb_result_t;

uint16_t    mb_crc16(const uint8_t *data, size_t len);
const char *mb_result_name(mb_result_t r);

// Trả về độ dài frame (gồm CRC), 0 nếu tham số sai.
size_t mb_build_read(uint8_t *frame, uint8_t unit, uint8_t fc, uint16_t start, uint16_t count);

// CRC được kiểm TRƯỚC mọi thứ khác, kể cả unit id.
mb_result_t mb_parse_read(const uint8_t *frame, size_t len, uint8_t unit, uint8_t fc,
                          uint16_t count, uint16_t *values, uint8_t *exception);

// Độ dài response mong đợi cho một lệnh đọc (để transport dừng sớm).
static inline size_t mb_expected_read_len(uint16_t count) { return (size_t)count * 2 + 5; }
