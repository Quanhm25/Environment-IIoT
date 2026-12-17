#include "modbus_master.h"

uint16_t mb_crc16(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  if (data == nullptr) return crc;          // '==' (không phải '=')
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++)
      crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0xA001) : (uint16_t)(crc >> 1);
  }
  return crc;
}

const char *mb_result_name(mb_result_t r) {
  switch (r) {
    case MB_OK:             return "ok";
    case MB_TIMEOUT:        return "timeout";
    case MB_SHORT_FRAME:    return "short frame";
    case MB_BAD_CRC:        return "bad crc";
    case MB_WRONG_UNIT:     return "wrong unit";
    case MB_WRONG_FUNCTION: return "wrong function";
    case MB_BAD_LENGTH:     return "bad length";
    case MB_EXCEPTION:      return "exception";
  }
  return "unknown";
}

size_t mb_build_read(uint8_t *f, uint8_t unit, uint8_t fc, uint16_t start, uint16_t count) {
  if (f == nullptr || unit < 1 || unit > 247) return 0;
  if (fc != 0x03 && fc != 0x04) return 0;
  if (count == 0 || count > 125) return 0;
  f[0] = unit;
  f[1] = fc;
  f[2] = start >> 8;  f[3] = start & 0xFF;
  f[4] = count >> 8;  f[5] = count & 0xFF;
  uint16_t crc = mb_crc16(f, 6);
  f[6] = crc & 0xFF;          // CRC: byte thấp trước
  f[7] = crc >> 8;
  return 8;
}

mb_result_t mb_parse_read(const uint8_t *f, size_t len, uint8_t unit, uint8_t fc,
                          uint16_t count, uint16_t *values, uint8_t *exception) {
  if (f == nullptr || values == nullptr || len < 5) return MB_SHORT_FRAME;

  uint16_t rx  = (uint16_t)(f[len - 2] | (f[len - 1] << 8));
  if (rx != mb_crc16(f, len - 2)) return MB_BAD_CRC;

  if (f[0] != unit) return MB_WRONG_UNIT;

  if (f[1] == (uint8_t)(fc | 0x80)) {
    if (len != 5) return MB_BAD_LENGTH;
    if (exception) *exception = f[2];
    return MB_EXCEPTION;
  }
  if (f[1] != fc) return MB_WRONG_FUNCTION;
  if (len != mb_expected_read_len(count)) return MB_BAD_LENGTH;
  if (f[2] != count * 2) return MB_BAD_LENGTH;

  for (uint16_t i = 0; i < count; i++)
    values[i] = (uint16_t)((f[3 + i * 2] << 8) | f[4 + i * 2]);
  return MB_OK;
}
