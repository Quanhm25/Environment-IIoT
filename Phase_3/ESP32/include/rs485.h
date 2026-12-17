#pragma once
#include "modbus_master.h"

void rs485_begin();

// Gửi 1 request, nhận 1 response. expected_len = độ dài response hợp lệ (để dừng sớm).
// Trả MB_TIMEOUT nếu không có byte nào trong timeout_ms; ngược lại MB_OK + *resp_len,
// việc validate nội dung do mb_parse_read làm.
mb_result_t rs485_transact(const uint8_t *req, size_t req_len,
                           uint8_t *resp, size_t cap, size_t *resp_len,
                           size_t expected_len, uint32_t timeout_ms);
