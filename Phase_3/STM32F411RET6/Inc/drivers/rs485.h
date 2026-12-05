#ifndef RS485_H
#define RS485_H

#include <stdbool.h>
#include <stdint.h>

#define RS485_BAUDRATE 19200
#define RS485_BITS_PER_CHAR 11
#define RS485_USART_CLK_HZ 84000000

#define RS485_BRR ((RS485_USART_CLK_HZ+RS485_BAUDRATE/2)/RS485_BAUDRATE)

#define RS485_T35_US ((RS485_BAUDRATE > 19200) ? 1750 : ((RS485_BITS_PER_CHAR * 3500000 + RS485_BAUDRATE / 2) / RS485_BAUDRATE))

#define RS485_BAUD_ACTUAL  (RS485_USART_CLK_HZ / RS485_BRR)
#define RS485_BAUD_ERR_PERMILLE \ (((RS485_BAUD_ACTUAL > RS485_BAUDRATE) ? (RS485_BAUD_ACTUAL - RS485_BAUDRATE) \ : (RS485_BAUDRATE - RS485_BAUD_ACTUAL)) \ * 1000u / RS485_BAUDRATE)

void RS485_Init(void);
uint16_t RS485_Read(uint8_t *dst, uint16_t max);
void RS485_Send(const uint8_t *d, uint16_t len);

uint16_t RS485_Available(void);
uint32_t RS485_SilenceUs(void);
uint8_t RS485_Takeerror(void);

#endif
