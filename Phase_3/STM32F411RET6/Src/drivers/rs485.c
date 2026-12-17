#include <drivers/rs485.h>
#include "drivers/gpio_macro.h"

#define RX_SIZE 256
#define RX_MASK (RX_SIZE -1)

static volatile uint8_t rx_buf[RX_SIZE];
static volatile uint16_t rx_head, rx_tail;
static volatile uint32_t rx_last_us;
static volatile uint8_t rx_error;

void RS485_Init(void) {
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
	RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
	RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;

	GPIOA->MODER &= ~((3<<18) | (3<<20) | (3<<22));
	GPIOA->MODER |= ((2<<18) | (2<<20) | (1<<22));
	GPIOA->AFR[1] &= ~((0xF<<4) | (0xF<<8));
	GPIOA->AFR[1] |= ((7<<4) | (7<<8));
	GPIOA->PUPDR |= (1<<20);
	PINRESET(GPIOA, 11);

	TIM2->PSC = 84-1;
	TIM2->ARR = 0xFFFFFFFF;
	TIM2->EGR = TIM_EGR_UG;
	TIM2->CR1 = TIM_CR1_CEN;

	USART1->BRR = 0x1117; //Baudrate = 19200
	USART1->CR1 = USART_CR1_UE | USART_CR1_M | USART_CR1_PCE | //8E1
			USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
	NVIC_EnableIRQ(USART1_IRQn);
}

void USART1_IRQHandler(void) {
	uint32_t sr = USART1->SR;
	if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
		uint8_t b = (uint8_t)USART1->DR;
		rx_last_us = TIM2->CNT;

		if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
			rx_error = 1;
			return;
		}

		uint16_t n = (rx_head + 1) & RX_MASK;
		if (n != rx_tail) {
			rx_buf[rx_head] = b;
			rx_head = n;
		} else {
			rx_error = 1;
		}
	}
}

void RS485_Send(const uint8_t *d, uint16_t len) {
	PINSET(GPIOA, 11);
	for (uint16_t i = 0; i < len; i++) {
		while (!(USART1->SR & USART_SR_TXE));
		USART1->DR = d[i];
	}
	while (!(USART1->SR & USART_SR_TC));
	PINRESET(GPIOA, 11);
	(void)USART1->SR;
	(void)USART1->DR;
}

uint16_t RS485_Read(uint8_t *dst, uint16_t max) {
	uint16_t n = 0;
	while (n < max && rx_tail != rx_head) {
		dst[n++] = rx_buf[rx_tail];
		rx_tail = (rx_tail + 1) & RX_MASK;
	}
	return n;
}

uint16_t RS485_Available(void) {
	return (rx_head - rx_tail) & RX_MASK;
}

uint32_t RS485_SilenceUs(void) {
	return TIM2->CNT - rx_last_us;
}

uint8_t RS485_Takeerror(void) {
	uint8_t e = rx_error; rx_error = 0;
	return e;
}

