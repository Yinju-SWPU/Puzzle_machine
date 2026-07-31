#ifndef __UART_PROTOCOL_H
#define __UART_PROTOCOL_H

#include "main.h"

#define RX_BUFFER_SIZE 128
extern uint8_t rx_dma_buf[RX_BUFFER_SIZE];

// 函数声明
void UART_RingBuf_Poll(void);

#endif