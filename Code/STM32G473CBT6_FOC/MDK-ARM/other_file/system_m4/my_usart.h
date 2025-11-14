#ifndef _USART_H
#define _USART_H
#include "sys.h"
#include "stdio.h"
#include "usart.h"
#include "lwrb.h"

extern lwrb_t usart1_tx_rb;
extern uint8_t usart1_tx_rb_data[256];
extern volatile size_t usart1_tx_dma_current_len;
extern uint8_t usart1_rx_dma_buffer[64];

void usart1_init(uint32_t bound);
void usart1_rx_check(void);
void usart1_process_data(const void *data, size_t len);
void usart1_send_string(const char *str);

#endif
