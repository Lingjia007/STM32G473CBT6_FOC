#include "bsp.h"
#include <string.h>
#include <stdbool.h>
#include <tim.h>
#include "foc_app.h"

void BSP_Init(void)
{

    delay_init(170);
    usart1_init(115200);

    delay_ms(100);

    MX_USB_Device_Init();

    lwrb_init(&usart1_tx_rb, usart1_tx_rb_data, sizeof(usart1_tx_rb_data));

    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, usart1_rx_dma_buffer, sizeof(usart1_rx_dma_buffer));

    usart1_send_string("BSP_Init: OK\r\n");

    FOC_Init();
}
