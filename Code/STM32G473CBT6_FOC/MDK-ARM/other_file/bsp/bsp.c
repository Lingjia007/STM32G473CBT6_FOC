#include "bsp.h"
#include <string.h>
#include <stdbool.h>
#include <tim.h>
#include "foc_app.h"
#include "shell_port.h"

void BSP_Init(void)
{

    delay_init(170);
    usart1_init(115200);

    delay_ms(100);

    lwrb_init(&usart1_rx_rb, usart1_rx_rb_data, sizeof(usart1_rx_rb_data));
    lwrb_init(&usart1_tx_rb, usart1_tx_rb_data, sizeof(usart1_tx_rb_data));

    userShellInit();

    printf("\r\nBSP_Init: Start.\r\n");

    MX_USB_Device_Init();

    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, usart1_rx_dma_buffer, sizeof(usart1_rx_dma_buffer));

    printf("BSP_Init: OK.\r\n");

    printf("FOC_Init: Start.\r\n");

    FOC_Init();
}
