/**
 ****************************************************************************************************
 * @file        usart.c
 * @author      正点原子团队(ALIENTEK)
 * @version     V1.0
 * @date        2023-08-01
 * @brief       串口初始化代码(一般是串口1)，支持printf
 * @license     Copyright (c) 2020-2032, 广州市星翼电子科技有限公司
 ****************************************************************************************************
 * @attention
 *
 * 实验平台:正点原子 STM32G474开发板
 * 在线视频:www.yuanzige.com
 * 技术论坛:www.openedv.com
 * 公司网址:www.alientek.com
 * 购买地址:openedv.taobao.com
 *
 * 修改说明
 * V1.0 20230801
 * 第一次发布
 *
 ****************************************************************************************************
 */
#include "my_usart.h"
#include "sys.h"
#include "shell_port.h"
#include "usart.h"

/******************************************************************************************/
/* 加入以下代码, 支持printf函数, 而不需要选择use MicroLIB */

#if 1
#if (__ARMCC_VERSION >= 6010050)           /* 使用AC6编译器时 */
__asm(".global __use_no_semihosting\n\t"); /* 声明不使用半主机模式 */
__asm(".global __ARM_use_no_argv \n\t");   /* AC6下需要声明main函数为无参数格式，否则部分例程可能出现半主机模式 */

#else
/* 使用AC5编译器时, 要在这里定义__FILE 和 不使用半主机模式 */
#pragma import(__use_no_semihosting)

struct __FILE
{
    int handle;
    /* Whatever you require here. If the only file you are using is */
    /* standard output using printf() for debugging, no file handling */
    /* is required. */
};

#endif

/* 不使用半主机模式，至少需要重定义_ttywrch\_sys_exit\_sys_command_string函数,以同时兼容AC6和AC5模式 */
int _ttywrch(int ch)
{
    ch = ch;
    return ch;
}

/* 定义_sys_exit()以避免使用半主机模式 */
void _sys_exit(int x)
{
    x = x;
}

char *_sys_command_string(char *cmd, int len)
{
    return NULL;
}

/* FILE 在 stdio.h里面定义. */
FILE __stdout;

/* 重定义fputc函数, printf函数最终会通过调用fputc输出字符串到串口 */
int fputc(int ch, FILE *f)
{
    char c = (char)ch;
    lwrb_write(&usart1_tx_rb, &c, 1); // 写入环形缓冲区
    usart1_start_tx_dma_transfer();   // 启动传输
    return ch;
}
#endif
/***********************************************END*******************************************/

void usart1_init(uint32_t baudrate)
{
    huart1.Instance = USART1;                    /* USART1 */
    huart1.Init.BaudRate = baudrate;             /* 波特率 */
    huart1.Init.WordLength = UART_WORDLENGTH_8B; /* 字长为8位数据格式 */
    huart1.Init.StopBits = UART_STOPBITS_1;      /* 一个停止位 */
    huart1.Init.Parity = UART_PARITY_NONE;       /* 无奇偶校验位 */
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE; /* 无硬件流控 */
    huart1.Init.Mode = UART_MODE_TX_RX;          /* 收发模式 */
    HAL_UART_Init(&huart1);                      /* HAL_UART_Init()会使能UART1 */

    /* 该函数会开启接收中断：标志位UART_IT_RXNE，并且设置接收缓冲以及接收缓冲接收最大数据量 */
    // HAL_UART_Receive_IT(&huart1, (uint8_t *)usart1_rxbuf_byte, 1);
}

/**
 * \brief           Calculate length of statically allocated array
 */
#define ARRAY_LEN(x) (sizeof(x) / sizeof((x)[0]))

/**
 * \brief           Ring buffer instance for RX data
 */
lwrb_t usart1_rx_rb;

/**
 * \brief           Ring buffer instance for TX data
 */
lwrb_t usart1_tx_rb;

/**
 * \brief           Ring buffer data array for RX DMA
 */
uint8_t usart1_rx_rb_data[256];

/**
 * \brief           Ring buffer data array for TX DMA
 */
uint8_t usart1_tx_rb_data[1024];

/**
 * \brief           Length of currently active TX DMA transfer
 */
volatile size_t usart1_tx_dma_current_len;

/**
 * \brief           USART RX buffer for DMA to transfer every received byte
 * \note            Contains raw data that are about to be processed by different events
 */
uint8_t usart1_rx_dma_buffer[64];

/* USER CODE BEGIN 4 */
/**
 * \brief           Check for new data received with DMA
 *
 * User must select context to call this function from:
 * - Only interrupts (DMA HT, DMA TC, UART IDLE) with same preemption priority level
 * - Only thread context (outside interrupts)
 *
 * If called from both context-es, exclusive access protection must be implemented
 * This mode is not advised as it usually means architecture design problems
 *
 * When IDLE interrupt is not present, application must rely only on thread context,
 * by manually calling function as quickly as possible, to make sure
 * data are read from raw buffer and processed.
 *
 * Not doing reads fast enough may cause DMA to overflow unread received bytes,
 * hence application will lost useful data.
 *
 * Solutions to this are:
 * - Improve architecture design to achieve faster reads
 * - Increase raw buffer size and allow DMA to write more data before this function is called
 */
void usart1_rx_check(void)
{
    static size_t old_pos;
    size_t pos;

    /* Calculate current position in buffer and check for new data available */
    pos = ARRAY_LEN(usart1_rx_dma_buffer) - __HAL_DMA_GET_COUNTER(&hdma_usart1_rx);
    if (pos != old_pos)
    { /* Check change in received data */
        if (pos > old_pos)
        { /* Current position is over previous one */
            /*
             * Processing is done in "linear" mode.
             *
             * Application processing is fast with single data block,
             * length is simply calculated by subtracting pointers
             *
             * [   0   ]
             * [   1   ] <- old_pos |------------------------------------|
             * [   2   ]            |                                    |
             * [   3   ]            | Single block (len = pos - old_pos) |
             * [   4   ]            |                                    |
             * [   5   ]            |------------------------------------|
             * [   6   ] <- pos
             * [   7   ]
             * [ N - 1 ]
             */
            usart1_process_data(&usart1_rx_dma_buffer[old_pos], pos - old_pos);
        }
        else
        {
            /*
             * Processing is done in "overflow" mode..
             *
             * Application must process data twice,
             * since there are 2 linear memory blocks to handle
             *
             * [   0   ]            |---------------------------------|
             * [   1   ]            | Second block (len = pos)        |
             * [   2   ]            |---------------------------------|
             * [   3   ] <- pos
             * [   4   ] <- old_pos |---------------------------------|
             * [   5   ]            |                                 |
             * [   6   ]            | First block (len = N - old_pos) |
             * [   7   ]            |                                 |
             * [ N - 1 ]            |---------------------------------|
             */
            usart1_process_data(&usart1_rx_dma_buffer[old_pos], ARRAY_LEN(usart1_rx_dma_buffer) - old_pos);
            if (pos > 0)
            {
                usart1_process_data(&usart1_rx_dma_buffer[0], pos);
            }
        }
        old_pos = pos; /* Save current position as old for next transfers */
    }
}

/**
 * \brief           Check if DMA is active and if not try to send data
 * \return          `1` if transfer just started, `0` if on-going or no data to transmit
 */
uint8_t
usart1_start_tx_dma_transfer(void)
{
    uint32_t primask;
    uint8_t started = 0;

    /*
     * First check if transfer is currently in-active,
     * by examining the value of usart_tx_dma_current_len variable.
     *
     * This variable is set before DMA transfer is started and cleared in DMA TX complete interrupt.
     *
     * It is not necessary to disable the interrupts before checking the variable:
     *
     * When usart_tx_dma_current_len == 0
     *    - This function is called by either application or TX DMA interrupt
     *    - When called from interrupt, it was just reset before the call,
     *         indicating transfer just completed and ready for more
     *    - When called from an application, transfer was previously already in-active
     *         and immediate call from interrupt cannot happen at this moment
     *
     * When usart_tx_dma_current_len != 0
     *    - This function is called only by an application.
     *    - It will never be called from interrupt with usart_tx_dma_current_len != 0 condition
     *
     * Disabling interrupts before checking for next transfer is advised
     * only if multiple operating system threads can access to this function w/o
     * exclusive access protection (mutex) configured,
     * or if application calls this function from multiple interrupts.
     *
     * This example assumes worst use case scenario,
     * hence interrupts are disabled prior every check
     */
    primask = __get_PRIMASK();
    __disable_irq();

    if (usart1_tx_dma_current_len == 0 && (usart1_tx_dma_current_len = lwrb_get_linear_block_read_length(&usart1_tx_rb)) > 0)
    {
        /* Disable channel if enabled and clear all flags*/
        HAL_DMA_Abort(&hdma_usart1_tx);

        /* Prepare DMA data and length and start transfer*/
        HAL_UART_Transmit_DMA(&huart1, (uint8_t *)lwrb_get_linear_block_read_address(&usart1_tx_rb), usart1_tx_dma_current_len);
        started = 1;
    }
    __set_PRIMASK(primask);
    return started;
}

/**
 * \brief           Process received data over UART
 * \note            Either process them directly or copy to other bigger buffer
 * \param[in]       data: Data to process
 * \param[in]       len: Length in units of bytes
 */
void usart1_process_data(const void *data, size_t len)
{
    lwrb_write(&usart1_rx_rb, data, len); /* Write data to TX buffer for loopback */
}

/**
 * \brief           Send string to USART
 * \param[in]       str: String to send
 */
void usart1_send_string(const char *str)
{
    lwrb_write(&usart1_tx_rb, str, strlen(str)); /* Write data to TX buffer for loopback */
    usart1_start_tx_dma_transfer();              /* Then try to start transfer */
}

/* Interrupt handlers here */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == USART1)
    {
        HAL_UART_RxEventTypeTypeDef rxEventType = HAL_UARTEx_GetRxEventType(huart);

        if (rxEventType == HAL_UART_RXEVENT_HT) /* Check half-transfer complete interrupt */
        {
            usart1_rx_check();
        }
        else if (rxEventType == HAL_UART_RXEVENT_TC) /* Check transfer-complete interrupt */
        {
            usart1_rx_check();
        }
        else if (rxEventType == HAL_UART_RXEVENT_IDLE) /* Check for IDLE line interrupt */
        {
            usart1_rx_check();
            shellTask(&shell);
        }

        /* Restart DMA transfer */
        HAL_UARTEx_ReceiveToIdle_DMA(huart, usart1_rx_dma_buffer, sizeof(usart1_rx_dma_buffer));
    }
}

/* Check transfer-complete interrupt */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        lwrb_skip(&usart1_tx_rb, usart1_tx_dma_current_len); /* Skip buffer, it has been successfully sent out */
        usart1_tx_dma_current_len = 0;                       /* Reset data length */
        usart1_start_tx_dma_transfer();                      /* Start new transfer */
    }
}
