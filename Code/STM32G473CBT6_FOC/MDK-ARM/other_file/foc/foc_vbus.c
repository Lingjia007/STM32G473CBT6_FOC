/**
 ****************************************************************************************************
 * @file        foc_vbus.c
 * @author      哔哩哔哩-Rebron大侠
 * @version     V0.0
 * @date        2025-01-11
 * @brief       VF强拖
 * @license     MIT License
 *              Copyright (c) 2025 Reborn大侠
 *              允许任何人使用、复制、修改和分发该代码，但需保留此版权声明。
 ****************************************************************************************************
 */

#include "foc_vbus.h"
#include "foc_math.h"



#include "adc.h"




void FOC_VBUS_Init(FOC_VBUS_t *foc_vbus)
{
    memset(foc_vbus->adc_buf, 0x00, sizeof(foc_vbus->adc_buf));

    Move_Filter_Init(&foc_vbus->vbuf_filter, 100);


    if(HAL_OK != HAL_ADC_Start_IT(&hadc1)){
    //   printf("HAL_ADC_Start_DMA: NO\r\n");
        while(1);
    }
}

void FOC_VBUS_DeInit(FOC_VBUS_t *foc_vbus)
{
    memset(foc_vbus->adc_buf, 0x00, sizeof(foc_vbus->adc_buf));

    Move_Filter_Clear(&foc_vbus->vbuf_filter);
}

float FOC_VBUS_Calc(FOC_VBUS_t *foc_vbus, uint32_t ad)
{
    // Move_Filter_fill(&foc_vbus->vbuf_filter, ad);

    float muc_ad = Move_Filter_calculate(&foc_vbus->vbuf_filter);
    
    foc_vbus->vbus = muc_ad/4095.0f*3.3f *11;

    return foc_vbus->vbus;
}









