#include "bsp.h"






/*****************ADC************************* */
#include "adc.h"
#include "foc_app.h"
/*注入转换完成中断
整个FOC的周期是通过PWM固定的周期触发电流采样，电流采样结束后触发中断，执行每个FOC周期需要执行的任务
*/
bool adc_flag[3] = {0};
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if(hadc==&hadc1){
        adc_flag[0] = true;
    }else if(hadc==&hadc2){
        adc_flag[1] = true;
    }else if(hadc==&hadc3){
        adc_flag[2] = true;
    }

    if(adc_flag[0]==true&&adc_flag[1]==true&&adc_flag[2]==true){

        adc_flag[0] = false;
        adc_flag[1] = false;
        adc_flag[2] = false;
        FOC_App_Run();                                      /*FOC周期运行*/
    }
}

/*周期中断*/
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if(hadc==&hadc1){

    }
}


/**********************************定时器***************************************** */
/*定时器捕获中断*/
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if(htim->Instance==TIM2){
        /*触发了编码器Z相*/
        FOC_ENC_IRQHandler(&FOC_MOTOR.enc);      /*执行编码器对齐函数*/
        // printf("FOC_ENC_IRQHandler: OK\r\n");
    }

    if(htim->Instance==TIM5){
        FOC_HALL_CC_IRQ_Handler(&FOC_MOTOR.hall);
    }
}

/*输出捕获中断*/
void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)
{   /*运行周期为2xpwm周期 20khz*/
     if(htim->Instance==TIM1){
        /*速度控制*/
        // FOC_Motor_Speed_Ctrl(&FOC_MOTOR);
        // printf("HAL_TIM_OC_DelayElapsedCallback\r\n");
    }
}

/*定时器周期中断*/
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{ 
    if(htim->Instance == TIM1){ /*20k Hz*/

        return;
    }

    if(htim->Instance == TIM6){     /*2000Hz的频率 0.5ms计算一次*/
        FOC_Motor_Speed_Calc(&FOC_MOTOR, 0.0005f);
        FOC_Motor_Speed_Ctrl(&FOC_MOTOR);

    }
}



