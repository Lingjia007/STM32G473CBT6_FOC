
#ifndef _FOC_ABZENC_H
#define _FOC_ABZENC_H

#include <stdbool.h>

#include "foc_type.h"
#include "foc_filter.h"

typedef struct
{
    bool align;
    uint32_t period;            /*一周的计数值*/

    ENC_Dir dir;
    SPEED_t speed;
    float PhaseShift; 

    int32_t over_count;         /*定时器发生的溢出次数*/                    
    int32_t PreviousCapture;    /*上次捕捉到的计数值*/    

    MOVE_FILTER_t move_filter;
}FOC_ABZENC_t;



void FOC_ABZENC_Init(FOC_ABZENC_t *enc, uint32_t period, uint32_t pole_pairs);
void FOC_ABZENC_Clear(FOC_ABZENC_t *enc);

float FOC_ABZENC_Angle_Calc(FOC_ABZENC_t *enc);
float FOC_ABZENC_Speed_Calc_T(FOC_ABZENC_t *enc, float t);
float FOC_ABZENC_Speed_Calc_M(FOC_ABZENC_t *enc, float t);


#endif
