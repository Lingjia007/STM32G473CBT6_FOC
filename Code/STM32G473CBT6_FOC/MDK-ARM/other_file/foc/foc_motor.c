/**
 ****************************************************************************************************
 * @file        foc_motor.c
 * @author      哔哩哔哩-Rebron大侠
 * @version     V0.0
 * @date        2025-01-11
 * @brief       FOC电机状态机
 * @license     MIT License
 *              Copyright (c) 2025 Reborn大侠
 *              允许任何人使用、复制、修改和分发该代码，但需保留此版权声明。
 ****************************************************************************************************
 */

#include "foc_motor.h"
#include <foc_math.h>
#include <stdio.h>
#include <delay.h>

/**
 * @brief 电机结构体初始化
 * 
 * @param foc_motor 
 */
void FOC_Motor_Init(FOC_MOTOR_t *foc_motor)
{
    foc_motor->motor_state = MOTOR_IDLE;
}


/**
 * @brief 清除电机的FOC各项计算参数
 * 
 * @param foc_motor 
 */
static void FOC_Motor_Clear(FOC_MOTOR_t *foc_motor)
{
    abc_t abc_NULL  = {0};
    qd_t qd_NULL    = {0};
    alphabeta_t alphabeta_NULL = {0};

    /*FOC参数清除*/
    foc_motor->foc_var.I_abc = abc_NULL;
    foc_motor->foc_var.I_qd  = qd_NULL;
    foc_motor->foc_var.U_qd  = qd_NULL;
    foc_motor->foc_var.I_alphabeta = alphabeta_NULL;
    
    foc_motor->foc_var.I_qd_ref = qd_NULL;

    /*关闭PWM*/
    FOC_Port_Pwm_Stop();
}

/**
 * @brief 切换状态机的下个状态
 * 
 * @param foc_motor 
 * @param new_state 
 */
static void Motor_NextState(FOC_MOTOR_t *foc_motor, MOTOR_State_t new_state)
{
    foc_motor->motor_state = new_state;
}

/*电机开环运行*/

/**
 * @brief 直接输出Uq进行开环运行
 * 
 * @param foc_motor 
 */
void Motor_Run_Open(FOC_MOTOR_t *foc_motor)
{
    FOC_VF_t *vf = &foc_motor->sensorless.vf;

    vf->Uqd.q = 1;
    FOC_VF_Angle_Calc(vf);

    float ElAngle = vf->speed.ElAngle;

    
    qd_t In = {0};
    /*更新电流*/
    
    foc_motor->foc_var.I_abc = (foc_motor->current.I_abc);
    /*克拉克变换*/
    foc_motor->foc_var.I_alphabeta  = FOC_Clarke(foc_motor->foc_var.I_abc);

    In = Foc_Park(foc_motor->foc_var.I_alphabeta, ElAngle);

    FOC_PWM_Run(&foc_motor->pwm, vf->Uqd, ElAngle);

    foc_motor->foc_var.I_qd = In;

}


/**
 * @brief 无感方式运行
 * 
 * @param foc_motor 
 */
void Motor_SL_RUN(FOC_MOTOR_t *foc_motor)
{
    FOC_SENSORLESS_t *foc_sl = &foc_motor->sensorless;

    qd_t In = {0};
    qd_t Out = {0};
    abc_t Iabc = {0};
    float ElAngle = 0.0f;
    alphabeta_t I_alphabeta = {0};
    alphabeta_t Last_Ualphabeta = foc_motor->pwm.alpha_beta;

    /*更新电流*/
    Iabc = foc_motor->current.I_abc;
    /*克拉克变换*/
    I_alphabeta  = FOC_Clarke(Iabc);
    
    FOC_ENC_Angle_Calc(&foc_motor->enc);

    /*进入无感观测*/
    I_alphabeta = FOC_SL_RUN(&foc_motor->sensorless, I_alphabeta, Last_Ualphabeta, foc_motor->target_speed);
    ElAngle = foc_motor->sensorless.speed.ElAngle;

    // if(foc_motor->enc1){
    //     FOC_ENC_Angle_Calc(&foc_motor->enc);
    //     ElAngle = foc_motor->enc.speed.ElAngle;
    // }
    // ElAngle = foc_motor->enc.speed.ElAngle;

    // foc_sl->err = FOC_ERR(Limit_Angle(ElAngle), Limit_Angle(foc_sl->flux.speed.ElAngle));    /*计算两个观测器之间的角度误差*/

    /*无感速度错误根据过流来判断, 需要清除三环参数，否则会反复过流*/
    // if(FOC_SL_Speed_ERR(foc_sl, foc_motor->foc_var.I_qd)){       
    //     PID_Clear(&foc_motor->pid_cur_iq);
    //     PID_Clear(&foc_motor->pid_cur_id);
    //     PID_Clear(&foc_motor->pid_speed);
    // }


    /*帕克变换*/
    In = Foc_Park(I_alphabeta, ElAngle);

    /*速度环控制*/    
    foc_motor->pid_cur_iq.SetPoint = foc_motor->foc_var.I_qd_ref.q;
    foc_motor->pid_cur_id.SetPoint = foc_motor->foc_var.I_qd_ref.d;

    Out.q = PID_Position_ctrl(&foc_motor->pid_cur_iq,  In.q);
    Out.d = PID_Position_ctrl(&foc_motor->pid_cur_id,  In.d) + foc_sl->d_bias;

    switch(foc_sl->sta){
        case VF_STA:
            PID_Clear(&foc_motor->pid_cur_iq);
            PID_Clear(&foc_motor->pid_cur_id);
            PID_Clear(&foc_motor->pid_speed);
            Out = foc_sl->vf.Uqd;
            break;
        case HFI_POL_STA:
            PID_Clear(&foc_motor->pid_cur_iq);
            PID_Clear(&foc_motor->pid_cur_id);
            PID_Clear(&foc_motor->pid_speed);
            Out.d = foc_sl->d_bias; 
            Out.q = 0;
            break;
        case HFI_STA:

            /*高频注入的时候不要对d轴电流进行PID控制，否则堵转下容易反转 并且要及时清除d轴PID参数，不然跳转到SMO会出问题*/
            PID_Clear(&foc_motor->pid_cur_id);
            Out.d = foc_sl->d_bias;      

            if(foc_motor->pid_cur_iq.ActualValue_limit != foc_motor->pid_qd_limit_hif){
                /*清除积分，设置高频注入q轴电流限制*/
                PID_Clear(&foc_motor->pid_cur_iq);
                foc_motor->pid_cur_iq.ActualValue_limit = foc_motor->pid_qd_limit_hif;         /*高频注入状态 需要限制电流环*/ 
            }
            
            break;
        case SMO_STA:
            foc_motor->pid_cur_iq.ActualValue_limit = foc_motor->pid_qd_limit;
            break;
        case FLUX_STA:
            foc_motor->pid_cur_iq.ActualValue_limit = foc_motor->pid_qd_limit;
            break;
    }

    // Out = foc_sl->vf.Uqd;
    FOC_PWM_Run(&foc_motor->pwm, Out, ElAngle);

    /*计算三相反电动势*/

    /*保存参数*/
    foc_motor->foc_var.speed = foc_motor->sensorless.speed;
    // foc_motor->foc_var.speed = foc_motor->enc.speed;
    foc_motor->foc_var.I_abc = Iabc;
    foc_motor->foc_var.U_qd = foc_motor->pwm.Uqd;
    foc_motor->foc_var.I_qd = In;
    foc_motor->foc_var.I_alphabeta = I_alphabeta;
}

/**
 * @brief ABZ编码器方式运行
 * 
 * @param foc_motor 
 */
void Motor_ABZ_ENC_RUN(FOC_MOTOR_t *foc_motor)
{
    qd_t In = {0};
    qd_t Out = {0};
    abc_t Iabc = {0};
    float ElAngle = 0.0f;
    alphabeta_t I_alphabeta = {0};
    /*速度环控制*/
    foc_motor->pid_cur_iq.SetPoint = foc_motor->foc_var.I_qd_ref.q;
    foc_motor->pid_cur_id.SetPoint = foc_motor->foc_var.I_qd_ref.d;

    /*更新电流*/
    Iabc = foc_motor->current.I_abc;
    /*克拉克变换*/
    I_alphabeta  = FOC_Clarke(Iabc);
             
    ElAngle = FOC_ENC_Angle_Calc(&foc_motor->enc);

    //FOC_SMO_Angle_Calc(smo, I_alphabeta, Last_Ualphabeta); 

    /*帕克变换*/
    In = Foc_Park(I_alphabeta, ElAngle);
    Out.q = PID_Position_ctrl(&foc_motor->pid_cur_iq,  In.q);
    Out.d = PID_Position_ctrl(&foc_motor->pid_cur_id,  In.d);

   // Out = foc_motor->sensorless.vf.Uqd;
   //Out.q = foc_motor->sensorless.vf.Uqd.q;
    FOC_PWM_Run(&foc_motor->pwm, Out, ElAngle);

    /*保存参数*/
    foc_motor->foc_var.speed = foc_motor->enc.speed;
    foc_motor->foc_var.I_abc = Iabc;
    foc_motor->foc_var.U_qd = foc_motor->pwm.Uqd;
    foc_motor->foc_var.I_qd = In;
    foc_motor->foc_var.I_alphabeta = I_alphabeta;
}

/**
 * @brief 霍尔传感器方式运行
 * 
 * @param foc_motor 
 */
void Motor_HALL_RUN(FOC_MOTOR_t *foc_motor)
{
    qd_t In = {0};
    qd_t Out = {0};
    abc_t Iabc = {0};
    float ElAngle = 0.0f;
    alphabeta_t I_alphabeta = {0};
    /*速度环控制*/
    foc_motor->pid_cur_iq.SetPoint = foc_motor->foc_var.I_qd_ref.q;
    foc_motor->pid_cur_id.SetPoint = foc_motor->foc_var.I_qd_ref.d;

    /*更新电流*/
    Iabc = foc_motor->current.I_abc;
    /*克拉克变换*/
    I_alphabeta  = FOC_Clarke(Iabc);
             
    ElAngle = FOC_HALL_Angle_Calc(&foc_motor->hall);

    //FOC_SMO_Angle_Calc(smo, I_alphabeta, Last_Ualphabeta); 

    /*帕克变换*/
    In = Foc_Park(I_alphabeta, ElAngle);
    Out.q = PID_Position_ctrl(&foc_motor->pid_cur_iq,  In.q);
    Out.d = PID_Position_ctrl(&foc_motor->pid_cur_id,  In.d);

    //Out = foc_motor->sensorless.vf.Uqd;
    //Out.q = foc_motor->sensorless.vf.Uqd.q;
    FOC_PWM_Run(&foc_motor->pwm, Out, ElAngle);
    
    /*保存参数*/
    foc_motor->foc_var.speed = foc_motor->hall.speed;
    foc_motor->foc_var.I_abc = Iabc;
    foc_motor->foc_var.U_qd = foc_motor->pwm.Uqd;
    foc_motor->foc_var.I_qd = In;
    foc_motor->foc_var.I_alphabeta = I_alphabeta;
}

/**
 * @brief 运行电机状态机
 * 
 * @param foc_motor 
 */
void FOC_Motor_Run(FOC_MOTOR_t *foc_motor)
{
	MOTOR_State_t state = foc_motor->motor_state;

    switch(state){
        case MOTOR_IDLE:  /*空闲状态*/
            Motor_NextState(foc_motor, MOTOR_IDLE_START);             /*跳转到空闲启动*/
            printf("IDLE\r\n");    
            break;
        case MOTOR_IDLE_START:    
            if(0==FOC_Current_Calib(&foc_motor->current)){
                FOC_Port_Pwm_Stop();
                // FOC_Port_Pwm_Start(true, true, true, true, true, true);
                Motor_NextState(foc_motor, MOTOR_CLEAR);        /*跳转到电容充电*/
                printf("IDLE_START\r\n"); 
            }           
            break;   
        case MOTOR_IDENTIFY:    
                if(FOC_Identify_R_QD(&foc_motor->iden, 1.0f, foc_motor->current.I_abc, &foc_motor->pwm)){
                    Motor_NextState(foc_motor, MOTOR_CLEAR);
                }

                // if(FOC_Identify_R(&foc_motor->iden, 1.0f, foc_motor->current.I_abc)){
                //     Motor_NextState(foc_motor, MOTOR_CLEAR);
                // }
                
                // if(FOC_Identify_L(&foc_motor->iden, 0.5f, foc_motor->current.I_abc)){
                //     Motor_NextState(foc_motor, MOTOR_CLEAR);
                // }
                // if(FOC_Identify_L_QD(&foc_motor->iden, 2.5f, foc_motor->current.I_abc, &foc_motor->pwm)){
                //     Motor_NextState(foc_motor, MOTOR_CLEAR);
                // }
                foc_motor->foc_var.I_abc = foc_motor->current.I_abc;
            break;      
        case MOTOR_CLEAR:
            FOC_Motor_Clear(foc_motor);
            FOC_Port_Pwm_Start(true,true,true,true,true,true);                                               /*打开PWM*/
            Motor_NextState(foc_motor, MOTOR_START);                                  /*跳转到启动*/
            printf("CLEAR\r\n"); 
            break;

        case MOTOR_START:
            Motor_NextState(foc_motor, MOTOR_SL_RUN);                           /*跳转到开始启动*/
            printf("START\r\n"); 
            break;

        case MOTOR_OPEN_RUN:
            Motor_Run_Open(foc_motor);
            break;
        case MOTOR_SL_RUN:
            Motor_SL_RUN(foc_motor);
            break;  
        case MOTOR_ENC_RUN:
            /*ABZ型编码器，需要先执行开环，将ABZ电角度对齐*/
            if(foc_motor->enc.align){
                Motor_ABZ_ENC_RUN(foc_motor);
            }else{
                Motor_Run_Open(foc_motor);
            }
            break;
        case MOTOR_HALL_RUN:
            /*霍尔传感器运行*/
            Motor_HALL_RUN(foc_motor);
            break;
        default:
            break;
    }
    
}

/**
 * @brief 电机速度计算
 * 
 * @param foc_motor 
 * @param Ts 该函数的调用周期: 单位s
 */
void FOC_Motor_Speed_Calc(FOC_MOTOR_t *foc_motor, float Ts)
{
    FOC_Sensorless_Speed_Cale(&foc_motor->sensorless, Ts);                   /*无感速度计算*/
    FOC_ENC_Speed_Calc_M(&foc_motor->enc, Ts);                               /*编码器M法速度计算*/

    // FOC_Hall_Speed_Calc(&foc_motor->hall);                                  /*霍尔传感器计算速度*/
}

/**
 * @brief 速度环控制，返回电流环的设定值
 * 
 * @param foc_motor 
 */
void FOC_Motor_Speed_Ctrl(FOC_MOTOR_t *foc_motor)
{

    foc_motor->pid_speed.SetPoint = foc_motor->target_speed;

    float speed = foc_motor->foc_var.speed.AvrMecSpeed;

    if(fabsf(speed)>15000){
    //    foc_motor->target_speed  = -foc_motor->target_speed;
    }

    foc_motor->foc_var.I_qd_ref.q = PID_Position_ctrl(&foc_motor->pid_speed, speed);
    foc_motor->foc_var.I_qd_ref.d = 0.00001f;       /*不能设置为0, 为了避免pid函数里进入退饱和*/

}


/**
 * @brief 电机堵转后的操作，可自由开发
 * 
 * @param foc_motor 
 */
void FOC_Motor_Lock(FOC_MOTOR_t *foc_motor)
{
    /*清除PID参数*/
    PID_Clear(&foc_motor->pid_cur_iq);
    PID_Clear(&foc_motor->pid_cur_id);
    PID_Clear(&foc_motor->pid_speed);
}

