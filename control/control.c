#include "control.h"
#include "dji-motor.h"
#include "pid.h"
#include "main.h"
#include "tim.h"
#include "remote-controller.h"

PIDInstance speed_PID;
PIDInstance angle_PID;

float angle_ref;
float angle_measure;
float angle_output;
float speed_ref;
float speed_measure;
float speed_output;
float output;

uint32_t time_cnt = 0; //矩形波

void ControlInit(void)
{
    PID_Init_Config_s speed_pid_config = {
        .Kp = 0.0f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .MaxOut = 8000.0f,
        .IntegralLimit = 3000.0f
    };

    PID_Init_Config_s angle_pid_config = {
        .Kp = 0.0f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .MaxOut = 3000.0f,
        .IntegralLimit = 0.0f
    };    

    PIDInit(&speed_PID,&speed_pid_config,0.001f); //1ms(0.001s)采样时间
    PIDInit(&angle_PID,&angle_pid_config,0.001f);

    HAL_TIM_Base_Start_IT(&htim6);
}

/*
SWA   >0:电机闭环控制     <0:电机不转
SWB   >0:速度环控制       <0:角度环
SWC   >0:遥控器           <0:矩形波
*/

void ControlTask(void)
{
    if(rc_data.SWA > 0)
    {
        if(rc_data.SWB > 0)
        {
            if(rc_data.SWC > 0)
            {
                speed_ref = (float)(rc_data.rocker_rx) / 784.0f * 3000.0f;
                speed_measure = motor1_measure.speed_aps;
                speed_output = PIDCalculate(&speed_PID,speed_measure,speed_ref);
            }
            else if (rc_data.SWC < 0)
            {
                time_cnt++;
                if(time_cnt >= 5000)
                {
                    if(speed_ref >= 0)     speed_ref = -3000;
                    else if(speed_ref < 0) speed_ref = 3000;
                    time_cnt = 0;
                }
                speed_measure = motor1_measure.speed_aps;
                speed_output = PIDCalculate(&speed_PID,speed_measure,speed_ref);
            }
        }
        else if(rc_data.SWB < 0)
        {
            if(rc_data.SWC > 0)
            {
                angle_ref += (float)(rc_data.rocker_rx) / 784.0f * 360.0f * 0.001f;
                angle_measure = motor1_measure.total_angle;
                angle_output = PIDCalculate(&angle_PID,angle_measure,angle_ref);

                speed_ref = angle_output;
                speed_measure = motor1_measure.speed_aps;
                speed_output = PIDCalculate(&speed_PID,speed_measure,speed_ref);
            }
            else if(rc_data.SWC < 0)
            {
                time_cnt++;
                if(time_cnt >= 5000)
                {
                    if(angle_ref >= 0)     angle_ref = -3000;
                    else if(angle_ref < 0) angle_ref = 3000;
                    time_cnt = 0;
                }
                angle_measure = motor1_measure.total_angle;
                angle_output = PIDCalculate(&angle_PID,angle_measure,angle_ref);

                speed_ref = angle_output;
                speed_measure = motor1_measure.speed_aps;
                speed_output = PIDCalculate(&speed_PID,speed_measure,speed_ref);
            }
        }
        output = speed_output;
        MotorCurrentSend((int16_t)output);
    }
    else
    {
        MotorCurrentSend(0);

        PIDClear(&speed_PID);
        PIDClear(&angle_PID);
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        ControlTask();
    }
}