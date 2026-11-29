#include "main.h"
#include "can.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "can_and_motor.h"
#include "pid.h"
#include "remote_control.h"

float speed_measure;
float speed_ref;
float speed_output;
float angle_measure;
float angle_ref;
float angle_output;
uint16_t timecnt;
PID_Init_Config_s pidconfig_speed;
PID_Init_Config_s pidconfig_angle;
PIDInstance speed_PID;
PIDInstance angle_PID;

void motorcontrolInit(){
  pidconfig_speed.IntegralLimit=1000;
  pidconfig_speed.Kd=0;
  pidconfig_speed.Ki=5;
  pidconfig_speed.Kp=1.4;
  pidconfig_speed.MaxOut=1000;
  PIDInit(&speed_PID,&pidconfig_speed,0.001);
  pidconfig_angle.IntegralLimit=1000;
  pidconfig_angle.Kd=6;
  pidconfig_angle.Ki=0;
  pidconfig_angle.Kp=300;
  pidconfig_angle.MaxOut=3000;
  PIDInit(&angle_PID,&pidconfig_angle,0.001);
  timecnt=0;
}


void motorcontrolTASK(){
    if (re.sw_a>0)//电机启动
    {
        if (re.sw_b>0)//速度环
        {
            if (re.sw_c>0)//遥控器的值
            {
                speed_ref=(float)(re.left_stick_x)/784.0f*3000.0f;
                speed_measure=motor1_measure.speed_aps;
                speed_output=PIDCalculate(&speed_PID,speed_measure,speed_ref);
            }
            else if(re.sw_c<0){
                timecnt++;
                if(timecnt>=5000){
                    if(speed_ref>=0) speed_ref=-2400;
                    else if(speed_ref<0) speed_ref=2400; 
                    timecnt=0;
                }
                speed_measure=motor1_measure.speed_aps;
                speed_output=PIDCalculate(&speed_PID,speed_measure,speed_ref);
            }
            
              massagesend((int16_t)speed_output);
        }
        else if (re.sw_b < 0)   // 角度环控制
        {
            if(re.sw_c > 0)
            {
                angle_ref += (float)(re.left_stick_x) / 784.0f * 360.0f * 0.001f;   // 目标角度,单位度
                angle_measure = motor1_measure.total_angle;                            // 实际角度,单位度
                angle_output = PIDCalculate(&angle_PID, angle_measure, angle_ref);

                speed_ref = angle_output;                          // 速度环目标速度,单位度/秒
                speed_measure = motor1_measure.speed_aps;          // 实际速度,单位度/秒
                speed_output = PIDCalculate(&speed_PID, speed_measure, speed_ref);
            }
            else if (re.sw_c < 0)
            {
                timecnt++;
                if(timecnt >= 5000)        // 5s切换一次
                {
                    if(angle_ref >= 0)      angle_ref = -180;
                    else if(angle_ref < 0)  angle_ref = 180;
                    timecnt = 0;
                }
                angle_measure = motor1_measure.total_angle;            // 实际角度,单位度
                angle_output = PIDCalculate(&angle_PID, angle_measure, angle_ref);

                speed_ref = angle_output;                          // 速度环目标速度,单位度/秒
                speed_measure = motor1_measure.speed_aps;          // 实际速度,单位度/秒
                speed_output = PIDCalculate(&speed_PID, speed_measure, speed_ref);
            }
            massagesend((int16_t)speed_output);
      
    }}

    else if (re.sw_a<0)
    {
        massagesend(0);
        PIDClear(&angle_PID);
        PIDClear(&speed_PID);
    }
    
    
}



void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
  if (htim==&htim6)
  {
    motorcontrolTASK();
  }
  
  
}