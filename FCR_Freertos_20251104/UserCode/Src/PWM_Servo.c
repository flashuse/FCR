#include "PWM_Servo.h"

PWM_Servo RotorSpinServo[2];

//PWM舵机初始化函数
void PWM_Servo_Init(PWM_Servo *servo,TIM_HandleTypeDef *TIM, uint8_t CHANNEL,float min_angle,float max_angle,int dir)
{
	servo->SetAngle = PWM_Servo_SetAngle;	//传入函数指针
  	servo->TIM =TIM ;
	servo->TIM_CHANNEL = CHANNEL ;
	servo->min_angle = min_angle;
	servo->max_angle = max_angle;
	servo->dir = dir;
}

//PWM舵机角度设置
void PWM_Servo_SetAngle(PWM_Servo *servo,float Angle)
{
	uint16_t CCR_;
	if(servo->dir==1)	CCR_ = (uint16_t)map(Angle,servo->min_angle,servo->max_angle,500,2500);
	else if(servo->dir==-1)		CCR_ = (uint16_t)map(Angle,servo->max_angle,servo->min_angle,500,2500);
  	servo->angle = Angle;
	__HAL_TIM_SetCompare(servo->TIM,servo->TIM_CHANNEL,CCR_); 
}


