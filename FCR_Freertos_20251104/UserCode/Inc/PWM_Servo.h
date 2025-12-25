#ifndef __PWM_SERVO_H
#define __PWM_SERVO_H

#include "bsp.h"

typedef struct _PWM_Servo
{
	uint8_t ID;
	uint8_t Run_Mode;
	
	uint16_t Target_Position;
	uint16_t Real_Position;
	
	uint16_t Target_Velocity;
	uint16_t Real_Velocity;
	
	uint16_t Run_Time;
	uint8_t Accel;
	
	int16_t Real_Current;
	int16_t Target_Current;
	uint8_t Temperature;
	uint8_t Voltage;
	
	int dir;
	float angle;
    TIM_HandleTypeDef *TIM;
	uint8_t TIM_CHANNEL;
	float min_angle;
	float max_angle;

	void (*SetAngle)(struct _PWM_Servo *servo, float Angle ); 

}PWM_Servo;

extern void PWM_Servo_SetAngle(PWM_Servo *servo,float Angle);
extern void PWM_Servo_Init(PWM_Servo *servo,TIM_HandleTypeDef *TIM, uint8_t CHANNEL,float min_angle,float max_angle,int dir);
extern PWM_Servo RotorSpinServo[2];

#endif



