#ifndef __MYACTUATOR_H
#define __MYACTUATOR_H


#include "bsp.h"



#define MODE_POSITION 2
#define MODE_VELOCITY 1
#define MOTOR_STOP 0



typedef enum
{
    CAN_X6_S2_ALL = 0x280,
    CAN_X6_S2_M1_ID = 0x141,
    CAN_X6_S2_M2_ID = 0x142,
    CAN_X6_S2_M3_ID = 0x143,
    CAN_X6_S2_M4_ID = 0x144,


} MyActuator_Motor_ID;

typedef struct _MyActuator{
	
	
	uint32_t CAN_ID;
	int16_t 	Real_Current;
  int16_t  	Target_Current;
	
	int64_t Target_Position;//abs angle range:
	int32_t Real_Position;//abs angle range:[0,65535]
	int32_t Last_Position;
	uint16_t Encoder_Position;
	int64_t		Total_Angle;
	int64_t		Last_Total_Angle;
	int64_t Actuator_Offset;
	
	int64_t Multi_Angle;
	int64_t Motor_Angle;
	int64_t Last_Motor_Angle;
	
	uint8_t Motor_Angle_read_lock;
	int64_t Encoder;
	int64_t Encoder_Offset;
	int64_t Encoder_Raw;
	
	uint16_t Circle_Angle;
	
	
	int32_t Target_Velocity;
	int32_t Real_Velocity;
	float My_Velocity;
	float Last_My_Velocity;
	float My_Accelerate;
	float Last_My_Accelerate;
  float My_Torque_External;
	float Torque;
	float J;
	uint8_t Mode;
	uint8_t Temperature;
	uint8_t Enable;
	int64_t reverse;
	
	
	int16_t iq_Kp;
	int16_t iq_Ki;
	
	int16_t speed_Kp;
	int16_t speed_Ki;
	
	int16_t angle_Kp;
	int16_t angle_Ki;

long unsigned long read_time;
long unsigned long last_read_time;


  void (*f_Actuator_Init)(struct _MyActuator *actuator , uint32_t can_id);
	void (*f_Position_Mode2)(struct _MyActuator *actuator, int32_t Target_Position, uint16_t Max_Velocity);
	void(*f_Actuator_Reply)(struct _MyActuator *actuator, uint8_t data[8]);

	 
	
}MyActuator;

extern MyActuator Actuator[5];

extern void Actuator_total_angle_read(MyActuator *ptr);
extern void Actuator_CMD(uint8_t ID,uint8_t Mode,float Target);
extern void Actuator_Init(MyActuator *actuator,uint32_t can_id);


extern void Actuator_Ask2(MyActuator *ptr);
extern void Actuator_Ask_MultiAngle(MyActuator *ptr);
extern void Actuator_Ask_EncoderRaw(MyActuator *ptr);
extern void Actuator_Ask_EncoderOffset(MyActuator *ptr);
extern void Actuator_Ask_MotorAngle(MyActuator *ptr);
extern void Actuator_Ask_CircleAngle(MyActuator *ptr);


extern int64_t Actuator_Motor_Angle_read(MyActuator *ptr);
extern int64_t Actuator_Total_Angle_read(MyActuator *ptr);
extern float Actuator_My_Velocity_read(MyActuator *ptr);
extern float Actuator_My_Accelerate_read(MyActuator *ptr);
extern float Torque_External_Cal(MyActuator *ptr);
extern void Actuator_Admittance_control(MyActuator *ptr, float X_d , float K,float D,float M);

extern void Position_Mode6(MyActuator *ptr, int32_t Delta_Position, uint16_t Max_Velocity);
extern void Position_Mode2(MyActuator *ptr, int32_t Target_Position, uint16_t Max_Velocity);
extern void Position_Mode1(MyActuator *ptr, int32_t Target_Position);
extern void Actuator_Reply(MyActuator *ptr, uint8_t data[8]);
extern void Velocity_Mode(MyActuator *ptr, int32_t Target_Velocity);
extern void Torque_Mode(MyActuator *ptr, int16_t Target_Torque);
extern void Torque_Mode_All(int16_t Target_Torque1,int16_t Target_Torque2,int16_t Target_Torque3,int16_t Target_Torque4);
extern void Actuator_Set_Zero(MyActuator *ptr);
#endif



