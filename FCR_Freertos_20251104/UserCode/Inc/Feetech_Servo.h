#ifndef __FEETECH_SERVO_H
#define __FEETECH_SERVO_H

#include "bsp.h"

typedef struct _Feetech_Servo
{
	uint8_t ID;
	uint8_t Run_Mode;
	
	int16_t Target_Position;
	int16_t Real_Position;
	
	int16_t Target_Velocity;
	int16_t Real_Velocity;
	
	uint16_t Run_Time;
	int8_t Accel;
	
	int8_t torque_switch;
	
	int16_t Real_Current;
	int16_t Target_Current;
	uint8_t Temperature;
	uint8_t Voltage;
}Feetech_Servo;

extern void FeetechServoUartInit(UART_HandleTypeDef *uart);
extern void ServoSyncWrite(Feetech_Servo * servo, uint8_t startID,uint8_t endID);
extern void ServoSyncRead(Feetech_Servo * servo, uint8_t startID, uint8_t endID);
extern void ServoSyncCloseTorque(Feetech_Servo * servo, uint8_t startID,uint8_t endID);
extern Feetech_Servo TiltServo[4];
extern Feetech_Servo ArmServo[4];
extern void FeetechServo_read(uint8_t rx_buffer[]);
extern void FeetechServo_read_ID(uint8_t rx_buffer[], uint8_t startID, uint8_t endID);
extern void FeetechServo_ask(uint8_t id);
extern void ServoAsnyWrite(Feetech_Servo *servo);
extern void RunAsny(void);
extern void ServoTorqueSwitch(Feetech_Servo *servo,uint8_t torque_open);
extern void ServoRecovery(Feetech_Servo *servo);
extern void ServoReset(Feetech_Servo *servo);

#endif

