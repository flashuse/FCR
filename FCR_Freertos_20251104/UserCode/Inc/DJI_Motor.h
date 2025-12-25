#ifndef DJI_MOTOR_H
#define DJI_MOTOR_H

#include "bsp.h"

#define FILTER_BUF_LEN		5
#define MODE_OPEN_LOOP_VELOCITY 3
#define MODE_POSITION 2
#define MODE_VELOCITY 1
#define MODE_STOP 0

typedef enum
{
	CAN_2006Moto_ALL_ID = 0x200,
	CAN_2006Moto1_ID = 0x201,
	CAN_2006Moto2_ID = 0x202,
	CAN_2006Moto3_ID = 0x203,
	CAN_2006Moto4_ID = 0x204,
	
}CAN_Message_ID;

typedef enum
{
    CAN_CHASSIS_ALL_ID = 0x200,
    CAN_3508_M1_ID = 0x201,
    CAN_3508_M2_ID = 0x202,
    CAN_3508_M3_ID = 0x203,
    CAN_3508_M4_ID = 0x204,

    CAN_YAW_MOTOR_ID = 0x205,
    CAN_PIT_MOTOR_ID = 0x206,
    CAN_TRIGGER_MOTOR_ID = 0x207,
    CAN_GIMBAL_ALL_ID = 0x1FF,

} can_msg_id_e;

typedef struct{
	int16_t Real_Current;
 	int16_t Target_Current;
	
	int32_t Target_Position;//abs angle range:[0,8191]
	int32_t Real_Position;//abs angle range:[0,8191]
	int32_t Last_Position;
	
	int32_t Target_Velocity;
	int32_t Real_Velocity;

	uint8_t Mode;
	uint8_t Temperature;
  	uint8_t Hall;
	uint8_t Enable;
	int8_t reverse;

	int32_t	Offset_Position;
	int32_t	Round_Count;
	int32_t	Total_Angle;
	uint8_t	buf_idx;
	uint16_t angle_buf[FILTER_BUF_LEN];
	uint16_t fited_angle;
	uint32_t msg_cnt;
}RoboMaster_Motor;

extern RoboMaster_Motor Motor[4];

extern void Motor_All_reset_ID(void);
extern void Motor_measure(RoboMaster_Motor *ptr, uint8_t data[8]);
extern void Motor_offset_read(RoboMaster_Motor *ptr, uint8_t data[8]);
extern void Motor_total_angle_read(RoboMaster_Motor *ptr);
extern void Motor_set(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);
extern void Motor_printf(void);
extern void Motor_CMD(uint8_t ID,uint8_t Mode,int32_t Target);
extern void Motor_Enable_Check(void);
extern const RoboMaster_Motor *get_chassis_motor_measure_point(uint8_t i);

#endif



