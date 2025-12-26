#ifndef __alorithm_H
#define __alorithm_H

#include "bsp.h"
#define Pi 3.14159

typedef struct _PID{
	
	float Target;
	float Measure;
	float Last_Measure;
	
	float Error;
	float Last_Error;
	float Last_Last_Error;
	float Sum_Error;
	
	float Deadband;

	float Proportion;
	float Integral;
	float Differential;
	
	float Kp,Ki,Kd; 
	
	float Output;
	float Output_Delta;
	
	float Output_Max;
	float Output_Min;
	
	float limit_Output_Max;
	float limit_Output_Min;
	
	float Integral_Max;
	float Integral_Min;
	
	float Output_Dir;
	
	uint16_t Cal_Interval;
	
	void (*f_param_init)(struct _PID *pid,  
						float Kp,float Ki,float Kd,
						float Integral_Max,float Integral_Min,
						float Output_Max,float Output_Min,float Output_Dir
							);
	void (*f_pid_reset)(struct _PID *pid, float kp,float ki, float kd);		
	float (*f_cal_pid_I)(struct _PID *pid, float target,float measure); 
	float (*f_cal_pid_P)(struct _PID *pid, float target,float measure); 				
}PID;

extern void PID_Init(PID* pid);
extern void All_PID_Init(void);

extern float map(float input_x,float x_min,float x_max,float y_min,float y_max);
extern float map_withDeadband(float input_x,float x_min,float x_max,float y_min,float y_max,float Deadband);
extern float deg2rad(float angle);
extern float rad2deg(float angle);
extern uint16_t CRC_cal(unsigned char *CrcBuf, unsigned char Length);
extern uint8_t check_sum_cal(uint8_t rx_buffer[],uint8_t start_index,uint8_t length);
extern uint8_t check_sum_cal_non(uint8_t rx_buffer[],uint8_t start_index,uint8_t length);

extern  PID Robot_Pitch_PID;
extern  PID Robot_Roll_PID;
extern  PID Robot_Yaw_PID;
 
extern PID Robot_Wx_PID;
extern PID Robot_Wy_PID;
extern PID Robot_Wz_PID;

extern PID Flight_Vx_PID;
extern PID Flight_Vy_PID;
extern PID Flight_Vz_PID;
 
extern PID Flight_x_PID;
extern PID Flight_y_PID;
extern PID Flight_z_PID;

extern  PID Motor_Velocity_PID[4];
extern  PID Motor_Position_PID[4];

extern float Wx_Ki_Origin;
extern float Wy_Ki_Origin;
extern float Wz_Ki_Origin;

#endif

