#ifndef __WIT_IMU_H
#define __WIT_IMU_H

#include "bsp.h"

typedef struct _IMU_SENSOR
{
	float ax;
	float ay;
	float az;
	
	float wx;
	float wy;
	float wz;
	
  	float wx_filted;
	float wy_filted;
	float wz_filted;
	
	float Last_wx;
	float Last_wy;
	float Last_wz;
	
	float wx_alpha;
	float wy_alpha;
	float wz_alpha;
	
	float Roll;
	float Pitch;
	float Yaw;
	
	float Last_Roll;
	float Last_Pitch;
	float Last_Yaw;
	
	float Total_Roll;
	float Total_Pitch;
	float Total_Yaw;
	
	float Hx;
	float Hy;
	float Hz;
	long unsigned long read_time;
	
	float Vx;
	float Vy;
	float Vz;
	
	float Sx;
	float Sy;
	float Sz;
	
	short Q0;
	short Q1;
	short Q2;
	short Q3;
	
	double Pressure;
	double Height;
	
	uint8_t read_lock;
//	float Q0;
//	float Q1;
//	float Q2;
//	float Q3;
	
	float Temperature;
}IMU_SENSOR;


extern IMU_SENSOR IMU;
extern void IMU_read(uint8_t rx_buffer[]);
extern void IMU_abs_Angle(IMU_SENSOR *ptr);
extern void IMU_printf(void);
extern void IMU_plot(void);
extern void IMU_Unlock(void);
extern void IMU_Save(void);
extern void IMU_Reset(void);
extern void IMU_Set_Transmit_Speed(uint8_t speed);
extern void IMU_SetBaud(uint32_t baud);
#endif












