#ifndef __MTF01SENSOR_H
#define __MTF01SENSOR_H

#include "bsp.h"


typedef struct _MTF01_SENSOR
{
	uint8_t pack_order;
	uint32_t sysTime;
	uint32_t distance;// value>=10, if 0 means	usable 
	uint8_t SignalStrength;
	uint8_t precision;
	uint8_t Tof_Status;
	uint8_t reserved1;
	int16_t flow_x; //cm/s
	int16_t flow_y;//cm/s
    int16_t last_flow_x;
    int16_t last_flow_y;
    float alpha_filter_param;
    int16_t flow_x_filted;
    int16_t flow_y_filted;
    
	uint8_t flow_quality;
	uint8_t flow_status;
	uint16_t reserved2;
    float velocity_x;
	float velocity_y;
}MTF01_SENSOR;

extern void MTF01_read(uint8_t rx_buffer[]);
extern MTF01_SENSOR MTF01;

#endif












