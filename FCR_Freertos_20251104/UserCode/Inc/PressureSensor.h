#ifndef __PRESSURESENSOR_H
#define __PRESSURESENSOR_H

#include "bsp.h"

typedef struct _PressureSensor
{
	uint8_t ID;
	
	int32_t raw_value;
	
	UART_HandleTypeDef *PressureSensorUart;
	float value;

	void (*init)(struct _PressureSensor *sensor,  //
							uint8_t ID,
							UART_HandleTypeDef *uart
						);
					
	void (*ReadValue)(struct _PressureSensor *sensor, uint8_t rx_buffer[]); 
	void (*AskValue)(struct _PressureSensor *sensor); 
	void (*ClearValue)(struct _PressureSensor *sensor); 
	void (*Calibrate)(struct _PressureSensor *sensor); 
	
	
}PressureSensor;

extern uint8_t send_flag;
extern PressureSensor ThrustPressureSensor;
extern void PressureSensorInit(PressureSensor *sensor,uint8_t ID,UART_HandleTypeDef *uart);
#endif



