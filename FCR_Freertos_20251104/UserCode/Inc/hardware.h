#ifndef __hardware_H
#define __hardware_H


#include "bsp.h"
#define System_Normal 50,100,200
#define Low_Volatge 500,0,0
#define Close 0,0,0
struct board_state
{
    volatile long unsigned long run_time;
    volatile long unsigned long last_run_time;
    volatile long unsigned long last_run_time_led;
    volatile float battery_voltage;
    volatile float temperature;
};

extern uint16_t ADC1_DATA[20];
extern uint16_t ADC3_DATA[20];
extern void board_LED(uint16_t R ,uint16_t G , uint16_t B);
extern void board_LED_Signal(void);
extern void board_printf(void);
extern struct board_state board;
extern void All_Init(void);
#endif



