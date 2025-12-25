#ifndef __RECEIVER_H
#define __RECEIVER_H

#include "bsp.h"

#define SBUS_Channel_Min 173//172
#define SBUS_Channel_Middle 991 
#define SBUS_Channel_Max 1810//1810
#define SBUS_Deadband 80
#define SBUS_Error 90

#define SBUS_SP1 SBUS_Channel_Min+0*(SBUS_Channel_Max-SBUS_Channel_Min)/5
#define SBUS_SP2 SBUS_Channel_Min+1*(SBUS_Channel_Max-SBUS_Channel_Min)/5
#define SBUS_SP3 SBUS_Channel_Min+2*(SBUS_Channel_Max-SBUS_Channel_Min)/5
#define SBUS_SP4 SBUS_Channel_Min+3*(SBUS_Channel_Max-SBUS_Channel_Min)/5
#define SBUS_SP5 SBUS_Channel_Min+4*(SBUS_Channel_Max-SBUS_Channel_Min)/5
#define SBUS_SP6 SBUS_Channel_Min+5*(SBUS_Channel_Max-SBUS_Channel_Min)/5

#define Channel_Min -800
#define Channel_Max 900

#define Channel_Deadband 10

extern int16_t Channel[18];
extern int16_t SBUS_Channel[18];
extern uint8_t SBUS_flags[8];
extern void SBUS_read(uint8_t rx_buffer[]);
extern void SBUS_printf(void);
extern void SBUS_deadband_filter(void);
extern void SBUS_map(void);
extern void Setup_Lock(void);

#endif










