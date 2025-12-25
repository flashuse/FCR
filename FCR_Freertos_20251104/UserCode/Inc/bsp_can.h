#ifndef BSP_CAN_H
#define BSP_CAN_H
#include "bsp.h"


#define MOTOR_CAN hcan1
#define FILTER_BUF_LEN		5


extern void can_filter_init(void);
extern void CAN2_transmit(uint16_t can_id,uint8_t *pData,uint16_t DataLen);
#endif
