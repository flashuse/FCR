#ifndef Dshot600_H
#define Dshot600_H


#include "bsp.h"


#define ESC_CMD_BUF_LEN 18






typedef struct _Dshot_ESC{
	
	int16_t 	Real_Current;
  int16_t  	Target_Current;
	
	int32_t Target_Position;//abs angle range:[0,8191]
	int32_t Real_Position;//abs angle range:[0,8191]
	int32_t Last_Position;
	
	int32_t Target_Velocity;
	int32_t Real_Velocity;

	uint8_t Mode;
	uint8_t Temperature;
  uint8_t  	Hall;
	uint8_t Enable;
	int8_t reverse;

	int32_t	Offset_Position;
	int32_t		Round_Count;
	int32_t		Total_Angle;
	uint8_t		buf_idx;
	uint16_t	angle_buf[FILTER_BUF_LEN];
	uint16_t	fited_angle;
	uint32_t	msg_cnt;
	
	
	TIM_HandleTypeDef *TIM;
	uint8_t TIM_CHANNEL;
	uint32_t PulseBuff[ESC_CMD_BUF_LEN];
	uint16_t Throttle;
	void (*init)(struct _Dshot_ESC*esc,TIM_HandleTypeDef *TIM , uint32_t TIM_CHANNEL);
	void (*SetThrottle)(struct _Dshot_ESC *esc, uint16_t throttle);   
	void (*LoadDMA)(struct _Dshot_ESC *esc);
	

	 
	
}Dshot_ESC;


extern Dshot_ESC Rotor_ESC[4];
extern void ESC_SetThrottle(Dshot_ESC *ptr, uint16_t value);
extern void ESC_Init(Dshot_ESC*esc,TIM_HandleTypeDef *TIM , uint32_t TIM_CHANNEL );
extern void ESC_LoadDMA(Dshot_ESC*esc);

extern void UnArm(void);
#endif



