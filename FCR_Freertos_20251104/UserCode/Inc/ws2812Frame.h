#ifndef ws2812Frame_h
#define ws2812Frame_h

#include "bsp.h"
#include "main.h"
#include "stdint.h"
#include "string.h"
 
#define WS_BIT_1            0xF0
#define WS_BIT_0            0x80
#define WS_RESET            0x00
 
#define WS_DATALENGTH       24
#define LED_num 12


typedef struct _RGB{
	
	uint16_t num;
	uint16_t index;
	uint8_t R;
	uint8_t G;
	uint8_t B;
	uint8_t sendbuff[LED_num*24];
	void (*init)(struct _RGB *rgb, uint16_t num);

	
}RGB;

extern void SetWSColor(RGB *rgb, uint8_t index, uint8_t R,uint8_t G,uint8_t B);
extern uint32_t gWS2812_TimeCNT;

extern RGB RGB_LED;
extern RGB leds[LED_num]; 

extern void WS2812_SendBit(uint8_t bit);
extern void WS2812_SendLED(RGB color) ;
extern void WS2812_Reset(void);
extern void WS2812_Show(RGB *leds, uint16_t num);

 
#endif /* ws2812Frame_h */


