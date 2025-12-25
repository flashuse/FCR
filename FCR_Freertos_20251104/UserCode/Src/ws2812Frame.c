#include "ws2812Frame.h"

uint32_t gWS2812_TimeCNT;
RGB RGB_LED;
RGB leds[LED_num]; 
 

void WS2812SendMassge(uint8_t *sendBuff, uint16_t sendSize){
 
    HAL_SPI_Transmit_DMA(&hspi1, sendBuff, sendSize);
 
}
 
 
 void CreatData(RGB *rgb, uint8_t index, uint8_t R,uint8_t G,uint8_t B){
    // 先组合成8*3个字节的数据
//    uint8_t temp[24] = {0};
    for (uint8_t i=0;i<8;i++){
         rgb->sendbuff[(index)*24+i] =  ( (G >> (7-i)) & 0x01) ? WS_BIT_1 : WS_BIT_0; 
    }
    for (uint8_t i=0;i<8;i++){
        rgb->sendbuff[(index)*24+8+i] =  ( (R >> (7-i)) & 0x01) ? WS_BIT_1 : WS_BIT_0; 
    }
    for (uint8_t i=0;i<8;i++){
        rgb->sendbuff[(index)*24+16+i] =  ( (B >> (7-i)) & 0x01) ? WS_BIT_1 : WS_BIT_0; 
    }
    // 拷贝到对应的Buff中
   
}
 

void SetWSColor(RGB *rgb, uint8_t index, uint8_t R,uint8_t G,uint8_t B){
    CreatData(rgb,index,R,G,B);
}
 

// 发送一位数据
void WS2812_SendBit(uint8_t bit) {
    if (bit) {
        // 1码：高电平≈800ns（134个NOP）
        HAL_GPIO_WritePin(WS2812_GPIO_Port,WS2812_Pin,GPIO_PIN_SET);
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();

        
        // 1码：低电平≈450ns（76个NOP）
        HAL_GPIO_WritePin(WS2812_GPIO_Port,WS2812_Pin,GPIO_PIN_RESET);
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();
    } else {
        // 0码：高电平≈400ns（67个NOP）
        HAL_GPIO_WritePin(WS2812_GPIO_Port,WS2812_Pin,GPIO_PIN_SET);
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();
        
        // 0码：低电平≈850ns（143个NOP）
        HAL_GPIO_WritePin(WS2812_GPIO_Port,WS2812_Pin,GPIO_PIN_RESET);
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
        __NOP();__NOP();__NOP();__NOP();__NOP();__NOP();__NOP();
    }
}

void WS2812_SendLED(RGB color) {
    // 按GRB顺序发送，高位在前
    for (uint8_t i = 0; i < 8; i++) WS2812_SendBit((color.G >> (7 - i)) & 0x01);  // 绿色
    for (uint8_t i = 0; i < 8; i++) WS2812_SendBit((color.R >> (7 - i)) & 0x01);    // 红色
    for (uint8_t i = 0; i < 8; i++) WS2812_SendBit((color.B >> (7 - i)) & 0x01);   // 蓝色
}


// 发送复位信号
void WS2812_Reset(void) {
    HAL_GPIO_WritePin(WS2812_GPIO_Port,WS2812_Pin,GPIO_PIN_RESET);
    HAL_Delay(1); 
}


// 显示所有LED
void WS2812_Show(RGB *leds, uint16_t num) {
    __disable_irq();    
    for (uint16_t i = 0; i < num; i++) WS2812_SendLED(leds[i]); 
    __enable_irq();
    WS2812_Reset();   
}


