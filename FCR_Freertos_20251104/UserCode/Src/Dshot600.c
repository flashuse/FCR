 #include "Dshot600.h" 

//定时器 4分频168/4=18mhz ;
//pwm波周期 1.67us 

#define ESC_BIT_0     14
#define ESC_BIT_1     27  
#define ESC_BIT_RESET 0

uint16_t ESC_CMD[ESC_CMD_BUF_LEN]={0};
Dshot_ESC Rotor_ESC[4];

void ESC_Init(Dshot_ESC*esc,TIM_HandleTypeDef *TIM , uint32_t TIM_CHANNEL )
{
	esc->SetThrottle = ESC_SetThrottle;
    esc->TIM =TIM ;
	esc->TIM_CHANNEL =TIM_CHANNEL ;
}


/*************************************************************
** Function name:       prepareDshotPacket
** Descriptions:        CRC校验以及要不要回传信息
** Input parameters:    value: 油门大小 注意取值范围, requestTelemetry 是否请求回传数据
** Output parameters:   None
** Returned value:      None
** Remarks:             None
*************************************************************/
static uint16_t prepareDshotPacket(const uint16_t value, bool requestTelemetry)
{
    // 油门大小为11位  所以这里先左移一位 添加上请求回传标志共12位
    uint16_t packet = (value << 1) | (requestTelemetry ? 1 : 0);
 
    // 将12位数据分为3组 每组4位, 进行异或
    // compute checksum
    int csum = 0;
    int csum_data = packet;
    for (int i = 0; i < 3; i++) {
        csum ^=  csum_data;   // xor data by nibbles
        csum_data >>= 4;
    }
    //取最后四位 其他的不要 
    csum &= 0xf;
    // append checksum 将CRC添加到后四位
    packet = (packet << 4) | csum;
    return packet;
}
 
 
/*************************************************************
** Function name:       pwmWriteDigital
** Descriptions:        根据输入 填充esc_cmd,填充的数值代表每一位的高低电平
** Input parameters:    None
** Output parameters:   None
** Returned value:      None
** Remarks:             None
*************************************************************/
void ESC_SetThrottle(Dshot_ESC *ptr, uint16_t value)
{
	value = ( (value > 2047) ? 2047 : value );
	value = prepareDshotPacket(value, 0);
  ptr->PulseBuff[0]  = (value & 0x8000) ? ESC_BIT_1 : ESC_BIT_0;
  ptr->PulseBuff[1]  = (value & 0x4000) ? ESC_BIT_1 : ESC_BIT_0;
  ptr->PulseBuff[2]  = (value & 0x2000) ? ESC_BIT_1 : ESC_BIT_0;
  ptr->PulseBuff[3]  = (value & 0x1000) ? ESC_BIT_1 : ESC_BIT_0;
  ptr->PulseBuff[4]  = (value & 0x0800) ? ESC_BIT_1 : ESC_BIT_0;
  ptr->PulseBuff[5]  = (value & 0x0400) ? ESC_BIT_1 : ESC_BIT_0;
  ptr->PulseBuff[6]  = (value & 0x0200) ? ESC_BIT_1 : ESC_BIT_0;
  ptr->PulseBuff[7]  = (value & 0x0100) ? ESC_BIT_1 : ESC_BIT_0;
  ptr->PulseBuff[8]  = (value & 0x0080) ? ESC_BIT_1 : ESC_BIT_0;
  ptr->PulseBuff[9]  = (value & 0x0040) ? ESC_BIT_1 : ESC_BIT_0;
  ptr->PulseBuff[10] = (value & 0x0020) ? ESC_BIT_1 : ESC_BIT_0;
  ptr->PulseBuff[11] = (value & 0x0010) ? ESC_BIT_1 : ESC_BIT_0; 	
  ptr->PulseBuff[12] = (value & 0x8) ? ESC_BIT_1 : ESC_BIT_0;
  ptr->PulseBuff[13] = (value & 0x4) ? ESC_BIT_1 : ESC_BIT_0;
  ptr->PulseBuff[14] = (value & 0x2) ? ESC_BIT_1 : ESC_BIT_0;
  ptr->PulseBuff[15] = (value & 0x1) ? ESC_BIT_1 : ESC_BIT_0;
  ptr->PulseBuff[16] = ESC_BIT_RESET;
  ptr->PulseBuff[17] = ESC_BIT_RESET;
}

 
/*************************************************************
** Function name:       HAL_TIM_PWM_PulseFinishedCallback
** Descriptions:        每次DMA发送完后会进这个回调函数，可以做标记。要记得关闭DMA
** Input parameters:    None
** Output parameters:   None
** Returned value:      None
** Remarks:             None
*************************************************************/

void ESC_LoadDMA(Dshot_ESC*esc)
{
  HAL_TIM_PWM_Start_DMA(esc->TIM,esc->TIM_CHANNEL,(uint32_t *)esc->PulseBuff,ESC_CMD_BUF_LEN);
}


void UnArm()
{
  Rotor_ESC[0].Throttle=0;
  Rotor_ESC[0].SetThrottle(&Rotor_ESC[0],Rotor_ESC[0].Throttle);
  
  Rotor_ESC[1].Throttle=0;
  Rotor_ESC[1].SetThrottle(&Rotor_ESC[1],Rotor_ESC[1].Throttle);
  
  Rotor_ESC[2].Throttle=0;
  Rotor_ESC[2].SetThrottle(&Rotor_ESC[2],Rotor_ESC[2].Throttle);
  
  Rotor_ESC[3].Throttle=0;
  Rotor_ESC[3].SetThrottle(&Rotor_ESC[3],Rotor_ESC[3].Throttle);

	HAL_Delay(4000);
}


//void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
//{
//	if(htim->Instance==TIM3)
//		HAL_TIM_PWM_Stop_DMA(&htim3,TIM_CHANNEL_1);
//	else if(htim->Instance==TIM4)
//	  HAL_TIM_PWM_Stop_DMA(&htim4,TIM_CHANNEL_3);
//}


