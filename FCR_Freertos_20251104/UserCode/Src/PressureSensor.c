#include "PressureSensor.h"

PressureSensor ThrustPressureSensor;



void ClearValue(PressureSensor *sensor)
{
	
}



void Calibrate(PressureSensor *sensor)
{
	
}


void AskValue(PressureSensor *sensor)
{
	
	
	uint8_t send_data[8];
	uint8_t index=0;
	
	uint16_t CRC_Result;
	uint8_t CRC_H,CRC_L;
	
	send_data[index] = sensor->ID;
	send_data[++index] = 0x03; //write
	

	send_data[++index] = 0x00; //Adress H
	send_data[++index] = 0x00; //Adress L
	
	send_data[++index] = 0x00; //Adress H
	send_data[++index] = 0x02; //Adress L
	

	CRC_Result = CRC_cal(send_data,6);
	CRC_H =(uint8_t)(CRC_Result >> 8);
	CRC_L =(uint8_t)(CRC_Result &(0x00FF));
	
	send_data[++index] = CRC_L; //Adress H
	send_data[++index] = CRC_H; //Adress L
	
	//HAL_UART_TransmitDMA(sensor->PressureSensorUart,send_data,sizeof(send_data),50);
	HAL_UART_Transmit(sensor->PressureSensorUart,send_data,sizeof(send_data),10);

	
	
	
}




void ReadValue(PressureSensor *sensor, uint8_t rx_buffer[])
{

		
							uint8_t  SUM = 0;
				
				
				for(int i=0;i<BUFFER_SIZE;i++)
				{			
					if(BUFFER_SIZE-i>8)
						{
						


								
							if(rx_buffer[i]==sensor->ID  && rx_buffer[i+1]==0x03)
							{
					
							uint8_t crc_buffer[9];
							uint16_t CRC_Result;
							uint8_t CRC_H,CRC_L;
								
							for(int k=0; k<9;k++)
								{
									crc_buffer[k] = rx_buffer[i+k];
								}
							
							CRC_Result = CRC_cal(crc_buffer,7);
							CRC_H =(uint8_t)(CRC_Result >> 8);
							CRC_L =(uint8_t)(CRC_Result &(0xFF));
//								for(int k=0; k<9;k++)
//								{
//									printf("%x ",rx_buffer[i+k]);
//								}
//								printf("|   %x,%x\r\n",CRC_H,CRC_L);

							//HAL_UART_Transmit(&huart5,crc_buffer,sizeof(crc_buffer),50);

							if( rx_buffer[i+8] == CRC_H && rx_buffer[i+7] == CRC_L)
//								printf("|   %x,%x\r\n",CRC_H,CRC_L);
								sensor->raw_value =  		((int32_t)rx_buffer[i+3]<<24)
																			+ ((int32_t)rx_buffer[i+4]<<16)
																			+ ((int32_t)rx_buffer[i+5]<<8)
																			+ ((int32_t)rx_buffer[i+6])
																			;
							}	
					}						

	
	
			}
}


void PressureSensorInit(PressureSensor *sensor,uint8_t ID,UART_HandleTypeDef *uart)
{
	sensor->ID = ID;
	sensor->init = PressureSensorInit;
	sensor->ClearValue = ClearValue;
	sensor->Calibrate = Calibrate;
	sensor->ReadValue = ReadValue;
	sensor->AskValue = AskValue;
	sensor->PressureSensorUart = uart;
	
}

uint16_t CRC_cal(unsigned char *CrcBuf, unsigned char Length)
{
    unsigned short crc = 0xFFFF;
		uint8_t CRC_H,CRC_L;
    unsigned char i;
    unsigned char j;
    if(Length > 78) return 0;
    j = 0;
    while(j < Length)
    {
        crc ^= CrcBuf[j];
        for(i=0; i < 8; i++)
        {
            if(crc & 0x01)
            {
                crc >>= 1;
                crc ^= 0xA001;
            }
            else
            {
                crc >>= 1;
            }
        }
        j++;
    }
//    CRC_L = crc % 0x100; 
//    CRC_H = crc / 0x100;
			CRC_H = (crc>>8)&0xFF;
			CRC_L	= crc &0xFF;
		return  crc;//((crc % 0x100)) + (crc / 0x100)<<8 ;
}


