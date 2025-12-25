#include "Receiver.h"

int16_t Channel[18];
int16_t SBUS_Channel[18];
uint8_t SBUS_flags[8];
uint16_t CH[18];  // ???
uint8_t  rc_flag = 0;

//解析SBUS协议的数据包，存储到CH数组中
void Sbus_Data_Count(uint8_t *buf)
{
	CH[ 0] = ((int16_t)buf[ 2] >> 0 | ((int16_t)buf[ 3] << 8 )) & 0x07FF;
	CH[ 1] = ((int16_t)buf[ 3] >> 3 | ((int16_t)buf[ 4] << 5 )) & 0x07FF;
	CH[ 2] = ((int16_t)buf[ 4] >> 6 | ((int16_t)buf[ 5] << 2 )  | (int16_t)buf[ 6] << 10 ) & 0x07FF;
	CH[ 3] = ((int16_t)buf[ 6] >> 1 | ((int16_t)buf[ 7] << 7 )) & 0x07FF;
	CH[ 4] = ((int16_t)buf[ 7] >> 4 | ((int16_t)buf[ 8] << 4 )) & 0x07FF;
	CH[ 5] = ((int16_t)buf[ 8] >> 7 | ((int16_t)buf[ 9] << 1 )  | (int16_t)buf[10] <<  9 ) & 0x07FF;
	CH[ 6] = ((int16_t)buf[10] >> 2 | ((int16_t)buf[11] << 6 )) & 0x07FF;
	CH[ 7] = ((int16_t)buf[11] >> 5 | ((int16_t)buf[12] << 3 )) & 0x07FF;
	CH[ 8] = ((int16_t)buf[13] << 0 | ((int16_t)buf[14] << 8 )) & 0x07FF;
	CH[ 9] = ((int16_t)buf[14] >> 3 | ((int16_t)buf[15] << 5 )) & 0x07FF;
	CH[10] = ((int16_t)buf[15] >> 6 | ((int16_t)buf[16] << 2 )  | (int16_t)buf[17] << 10 ) & 0x07FF;
	CH[11] = ((int16_t)buf[17] >> 1 | ((int16_t)buf[18] << 7 )) & 0x07FF;
	CH[12] = ((int16_t)buf[18] >> 4 | ((int16_t)buf[19] << 4 )) & 0x07FF;
	CH[13] = ((int16_t)buf[19] >> 7 | ((int16_t)buf[20] << 1 )  | (int16_t)buf[21] <<  9 ) & 0x07FF;
	CH[14] = ((int16_t)buf[21] >> 2 | ((int16_t)buf[22] << 6 )) & 0x07FF;
	CH[15] = ((int16_t)buf[22] >> 5 | ((int16_t)buf[23] << 3 )) & 0x07FF;
}


void SBUS_read(uint8_t rx_buffer[])
{
	for(int i=-1;i<BUFFER_SIZE;i++)
	{						
		if(BUFFER_SIZE-i>28)
		{
			// printf("data");
			// 								for(int j = 0;j<25;j++)
			// 	{printf("%x,",rx_buffer[j]);}
			// 	printf("\r\n");
			if(rx_buffer[i+1] == 0x0F && rx_buffer[i+25] ==0x00)
			{	
				//printf("here");
				// Channel[ 0 ] = ( ((int16_t)rx_buffer[i+ 2]&0x07) << 8 ) +  (int16_t)rx_buffer[i+ 1]; //sBus[ 2] low3 + sBus[ 1] low8
				// Channel[ 1 ] = ( ((int16_t)rx_buffer[i+ 3]&0x3F) << 5 ) + (((int16_t)rx_buffer[i+ 2]) >> 3 ); //sBus[ 3] low6 + sBus[ 2] high5
				// Channel[ 2 ] = ( ((uint16_t)rx_buffer[i+ 5]&0x01) << 10) + ((uint16_t)rx_buffer[i+ 4] << 2 ) + ((uint16_t)rx_buffer[i+ 3] >> 6); //sBus[ 5] low1 + sBus[ 4] low8 + sBus[ 3] high2
				// Channel[ 3 ] = ( ((uint16_t)rx_buffer[i+ 6]&0x0F) << 7 ) + ((uint16_t)rx_buffer[i+ 5] >> 1 ); //sBus[ 6] low4 + sBus[ 5] high7
				// Channel[ 4 ] = ( ((uint16_t)rx_buffer[i+ 7]&0x7F) << 4 ) + ((uint16_t)rx_buffer[i+ 6] >> 4 ); //sBus[ 7] low7 + sBus[ 6] high4
				// Channel[ 5 ] = ( (rx_buffer[i+ 9]&0x03) << 9 ) + ((uint16_t)rx_buffer[i+ 8] << 1 ) + ((uint16_t)rx_buffer[i+ 7] >> 7); //sBus[ 9] low2 + sBus[ 8] low8 + sBus[ 7] high1
				// Channel[ 6 ] = ( (rx_buffer[i+10]&0x1F) << 6 ) + (rx_buffer[i+ 9] >> 2 ); //sBus[10] low5 + sBus[ 9] high6
				// Channel[ 7 ] = ( (rx_buffer[i+11]&0xFF) << 3 ) + (rx_buffer[i+10] >> 5 ); //sBus[11] low8 + sBus[10] high3

				// Channel[ 8 ] = ( (rx_buffer[i+13]&0x07) << 8 ) + rx_buffer[i+12]; //sBus[13] low3 + sBus[12] low8
				// Channel[ 9 ] = ( (rx_buffer[i+14]&0x3F) << 5 ) + (rx_buffer[i+13] >> 3 ); //sBus[14] low6 + sBus[13] high5
				// Channel[ 10 ] = ( (rx_buffer[i+16]&0x01) << 10) + (rx_buffer[i+15] << 2 ) + (rx_buffer[i+14] >> 6); //sBus[16] low1 + sBus[15] low8 + sBus[14] high2
				// Channel[ 11 ] = ( (rx_buffer[i+17]&0x0F) << 7 ) + (rx_buffer[i+16] >> 1 ); //sBus[17] low4 + sBus[16] high7
				// Channel[ 12 ] = ( (rx_buffer[i+18]&0x7F) << 4 ) + (rx_buffer[i+17] >> 4 ); //sBus[18] low7 + sBus[17] high4
				// Channel[ 13 ] = ( (rx_buffer[i+20]&0x03) << 9 ) + (rx_buffer[i+19] << 1 ) + (rx_buffer[i+18] >> 7); //sBus[20] low2 + sBus[19] low8 + sBus[18] high1
				// Channel[ 14 ] = ( (rx_buffer[i+21]&0x1F) << 6 ) + (rx_buffer[i+20] >> 2 ); //sBus[21] low5 + sBus[20] high6
				// Channel[ 15 ] = ( (rx_buffer[i+22]&0xFF) << 3 ) + (rx_buffer[i+21] >> 5 ); //sBus[22] low8 + sBus[21] high3
				

				// Channel[ 0] = ((int16_t)rx_buffer[i+ 2] >> 0 | ((int16_t)rx_buffer[i+ 3] << 8 )) & 0x07FF;
				// Channel[ 1] = ((int16_t)rx_buffer[i+ 3] >> 3 | ((int16_t)rx_buffer[i+ 4] << 5 )) & 0x07FF;
				// Channel[ 2] = ((int16_t)rx_buffer[i+ 4] >> 6 | ((int16_t)rx_buffer[i+ 5] << 2 )  | (int16_t)rx_buffer[ 6] << 10 ) & 0x07FF;
				// Channel[ 3] = ((int16_t)rx_buffer[i+ 6] >> 1 | ((int16_t)rx_buffer[i+ 7] << 7 )) & 0x07FF;
				// Channel[ 4] = ((int16_t)rx_buffer[i+ 7] >> 4 | ((int16_t)rx_buffer[i+ 8] << 4 )) & 0x07FF;
				// Channel[ 5] = ((int16_t)rx_buffer[i+ 8] >> 7 | ((int16_t)rx_buffer[i+ 9] << 1 )  | (int16_t)rx_buffer[10] <<  9 ) & 0x07FF;
				// Channel[ 6] = ((int16_t)rx_buffer[i+10] >> 2 | ((int16_t)rx_buffer[i+11] << 6 )) & 0x07FF;
				// Channel[ 7] = ((int16_t)rx_buffer[i+11] >> 5 | ((int16_t)rx_buffer[i+12] << 3 )) & 0x07FF;
				
				// Channel[ 8] = ((int16_t)rx_buffer[i+13] << 0 | ((int16_t)rx_buffer[i+14] << 8 )) & 0x07FF;
				// Channel[ 9] = ((int16_t)rx_buffer[i+14] >> 3 | ((int16_t)rx_buffer[i+15] << 5 )) & 0x07FF;
				// Channel[10] = ((int16_t)rx_buffer[i+15] >> 6 | ((int16_t)rx_buffer[i+16] << 2 )  | (int16_t)rx_buffer[17] << 10 ) & 0x07FF;
				// Channel[11] = ((int16_t)rx_buffer[i+17] >> 1 | ((int16_t)rx_buffer[i+18] << 7 )) & 0x07FF;
				// Channel[12] = ((int16_t)rx_buffer[i+18] >> 4 | ((int16_t)rx_buffer[i+19] << 4 )) & 0x07FF;
				// Channel[13] = ((int16_t)rx_buffer[i+19] >> 7 | ((int16_t)rx_buffer[i+20] << 1 )  | (int16_t)rx_buffer[21] <<  9 ) & 0x07FF;
				// Channel[14] = ((int16_t)rx_buffer[i+21] >> 2 | ((int16_t)rx_buffer[i+22] << 6 )) & 0x07FF;
				// Channel[15] = ((int16_t)rx_buffer[i+22] >> 5 | ((int16_t)rx_buffer[i+23] << 3 )) & 0x07FF;

				SBUS_Channel[0]  = ((rx_buffer[1]|rx_buffer[2]<<8) & 0x07FF);
				SBUS_Channel[1]  = ((rx_buffer[2]>>3 |rx_buffer[3]<<5) & 0x07FF);
				SBUS_Channel[2]  = ((rx_buffer[3]>>6 |rx_buffer[4]<<2 |rx_buffer[5]<<10) & 0x07FF);
				SBUS_Channel[3]  = ((rx_buffer[5]>>1 |rx_buffer[6]<<7) & 0x07FF);
				SBUS_Channel[4]  = ((rx_buffer[6]>>4 |rx_buffer[7]<<4) & 0x07FF);
				SBUS_Channel[5]  = ((rx_buffer[7]>>7 |rx_buffer[8]<<1 |rx_buffer[9]<<9) & 0x07FF);
				SBUS_Channel[6]  = ((rx_buffer[9]>>2 |rx_buffer[10]<<6) & 0x07FF);
				SBUS_Channel[7]  = ((rx_buffer[10]>>5|rx_buffer[11]<<3) & 0x07FF);
				SBUS_Channel[8]  = ((rx_buffer[12]   |rx_buffer[13]<<8) & 0x07FF);
				SBUS_Channel[9]  = ((rx_buffer[13]>>3|rx_buffer[14]<<5) & 0x07FF);
				SBUS_Channel[10] = ((rx_buffer[14]>>6|rx_buffer[15]<<2|rx_buffer[16]<<10) & 0x07FF);
				SBUS_Channel[11] = ((rx_buffer[16]>>1|rx_buffer[17]<<7) & 0x07FF);
				SBUS_Channel[12] = ((rx_buffer[17]>>4|rx_buffer[18]<<4) & 0x07FF);
				SBUS_Channel[13] = ((rx_buffer[18]>>7|rx_buffer[19]<<1|rx_buffer[20]<<9)& 0x07FF);
				SBUS_Channel[14] = ((rx_buffer[20]>>2|rx_buffer[21]<<6) & 0x07FF);
				SBUS_Channel[15] = ((rx_buffer[21]>>5|rx_buffer[22]<<3) & 0x07FF);

				//	Channel[ 0] = ((uint16_t)rx_buffer[ 2] >> 0 | ((uint16_t)rx_buffer[ 3] << 8 )) & 0x07FF;
				//	Channel[ 1] = ((uint16_t)rx_buffer[ 3] >> 3 | ((uint16_t)rx_buffer[ 4] << 5 )) & 0x07FF;
				//	Channel[ 2] = ((uint16_t)rx_buffer[ 4] >> 6 | ((uint16_t)rx_buffer[ 5] << 2 )  | (uint16_t)rx_buffer[ 6] << 10 ) & 0x07FF;
				//	Channel[ 3] = ((uint16_t)rx_buffer[ 6] >> 1 | ((uint16_t)rx_buffer[ 7] << 7 )) & 0x07FF;
				//	Channel[ 4] = ((uint16_t)rx_buffer[ 7] >> 4 | ((uint16_t)rx_buffer[ 8] << 4 )) & 0x07FF;
				//	Channel[ 5] = ((uint16_t)rx_buffer[ 8] >> 7 | ((uint16_t)rx_buffer[ 9] << 1 )  | (uint16_t)rx_buffer[10] <<  9 ) & 0x07FF;
				//	Channel[ 6] = ((uint16_t)rx_buffer[10] >> 2 | ((uint16_t)rx_buffer[11] << 6 )) & 0x07FF;
				//	Channel[ 7] = ((uint16_t)rx_buffer[11] >> 5 | ((uint16_t)rx_buffer[12] << 3 )) & 0x07FF;
				//	
				//	Channel[ 8] = ((uint16_t)rx_buffer[13] << 0 | ((uint16_t)rx_buffer[14] << 8 )) & 0x07FF;
				//	Channel[ 9] = ((uint16_t)rx_buffer[14] >> 3 | ((uint16_t)rx_buffer[15] << 5 )) & 0x07FF;
				//	Channel[10] = ((uint16_t)rx_buffer[15] >> 6 | ((uint16_t)rx_buffer[16] << 2 )  | (uint16_t)rx_buffer[17] << 10 ) & 0x07FF;
				//	Channel[11] = ((uint16_t)rx_buffer[17] >> 1 | ((uint16_t)rx_buffer[18] << 7 )) & 0x07FF;
				//	Channel[12] = ((uint16_t)rx_buffer[18] >> 4 | ((uint16_t)rx_buffer[19] << 4 )) & 0x07FF;
				//	Channel[13] = ((uint16_t)rx_buffer[19] >> 7 | ((uint16_t)rx_buffer[20] << 1 )  | (uint16_t)rx_buffer[21] <<  9 ) & 0x07FF;
				//	Channel[14] = ((uint16_t)rx_buffer[21] >> 2 | ((uint16_t)rx_buffer[22] << 6 )) & 0x07FF;
				//	Channel[15] = ((uint16_t)rx_buffer[22] >> 5 | ((uint16_t)rx_buffer[23] << 3 )) & 0x07FF;

				SBUS_map();
		
				for(int index=0;index<8;index++)
				{
					SBUS_flags[index] = (rx_buffer[i+24]>>(index+1))&0x01;
				}		
			}	
		}
	}	
}


void SBUS_deadband_filter()
{
	for(int index;index<18;index++)
	{
		if(abs(Channel[index] - SBUS_Channel_Middle)<Channel_Deadband)
			Channel[index] = SBUS_Channel_Middle;
		else;
	}
}


void SBUS_printf()
{
	printf("channels:");
	for(int i = 0;i<16; i++)
	{
		printf("|%5d|",Channel[i]);
	}
	
	printf("flag:");
	for(int i = 0;i<8; i++)
	{
		printf("|%2d|",SBUS_flags[i]);
	}
	printf("\r\n");
}


//遥控原始值映射
void SBUS_map()
{
	for(int i =0;i<16;i++)
	{
		if(abs(SBUS_Channel[i] - SBUS_Channel_Middle)<Channel_Deadband) SBUS_Channel[i] = SBUS_Channel_Middle ; 
		//Channel[i] = map((int16_t)SBUS_Channel[i],SBUS_Channel_Min,SBUS_Channel_Max,-800,800);
		Channel[i] = SBUS_Channel[i] ; 
	}
}


void Setup_Lock()
{
	int max = SBUS_Channel_Max -20;
	int middle = SBUS_Channel_Middle;
	int min = SBUS_Channel_Min +20;
	int dead_band = 100;

	// 	while (!(abs(Channel[0] - max)<dead_band   &&  abs(Channel[1] - min)<dead_band  &&  abs(Channel[2] - min)<dead_band && abs(Channel[3] - min)<dead_band ))
	// {
		
	// 	SBUS_printf();

	// 		HAL_Delay(1);
	// }
	
	// while (!(abs(Channel[0] - middle)<dead_band   &&  abs(Channel[1] - middle)<dead_band  &&  abs(Channel[2] - middle)<dead_band && abs(Channel[3] - middle)<dead_band ))
	// {
	// 	SBUS_printf();
	// }
	
	while (!(abs(Channel[0] - max)<dead_band   &&  abs(Channel[1] - min)<dead_band ))
	{
		SBUS_printf();
		HAL_Delay(1);
	}
	
	while (!(abs(Channel[0] - middle)<dead_band   &&  abs(Channel[1] - middle)<dead_band  ))
	{
		SBUS_printf();
	}
}

