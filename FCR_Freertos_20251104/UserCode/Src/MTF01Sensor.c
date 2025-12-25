#include "MTF01Sensor.h"
#define imu_g 0.8
MTF01_SENSOR MTF01;

void MTF01_read(uint8_t rx_buffer[])
{
    uint8_t  SUM = 0;
    for(int i=0;i<BUFFER_SIZE;i++)
    {			
        if(BUFFER_SIZE-i>30)
        {
        SUM = 0;
        int j;
         for(j = 0;j<26;j++)
        {
            SUM += rx_buffer[i+j];
        }
            if(rx_buffer[i]==0xEF &&	SUM == rx_buffer[i+26])
            {
                MTF01.pack_order =rx_buffer[4];
                
                MTF01.sysTime =   (uint32_t)(rx_buffer[i+9]<<24)
                                                + (uint32_t)(rx_buffer[i+8]<<16)
                                                + (uint32_t)(rx_buffer[i+7]<<8)
                                                + (uint32_t)(rx_buffer[i+6]);
                
                MTF01.distance =	(uint32_t)(rx_buffer[i+13]<<24)
                                                + (uint32_t)(rx_buffer[i+12]<<16)
                                                + (uint32_t)(rx_buffer[i+11]<<8)
                                                + (uint32_t)(rx_buffer[i+10]);
                
                MTF01.SignalStrength = rx_buffer[i+14];
                
                MTF01.precision = rx_buffer[i+15];
                
                MTF01.Tof_Status =rx_buffer[i+16];
                MTF01.reserved1 =rx_buffer[i+17];
                
                MTF01.last_flow_x = MTF01.flow_x_filted;
                MTF01.last_flow_y = MTF01.flow_y_filted;
                MTF01.flow_x = (int16_t)(rx_buffer[i+19]<<8)
                                         + (int16_t)(rx_buffer[i+18]);                                      
                MTF01.flow_y = (int16_t)(rx_buffer[i+21]<<8)
                                         + (int16_t)(rx_buffer[i+20]);                                       
                MTF01.flow_x_filted = MTF01.alpha_filter_param * MTF01.flow_x + (1.0f -MTF01.alpha_filter_param) * MTF01.last_flow_x;
                MTF01.flow_y_filted = MTF01.alpha_filter_param * MTF01.flow_y + (1.0f -MTF01.alpha_filter_param) * MTF01.last_flow_y;                    

               
                MTF01.flow_quality = rx_buffer[i+22];
                MTF01.flow_status = rx_buffer[i+23];
                MTF01.reserved2 =(uint16_t)(rx_buffer[i+25]<<8)
                                         + (uint16_t)(rx_buffer[i+24]);
                                         
                if(MTF01.flow_status==1 && MTF01.distance>10)
                {
                    MTF01.velocity_x = 0.001f*(float)MTF01.flow_x_filted * (float)MTF01.distance;
                    MTF01.velocity_y = 0.001f*(float)MTF01.flow_y_filted * (float)MTF01.distance;
                }		
            }
        }
    }				
}

