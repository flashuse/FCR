#include "WIT_IMU.h"
#define imu_g 0.8

IMU_SENSOR IMU;


void IMU_read(uint8_t rx_buffer[])
{
	uint8_t  SUM = 0;
	for(int i=0;i<BUFFER_SIZE;i++)
	{			
		if(BUFFER_SIZE-i>20)
		{
			SUM = 0;
			int j;
			for(j = 0;j<10;j++)
			{
				SUM += rx_buffer[i+j];
			}
			if(rx_buffer[i]==0x55 &&	SUM == rx_buffer[i+10])
			{
				switch (rx_buffer[i+1])
				{
//					long unsigned long delta_time;
					case 0x51:
//						delta_time = board.run_time - IMU.read_time ;
						IMU.ax =16.0*imu_g*(((short)(rx_buffer[i+3]<<8))|rx_buffer[i+2])/32768.0;
						IMU.ay =16.0*imu_g*(((short)(rx_buffer[i+5]<<8))|rx_buffer[i+4])/32768.0;
						IMU.az =16.0*imu_g*(((short)(rx_buffer[i+7]<<8))|rx_buffer[i+6])/32768.0;
						IMU.Temperature	 =(((short)(rx_buffer[i+9]<<8))|rx_buffer[i+8])/100; 
									
						// IMU.Vx += IMU.ax*delta_time;
						// IMU.Vy += IMU.ay*delta_time;
						// IMU.Vz += IMU.az*delta_time;
				
						// IMU.Sx += IMU.Vx*delta_time;
						// IMU.Sy += IMU.Vy*delta_time;
						// IMU.Sz += IMU.Vz*delta_time;
						IMU.read_time = board.run_time;
						//	printf("0x51 \r\n");
						break;

					case 0x52:
						IMU.Last_wx = IMU.wx_filted;
						IMU.Last_wy = IMU.wy_filted;
						IMU.Last_wz = IMU.wz_filted;
						
						IMU.wx =2000.0*(((short)(rx_buffer[i+3]<<8))|rx_buffer[i+2])/32768.0;
						IMU.wy =2000.0*(((short)(rx_buffer[i+5]<<8))|rx_buffer[i+4])/32768.0;
						IMU.wz =2000.0*(((short)(rx_buffer[i+7]<<8))|rx_buffer[i+6])/32768.0;

						IMU.wx_filted = IMU.wx_alpha*IMU.wx+(1.0f-IMU.wx_alpha)*IMU.Last_wx;
						IMU.wy_filted = IMU.wy_alpha*IMU.wy+(1.0f-IMU.wy_alpha)*IMU.Last_wy;
						IMU.wz_filted = IMU.wz_alpha*IMU.wz+(1.0f-IMU.wz_alpha)*IMU.Last_wz;

						IMU.Temperature	 =(((short)(rx_buffer[i+9]<<8))|rx_buffer[i+8])/100;
						//printf("0x52 \r\n");
						break;

					case 0x53:				
						IMU.Last_Roll = IMU.Roll;
						IMU.Last_Pitch = IMU.Pitch;
						IMU.Last_Yaw = IMU.Yaw;
				
						IMU.Roll  = 180.0*(((short)(rx_buffer[i+3]<<8))|rx_buffer[i+2])/32768.0;
						IMU.Pitch = 180.0*(((short)(rx_buffer[i+5]<<8))|rx_buffer[i+4])/32768.0;
						IMU.Yaw   = 180.0*(((short)(rx_buffer[i+7]<<8))|rx_buffer[i+6])/32768.0;
						IMU_abs_Angle(&IMU);
						// printf("0x53 \r\n");
						break;

					case 0x54:
						IMU.Hx	=(((short)(rx_buffer[i+3]<<8))| rx_buffer[i+2]) ;
						IMU.Hy	=(((short)(rx_buffer[i+5] <<8))|rx_buffer[i+4]) ;
						IMU.Hz 	=(((short)(rx_buffer[i+7]<<8))| rx_buffer[i+6]) ;
						IMU.Temperature		=(((short)(rx_buffer[i+9]<<8))|rx_buffer[i+8])/100; 
						//printf("0x54 \r\n");
						break;

					case 0x56:
						IMU.Pressure	=(((short)(rx_buffer[i+5]<<24))| ((short)(rx_buffer[i+4]<<16))|((short)(rx_buffer[i+3]<<8))|((short)(rx_buffer[i+2]))) ;
						IMU.Height	=(((short)(rx_buffer[i+9]<<24))| ((short)(rx_buffer[i+8]<<16))|((short)(rx_buffer[i+7]<<8))|((short)(rx_buffer[i+6]))) ;
						// printf("0x56 \r\n");
						break;
							
					default:
						break;
				}
			}
		}
	}				
}


void IMU_abs_Angle(IMU_SENSOR *ptr)
{
	ptr->read_lock =1;
	float res1, res2;
	float Now[3],Last[3];
	float delta[3];
	
	Now[0] = ptr->Roll;
	Last[0] = ptr->Last_Roll;
	
	Now[1] = ptr->Pitch;
	Last[1] = ptr->Last_Pitch;
	
	Now[2] = ptr->Yaw;
	Last[2] = ptr->Last_Yaw;
	
	for(int i =0;i<3;i++)
	{
		if(Now[i] < Last[i])
		{			
			res1 = Now[i] + 360 - Last[i];	//��תdelta=+
			res2 = Now[i] - Last[i];				//��תdelta=-
		}
		else
		{	
			res1 = Now[i] - 360 - Last[i] ;//��תdelta -
			res2 = Now[i] -Last[i];				//��תdelta +
		}
		
	if(fabs(res1)<fabs(res2))
		delta[i] = res1;
	else
		delta[i] = res2;
	}
	ptr->Total_Roll += delta[0];
	ptr->Total_Pitch += delta[1];
	ptr->Total_Yaw += delta[2];
	//	for(int i =0;i<3;i++)
	//	{

	//		if(Now[i] - Last[i]>180)
	//		{			
	//			delta[i] = -360;
	//		}
	//		else if(Last[i]-Now[i]>180)
	//		{	
	//      delta[i] = 360;
	//		}
	//		
	//	}
	//	ptr->Total_Roll  = Now[0]  + delta[0];
	//	ptr->Total_Pitch = Now[1] + delta[1];
	//	ptr->Total_Yaw   = Now[2]   + delta[2];
	ptr->read_lock =0;
}


void IMU_printf()
{
//	  printf("Roll,Pitch,Yaw");
	printf(" %12.2f  ,",IMU.Roll);
	printf(" %12.2f  ,",IMU.Pitch);
	printf(" %12.2f  ,",IMU.Yaw);
	
//		printf("wx,wy,wz");
	printf(" %8.3f  ,",(float)IMU.wx);
	printf(" %8.3f  ,",(float)IMU.wy);
	printf(" %8.3f  ,",(float)IMU.wz);
	//printf("\r\n");
}


void IMU_plot()
{

	printf("%f,",Robot_Pitch_PID.Target);
	printf("%f,",IMU.Roll);
	printf("%f,",fabs(Robot_Pitch_PID.Output));
	printf("%f,%f,%f,",Robot_Pitch_PID.Kp , Robot_Pitch_PID.Ki ,Robot_Pitch_PID.Kd);
	printf("%d,%d", abs(Motor[0].Target_Velocity),abs(Motor[0].Real_Velocity));
	//printf(",%f",IMU.Pitch);
	//printf(",%f",IMU.Yaw);
	//	printf("%d",Motor[0].Target_Velocity);
	printf("\r\n");
}


void IMU_Set_Transmit_Speed(uint8_t speed)
{
	uint8_t send_data[5];
	uint8_t index=0;
	send_data[index] = 0xFF;
	send_data[++index] = 0xAA;
	send_data[++index] = 0x03;
	switch(speed)
	{
		case 100:
			send_data[++index] = 0x09;
			send_data[++index] = 0x00;
			break;
		case 200:
			send_data[++index] = 0x0B;
			send_data[++index] = 0x00;
			break;
		default:
			break;	
	}
	HAL_UART_Transmit(&huart3,send_data,sizeof(send_data),50);
}


void IMU_SetBaud(uint32_t baud)
{
	uint8_t send_data[5];
	uint8_t index=0;
	
	send_data[index] = 0xFF;
	send_data[++index] = 0xAA;
	send_data[++index] = 0x04;
	switch(baud)
	{
		case 9600:
			send_data[++index] = 0x02;
			send_data[++index] = 0x00;
			break;
		case 115200:
			send_data[++index] = 0x06;
			send_data[++index] = 0x00;
			break;
		case 230400:
			send_data[++index] = 0x07;
			send_data[++index] = 0x00;
			break;
		case 460800:
			send_data[++index] = 0x08;
			send_data[++index] = 0x00;
			break;
		case 921600:
			send_data[++index] = 0x09;
			send_data[++index] = 0x00;
			break;
		default:
			break;	
	}
		HAL_UART_Transmit(&huart3,send_data,sizeof(send_data),50);
}


void IMU_Save()
{
	uint8_t send_data[5];
	uint8_t index=0;
	
	send_data[index] = 0xFF;
	send_data[++index] = 0xAA;
	send_data[++index] = 0x00;
	send_data[++index] = 0x00;
	send_data[++index] = 0x00;

	HAL_UART_Transmit(&huart3,send_data,sizeof(send_data),50);
}


void IMU_Reset()
{
	uint8_t send_data[5];
	uint8_t index=0;
	

	send_data[index] = 0xFF;
	send_data[++index] = 0xAA;
	send_data[++index] = 0x00;
	send_data[++index] = 0xFF;
	send_data[++index] = 0x00;

	HAL_UART_Transmit(&huart3,send_data,sizeof(send_data),50);
}


void IMU_Unlock()
{
	uint8_t send_data[5];
	uint8_t index=0;
	
	send_data[index] = 0xFF;
	send_data[++index] = 0xAA;
	send_data[++index] = 0x69;
	send_data[++index] = 0x88;
	send_data[++index] = 0xB5;

	HAL_UART_Transmit(&huart3,send_data,sizeof(send_data),50);
}





