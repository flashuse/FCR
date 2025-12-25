#include "Feetech_Servo.h"

Feetech_Servo TiltServo[4];
Feetech_Servo ArmServo[4];
UART_HandleTypeDef *ServoUart;

// 初始化舵机串口
void FeetechServoUartInit(UART_HandleTypeDef *uart)
{
	ServoUart = uart;
}


// 接收发送的读指令返回的数据--位置速度
void FeetechServo_read(uint8_t rx_buffer[])
{	
	for(int i=0;i<BUFFER_SIZE;i++)
	{			
		if(BUFFER_SIZE-i>16)
		{
			if(rx_buffer[i]==0xFF && rx_buffer[i+1]==0xFF )
			{	
				uint8_t  SUM = 0;        
				for(int j = 0;j<rx_buffer[i+3]+1;j++)
				{
					SUM += rx_buffer[i+2+j];
				}
				SUM = ~SUM;
				
				if(rx_buffer[i+rx_buffer[i+3]+3]==SUM)
				{
					uint8_t index;
					for(index =0;index<4;index++)
					{
						if(rx_buffer[i+2]==ArmServo[index].ID && rx_buffer[i+4]==0)
						{
                            //printf("here ID = %x\r\n",rx_buffer[i+4]);
                            ArmServo[index].Real_Position = (int16_t)(rx_buffer[i+6]<<8) + (int16_t)rx_buffer[i+5];
                            ArmServo[index].Real_Velocity = (int16_t)(rx_buffer[i+8]<<8) + (int16_t)rx_buffer[i+7];
                            //ArmServo[index].Real_Current = (rx_buffer[i+9]<<8)|rx_buffer[i+10];	
						}
					}
				}
			}
		}
	}				
}


// 接收发送的读指令返回的数据--ID
void FeetechServo_read_ID(uint8_t rx_buffer[], uint8_t startID, uint8_t endID)
{
    for(int i=0;i<BUFFER_SIZE;i++)
    {
        if(rx_buffer[i] == 0xFF && rx_buffer[i+1] == 0xFF)
        {
            uint8_t  SUM = 0;
            for(int j = 0; j < rx_buffer[i+3]+1; j++)
            {
                SUM += rx_buffer[i+2+j];
            }
            SUM =~ SUM;
            if(rx_buffer[i+rx_buffer[i+3]+3]==SUM)
            {
                for(uint8_t index = startID; index <= endID; index++)
                {
                    if(rx_buffer[i+2]==ArmServo[index].ID && rx_buffer[i+4]==0)
                    {
                        ArmServo[index].ID = rx_buffer[5];
                    }
                }
            }
        }
    }
}    


// MCU发送数据，从舵机内存控制表里读出数据
void FeetechServo_ask(uint8_t id)
{
	uint8_t Check_Sum;
	uint8_t ID,Length,Instru;
	uint8_t Para_sum=0;
	
	uint8_t send_data[8];
	uint8_t index=0;
	
	ID= id;
	Length =0x04;
	Instru = 0x02;
	
	send_data[index] = 0xFF;
	send_data[++index] = 0xFF;
	send_data[++index] = ID;
	send_data[++index] = Length;
	send_data[++index] = Instru;
	
	send_data[++index] = 0x38;
	send_data[++index] = 0x04;	
	
	Para_sum = 0x38+0x04;
	
	Check_Sum = ~(ID+Length+Instru+Para_sum);
	send_data[++index] = Check_Sum;
	HAL_UART_Transmit(ServoUart,send_data,sizeof(send_data),50);
}


// 飞特伺服舵机同步写入,采用广播 ID 发送指令，不会有数据返回
void ServoSyncWrite(Feetech_Servo *servo, uint8_t startID, uint8_t endID)
{
	uint8_t Check_Sum;
	uint8_t ID,Length,Instru;
	uint8_t Para_sum=0;
	uint8_t send_data[40];
	uint8_t index=0;
	//  3    0
	//  2    1
	ID=0xFE;
	Length =(6+1)*(endID-startID+1)+4;//(6+1)*4+4;
	Instru = 0x83;

	send_data[index] = 0xFF;
	send_data[++index] = 0xFF;
	send_data[++index] = ID;
	send_data[++index] = Length;
	send_data[++index] = Instru;
	send_data[++index] = 0x2A;
	send_data[++index] = 0x06;
	Para_sum += 0x2A+0x06;
	for(uint8_t servo_id =startID;servo_id<=endID;servo_id++)
	{
		send_data[++index] = servo_id;

		send_data[++index] = (servo->Target_Position &0XFF);
		send_data[++index] = (servo->Target_Position>>8);

		send_data[++index] = (servo->Run_Time&0XFF);
		send_data[++index] = (servo->Run_Time>>8);

		send_data[++index] = (servo->Target_Velocity&0XFF);
		send_data[++index] = (servo->Target_Velocity>>8);

		Para_sum +=   servo_id
								+ (servo->Target_Position&0XFF) + (servo->Target_Position>>8)
								+ (servo->Run_Time&0XFF) + (servo->Run_Time>>8)
								+ (servo->Target_Velocity&0XFF) + (servo->Target_Velocity>>8);
		servo->torque_switch =1;
		servo++;
	}
	Check_Sum = ~(ID+Length+Instru+Para_sum);
	send_data[++index] = Check_Sum;
	HAL_UART_Transmit(ServoUart,send_data,sizeof(send_data),50);
}


//舵机同步读指令
void ServoSyncRead(Feetech_Servo * servo, uint8_t startID, uint8_t endID)
{
    uint8_t index = 0;
    uint8_t send_data[7 + (endID - startID + 1)];
    uint8_t Length = endID - startID + 1;
    uint8_t Instru = 0X82;
    
    send_data[index] = 0XFF;
    send_data[++index] = 0XFF;
    send_data[++index] = 0XFE;
    send_data[++index] = Length;
    send_data[++index] = 0X05;
    send_data[++index] = 0X01;
    uint8_t ParaSum = 0X05 + 0X01;
    for(uint8_t i = startID; i <= endID; i++)
    {
        send_data[++index] = i;
        ParaSum += i;
    }
    uint8_t CheckSum = ~(0XFE + Length + Instru + ParaSum);
    send_data[++index] = CheckSum;
    HAL_UART_Transmit(ServoUart,send_data,sizeof(send_data),50);
}



//舵机异步写入
void ServoAsnyWrite(Feetech_Servo *servo)
{
	uint8_t Check_Sum;
	uint8_t ID,Length,Instru;
	uint8_t Para_sum=0;
	
	uint8_t send_data[13];
	uint8_t index=0;
	
	ID=servo->ID;
	Length =0x09;
	Instru = 0x04;

	send_data[index] = 0xFF;
	send_data[++index] = 0xFF;
	send_data[++index] = ID;
	send_data[++index] = Length;
	send_data[++index] = Instru;
	send_data[++index] = 0x2A;

	send_data[++index] = (servo->Target_Position &0XFF);
	send_data[++index] = (servo->Target_Position>>8);
	
	send_data[++index] = (servo->Run_Time&0XFF);
	send_data[++index] = (servo->Run_Time>>8);

	send_data[++index] = (servo->Target_Velocity&0XFF);
	send_data[++index] = (servo->Target_Velocity>>8);

	Para_sum =  0x2A
							+ (servo->Target_Position&0XFF) + (servo->Target_Position>>8)
							+ (servo->Run_Time&0XFF) + (servo->Run_Time>>8)
							+ (servo->Target_Velocity&0XFF) + (servo->Target_Velocity>>8);
	
	 if((ID+Length+Instru+Para_sum)>0xFF)
		Check_Sum = ~(ID+Length+Instru+Para_sum);
	 else
		Check_Sum = (ID+Length+Instru+Para_sum);
	
	send_data[++index] = Check_Sum;

	HAL_UART_Transmit(ServoUart,send_data,sizeof(send_data),50);
}


// 运行异步写指令，需在异步写指令之后加上方可运行
void RunAsny()
{
	uint8_t send_data[6]={0xFF,0xFF,0xFE,0x02,0x05,0xFA};
	HAL_UART_Transmit(ServoUart,send_data,sizeof(send_data),50);
}


//舵机力矩开关
void ServoTorqueSwitch(Feetech_Servo *servo,uint8_t torque_open)
{
	servo->torque_switch =torque_open;
	uint8_t Check_Sum;
	uint8_t ID,Length,Instru;
	uint8_t Para_sum=0;
	
	uint8_t send_data[8];
	uint8_t index=0;
	
	ID = servo->ID;
	Length =0x04;
	Instru = 0x03;

	send_data[index] = 0xFF;
	send_data[++index] = 0xFF;
	send_data[++index] = ID;
	send_data[++index] = Length;
	send_data[++index] = Instru;
	send_data[++index] = 0x28;
	send_data[++index] = torque_open;

	Para_sum =  0x28 + torque_open;
	Check_Sum = ~(ID+Length+Instru+Para_sum);
	send_data[++index] = Check_Sum;

	HAL_UART_Transmit(ServoUart,send_data,sizeof(send_data),50);
}


//舵机同步关闭力矩
void ServoSyncCloseTorque(Feetech_Servo *servo, uint8_t startID,uint8_t endID)
{
	uint8_t Check_Sum;
	uint8_t ID,Length,Instru;
	uint8_t Para_sum=0;
	uint8_t send_data[40];
	uint8_t index=0;

	ID=0xFE;
	Length =(2+1)*(endID-startID+1)+4;//(6+1)*4+4;
	Instru = 0x83;

	send_data[index] = 0xFF;
	send_data[++index] = 0xFF;
	send_data[++index] = ID;
	send_data[++index] = Length;
	send_data[++index] = Instru;
	send_data[++index] = 0x28;
	send_data[++index] = 0x02;
		
	Para_sum += 0x28+0x02;
	for(uint8_t servo_id =startID;servo_id<=endID;servo_id++)
	{
		send_data[++index] = servo_id+1;	
		send_data[++index] = (servo->torque_switch);
		Para_sum +=   servo_id+1 + (servo->torque_switch);
		servo++;
	}
	if((ID+Length+Instru+Para_sum)>0xFF)
		Check_Sum = ~(ID+Length+Instru+Para_sum);
	else
		Check_Sum = (ID+Length+Instru+Para_sum);

	send_data[++index] = Check_Sum;
	HAL_UART_Transmit(ServoUart,send_data,sizeof(send_data),50);
}


//把内存控制表里特定的数据恢复出厂值
void ServoRecovery(Feetech_Servo *servo)
{
	uint8_t Check_Sum;
	uint8_t send_data[6];
	uint8_t index=0;
	
	uint8_t ID = servo->ID;
	uint8_t Length = 0x02;
	uint8_t Instru = 0x06;

	send_data[index] = 0xFF;
	send_data[++index] = 0xFF;
	send_data[++index] = ID;
	send_data[++index] = Length;
	send_data[++index] = Instru;

	Check_Sum = ~(ID+Length+Instru);
	send_data[++index] = Check_Sum;

	HAL_UART_Transmit(ServoUart,send_data,sizeof(send_data),50);
}


// 重置舵机状态(重置舵机圈数)
void ServoReset(Feetech_Servo *servo)
{
	uint8_t Check_Sum;
	uint8_t send_data[6];
	uint8_t index=0;
	
	uint8_t ID = servo->ID;
	uint8_t Length = 0x02;
	uint8_t Instru = 0x0A;

	send_data[index] = 0xFF;
	send_data[++index] = 0xFF;
	send_data[++index] = ID;
	send_data[++index] = Length;
	send_data[++index] = Instru;

	Check_Sum = ~(ID+Length+Instru);
	send_data[++index] = Check_Sum;

	HAL_UART_Transmit(ServoUart,send_data,sizeof(send_data),50);
}

