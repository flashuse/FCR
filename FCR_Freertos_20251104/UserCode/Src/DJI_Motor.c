#include "DJI_Motor.h"

RoboMaster_Motor Motor[4];

//读电机数据-位置、速度、电流
void Motor_measure(RoboMaster_Motor *ptr, uint8_t data[8])
{

	ptr->Last_Position = ptr->Real_Position;
	ptr->Real_Position = (uint16_t)((data)[0]<<8 | (data)[1]) ;
	ptr->Real_Velocity  = ((int16_t)((data)[2]<<8 | (data)[3]));
	ptr->Real_Current = (int16_t)((int16_t)(data)[4] << 8 | (int16_t)(data)[5]);//*5.f/100000.f;

	ptr->Hall = (data)[6];
	
	
	if(ptr->Real_Position - ptr->Last_Position > 4096)
		ptr->Round_Count --;
	else if (ptr->Real_Position - ptr->Last_Position < -4096)
		ptr->Round_Count ++;
		//ptr->Total_Angle = ptr->Round_Count * 8192 + ptr->Real_Current - ptr->Offset_Position;
}


// 读取电机的基准偏移位置（零点校准）
void Motor_offset_read(RoboMaster_Motor *ptr, uint8_t data[8])
{
	ptr->Real_Position = (uint16_t)((data)[0]<<8 | (data)[1]) ;
	ptr->Offset_Position = ptr->Real_Position;
	Motor_total_angle_read(ptr);
}


// 计算电机的累计总角度（处理位置值回绕问题）
void Motor_total_angle_read(RoboMaster_Motor *ptr)
{
	
	int res1, res2, delta;
	if(ptr->Real_Position < ptr->Last_Position){			//?????
		res1 = ptr->Real_Position + 8192 - ptr->Last_Position;	//??,delta=+
		res2 = ptr->Real_Position - ptr->Last_Position;				//??	delta=-
	}
	else{	//angle > last
		res1 = ptr->Real_Position - 8192 - ptr->Last_Position ;//??	delta -
		res2 = ptr->Real_Position - ptr->Last_Position;				//??	delta +
	}
	if(abs(res1)<abs(res2))
		delta = res1;
	else
		delta = res2;

	ptr->Total_Angle += delta;
	ptr->Last_Position = ptr->Real_Position;
}

static CAN_TxHeaderTypeDef can_tx_message;
static uint8_t can_send_data[8];


// 重置所有电机的ID
void Motor_All_reset_ID(void)
{
    uint32_t send_mail_box;
    can_tx_message.StdId = 0x700;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;
    can_send_data[0] = 0;
    can_send_data[1] = 0;
    can_send_data[2] = 0;
    can_send_data[3] = 0;
    can_send_data[4] = 0;
    can_send_data[5] = 0;
    can_send_data[6] = 0;
    can_send_data[7] = 0;

    HAL_CAN_AddTxMessage(&hcan1, &can_tx_message, can_send_data, &send_mail_box);
}


// 向4个底盘电机发送电流控制指令
void Motor_set(int16_t motor1_iq, int16_t motor2_iq, int16_t motor3_iq, int16_t motor4_iq)
{
    uint32_t send_mail_box;
    can_tx_message.StdId = CAN_CHASSIS_ALL_ID;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;
    can_send_data[0] = motor1_iq >> 8;
    can_send_data[1] = motor1_iq;
    can_send_data[2] = motor2_iq >> 8;
    can_send_data[3] = motor2_iq;
    can_send_data[4] = motor3_iq >> 8;
    can_send_data[5] = motor3_iq;
    can_send_data[6] = motor4_iq >> 8;
    can_send_data[7] = motor4_iq;

    HAL_CAN_AddTxMessage(&hcan1, &can_tx_message, can_send_data, &send_mail_box);
}


// 电机运行状态打印
void Motor_printf()
{
	printf("%d,",Motor[0].Target_Position);
	printf("%8d",Motor[0].Real_Current);
	printf("%d,",Motor[0].Real_Velocity);
	printf("%d",Motor[0].Real_Position);
	printf("\r\n");
}


//电机PID控制，位置、速度、开环速度模式控制
void Motor_CMD(uint8_t ID,uint8_t Mode,int32_t Target)
{
	Target *= Motor[ID].reverse ;
	if(Motor[ID].Mode != Mode)
	{
		if(Motor[ID].Mode == MODE_VELOCITY && Mode == MODE_POSITION)	Motor[ID].Total_Angle = 0;
		Motor_Position_PID[ID].Integral = 0 ;
		Motor_Velocity_PID[ID].Integral = 0 ;
		Motor[ID].Mode = Mode;
	}
	
	if(Motor[ID].Mode == MODE_POSITION)
	{
		Motor[ID].Mode = MODE_POSITION;
		Motor_Position_PID[ID].f_cal_pid_P(&Motor_Position_PID[ID],Target,Motor[ID].Total_Angle);
		Motor_Velocity_PID[ID].f_cal_pid_I(&Motor_Velocity_PID[ID],Motor_Position_PID[ID].Output,Motor[ID].Real_Velocity);
	}
	else if(Motor[ID].Mode == MODE_VELOCITY)
	{
		Motor[ID].Mode = MODE_VELOCITY;
		Motor[ID].Target_Velocity = Target;
		Motor_Velocity_PID[ID].f_cal_pid_I(&Motor_Velocity_PID[ID],Target,Motor[ID].Real_Velocity);
		Motor[ID].Total_Angle = 0;
	}
	else if(Motor[ID].Mode == MODE_OPEN_LOOP_VELOCITY)
	{
		Motor_Velocity_PID[ID].Output = Target;
	}
}


// 电机使能，遥控拨杆向上
void Motor_Enable_Check()
{
	if(Channel[4]<SBUS_Channel_Middle)
	{
		for(int i=0;i<4;i++)
		{
			Motor[i].Enable =1;
		}
	}
	else
	{
		for(int i=0;i<4;i++)
		{
			Motor[i].Enable =0;
		}
	}
}

