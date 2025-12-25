#include "MyActuator.h"


MyActuator Actuator[5];




void Actuator_Init (MyActuator *actuator , uint32_t can_id)
{
actuator->f_Position_Mode2 = Position_Mode2;
actuator->f_Actuator_Reply = Actuator_Reply;
actuator->CAN_ID = can_id;	
actuator->f_Actuator_Init = Actuator_Init;
	
actuator->Last_Position = actuator->Real_Position;
actuator->Total_Angle = 0;
actuator->J = 1;
}



static CAN_TxHeaderTypeDef  can_tx_message;
static uint8_t              can_send_data[8];

/************************自定义*******************************/
/*******多圈角度计算**********/

void Actuator_total_angle_read(MyActuator *ptr)
{
	
	int64_t res1, res2, delta;
	if(ptr->Real_Position < ptr->Last_Position){			//?????
		res1 = ptr->Real_Position + 65535 - ptr->Last_Position;	//正转delta=+
		res2 = ptr->Real_Position - ptr->Last_Position;				//反转delta=-
	}
	else{	//angle > last
		res1 = ptr->Real_Position - 65535 - ptr->Last_Position ;//反转delta -
		res2 = ptr->Real_Position - ptr->Last_Position;				//正转delta +
	}
	
	

	if(llabs(res1)<llabs(res2))
		delta = res1;
	else
		delta = res2;

	ptr->Total_Angle += delta;
	ptr->Last_Position = ptr->Real_Position;
	
	ptr->last_read_time = ptr->read_time;
	ptr->read_time = board.run_time;
	ptr->My_Velocity = (5.49*(float)delta/((float)ptr->read_time-	(float)ptr->last_read_time));
}

/*******电机各模式PID计算**********/
void Actuator_CMD(uint8_t ID,uint8_t Mode,float Target)
{
	Target*= Actuator[ID].reverse ;

	if(Actuator[ID].Mode != Mode)
	{
		if(Actuator[ID].Mode == MODE_VELOCITY && Mode == MODE_POSITION)Actuator[ID].Total_Angle = 0;
		Actuator_Position_PID[ID].Integral = 0 ;
		Actuator_Velocity_PID[ID].Integral = 0 ;
		Actuator[ID].Mode = Mode;
	}
	
	if(Actuator[ID].Mode == MODE_POSITION)
	{
		Actuator[ID].Mode = MODE_POSITION;
		Actuator_Position_PID[ID].f_cal_pid_P(&Actuator_Position_PID[ID],Target,(float)Actuator_Total_Angle_read(&Actuator[ID]));
		//Actuator_Velocity_PID[ID].f_cal_pid_I(&Actuator_Velocity_PID[ID],Actuator_Position_PID[ID].Output,Actuator_My_Velocity_read(&Actuator[ID]));
		
	}
	else if(Actuator[ID].Mode == MODE_VELOCITY)
	{

		Actuator[ID].Mode = MODE_VELOCITY;
		//Actuator_Velocity_PID[ID].f_cal_pid_I(&Actuator_Velocity_PID[ID],Target,Actuator_My_Velocity_read(&Actuator[ID]));
	}
	else if(Actuator[ID].Mode == MODE_OPEN_LOOP_VELOCITY)
	{
		Actuator_Velocity_PID[ID].Output = Target;
	}
	
	
	Actuator[ID].Target_Current = Actuator_Velocity_PID[ID].Output;
}
/***********************************************原厂CAN协议指令**********************************************/
/********************************Write**********************************/
void Torque_Mode(MyActuator *ptr, int16_t Target_Torque)
{
    uint32_t send_mail_box;
    can_tx_message.StdId = ptr->CAN_ID;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;
    can_send_data[0] = 0xA1;
    can_send_data[1] = 0x00;
    can_send_data[2] = 0x00;
    can_send_data[3] = 0x00;
	
    can_send_data[4] = Target_Torque ;
    can_send_data[5] = Target_Torque >> 8;
    can_send_data[6] = 0x00;
    can_send_data[7] = 0x00;

    HAL_CAN_AddTxMessage(&MOTOR_CAN, &can_tx_message, can_send_data, &send_mail_box);
}


void Torque_Mode_All(int16_t Target_Torque1,int16_t Target_Torque2,int16_t Target_Torque3,int16_t Target_Torque4)
{
    uint32_t send_mail_box;
    can_tx_message.StdId = CAN_X6_S2_ALL;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;
    can_send_data[0] = Target_Torque1 ;
    can_send_data[1] = Target_Torque1 >> 8;
    can_send_data[2] = Target_Torque2 ;
    can_send_data[3] = Target_Torque2 >> 8;
	
    can_send_data[4] = Target_Torque3 ;
    can_send_data[5] = Target_Torque3 >> 8;
    can_send_data[6] = Target_Torque4 ;
    can_send_data[7] = Target_Torque4 >> 8;

    HAL_CAN_AddTxMessage(&MOTOR_CAN, &can_tx_message, can_send_data, &send_mail_box);
}


void Velocity_Mode(MyActuator *ptr, int32_t Target_Velocity)
{
    uint32_t send_mail_box;
    can_tx_message.StdId = ptr->CAN_ID;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;
    can_send_data[0] = 0xA2;
    can_send_data[1] = 0x00;
    can_send_data[2] = 0x00;
    can_send_data[3] = 0x00;
	
    can_send_data[4] = Target_Velocity ;
    can_send_data[5] = Target_Velocity >> 8;
    can_send_data[6] = Target_Velocity >> 16;
    can_send_data[7] = Target_Velocity >> 24;

    HAL_CAN_AddTxMessage(&MOTOR_CAN, &can_tx_message, can_send_data, &send_mail_box);
}
void Position_Mode1(MyActuator *ptr, int32_t Target_Position)
{
    uint32_t send_mail_box;
    can_tx_message.StdId = ptr->CAN_ID;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;
    can_send_data[0] = 0xA4;
    can_send_data[1] = 0x00;
    can_send_data[2] = 0x00;
    can_send_data[3] = 0x00;
	
    can_send_data[4] = Target_Position ;
    can_send_data[5] = Target_Position >> 8;
    can_send_data[6] = Target_Position >> 16;
    can_send_data[7] = Target_Position >> 24;

    HAL_CAN_AddTxMessage(&MOTOR_CAN, &can_tx_message, can_send_data, &send_mail_box);
}
void Position_Mode2(MyActuator *ptr, int32_t Target_Position, uint16_t Max_Velocity)
{
		uint16_t Target_Velocity;
		Target_Velocity = map(llabs(Target_Position - ptr->Motor_Angle),0,36000,0,Max_Velocity);
    uint32_t send_mail_box;
    can_tx_message.StdId = ptr->CAN_ID;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;
    can_send_data[0] = 0xA4;
    can_send_data[1] = 0x00;
    can_send_data[2] = Target_Velocity;
    can_send_data[3] = Target_Velocity >> 8;
	
    can_send_data[4] = Target_Position ;
    can_send_data[5] = Target_Position >> 8;
    can_send_data[6] = Target_Position >> 16;
    can_send_data[7] = Target_Position >> 24;

//	while(HAL_CAN_GetTxMailboxesFreeLevel( &hcan1 ) == 0 ){}
    HAL_CAN_AddTxMessage(&MOTOR_CAN, &can_tx_message, can_send_data, &send_mail_box);
	
}


void Position_Mode6(MyActuator *ptr, int32_t Delta_Position, uint16_t Max_Velocity)
{
    uint32_t send_mail_box;
    can_tx_message.StdId = ptr->CAN_ID;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;
    can_send_data[0] = 0xA8;
    can_send_data[1] = 0x00;
    can_send_data[2] = Max_Velocity;
    can_send_data[3] = Max_Velocity >> 8;
	
    can_send_data[4] = Delta_Position ;
    can_send_data[5] = Delta_Position >> 8;
    can_send_data[6] = Delta_Position >> 16;
    can_send_data[7] = Delta_Position >> 24;

//	while(HAL_CAN_GetTxMailboxesFreeLevel( &hcan1 ) == 0 ){}
    HAL_CAN_AddTxMessage(&MOTOR_CAN, &can_tx_message, can_send_data, &send_mail_box);
	
}


void Position_Mode5(MyActuator *ptr, int32_t Target_Position, uint16_t Max_Velocity)
{
    uint32_t send_mail_box;
    can_tx_message.StdId = ptr->CAN_ID;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;
    can_send_data[0] = 0xA4;
    can_send_data[1] = 0x00;
    can_send_data[2] = Max_Velocity;
    can_send_data[3] = Max_Velocity >> 8;
	
    can_send_data[4] = Target_Position ;
    can_send_data[5] = Target_Position >> 8;
    can_send_data[6] = Target_Position >> 16;
    can_send_data[7] = Target_Position >> 24;

    HAL_CAN_AddTxMessage(&MOTOR_CAN, &can_tx_message, can_send_data, &send_mail_box);
}



void Actuator_Ask2(MyActuator *ptr)
{
	   uint32_t send_mail_box;
    can_tx_message.StdId = ptr->CAN_ID;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;
    can_send_data[0] = 0x9C;
    can_send_data[1] = 0x00;
    can_send_data[2] = 0x00;
    can_send_data[3] = 0x00;
    can_send_data[4] = 0x00;
    can_send_data[5] = 0x00;
    can_send_data[6] = 0x00;
    can_send_data[7] = 0x00;

    HAL_CAN_AddTxMessage(&MOTOR_CAN, &can_tx_message, can_send_data, &send_mail_box);
}
void Actuator_Ask_MultiAngle(MyActuator *ptr)
{
	   uint32_t send_mail_box;
    can_tx_message.StdId = ptr->CAN_ID;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;
    can_send_data[0] = 0x60;
    can_send_data[1] = 0x00;
    can_send_data[2] = 0x00;
    can_send_data[3] = 0x00;
    can_send_data[4] = 0x00;
    can_send_data[5] = 0x00;
    can_send_data[6] = 0x00;
    can_send_data[7] = 0x00;

    HAL_CAN_AddTxMessage(&MOTOR_CAN, &can_tx_message, can_send_data, &send_mail_box);
}

void Actuator_Ask_EncoderRaw(MyActuator *ptr)
{
	   uint32_t send_mail_box;
    can_tx_message.StdId = ptr->CAN_ID;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;
    can_send_data[0] = 0x61;
    can_send_data[1] = 0x00;
    can_send_data[2] = 0x00;
    can_send_data[3] = 0x00;
    can_send_data[4] = 0x00;
    can_send_data[5] = 0x00;
    can_send_data[6] = 0x00;
    can_send_data[7] = 0x00;

    HAL_CAN_AddTxMessage(&MOTOR_CAN, &can_tx_message, can_send_data, &send_mail_box);
}

void Actuator_Ask_EncoderOffset(MyActuator *ptr)
{
	   uint32_t send_mail_box;
    can_tx_message.StdId = ptr->CAN_ID;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;
    can_send_data[0] = 0x62;
    can_send_data[1] = 0x00;
    can_send_data[2] = 0x00;
    can_send_data[3] = 0x00;
    can_send_data[4] = 0x00;
    can_send_data[5] = 0x00;
    can_send_data[6] = 0x00;
    can_send_data[7] = 0x00;

    HAL_CAN_AddTxMessage(&MOTOR_CAN, &can_tx_message, can_send_data, &send_mail_box);
}
void Actuator_Ask_MotorAngle(MyActuator *ptr)
{
	   uint32_t send_mail_box;
    can_tx_message.StdId = ptr->CAN_ID;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;
    can_send_data[0] = 0x92;
    can_send_data[1] = 0x00;
    can_send_data[2] = 0x00;
    can_send_data[3] = 0x00;
    can_send_data[4] = 0x00;
    can_send_data[5] = 0x00;
    can_send_data[6] = 0x00;
    can_send_data[7] = 0x00;

    HAL_CAN_AddTxMessage(&MOTOR_CAN, &can_tx_message, can_send_data, &send_mail_box);
}

void Actuator_Ask_CircleAngle(MyActuator *ptr)
{
	   uint32_t send_mail_box;
    can_tx_message.StdId = ptr->CAN_ID;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;
    can_send_data[0] = 0x94;
    can_send_data[1] = 0x00;
    can_send_data[2] = 0x00;
    can_send_data[3] = 0x00;
    can_send_data[4] = 0x00;
    can_send_data[5] = 0x00;
    can_send_data[6] = 0x00;
    can_send_data[7] = 0x00;

    HAL_CAN_AddTxMessage(&MOTOR_CAN, &can_tx_message, can_send_data, &send_mail_box);
}

void Actuator_Set_Zero(MyActuator *ptr)
{
	   uint32_t send_mail_box;
    can_tx_message.StdId = ptr->CAN_ID;
    can_tx_message.IDE = CAN_ID_STD;
    can_tx_message.RTR = CAN_RTR_DATA;
    can_tx_message.DLC = 0x08;
    can_send_data[0] = 0x19;
    can_send_data[1] = 0x00;
    can_send_data[2] = 0x00;
    can_send_data[3] = 0x00;
    can_send_data[4] = 0x00;
    can_send_data[5] = 0x00;
    can_send_data[6] = 0x00;
    can_send_data[7] = 0x00;

    HAL_CAN_AddTxMessage(&MOTOR_CAN, &can_tx_message, can_send_data, &send_mail_box);
}

int64_t Actuator_Motor_Angle_read(MyActuator *ptr)
{
	if(ptr->Motor_Angle_read_lock == 1)
		return ptr->Last_Motor_Angle;
	else
		return ptr->Motor_Angle;
}

int64_t Actuator_Total_Angle_read(MyActuator *ptr)
{
	if(ptr->Motor_Angle_read_lock == 1)
		return ptr->Last_Total_Angle;
	else
		return ptr->Total_Angle;
}
float Actuator_My_Velocity_read(MyActuator *ptr)
{
	if(ptr->Motor_Angle_read_lock == 1)
		return ptr->Last_My_Velocity;
	else
		return ptr->My_Velocity;
}

float Actuator_My_Accelerate_read(MyActuator *ptr)
{
	if(ptr->Motor_Angle_read_lock == 1)
		return ptr->Last_My_Accelerate;
	else
		return ptr->My_Accelerate;
}

float Torque_External_Cal(MyActuator *ptr)
{
	float I;
	I = ptr->Real_Current*31/2048.0;
	if(I>0.5)
	ptr->Torque = (3.06539*I - 1.56814);
	else if(I<-0.5)
	ptr->Torque = (3.06539*I + 1.56814);
	else
	ptr->Torque = 0;
	ptr->My_Torque_External = ptr->J * ptr->My_Accelerate - ptr->Torque;
//	if(Actuator_My_Accelerate_read(ptr)!=0)
//	ptr->J = ptr->Torque/ Actuator_My_Accelerate_read(ptr);

	return ptr->My_Torque_External;
}


void Actuator_Admittance_control(MyActuator *ptr, float X_d , float K,float D,float M)
{
	Torque_External_Cal(ptr);
	float X;
//	X =  ptr->reverse *  (Actuator_Motor_Angle_read(ptr) - ptr->Actuator_Offset)/3600.0 ;
//	ptr->My_Torque_External =  K*(X_d-X);
	X =X_d -  ptr->My_Torque_External/K;
	ptr->Target_Position = X *3600;
		printf("%f,",X);
	Position_Mode2(ptr,ptr->reverse * ptr->Target_Position + ptr->Actuator_Offset,3000);
}

/*******原厂协议解析**********/
void Actuator_Reply(MyActuator *ptr, uint8_t data[8])
{

	if(data[0]==0xA4 || data[0]==0xA3 || data[0]==0xA2 || data[0]==0xA1 || data[0]==0x9C)
		{
//			ptr->Last_Position = ptr->Real_Position;
		
			ptr->Temperature =  (int8_t)(data[1]);
			ptr->Real_Current = (int16_t)((int16_t)(data)[3] << 8 | (int16_t)(data)[2]);
			ptr->Real_Velocity  = (int16_t)((int16_t)(data)[5]<<8 | (int16_t)(data)[4]);
			ptr->Real_Position = (uint16_t)((int16_t)(data)[7]<<8 | (int16_t)(data)[6]) ;

			//printf("%d\r\n",ptr->read_time-ptr->last_read_time);
		}

	else if(data[0]==0x30)
	{
		ptr->iq_Kp = data[2];
		ptr->iq_Ki = data[3];
		ptr->speed_Kp = data[4];
		ptr->speed_Ki = data[5];
		ptr->angle_Kp = data[6];
		ptr->angle_Ki = data[7];
	}
	
		else if(data[0]==0x60)
	{
			ptr->Multi_Angle = ((int64_t)data[6]<<40)+
													((int64_t)data[5]<<32)+
													((int64_t)data[4]<<24)+
													((int64_t)data[3]<<16)+
													((int64_t)data[2]<<8)+
													((int64_t)data[1]);
			if(data[7])
				ptr->Multi_Angle*=-1;
			
			//printf("0x60\r\n");
	}
	
		else if(data[0]==0x61)
	{
			ptr->Encoder_Raw = ((int64_t)data[6]<<40)+
													((int64_t)data[5]<<32)+
													((int64_t)data[4]<<24)+
													((int64_t)data[3]<<16)+
													((int64_t)data[2]<<8)+
													((int64_t)data[1]);
		if(data[7])
				ptr->Encoder_Raw *=-1;
		//printf("0x61\r\n");
	}
	
		else if(data[0]==0x62)
	{
			ptr->Encoder_Offset = ((int64_t)data[6]<<40)|
													((int64_t)data[5]<<32)|
													((int64_t)data[4]<<24)|
													((int64_t)data[3]<<16)|
													((int64_t)data[2]<<8)|
													((int64_t)data[1]);
		if(data[7])
				ptr->Encoder_Offset *=-1;
		//printf("0x62\r\n");
	}
	
	
	
			else if(data[0]==0x92)
		{
			float delta_time;
			ptr->Motor_Angle_read_lock = 1;
			
			ptr->Last_Total_Angle = ptr->Total_Angle;
			ptr->Last_Motor_Angle = ptr->Motor_Angle;
			ptr->Last_My_Velocity = ptr->My_Velocity;
			ptr->Last_My_Accelerate = ptr->My_Accelerate;
			
			if(data[7] >=(128))
				ptr->Motor_Angle = (
													((int64_t)data[7]<<48)+
													((int64_t)data[6]<<40)+
													((int64_t)data[5]<<32)+
													((int64_t)data[4]<<24)+
													((int64_t)data[3]<<16)+
													((int64_t)data[2]<<8)+
													((int64_t)data[1])
													)- 0xFFFFFFFFFFFFFF;//72057594037927935
			else
							ptr->Motor_Angle =  (
													((int64_t)data[7]<<48)+
													((int64_t)data[6]<<40)+
													((int64_t)data[5]<<32)+
													((int64_t)data[4]<<24)+
													((int64_t)data[3]<<16)+
													((int64_t)data[2]<<8)+
													((int64_t)data[1])
													);
			

			ptr->read_time = board.run_time;
			delta_time = (float)ptr->read_time-	(float)ptr->last_read_time;
			if(llabs(ptr->Motor_Angle)>=720000 )ptr->Motor_Angle = ptr->Last_Motor_Angle; // ID 4 偶尔会爆值 1075180994
			
		
			if(llabs(ptr->Motor_Angle -ptr->Last_Motor_Angle)>1512*(ptr->read_time - ptr->last_read_time)); //1512满速 
			else
			ptr->Total_Angle += ptr->Motor_Angle -ptr->Last_Motor_Angle;
		
			ptr->My_Velocity = ((float)(ptr->Total_Angle - ptr->Last_Total_Angle)/(delta_time));
			ptr->My_Accelerate = ((float)(ptr->My_Velocity - ptr->Last_My_Velocity)/(delta_time));
			
			ptr->last_read_time = ptr->read_time;
			ptr->Motor_Angle_read_lock = 0;
//			printf("    0x92\r\n");
		}
		else if(data[0]==0x94)
		{
			ptr->Circle_Angle = ((uint16_t)data[7]<<8)+
													((uint16_t)data[6]);

			//printf("0x94\r\n");
		}
}


