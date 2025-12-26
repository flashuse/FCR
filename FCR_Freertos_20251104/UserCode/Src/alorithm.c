#include "alorithm.h"

 PID Robot_Pitch_PID;
 PID Robot_Roll_PID;
 PID Robot_Yaw_PID;
 
 PID Robot_Wx_PID;
 PID Robot_Wy_PID;
 PID Robot_Wz_PID;
 
 PID Flight_Vx_PID;
 PID Flight_Vy_PID;
 PID Flight_Vz_PID;
 
 PID Flight_x_PID;
 PID Flight_y_PID;
 PID Flight_z_PID;
 
 PID Motor_Velocity_PID[4];
 PID Motor_Position_PID[4];
 
  float Wx_Ki_Origin = 0.f;
  float Wy_Ki_Origin = 0.f;
  float Wz_Ki_Origin = 0.f;


//增量式PID计算
static float I_PID_Cal(PID *pid, float Target, float Measure) 
{
	pid->Measure = Measure;
	pid->Target = Target;
	
	pid->Last_Last_Error = pid->Last_Error;
	pid->Last_Error	= pid->Error;
	pid->Error = pid->Output_Dir * (pid->Target - pid->Measure);

	pid->Proportion 	= pid->Kp * (pid->Error - pid->Last_Error);	
	pid->Integral  		= pid->Ki * (pid->Error);
	pid->Differential = pid->Kd * (pid->Error - 2 * pid->Last_Error + pid->Last_Last_Error);
	
	if (pid->Ki * pid->Integral > pid->Integral_Max)   	pid->Integral = pid->Integral_Max;
	if (pid->Ki * pid->Integral < pid->Integral_Min)	  pid->Integral = pid->Integral_Min;
	
	pid->Output_Delta = (pid->Proportion +  pid->Integral +  pid->Differential);
	pid->Output += pid->Output_Delta;
	
	if (pid->Output > pid->Output_Max) pid->Output = pid->Output_Max;
	if (pid->Output < pid->Output_Min) pid->Output = pid->Output_Min;	

	return pid->Output;
}

//位置式PID计算
static float P_PID_Cal(PID *pid, float Target, float Measure) 
{
	pid->Measure = Measure;
	pid->Target = Target;
	
	pid->Last_Error = pid->Error;
	pid->Error = pid->Target - pid->Measure;	
	
	pid->Sum_Error += pid->Error;
	
	pid->Proportion    = pid->Kp *(pid->Error);	
	pid->Integral		   = pid->Ki *(pid->Sum_Error);
	pid->Differential  = pid->Kd *(pid->Error - pid->Last_Error);
	
	if (pid->Ki * pid->Integral > pid->Integral_Max)    pid->Integral = pid->Integral_Max;
	if (pid->Ki * pid->Integral < pid->Integral_Min)	pid->Integral = pid->Integral_Min;
	
	pid->Output = pid->Output_Dir*(pid->Proportion +  pid->Integral +  pid->Differential);
	
	if (pid->Output > pid->Output_Max) pid->Output = pid->Output_Max;
	if (pid->Output < pid->Output_Min) pid->Output = pid->Output_Min;	
	
	return  pid->Output;
}


//重制PID参数
static void PID_Reset(PID * pid, float kp, float ki, float kd)
{
	pid->Kp = kp;
	pid->Ki = ki;
	pid->Kd = kd;
}


//积分项清除
//static void Integral_Clear(PID * pid)
//{
//	pid->Integral = 0;
//}


//PID参数初始化
static void PID_Param_Init (PID *pid, float Kp,float Ki,float Kd,float Integral_Max,float Integral_Min,float Output_Max,float Output_Min,float Output_Dir)
{
	pid->Kp = Kp;
	pid->Ki = Ki;
	pid->Kd = Kd;
	pid->Integral_Max = Integral_Max;
	pid->Integral_Min = Integral_Min;
	pid->Output_Max = Output_Max;
	pid->Output_Min = Output_Min;
	pid->Output_Dir = Output_Dir;	
}


//PID初始化
void PID_Init(PID* pid)
{
	pid->f_param_init = PID_Param_Init;
	pid->f_pid_reset = PID_Reset;
	pid->f_cal_pid_I = I_PID_Cal;
	pid->f_cal_pid_P = P_PID_Cal;
}


//映射
float map(float input_x,float x_min,float x_max,float y_min,float y_max)
{
	float output_x;
	output_x= ((y_max-y_min)/(x_max -x_min))*(input_x-x_min)+y_min;
	return output_x; 
}


//带死区映射
float map_withDeadband(float input_x,float x_min,float x_max,float y_min,float y_max,float Deadband)
{
	float x_middle,y_middle;
	x_middle = (x_min+x_max)/2.0f;
	y_middle = (y_min+y_max)/2.0f;
	if(fabs(input_x-x_middle) >Deadband)
	return map(input_x,x_middle + Deadband ,x_max,y_middle,y_max) + map(input_x,x_min,x_middle-Deadband,y_min,y_middle);
	else return 0;
}

// 角度转弧度
float deg2rad(float angle)
{
	return angle * (float)Pi / 180.0f;
}

// 弧度转角度
float rad2deg(float angle)
{
	return angle * 180.0f / (float)Pi;
}


//循环和校验带取反
uint8_t check_sum_cal(uint8_t rx_buffer[],uint8_t start_index,uint8_t length)
{
	uint16_t check_sum=0;
	for (int i= 0 + start_index; i< start_index + length;i++)
		check_sum+=rx_buffer[i];
	
    if(check_sum>0xFF) 
	{ 
		check_sum = ~check_sum;
		check_sum += 1; 
	} 

	check_sum = check_sum&0xFF;
	return check_sum;
}


//循环和校验不带取反
uint8_t check_sum_cal_non(uint8_t rx_buffer[],uint8_t start_index,uint8_t length)
{
	uint16_t check_sum=0;
	for (int i=0 + start_index; i<start_index + length;i++)
		check_sum+=rx_buffer[i];

	check_sum = check_sum&0xFF;
	return check_sum;
}
 
 
//初始化所有PID,PID参数初始化
void All_PID_Init()
{
	PID_Init(&Robot_Pitch_PID);
	PID_Init(&Robot_Roll_PID);	
	PID_Init(&Robot_Yaw_PID);
	
	PID_Init(&Robot_Wx_PID);
	PID_Init(&Robot_Wy_PID);	
	PID_Init(&Robot_Wz_PID);

	PID_Init(&Flight_Vx_PID);
	PID_Init(&Flight_Vy_PID);	
	PID_Init(&Flight_Vz_PID);

	PID_Init(&Flight_x_PID);
	PID_Init(&Flight_y_PID);	
	PID_Init(&Flight_z_PID);	
	
    // 四轮速度环PID
	for(int i=0;i<4;i++)
	{
		PID_Init(&Motor_Velocity_PID[i]);
		PID_Init(&Motor_Position_PID[i]);
			
		Motor_Velocity_PID[i].f_param_init(&Motor_Velocity_PID[i],1.0,0.6,0,10000,-10000,10000,-10000,1);
		Motor_Position_PID[i].f_param_init(&Motor_Position_PID[i],0.01,0.0000,0,9000,-9000,9000,-9000,1);
	}

    MTF01.alpha_filter_param = 0.9;
    // 角速度一阶滤波参数
	IMU.wx_alpha =0.9;
	IMU.wy_alpha =0.9;
	IMU.wz_alpha =0.9;


    // 角速度环PID	，在推力小于0.3mg和误差过大情况下，取消积分值
//  Robot_Wx_PID.f_param_init(&Robot_Wx_PID,0.01,0.0,0,Wx_Max,Wx_Min,Wx_Max,Wx_Min,1);
//	Robot_Wy_PID.f_param_init(&Robot_Wy_PID,0.01,0.0,0,Wy_Max,Wy_Min,Wy_Max,Wy_Min,-1);
//	Robot_Wz_PID.f_param_init(&Robot_Wz_PID,0.009,0.0,0,M_z_max,M_z_min, M_z_max,M_z_min,1);
    
		Robot_Wy_PID.f_param_init(&Robot_Wy_PID,0,0,0,Wy_Max,Wy_Min,Wy_Max,Wy_Min,-1);
		Robot_Wz_PID.f_param_init(&Robot_Wz_PID,0,0,0,M_z_max,M_z_min, M_z_max,M_z_min,1);
		Robot_Wx_PID.f_param_init(&Robot_Wx_PID,0.03,0,0,M_x_max,M_x_min,M_x_max,M_x_min,1);	

		Wx_Ki_Origin = Robot_Wx_PID.Ki;
		Wy_Ki_Origin = Robot_Wy_PID.Ki;
		Wz_Ki_Origin = Robot_Wz_PID.Ki;	
 
    // 姿态环PID，只使用P控制 
//	Robot_Roll_PID.f_param_init(&Robot_Roll_PID,2,0,0,Wx_Max,Wx_Min,Wx_Max,Wx_Min,1);
//	Robot_Pitch_PID.f_param_init(&Robot_Pitch_PID,2,0,0,Wy_Max,Wy_Min,Wy_Max,Wy_Min,1);
//	Robot_Yaw_PID.f_param_init(&Robot_Yaw_PID,1,0,2,Wz_Max,Wz_Min,Wz_Max,Wz_Min,1);
    
    Robot_Roll_PID.f_param_init(&Robot_Roll_PID,2,0,0,Wx_Max,Wx_Min,Wx_Max,Wx_Min,1);
		Robot_Pitch_PID.f_param_init(&Robot_Pitch_PID,2,0,0,Wy_Max,Wy_Min,Wy_Max,Wy_Min,1);
		Robot_Yaw_PID.f_param_init(&Robot_Yaw_PID,1,0,0,Wz_Max,Wz_Min,Wz_Max,Wz_Min,1);

    // 速度环PID
//		Flight_Vx_PID.f_param_init(&Flight_Vx_PID,0.13,0,0,Roll_Max,Roll_Min,Roll_Max,Roll_Min,-1);
//		Flight_Vy_PID.f_param_init(&Flight_Vy_PID,0.02,0,0,Pitch_Max,Pitch_Min,Pitch_Max,Pitch_Min,1);
			
//    Flight_Vx_PID.f_param_init(&Flight_Vx_PID,0,0,0,Roll_Max,Roll_Min,Roll_Max,Roll_Min,-1);
//	  Flight_Vy_PID.f_param_init(&Flight_Vy_PID,0,0,0,Pitch_Max,Pitch_Min,Pitch_Max,Pitch_Min,1);


	
}






