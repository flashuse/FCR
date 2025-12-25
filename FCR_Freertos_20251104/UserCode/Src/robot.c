#include "robot.h"

#define g 9.81f
#define Least_Throttle 800
#define M_z_Mode 0

//cycle 
long unsigned long last_Velocity_Cycle_time;
long unsigned long Velocity_Cycle_time =20;

long unsigned long last_Angle_Cycle_time;
long unsigned long Angle_Cycle_time =4;

long unsigned long last_Angle_Rate_Cycle_time;
long unsigned long Angle_Rate_Cycle_time=1;

long unsigned long last_Chassis_Cycle_time;
long unsigned long Chassis_Cycle_time=10;

long unsigned long l_wb_time;

// 状态标志使能
uint8_t Operation_Mode = Hybrid_Mode;
uint8_t Enable;
uint8_t Enable_ChassisArm;
uint8_t Enable_ChassisArm_rear;
uint8_t Enable_ChassisArm_front;
uint8_t Enable_MagnetArm;
uint8_t Enable_MagnetArm_rear;
uint8_t Enable_MagnetArm_front;
uint8_t ClimbingType =Plane;

// Status Climbing status
uint8_t Flag_InnerCorner =0; //0: before transit   1: front passing 2:front pass finished 3: rear_passing 4: rear pass finished
float RotateMagnet_Angle;
float wx,wy,wz;
float ax,ay,az;

// 机体控制
float M_x,M_y,M_z;  //三轴力矩
float a_x,a_y,a_z;  // 三轴加速度
float F_x,F_y,F_z,F_T[4],F_Tx[4],F_Tz[4];
float Target_wx,Target_wy,Target_wz;	//目标姿态角速度
float Target_Yaw,Target_Roll,Target_Pitch;	//目标姿态角
float Target_Flight_Vx,Target_Flight_Vy,Target_Flight_Vz;	//目标飞行速度
float theta_p;	//悬停时俯仰角度
float K_theta_p =0.6;
float K_FF_Tau_G[3]={0.0,1.0,0.0};
float FF_Tau_G[3];

//旋翼电机及倾转舵机
float Thrust[2];	//旋翼推力
float x_c,z_c,y_c;	//总质心在机体坐标系的表示
float G_Torque[3];	//重力矩
float Rotor_Speed[4];	//旋翼转速
float Tilt_Angle[4];	//倾转角度
float Tilt_Angle_Offset[4]={0,0,0,0};	//倾角偏移，舵机回中							
float MaxTilt = 15;			//最大倾角
float Hybrid_Rotor_Thrust;	//混合模式旋翼推力
float Hybrid_Tilt_Angle;	//混合模式下旋翼倾角

//光电开关值
uint8_t d_FL,d_FR,d_RL,d_RR;

//轮臂转角
float sigma1;
float sigma2;
float sigma1_now;
float sigma2_now;
float dot_sigma1_now;	
float dot_sigma2_now;

//前后轮轴距
double l_wb;	
double last_l_wb;
double dot_l_wb;    //轮轴距变化率

float sigma_mid;	//两轮臂角平分线转角
float sigma_mid_delta;		//两轮臂角平分线转角偏移值

//旋转磁铁 
int16_t gama1;  //相对中位的偏移角度
int16_t gama2;
int16_t adsorb;    //吸附转角
int16_t adsorb_rear;
int16_t adsorb_front;
uint16_t plane_trans_rear;  //平面过渡转角
uint16_t plane_trans_front;

float W_FL,W_FR,W_RL,W_RR;	//底盘轮子转速
float Motor_gear = 2.4f*36;	//减速箱传动比

// 机械尺寸
float L_Rotor_Arm = 0.205205f;//m
float H_center = 0.10129f;//m
float D_WheeltoWheel = 0.001f * 109.2f;	//左右轮心间隔 单位：m
float R_Wheel = 0.001f * 75;	            //轮子直径 单位：m
float H[4] ={0.145f,0.145f,0.10129f,0.10129f};	//m
float L[4] ={0.290f,0.290f,0.205205f,0.257495f};	//m

float m_w1 = 800.0f / 1000.0f;// 轮臂1质量 单位：kg
float m_w2 = 800.0f / 1000.0f;// 轮臂1质量 单位：kg
float m_r = 400.0f / 1000.0f;// 旋翼质量 单位：kg
float m_e = 700.0f / 1000.0f;// 基座质量 单位：kg
float l_w1 = 170 ; // 轮臂1长度 单位：mm
float l_w2 = 170 ; // 轮臂2长度 单位：mm
float l_r = 116 ; // 旋翼质心到机体坐标原点z方向距离 单位：mm	
float l_e = 150 ; // 基座质心到机体坐标原点z方向距离 单位：mm

Robot FCR;

float Mechanical_Zero[3]={0,0,0};
float Height_Zero=0;


//*****************************************遥控使能映射*********************************
void Control_Map()
{
	//遥控驱动使能	
	Enable = (SBUS_Channel[4]>SBUS_Channel_Middle)?1:0;
	
	Enable_MagnetArm_front = (SBUS_Channel[5]>SBUS_Channel_Middle+200)?0:1;
	Enable_MagnetArm_rear = (SBUS_Channel[5]>SBUS_Channel_Middle+200)?0:1;
	
	Enable_ChassisArm_front = (SBUS_Channel[5]>SBUS_Channel_Middle+200)?0:1;
	Enable_ChassisArm_rear = (SBUS_Channel[5]>SBUS_Channel_Middle+200)?0:1;
	
	//机体速度遥控		
	FCR.Vw = FCR.Sensity_Vw * map_withDeadband(SBUS_Channel[3],SBUS_Channel_Min,SBUS_Channel_Max,-35.0,35.0,SBUS_Deadband);
	FCR.Vy = FCR.Sensity_Vy * map_withDeadband(SBUS_Channel[1],SBUS_Channel_Min,SBUS_Channel_Max,-1.0,1.0,SBUS_Deadband);
    
    
	//爬行、混合、飞行模式选择
	if(SBUS_Channel[6]>SBUS_Channel_Middle+200)
	Operation_Mode = Climbing_Mode;
	else	if(SBUS_Channel[6]<SBUS_Channel_Middle-200)
	Operation_Mode = Flying_Mode;
	else
	Operation_Mode = Hybrid_Mode;
		
	sigma_mid= map(SBUS_Channel[11],SBUS_Channel_Min,SBUS_Channel_Max,-90,90) ;   //轮臂角平分线摆转角度
	sigma_mid_delta= map(SBUS_Channel[8],SBUS_Channel_Min,SBUS_Channel_Max,30,100) ;    //轮臂间夹角

	adsorb= map(SBUS_Channel[10],SBUS_Channel_Min,SBUS_Channel_Max,-1023,1023) ;    	// 磁铁吸附角度偏移
	adsorb_rear = adsorb;
	adsorb_front = adsorb;
	
	//爬行类型选择(平面、外角、内角、板边缘)
	// SBUS_SPx must be front ,or it will calculate wrong
	if(fabs(SBUS_SP1-(float)SBUS_Channel[7])<SBUS_Error)
	{ClimbingType = Plane;}
	else if(fabs(SBUS_SP2-(float)SBUS_Channel[7])<SBUS_Error)
	{ClimbingType = OutsideCorner;}
	else if(fabs(SBUS_SP3-(float)SBUS_Channel[7])<SBUS_Error)
	{ClimbingType = InnerCorner;}
	else if(fabs(SBUS_SP4-(float)SBUS_Channel[7])<SBUS_Error)
	{ClimbingType = Edge;}
	else
	{ClimbingType = Plane;}
	
	if(ClimbingType == Plane)	//平面爬行使能
	{
//		sigma_mid+=90;
		Enable_MagnetArm_front =1;
		Enable_MagnetArm_rear =1;
		Flag_InnerCorner =0;
	}

	if(ClimbingType == OutsideCorner)	//外角过渡使能
	{
//		sigma_mid = 90 - sigma_mid_delta/2.0f  + map(SBUS_Channel[11],SBUS_Channel_Min,SBUS_Channel_Max,-45,45) ;
		Enable_MagnetArm_front =0;
		Enable_MagnetArm_rear =0;
		Flag_InnerCorner =0;
	}

	if(ClimbingType == InnerCorner)	//内角过渡状态转移使能
	{
//		sigma_mid = 90 - sigma_mid_delta/2.0f + map(SBUS_Channel[11],SBUS_Channel_Min,SBUS_Channel_Max,-45,45) ;
		Enable_MagnetArm_front =0;
		Enable_MagnetArm_rear =0;
		static long unsigned long InnerCorner_runtime;
        
        if(d_FL==touch && d_FR == touch && Flag_InnerCorner ==0)    //内角状态机切换
		{
			Flag_InnerCorner =1;
			InnerCorner_runtime = board.run_time;
		}
		if(d_FL==untouch && d_FR == untouch && Flag_InnerCorner ==1 && (board.run_time-InnerCorner_runtime)>1000)
		{
			Flag_InnerCorner =2;
		}
		if(d_RL == touch && Flag_InnerCorner ==2)
		{
			Flag_InnerCorner =3;
			InnerCorner_runtime = board.run_time;
		}
		if(d_RL==untouch && Flag_InnerCorner ==3 && (board.run_time-InnerCorner_runtime)>2000)
		{
			Flag_InnerCorner =4;
		}

		if(Flag_InnerCorner ==1)	//针对不同的内角过渡状态使能
		{
			Enable_MagnetArm_front =1;
			plane_trans_front=1023;
			adsorb_front=0;
			
			Enable_MagnetArm_rear =0;
			plane_trans_rear=0;
			adsorb_rear=0;
			
			FCR.Vy =0;
			FCR.Vw =0;
		}
		else if(Flag_InnerCorner ==2)
		{
			Enable_MagnetArm_front =0;
			plane_trans_front=0;
			adsorb_front=0;
			
			Enable_MagnetArm_rear =0;
			plane_trans_rear=0;
			adsorb_rear=0;
		}
		else if(Flag_InnerCorner ==3)
		{
			Enable_MagnetArm_front =0;
			plane_trans_front=0;
			adsorb_front=0;
			
			Enable_MagnetArm_rear =1;
			plane_trans_rear=0;
			adsorb_rear=0;
			
			FCR.Vy =0;
			FCR.Vw =0;
		}
		else if(Flag_InnerCorner == 4)
		{
			Enable_MagnetArm_front =0;
			plane_trans_front=0;
			adsorb_front=0;
			
			Enable_MagnetArm_rear =0;
			plane_trans_rear=0;
			adsorb_rear=0;
			
			Flag_InnerCorner =0;
		}
	}

	if(ClimbingType == Edge)	//板边缘过渡使能
	{
//		sigma_mid = 90 - sigma_mid_delta/2.0f  + map(SBUS_Channel[11],SBUS_Channel_Min,SBUS_Channel_Max,-90,90) ;
		Enable_MagnetArm_front =0;
		Enable_MagnetArm_rear =0;
		Flag_InnerCorner =0;
		
		Hybrid_Tilt_Angle= -IMU.Total_Roll + sigma_mid;
		Hybrid_Rotor_Thrust = map(SBUS_Channel[2],SBUS_Channel_Min,SBUS_Channel_Max,Thrust_Rotor_Min,Thrust_Rotor_Max);

		Enable_ChassisArm_front =1;
        Enable_ChassisArm_rear =1;
	}
	else
	{
		 Hybrid_Tilt_Angle = 0;
		 Hybrid_Rotor_Thrust =0;
	}
}


//*******************************整机控制*******************************//
void Vehicle_Control(float CH1,float CH2,float CH3 ,float CH4)
{
	if(!Enable || Operation_Mode!=Flying_Mode)  // 未使能或非飞行模式下，pid积分置0
	{
		Reset_ZeroPoint(100); 	//采样100次取平均值测量机体姿态和高度

		Robot_Wx_PID.Integral = 0;  //角速度pid
		Robot_Wy_PID.Integral = 0;
		Robot_Wz_PID.Integral = 0;

		Robot_Pitch_PID.Integral = 0;   // 角度pid
		Robot_Roll_PID.Integral = 0;
		Robot_Yaw_PID.Integral = 0;
		
		Motor_Velocity_PID[0].Integral = 0;     // 车轮速度pid
		Motor_Velocity_PID[1].Integral = 0;
		Motor_Velocity_PID[2].Integral = 0;
		Motor_Velocity_PID[3].Integral = 0;
	}
	
	if(Operation_Mode != Climbing_Mode)	//飞行或混合模式下
	{
		 F_z = map(SBUS_Channel[2],SBUS_Channel_Min,SBUS_Channel_Max,F_z_min,F_z_max);

		//机体速度环控制周期，根据遥控器的输入信号实时调整目标飞行速度
		if(board.run_time-last_Velocity_Cycle_time>Velocity_Cycle_time)	//大于一个运行周期才采样
		{
			Target_Flight_Vx = map_withDeadband(SBUS_Channel[1],SBUS_Channel_Min,SBUS_Channel_Max,Flight_Vx_Min,Flight_Vx_Max,SBUS_Deadband);
			Target_Flight_Vy = map_withDeadband(SBUS_Channel[0],SBUS_Channel_Min,SBUS_Channel_Max,Flight_Vy_Min,Flight_Vy_Max,SBUS_Deadband);
			last_Velocity_Cycle_time = board.run_time;
		}	

		//机体角度环控制周期，根据目前飞行速度实时计算目标飞行姿态
		if(board.run_time-last_Angle_Cycle_time>Angle_Cycle_time)
		{
			Flight_Vx_PID.Measure = MTF01.velocity_x;
			Flight_Vy_PID.Measure = MTF01.velocity_y;
			
//			Target_Roll  = Flight_Vx_PID.f_cal_pid_I(&Flight_Vx_PID,Target_Flight_Vx,Flight_Vx_PID.Measure) + K_theta_p*(-theta_p);
            Target_Roll  = Flight_Vx_PID.f_cal_pid_I(&Flight_Vx_PID,Target_Flight_Vx,Flight_Vx_PID.Measure);
			Target_Pitch = Flight_Vy_PID.f_cal_pid_I(&Flight_Vy_PID,Target_Flight_Vy,Flight_Vy_PID.Measure);
			Target_Yaw = map(SBUS_Channel[3],SBUS_Channel_Min,SBUS_Channel_Max,-100,100)+ Mechanical_Zero[2];
			
			//Target_Roll = map(SBUS_Channel[1],SBUS_Channel_Min,SBUS_Channel_Max,-45,45)+ K_theta_p*(-theta_p);
			//Target_Pitch= map(SBUS_Channel[0],SBUS_Channel_Min,SBUS_Channel_Max,-45,45);
			//Target_Yaw = 	map(SBUS_Channel[3],SBUS_Channel_Min,SBUS_Channel_Max,-100,100)+ Mechanical_Zero[2];
			
			last_Angle_Cycle_time = board.run_time;	
		}

		if(board.run_time-last_Angle_Rate_Cycle_time>Angle_Rate_Cycle_time)
		{
			if(Operation_Mode==Hybrid_Mode)
			{
				//混驱角度环输出
				Target_wx = map_withDeadband(SBUS_Channel[1],SBUS_Channel_Min,SBUS_Channel_Max,-200,200,SBUS_Deadband);
				Target_wy = map_withDeadband(SBUS_Channel[0],SBUS_Channel_Min,SBUS_Channel_Max,-200,200,SBUS_Deadband);
				Target_wz = map_withDeadband(SBUS_Channel[3],SBUS_Channel_Min,SBUS_Channel_Max,-100,100,SBUS_Deadband);
			}
			else
			{
				// 飞行角度环输出
				Target_wx = Robot_Roll_PID.f_cal_pid_P(&Robot_Roll_PID,Target_Roll,-IMU.Total_Roll);	
				Target_wy = Robot_Pitch_PID.f_cal_pid_P(&Robot_Pitch_PID,Target_Pitch,IMU.Total_Pitch);
				Target_wz = Robot_Yaw_PID.f_cal_pid_P(&Robot_Yaw_PID,Target_Yaw,IMU.Total_Yaw);
			}
			last_Angle_Rate_Cycle_time = board.run_time;	 
		}
			
		//根据模式计算力矩大小
		if(Operation_Mode==Hybrid_Mode)
		{
            //混合驱动角速度环输出
			M_y = map_withDeadband(SBUS_Channel[1],SBUS_Channel_Min,SBUS_Channel_Max,M_z_min/2,M_z_max/2,SBUS_Deadband);
			M_x = map_withDeadband(SBUS_Channel[0],SBUS_Channel_Min,SBUS_Channel_Max,M_x_min/4,M_x_max/4,SBUS_Deadband);
			M_z = map_withDeadband(SBUS_Channel[3],SBUS_Channel_Min,SBUS_Channel_Max,M_y_min,M_y_max,SBUS_Deadband);
			//M_z = Robot_Wz_PID.f_cal_pid_I(&Robot_Wz_PID,Target_wz,IMU.wz_filted);
			//M_z=	map(SBUS_Channel[3],SBUS_Channel_Min,SBUS_Channel_Max,M_z_min/2,M_z_max/2);		
			//M_x = map(SBUS_Channel[0],SBUS_Channel_Min,SBUS_Channel_Max,M_x_min,M_x_max);
			//M_y = map(SBUS_Channel[1],SBUS_Channel_Min,SBUS_Channel_Max,M_y_min,M_y_max);
		}
		else
		{
            //飞行角速度环输出
//			M_y = Robot_Wx_PID.f_cal_pid_I(&Robot_Wx_PID,Target_wx,IMU.wx_filted) + K_FF_Tau_G[1]*G_Torque[1];//M_y --> IMU w x
            M_y = Robot_Wx_PID.f_cal_pid_I(&Robot_Wx_PID,Target_wx,-IMU.wx_filted);
			M_x = Robot_Wy_PID.f_cal_pid_I(&Robot_Wy_PID,Target_wy,IMU.wy_filted);//M_x --> IMU wy
			M_z = Robot_Wz_PID.f_cal_pid_I(&Robot_Wz_PID,Target_wz,IMU.wz_filted);
			//M_z =0;
		}

		//if(fabs(Target_wz)<0.01) M_z =0;
		//if(fabs(Target_wx)<0.01) M_x =0;
		//if(fabs(M_y)<0.01) M_y =0;

		if(F_z<0) F_z=0.001;

		// Bicopter reverse dynamic
		F_Tx[0] = -(M_z/2)/L_X -(M_y/2)/L_H ;	//旋翼x方向推力
		F_Tx[1] =  (M_z/2)/L_X -(M_y/2)/L_H ;	

		if(M_x<0)
		{
			F_Tz[0] = F_z/2 + fabs(M_x/L_H);    //旋翼z方向推力
			F_Tz[1] = F_z/2 ;
		}
		else if(M_x>0)
		{
			F_Tz[0] = F_z/2 ;
			F_Tz[1] = F_z/2 + fabs(M_x/L_H);
		}
		else
		{
			F_Tz[0] = F_z/2 ;
			F_Tz[1] = F_z/2 ;
		}

		// 倾转旋翼逆动力学，根据升力分量计算倾斜角度和电机推力
		//左倾转舵机	
		Tilt_Angle[0] = (180./Pi)*atan2(F_Tz[0],F_Tx[0])-90;
		//右倾转舵机		
		Tilt_Angle[1] = (180./Pi)*atan2(F_Tz[1],F_Tx[1])-90;
		//左旋翼电机	
		Thrust[0] = sqrt(F_Tx[0]*F_Tx[0] + F_Tz[0]*F_Tz[0]) ;
		//右旋翼电机	
		Thrust[1] = sqrt(F_Tx[1]*F_Tx[1] + F_Tz[1]*F_Tz[1]) ;

   		//Thrust = 0.4112*throttle - 5.9727;
		//throttle =(Thrust+5.9727)/0.4112 	
			
		// 推力映射到旋翼电机油门值
		Rotor_Speed[0] = map(Thrust[0],Thrust_Rotor_Min,Thrust_Rotor_Max,48,2047);
		Rotor_Speed[1] = map(Thrust[1],Thrust_Rotor_Min,Thrust_Rotor_Max,48,2047);

		//Rotor_Speed[0] = map((Thrust[0]+5.9727)/0.4112 ,0,100,48,2047);
		//Rotor_Speed[1] = map((Thrust[0]+5.9727)/0.4112 ,0,100,48,2047);
	}	
	else
	{
		Rotor_Speed[0] = 0 + map(Hybrid_Rotor_Thrust,Thrust_Rotor_Min,Thrust_Rotor_Max,48,2047); 												
		Rotor_Speed[1] = 0 + map(Hybrid_Rotor_Thrust,Thrust_Rotor_Min,Thrust_Rotor_Max,48,2047); 
	}
		
	// *********************轮臂及旋转磁铁控制***************************//
	//两轮臂舵机
	ArmServo[0].ID = 5; 	
	ArmServo[1].ID = 6;

	//两旋转磁铁舵机
	ArmServo[2].ID = 7;
	ArmServo[3].ID = 8;

	//轮臂角度计算
	sigma1 = sigma_mid+sigma_mid_delta/2.0f;
	sigma2 = sigma_mid-sigma_mid_delta/2.0f;
	
	//轮臂目标角度位置输入映射
//    ArmServo[0].Target_Position =map(sigma2,0,180,3466,3466-2047) ;
//    ArmServo[1].Target_Position =map(sigma1,0,180,277,277+2047) ;

    ArmServo[0].Target_Position =map(sigma2,-90,90,2047+1024,2047-1024);
	ArmServo[1].Target_Position =map(sigma1,-90,90,2047-1024,2047+1024);
	
	//轮臂当前角度位置反馈
//	sigma1_now = map(ArmServo[1].Real_Position,277,277+2047,0,180) ;
//	sigma2_now = map(ArmServo[0].Real_Position,3466,3466-2047,0,180) ;

	//轮臂角度变化磁铁仍保持壁面法向
	gama1 =sigma_mid_delta/2.0f;
	gama2 =sigma_mid_delta/2.0f;
    
	if(ClimbingType==Plane)
	{
		//前磁铁
		ArmServo[2].Target_Position = 2047 - map(gama1,0,180,0,2047) + adsorb_front + plane_trans_front; 
		//后磁铁
		ArmServo[3].Target_Position = 2047 - map(gama2,0,180,0,2047) - adsorb_rear - plane_trans_rear + 100; 
	}
	else
	{
		//前磁铁
		ArmServo[2].Target_Position = 2047 - map(gama1,0,180,0,2047) + plane_trans_front; 
		//后磁铁
		ArmServo[3].Target_Position = 2047 - map(gama2,0,180,0,2047) - plane_trans_rear + 100; 
	}

	//光电开关
	d_FL = HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_15);
	d_FR = HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_14);
	d_RR = HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_13);
	d_RL = HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_12);
	
	// ************************底盘轮子控制********************//
	//DJI电机分配
	Motor[0].reverse =-1;
	Motor[1].reverse =1;
	Motor[2].reverse =-1;
	Motor[3].reverse =1;
	
	//底盘运动学
	if(Operation_Mode == Climbing_Mode)	
	{
		if(board.run_time-last_Chassis_Cycle_time>Chassis_Cycle_time)
		{
			last_l_wb = l_wb;
			l_wb = 0.5f * Cal_l_wb(sigma1,sigma2) + 0.5f * last_l_wb;
			dot_l_wb = (l_wb-last_l_wb)/100.0f;//mm/ms = m/s

			//轮子转速计算 参考移动机器人运动学
			W_FL = Motor_gear*(9.55f*(30/Pi)*((FCR.Vy+dot_l_wb/2.0f)/R_Wheel) + (9.55f/R_Wheel)*((D_WheeltoWheel/2)*FCR.Vw));//rpm
			W_FR = Motor_gear*(9.55f*(30/Pi)*((FCR.Vy+dot_l_wb/2.0f)/R_Wheel) - (9.55f/R_Wheel)*((D_WheeltoWheel/2)*FCR.Vw));//rpm
			W_RL = Motor_gear*(9.55f*(30/Pi)*((FCR.Vy-dot_l_wb/2.0f)/R_Wheel) + (9.55f/R_Wheel)*((D_WheeltoWheel/2)*FCR.Vw));//rpm
			W_RR = Motor_gear*(9.55f*(30/Pi)*((FCR.Vy-dot_l_wb/2.0f)/R_Wheel) - (9.55f/R_Wheel)*((D_WheeltoWheel/2)*FCR.Vw));//rpm
			last_Chassis_Cycle_time = board.run_time;
		}
	}
	else
	{
		W_FL = 0;
		W_FR = 0;
		W_RL = 0;
		W_RR = 0;
	}

	//轮子PID控制
	Motor_CMD(0,MODE_VELOCITY,W_FL);
	Motor_CMD(1,MODE_VELOCITY,W_FR);
	Motor_CMD(2,MODE_VELOCITY,W_RL);
	Motor_CMD(3,MODE_VELOCITY,W_RR);

	//重力矩计算
	float phi,theta,psi;
	phi = IMU.Total_Pitch;
	theta = -IMU.Total_Roll;
	psi = IMU.Total_Yaw;
	Cal_G_Torque(sigma1,sigma2,phi,theta ,psi);
	
	// *********************轮子电机、舵机、旋翼电机驱动*****************************//
	//轮子电机驱动
	if(Enable)	
		Motor_set(
			Motor_Velocity_PID[0].Output,
			Motor_Velocity_PID[1].Output,
			Motor_Velocity_PID[2].Output,
			Motor_Velocity_PID[3].Output);
	else 
		Motor_set(0,0,0,0);
        osDelay(2); 

	//倾转PWM舵机驱动
    if(Enable)
    {
        if(Operation_Mode == Climbing_Mode)
        {
            if(ClimbingType == Edge)    //爬行倾转角设置
            {
                RotorSpinServo[0].SetAngle(&RotorSpinServo[0],90 + (180-Hybrid_Tilt_Angle) );
                RotorSpinServo[1].SetAngle(&RotorSpinServo[1],90 + (180-Hybrid_Tilt_Angle) );
            }
            else
            {
                RotorSpinServo[0].SetAngle(&RotorSpinServo[0],90);
                RotorSpinServo[1].SetAngle(&RotorSpinServo[1],90);
            }
        }
        
        if(Operation_Mode == Hybrid_Mode)   // 混驱倾转角设置
        {
            RotorSpinServo[0].SetAngle(&RotorSpinServo[0],90+Hybrid_Tilt_Angle);
			RotorSpinServo[1].SetAngle(&RotorSpinServo[1],90+Hybrid_Tilt_Angle);
        }
        
        if(Operation_Mode == Flying_Mode)   // 飞行倾转角设置
        {
            if(Rotor_Speed[0]>Least_Throttle && Rotor_Speed[1]>Least_Throttle)
			{   
				RotorSpinServo[0].SetAngle(&RotorSpinServo[0],-Tilt_Angle[0]+90);
				RotorSpinServo[1].SetAngle(&RotorSpinServo[1],-Tilt_Angle[1]+90);
			}
			else
			{
				RotorSpinServo[0].SetAngle(&RotorSpinServo[0],90);
				RotorSpinServo[1].SetAngle(&RotorSpinServo[1],90);
			}
        }
    }
		
    
	//轮臂、旋转磁铁四个总线舵机驱动
	if(Enable_ChassisArm_front && Enable_ChassisArm_rear  && Enable_MagnetArm_front && Enable_MagnetArm_rear)
	{
		ServoSyncWrite(&ArmServo[0],5,8);	
		osDelay(5);
	}
	else
	{
		if(Enable_ChassisArm_rear==0)	//后臂
		{
//            if(ArmServo[1].torque_switch==1)
//            {
                ServoTorqueSwitch(&ArmServo[1],0);
//            }
		}
		else
			ServoSyncWrite(&ArmServo[1],6,6);

		if(Enable_ChassisArm_front==0)	//前臂
		{
//            if(ArmServo[0].torque_switch==1)
//            {
                ServoTorqueSwitch(&ArmServo[0],0);
//            }
		}
		else
			ServoSyncWrite(&ArmServo[0],5,5);	
				
		if(Enable_MagnetArm_front==0)	//旋转磁铁前端
		{
//            if(ArmServo[2].torque_switch==1)
//            {
                ServoTorqueSwitch(&ArmServo[2],0);
//            }
		}
		else
			ServoSyncWrite(&ArmServo[2],7,7);	

		if(Enable_MagnetArm_rear==0)	//旋转磁铁后端
		{
//            if(ArmServo[3].torque_switch==1)
//            {
                ServoTorqueSwitch(&ArmServo[3],0);
//            }
		}
		else
			ServoSyncWrite(&ArmServo[3],8,8);	
	}	

	//旋翼电机驱动
	if(Enable)	
	{
		Rotor_ESC[0].Throttle=(uint16_t)Rotor_Speed[0];
		Rotor_ESC[0].SetThrottle(&Rotor_ESC[0],Rotor_ESC[0].Throttle);
		
		Rotor_ESC[1].Throttle=(uint16_t)Rotor_Speed[1];
		Rotor_ESC[1].SetThrottle(&Rotor_ESC[1],Rotor_ESC[1].Throttle);
		
		Rotor_ESC[2].Throttle=(uint16_t)Rotor_Speed[2];
		Rotor_ESC[2].SetThrottle(&Rotor_ESC[2],Rotor_ESC[2].Throttle);
		
		Rotor_ESC[3].Throttle=(uint16_t)Rotor_Speed[3];
		Rotor_ESC[3].SetThrottle(&Rotor_ESC[3],Rotor_ESC[3].Throttle);
	}
	else
	{		
		Rotor_ESC[0].SetThrottle(&Rotor_ESC[0],0);
		Rotor_ESC[1].SetThrottle(&Rotor_ESC[1],0);
		Rotor_ESC[2].SetThrottle(&Rotor_ESC[2],0);
		Rotor_ESC[3].SetThrottle(&Rotor_ESC[3],0);
	}
}


//轮轴距计算
float Cal_l_wb(float sigma1,float sigma2)
{
	float l1,l2;
	float delta_sigma,delta_sigma_rad;

	l1 = l_w1;
	l2 = l_w2;
	
    delta_sigma = sigma1-sigma2;
    delta_sigma_rad = deg2rad(delta_sigma);

    return sqrt(l1*l1+l2*l2-2*l1*l2*cos(delta_sigma_rad)); 
}


//重力矩计算
void Cal_G_Torque(float sigma1,float sigma2, float phi,float theta ,float psi)
{
	float m1,m2,m3,m4,m5,m_s;
	float l1,l2,l3,l4,l5;
    float theta_p_rad;	    //悬停俯仰角弧度制
//	float delta_sigma_rad;	//两轮臂间夹角
//	float land_angle;		//着陆吸附角
	float x1,x2,x3,x4,x5; 
	float z1,z2,z3,z4,z5;
	float F_G[3];
    
	l1 = l_w1;
	l2 = l_w2;
	l3 = l_r;
	l4 = l_r;
	l5 = l_e;

	m1 = m_w1;
	m2 = m_w2;
	m3 = m_r;
	m4 = m_r;
	m5 = m_e;
	m_s = m1+m2+m3+m4+m5;

//    delta_sigma_rad = deg2rad(sigma1-sigma2);
    
	//各质量块质心相对机体坐标原点位置，此处有error
    x1 = l1 * cos(deg2rad(sigma1));
    z1 = l1 * -sin(deg2rad(sigma1));

    x2 = l2 * cos(deg2rad(sigma2));
    z2 = l2 * -sin(deg2rad(sigma2));

    x3 = 0; 
    z3 = -l3;
    
    x4 = 0; 
    z4 = -l4;

    x5 = 0;  
    z5 =  l5;

    x_c = m1*x1;     //x_c
    z_c = m1*z1 ;    //z_c	unit :mm

    x_c = (m1*x1 + m2*x2 + m3*x3 + m4*x4 + m5*x5)/m_s ;	//x_c
    z_c = (m1*z1 + m2*z2 + m3*z3 + m4*z4 + m5*z5)/m_s;  //z_c

    theta_p_rad =  acos((z_c+l3)/sqrt(x_c*x_c+(z_c+l3)*(z_c+l3)));
    theta_p = rad2deg(theta_p_rad);

    if (x_c>=0)	theta_p=theta_p*(-1);

//    land_angle = (sigma1+sigma2)/2+theta_p-90;

	// unit N
	F_G[0] = - m_s * g * sin(deg2rad(theta));
	F_G[1] =   m_s * g * sin(deg2rad(phi)) * cos(deg2rad(theta));
	F_G[2] =   m_s * g * cos(deg2rad(phi)) * cos(deg2rad(theta));
	//unit N.m
	G_Torque[0] = 0.001f*(y_c * F_G[2] -z_c*F_G[1]);
	G_Torque[1] = 0.001f*(z_c * F_G[0] -x_c*F_G[2]);
	G_Torque[2] = 0.001f*(x_c * F_G[1] -y_c*F_G[0]);
}



//高度估计计算
float Height_Estimator(float measure,float phi,float theta ,float psi)
{
	float Height_Estimat;
	Height_Estimat = measure* cos(deg2rad(phi)) * cos(deg2rad(theta));
	return Height_Estimat;
}


//位置估计计算
void Pos_Estimator(float delta_time)
{
	float phi,theta,psi;
	phi = IMU.Total_Pitch;
	theta = -IMU.Total_Roll;
	psi = IMU.Total_Yaw;
	
	FCR.Pos_x += 0.7f * MTF01.velocity_x*delta_time;// + 0.3*IMU.ay*delta_time*delta_time ;
	FCR.Pos_y += 0.7f * MTF01.velocity_y*delta_time;// + 0.3*IMU.ax*delta_time*delta_time ;;
	FCR.Pos_z  = Height_Estimator(MTF01.distance,phi,theta ,psi);
}


//机械零点校准，输入采样次数，取加和平均值
void Reset_ZeroPoint(uint16_t sample_times)
{
	Mechanical_Zero[0]  =0;
	Mechanical_Zero[1]  =0;
	Mechanical_Zero[2]  =0;
	Height_Zero =0;

	float phi,theta,psi;
	for(int i = 0; i<sample_times;i++)
	{
		Mechanical_Zero[0]  += IMU.Total_Roll/sample_times;
		Mechanical_Zero[1]  += IMU.Total_Pitch/sample_times;
		Mechanical_Zero[2]  += IMU.Total_Yaw/sample_times;

	Height_Zero +=Height_Estimator(MTF01.distance,phi,theta ,psi)/sample_times;
	}
}

