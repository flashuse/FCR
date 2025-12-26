#ifndef __ROBOT_H
#define __ROBOT_H

#include "bsp.h"

//机器人模式
#define FlyingAuto 3
#define Flying_Mode 0
#define Hybrid_Mode 1
#define Climbing_Mode 2

//爬行类型
#define Plane 0
#define OutsideCorner 1
#define InnerCorner 2
#define Edge 3

// 轮壁传感状态
#define touch 1
#define untouch 0

// 飞行动力参数
#define Wx_Min -200.0f	// 角加速度
#define Wx_Max 200.0f

#define Wy_Min -200.0f
#define Wy_Max 200.0f

#define Wz_Min -200.0f
#define Wz_Max 200.0f

#define Flight_Vx_Max  200	//线速度
#define Flight_Vx_Min -200

#define Flight_Vy_Max  200
#define Flight_Vy_Min -200

#define Flight_Vx_Max  200
#define Flight_Vx_Min -200

#define Flight_Vz_Max  200
#define Flight_Vz_Min -200

#define Ax_Min -200.0f	//线加速度
#define Ax_Max 200.0f

#define Ay_Min -200.0f
#define Ay_Max 200.0f

#define Az_Min -200.0f
#define Az_Max 200.0f

#define Roll_Max  45	//姿态角
#define Roll_Min -45

#define Pitch_Max  45
#define Pitch_Min -45

#define Thrust_Rotor_Max 40 //N		//推力
#define Thrust_Rotor_Min 0 //N

#define L_X 0.274f //m		//力臂
#define L_H 0.116f //m

//机体力矩及力范围
#define M_x_min (-2*Thrust_Rotor_Max*L_X)//Nm
#define M_x_max  (2*Thrust_Rotor_Max*L_X)//Nm
		
#define M_y_min (-Thrust_Rotor_Max*L_H)//Nm
#define M_y_max  Thrust_Rotor_Max*L_H//Nm

#define M_z_min (-Thrust_Rotor_Max*L_X)//Nm
#define M_z_max  (Thrust_Rotor_Max*L_X)//Nm

#define F_z_min (2*Thrust_Rotor_Min)//N
#define F_z_max  (2*Thrust_Rotor_Max)//N

typedef struct _Robot
{
    // 期望位姿、速度、加速度
    float target_pos_x, target_pos_y, target_pos_z;
    float target_vel_x, target_vel_y, target_vel_z;
    float target_acc_x, targrt_acc_y, targrt_acc_z;
    float target_roll, target_pitch, target_yaw;
    float target_droll, target_dpitch, target_dyaw;
    
	float Vx;	//机体坐标下
	float Vy;
	float Vw;	//机体转动角速度
	
	float Sensity_Vx;	//遥控映射灵敏度
	float Sensity_Vy;
	float Sensity_Vw;
	
	float Vx_World;		//世界坐标下
	float Vy_World;
	float Vw_World;	

	float Theta_World;	//世界坐标系下俯仰角
	float Theta_World_Offset;	//世界坐标系下俯仰角补偿

	float V_total;	//速度模
	float Theta;

	float Pos_x;
	float Pos_y;
	float Pos_z;
	
	int Vw_flag;
	uint8_t Mode;
	uint8_t Enable;
	long unsigned long last_Robot_control_time;
	long unsigned long last_Motor_control_time;
	
	uint16_t Motor_control_cycle;
	uint16_t Motor_control_count;
	uint16_t Motor_control_count_real;
	
	uint16_t Robot_control_cycle;
	uint16_t Robot_control_count;
	uint16_t Robot_control_count_real;
	void (*robot_move)(struct _Robot*robot,float Vx,float Vy,float Vw); 
}Robot;


extern uint8_t Operation_Mode;
extern float Mechanical_Zero[3];
extern float L_Rotor_Arm;
extern float H_center;
extern float debug_buffer;

extern Robot FCR;

extern float RotateMagnet_Angle;

extern float M_x,M_y,M_z;
extern float a_x,a_y,a_z;
extern float F_x,F_y,F_z,F_T[4],F_Tx[4],F_Tz[4];
extern float Tilt_Angle[4];
extern float Rotor_Speed[4];
extern float Thrust[2];
extern float G_Torque[3];
extern float K_FF_Tau_G[3];
extern float FF_Tau_G[3];

extern 	uint8_t d_FL,d_FR,d_RL,d_RR;
extern float sigma1;
extern float sigma2;

extern float sigma1_now;
extern float sigma2_now;

extern double l_wb;
extern double last_l_wb;
extern double dot_l_wb;

extern float dot_sigma1_now;
extern float dot_sigma2_now;
extern float sigma_mid;
extern float sigma_mid_delta;

extern float theta_p;
extern float K_theta_p;
extern float x_c,z_c,y_c;
extern uint8_t Enable;
extern uint8_t Enable_ChassisArm;
extern uint8_t Enable_ChassisArm_rear;
extern uint8_t Enable_ChassisArm_front;
extern uint8_t Enable_MagnetArm;
extern uint8_t Enable_MagnetArm_rear;
extern uint8_t Enable_MagnetArm_front;
extern uint8_t ClimbingType;
extern long unsigned long l_wb_time;
extern uint8_t Flag_InnerCorner ;

extern void Control_Map(void);
extern void Vehicle_Control(float CH1,float CH2,float CH3 ,float CH4);
extern float Cal_l_wb(float sigma1,float sigma2);
extern void Cal_G_Torque(float sigma1,float sigma2, float phi,float theta ,float psi);
extern void Reset_ZeroPoint(uint16_t sample_times);
extern void Pos_Estimator(float delta_time);

#endif

