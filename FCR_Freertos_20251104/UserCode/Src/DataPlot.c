#include "DataPlot.h"


void DataPlot3()
{
// IMU数据
//  printf("<IMU-roll-pitch-yaw-height>:%6f ,%6f , %6f ,%6f\n",IMU.Total_Pitch,-IMU.Total_Roll,IMU.Total_Yaw,IMU.Height);
//  printf("<IMU-wx-wy-wz>:%6f ,%6f , %6f\n",IMU.wy,-IMU.wx,IMU.wz);
    
//MTF01数据
//    printf("<MTF01-H-fx-fy-fq-fs>:%d, %d, %d, %d, %d:\n",MTF01.distance,MTF01.flow_x,MTF01.flow_y,MTF01.flow_quality,MTF01.flow_status);
//    printf("<MTF01-vx-vy>:%6f, %6f\n",MTF01.velocity_x,MTF01.velocity_y);

//总线舵机数据
//    printf("<ArmServo-pos>:%6d, %6d, %6d, %6d, \n",
//    ArmServo[0].Real_Position,ArmServo[1].Real_Position,ArmServo[2].Real_Position,ArmServo[3].Real_Position);
//    printf("<WheelLeg-sigma1-sigma2-sigma1now-sigma2now-sigmamid-sigmadelta>:%3f, %3f, %3f, %3f, %3f, %3f\n",
//    sigma1,sigma2,sigma1_now,sigma2_now,sigma_mid,sigma_mid_delta);
    
//遥控通道映射
//    SBUS_printf();
    
//机体数据
//    printf("<FCR-Vx-Vw>:%6f, %6f\n",FCR.Vy,FCR.Vw);
    
//轮子电机
    printf("<DJI>:%d, %d, %d\r\n",Motor[0].Target_Velocity,Motor[0].Real_Velocity,Motor[0].Real_Current);

//飞行PID
//      printf("<WyTarget-M-O>:%3f, %3f, %3f\r\n",Robot_Wy_PID.Target,Robot_Wy_PID.Measure,Robot_Wy_PID.Output);
//      printf("<WxTarget-M-O>:%3f, %3f, %3f\r\n",Robot_Wx_PID.Target,Robot_Wx_PID.Measure,Robot_Wx_PID.Output);
//      printf("<WzTarget-M-O>:%3f, %3f, %3f\r\n",Robot_Wz_PID.Target,Robot_Wz_PID.Measure,Robot_Wz_PID.Output);
//      
//      printf("<RollTarget-M-O>:%3f, %3f, %3f\r\n",Robot_Roll_PID.Target,Robot_Roll_PID.Measure,Robot_Roll_PID.Output);
//      printf("<PitchTarget-M-O>:%3f, %3f, %3f\r\n",Robot_Pitch_PID.Target,-IMU.Total_Roll,Robot_Pitch_PID.Output);
//      printf("<YawTarget-M-O>:%3f, %3f, %3f\r\n",Robot_Yaw_PID.Target,Robot_Yaw_PID.Measure,Robot_Yaw_PID.Output);
//      
//      printf("<VxTarget-M-O>:%3f, %3f, %3f\r\n",Flight_Vx_PID.Target,Flight_Vx_PID.Measure,Flight_Vx_PID.Output);
//      printf("<VyTarget-M-O>:%3f, %3f, %3f\r\n",Flight_Vy_PID.Target,Flight_Vy_PID.Measure,Flight_Vy_PID.Output);
}


//数据打印
void DataPlot()
{
//	printf("{Voltage}");
//  printf("%6f",board.battery_voltage);
//	printf("\n");
//	printf("<%lld sec> Status:",board.run_time);
//	printf("Mode=");
//  printf("%1d",Operation_Mode);
//	printf("ClimbingType=");
//	printf("%1d ",Climbing_Mode);
//	printf("InnerCornerState=");
//	printf("%1d ",Flag_InnerCorner);
//	printf("Enable_ChassisArm_front=");
//	printf("%1d ",Enable_ChassisArm_front);
//	printf("Enable_ChassisArm_rear=");
//	printf("%1d ",Enable_ChassisArm_rear);
//	printf("Enable_MagnetArm_front=");
//	printf("%1d ",Enable_MagnetArm_front);
//	printf("Enable_MagnetArm_rear=");
//	printf("%1d",Enable_MagnetArm_rear);
//	printf("\n");

//	printf("<%lld sec> Gyro:",board.run_time);
//    printf("Pitch=");
//    printf("%6f ",IMU.Total_Roll);
//	printf("Roll=");
//	printf("%6f ",IMU.Total_Pitch);
//	printf("Yaw=");
//	printf("%6f ",IMU.Total_Yaw);
//	printf("Pressure=");
//	printf("%6f ",IMU.Pressure);
//	printf("Height=");
//	printf("%6f",IMU.Height);
//	printf("\n");

//	printf("<%lld sec> IMU_a:",board.run_time);
//    printf("ax=");
//    printf("%6f ",IMU.ax);
//	printf("ay=");
//	printf("%6f ",IMU.ay);
//	printf("az=");
//	printf("%6f ",IMU.az);
//	printf("\n");

//	printf("<%lld sec> IMU_w:",board.run_time);
//    printf("wx=");
//    printf("%6f ",IMU.wx);
//	printf("wy=");
//	printf("%6f ",IMU.wy);
//	printf("wz=");
//	printf("%6f ",IMU.wz);
//	printf("\n");

//	printf("{MTF01}");
//	printf("%d,",MTF01.sysTime);
//	printf("%d,",MTF01.distance);
//	printf("%d,",MTF01.flow_x);
//	printf("%d,",MTF01.flow_y);
//	printf("%f,",MTF01.velocity_x);
//	printf("%f,",MTF01.velocity_y);
//	printf("%d,",MTF01.flow_quality);
//	printf("%d,",MTF01.flow_status);
//	printf("%d,",MTF01.SignalStrength);
//	printf("%d,",MTF01.precision);
//	printf("%d",MTF01.Tof_Status);
//	printf("\n");
		
//	printf("<%lld sec> Roll_PID:",board.run_time/1000);
//	printf("Measure = %6f ",Robot_Roll_PID.Measure);
//	printf("Target = %6f ",Robot_Roll_PID.Target);
//	printf("Output = %6f ",Robot_Roll_PID.Output);
//	printf("Diff = %6f",Robot_Roll_PID.Differential);
//	printf("\n");

//	printf("<%lld sec> Pitch_PID:",board.run_time/1000);
//	printf("Measure = %6f ",Robot_Pitch_PID.Measure);
//	printf("Target = %6f ",Robot_Pitch_PID.Target);
//	printf("Output = %6f ",Robot_Pitch_PID.Output);
//	printf("Diff = %6f",Robot_Pitch_PID.Differential);
//	printf("\n");
//	
//	printf("<%lld sec> Yaw_PID:",board.run_time/1000);
//	printf("Measure = %6f ",Robot_Yaw_PID.Measure);
//	printf("Target = %6f ",Robot_Yaw_PID.Target);
//	printf("Output = %6f ",Robot_Yaw_PID.Output);
//	printf("Diff = %6f",Robot_Yaw_PID.Differential);
//	printf("\n");
//		
//	printf("<%lld sec> Wx_PID:",board.run_time/1000);
//	printf("Measure = %6f ",Robot_Wx_PID.Measure);
//	printf("Target = %6f ",Robot_Wx_PID.Target);
//	printf("Output = %6f ",Robot_Wx_PID.Output);
//	printf("Diff = %6f",Robot_Wx_PID.Differential);
//	printf("\n");
//	
//	printf("<%lld sec> Wy_PID:",board.run_time/1000);
//	printf("Measure = %6f ",Robot_Wy_PID.Measure);
//	printf("Target = %6f ",Robot_Wy_PID.Target);
//	printf("Output = %6f ",Robot_Wy_PID.Output);
//	printf("Diff = %6f",Robot_Wy_PID.Differential);
//	printf("\n");
//				
//	printf("<%lld sec> Wz_PID:",board.run_time/1000);
//	printf("Measure = %6f ",Robot_Wz_PID.Measure);
//	printf("Target = %6f ",Robot_Wz_PID.Target);
//	printf("Output = %6f ",Robot_Wz_PID.Output);
//	printf("Diff = %6f",Robot_Wz_PID.Differential);
//	printf("\n");
//			
//	printf("<%lld sec> Flight_Vx_PID:",board.run_time/1000);
//	printf("Measure = %6f ",Flight_Vx_PID.Measure);
//	printf("Target = %6f ",Flight_Vx_PID.Target);
//	printf("Output = %6f ",Flight_Vx_PID.Output);
//	printf("Diff = %6f",Flight_Vx_PID.Differential);
//	printf("\n");
//	
//	printf("<%lld sec> Flight_Vy_PID:",board.run_time/1000);
//	printf("Measure = %6f ",Flight_Vy_PID.Measure);
//	printf("Target = %6f ",Flight_Vy_PID.Target);
//	printf("Output = %6f ",Flight_Vy_PID.Output);
//	printf("Diff = %6f",Flight_Vy_PID.Differential);
//	printf("\n");	
		
	// printf("%6f,",Mechanical_Zero[2]);
	// printf("{Yaw_PID}");
	// printf("%6f,",IMU.Total_Yaw);
	// printf("%6f,",Robot_Yaw_PID.Target);
	// printf("%6f,",Robot_Yaw_PID.Output);
	// printf("%6f",Robot_Yaw_PID.Differential);
	// printf("\n");

	// printf("{FlightForce}");
	// printf("%f  ,",M_y);
	// printf("%f  ,",M_x);
	// printf("%f  ,",M_z);
	// printf("%f  ",F_z);
	// printf("\n");

	// printf("{Thrust}");
	// printf("%f,",Thrust[0]);
	// printf("%f",Thrust[1]);
	
	// printf("%f,",Rotor_Speed[0]);
	// printf("%f",Rotor_Speed[1]);
	// printf("\n");
			
	// printf("{Tilt_Angle}");
	// printf("%f,",Tilt_Angle[0]);
	// printf("%f",Tilt_Angle[1]);
	// printf("\n");

	// 	printf("{Flight_Vx_PID}");
	// 	printf("%6f,",Flight_Vx_PID.Measure);
	// 	printf("%6f",Flight_Vx_PID.Target);
	// 	printf("\n");
		
	// 	printf("{Flight_Vy_PID}");
	// 	printf("%6f,",Flight_Vy_PID.Measure);
	// 	printf("%6f",Flight_Vy_PID.Target);
	// 	printf("\n");

	// 	printf("{Flight_Vz_PID}");
	// 	printf("%6f,",Flight_Vz_PID.Measure);
	// 	printf("%6f",Flight_Vz_PID.Target);
	// 	printf("\n");
		
	// 	printf("{wx_PID}");
	// 	printf("%6f,",IMU.wx);
	// 	printf("%6f,",IMU.wx_filted);
	// 	printf("%6f",Robot_Wx_PID.Target);
	// 	printf("\n");
		
	// 	printf("{wy_PID}");
	// 	printf("%6f,",IMU.wy);
	// 	printf("%6f,",IMU.wy_filted);
	// 	printf("%6f",Robot_Wy_PID.Target);
	// 	printf("\n");
				
	// 	printf("{wz_PID}");
	// 	printf("%6f,",IMU.wz);
	// 	printf("%6f,",IMU.wz_filted);
	// 	printf("%6f",Robot_Wz_PID.Target);
	// 	printf("\n");

	// printf("{ArmServo}");
	// printf("%6f,",sigma1);
	// printf("%6f,",sigma2);
	// printf("%6d,",ArmServo[1].Real_Position);
	// printf("%6d,",ArmServo[0].Real_Position);
	// printf("%6d,",ArmServo[3].Real_Position);
	// printf("%6d,",ArmServo[2].Real_Position);
	// printf("%6d,",ArmServo[1].Real_Velocity);
	// printf("%6d,",ArmServo[0].Real_Velocity);
	// printf("%6d,",ArmServo[3].Real_Velocity);
	// printf("%6d",ArmServo[2].Real_Velocity);
	// printf("\n");

   	// printf("{MotorPID}");
	// printf("%d,",Motor[0].Target_Velocity);
	// printf("%d,",Motor[1].Target_Velocity);
	// printf("%d,",Motor[2].Target_Velocity);
	// printf("%d",Motor[3].Target_Velocity);
	
	// printf("%6d,",Motor[0].Real_Velocity);
	// printf("%6d,",Motor[1].Real_Velocity);
	// printf("%6d,",Motor[2].Real_Velocity);
	// printf("%6d",Motor[3].Real_Velocity);
	// printf("\n");
	
	// printf("{CoG}");
	// printf("%f,",x_c);
	// printf("%f,",y_c);
	// printf("%f",z_c);
	// printf("\n");
	
	// printf("{G_Troque}");
	// printf("%6f,",G_Torque[0]);
	// printf("%6f,",G_Torque[1]);
	// printf("%6f",G_Torque[2]);
	// printf("\n");
	
	// osDelay(1);
 	// printf("%6f,",l_wb);
	// printf("%6f,",dot_l_wb);
	// printf("%lld,",l_wb_time);
}




//数据打印2
void DataPlot2()
{	
    // printf("%6lld,",board.run_time);
	// printf("%f,",FCR.Pos_x);
	// printf("%f,",FCR.Pos_y);
	// printf("%f,",FCR.Pos_z);
	// printf("%d,",MTF01.sysTime);
    
//	printf("%d, %f, %f\n",MTF01.distance,MTF01.velocity_x,MTF01.velocity_y);
	// printf("%f,",IMU.Pressure);
	// printf("%f,",IMU.Height);
	// printf("%d,",MTF01.SignalStrength);
	// printf("%d,",MTF01.precision);
		
	// printf("%d,",MTF01.Tof_Status);
	// printf("%d,",MTF01.flow_x);
	// printf("%d,",MTF01.flow_y);
	// printf("%d,",MTF01.flow_quality);
	// printf("%d,",MTF01.flow_status);
	
//	printf("%f,",MTF01.velocity_x);
//	printf("%f,",MTF01.velocity_y);
	// printf("%1d,",Enable_ChassisArm_front);
	// printf("%1d,",Enable_ChassisArm_rear);
	// printf("%1d,",Enable_MagnetArm_front);
	// printf("%1d,",Enable_MagnetArm_rear);
	
	// printf("%6d,",sigma1);
	// printf("%6d,",sigma2);
	// printf("%6f,",-theta_p);
	// printf("%6f,",IMU.Total_Roll);
	// printf("%6f,",Robot_Roll_PID.Target);
	//printf("%6f,",Robot_Roll_PID.Output);
	//printf("%6f,",Robot_Roll_PID.Differential);
		
//	printf("%6f,",IMU.Total_Pitch);
//	printf("%6f,",Robot_Pitch_PID.Target);
	// printf("%6f,",Robot_Pitch_PID.Output);
	// printf("%6f,",Robot_Pitch_PID.Differential);

	//printf("%6f,",Mechanical_Zero[2]);
//	printf("%6f,",IMU.Total_Yaw);
//	printf("%6f,",Robot_Yaw_PID.Target);

	// printf("%6f,",Robot_Yaw_PID.Output);
	// printf("%6f,",Robot_Yaw_PID.Differential);

	// printf("%f,",x_c);
	// printf("%f,",y_c);
	// printf("%f,",z_c);

	// printf("%6f,",G_Torque[0]);
	// printf("%6f,",G_Torque[1]);
	// printf("%6f,",G_Torque[2]);
	// printf("%f,",IMU.wx);
	// printf("%f,",IMU.wy);
	// printf("%f,",IMU.wz);

	// printf("%f,",IMU.ax);
	// printf("%f,",IMU.ay);
	// printf("%f,",IMU.az); 
	
	// printf("%f  ,",M_y);
	// printf("%f  ,",M_x);
	// printf("%f  ,",M_z);
	// printf("%f  ,",F_z);

	// printf("%f,",Tilt_Angle[0]);
	// printf("%f,",Tilt_Angle[1]);
	// printf("%f,",Thrust[0]);
	// printf("%f,",Thrust[1]);

	// printf("%f,",Rotor_Speed[0]);
	// printf("%f,",Rotor_Speed[1]);
	
//	printf("%6f,",IMU.wx);
//	printf("%6f,",IMU.wx_filted);
//	printf("%6f,",Robot_Wx_PID.Target);

//	printf("%6f,",IMU.wy);
//	printf("%6f,",IMU.wy_filted);
//	printf("%6f,",Robot_Wy_PID.Target);

//	printf("%6f,",IMU.wz);
//	printf("%6f,",IMU.wz_filted);
//	printf("%6f,",Robot_Wz_PID.Target);
	
	// printf("%1d,",d_FL);
	// printf("%1d,",d_FR);
	// printf("%1d,",d_RL);
	// printf("%1d,",d_RR);
	
	// printf("%6d,",ArmServo[1].Real_Position);
	// printf("%6d,",ArmServo[0].Real_Position);
	// printf("%6d,",ArmServo[3].Real_Position);
	// printf("%6d,",ArmServo[2].Real_Position);

	// printf("%6d,",ArmServo[1].Real_Velocity);
	// printf("%6d,",ArmServo[0].Real_Velocity);
	// printf("%6d,",ArmServo[3].Real_Velocity);
	// printf("%6d,",ArmServo[2].Real_Velocity);
	// printf("%f,",Robot_Wz_PID.Output);

	// printf("%d,",Motor[0].Target_Velocity);
	// printf("%d,",Motor[1].Target_Velocity);
	// printf("%d,",Motor[2].Target_Velocity);
	// printf("%d,",Motor[3].Target_Velocity);
	
	// printf("%d,",ArmServo[1].Target_Position);
	// printf("%d,",ArmServo[0].Target_Position);
	// printf("%d,",ArmServo[2].Target_Position);
	// printf("%d,",ArmServo[3].Target_Position);

	// printf("%6d,",Motor[0].Real_Velocity);
	// printf("%6d,",Motor[1].Real_Velocity);
	// printf("%6d,",Motor[2].Real_Velocity);
	// printf("%6d,",Motor[3].Real_Velocity);

	// printf("%6f,",l_wb);
	// printf("%6f,",dot_l_wb);
	// printf("%lld,",l_wb_time);
	// printf("%1d,",Flag_InnerCorner);
	
	// printf("%d,",Motor[0].Target_Position);
	// printf("%d,",Motor[0].Total_Angle);
	// printf("%d,",Motor[1].Total_Angle);
	// printf("%d,",Motor[2].Total_Angle);
	// printf("%d,",Motor[3].Total_Angle);
		
	// printf("%f,",q_stretch);
	// printf("%f,",q[0]);
	// printf("%f,",q[1]);
	
	// printf("%f,",q_bend);
	// printf("%f,",q[2]);
	// printf("%f,",q[3]);
	
	// printf("%f,",IMU.wz);
	// printf("%f,",(180/Pi)*dot_theta_e2);
	// printf("%f,",(180/Pi)*dot_theta_e);
	
	// printf("%d  ,",Robot3.Robot_control_count_real);
	// printf("%f  ,",RotorSpinServo[0].angle);
	// printf("%f  ,",RotorSpinServo[1].angle);
	// printf("%d  ,",Rotor_ESC[0].Throttle);
	// printf("%d  ,",Rotor_ESC[1].Throttle);
	
	// printf("%f,",Robot_Pitch_PID.Target);
	// printf("%f",Robot_Pitch_PID.Output);

	// SBUS_printf();

//	printf("\r\n");
	// SBUS_printf();
			
//	osDelay(10);
}



//打印文本
void DataPlot_Text()
{
	// printf("{Voltage}");
 	// printf("%6f",board.battery_voltage);
	// printf("\n");
	
//	printf("{Status}");                                      
//  printf("%1d",Operation_Mode);
//	printf("%1d",Climbing_Mode);
//	printf("%1d,",Flag_InnerCorner);
//	printf("%1d,",Enable_ChassisArm_front);
//	printf("%1d,",Enable_ChassisArm_rear);
//	printf("%1d,",Enable_MagnetArm_front);
//	printf("%1d",Enable_MagnetArm_rear);
//	printf("\n");
//	
//	printf("{gyro}");
//  printf("%6f,",IMU.Total_Roll);
//	printf("%6f,",IMU.Total_Pitch);
//	printf("%6f,",IMU.Total_Yaw);
//	printf("%6f,",IMU.Pressure);
//	printf("%6f",IMU.Height);
//	printf("\n");
//	
//	printf("{a}");
//  printf("%6f,",IMU.ax);
//	printf("%6f,",IMU.ay);
//	printf("%6f",IMU.az);
//	printf("\n");
//	
//	printf("{w}");
//  	printf("%6f,",IMU.wx);
//	printf("%6f,",IMU.wy);
//	printf("%6f",IMU.wz);
//	printf("\n");
//	
//	printf("{MTF01}");
//	printf("%d,",MTF01.sysTime);
//	printf("%d,",MTF01.distance);
//	printf("%d,",MTF01.flow_x);
//	printf("%d,",MTF01.flow_y);
//	printf("%f,",MTF01.velocity_x);
//	printf("%f,",MTF01.velocity_y);
//	printf("%d,",MTF01.flow_quality);
//	printf("%d,",MTF01.flow_status);
//	printf("%d,",MTF01.SignalStrength);
//	printf("%d,",MTF01.precision);
//	printf("%d",MTF01.Tof_Status);
//	printf("\n");

//	printf("{Roll_PID}");
//	printf("%6f,",IMU.Total_Roll);
//	printf("%6f,",Robot_Roll_PID.Target);
//	printf("%6f,",Robot_Roll_PID.Output);
//	printf("%6f",Robot_Roll_PID.Differential);
//	printf("\n");

//	printf("{Pitch_PID}");
//	printf("%6f,",IMU.Total_Pitch);
//	printf("%6f,",Robot_Pitch_PID.Target);
//	printf("%6f,",Robot_Pitch_PID.Output);
//	printf("%6f",Robot_Pitch_PID.Differential);
//	printf("\n");

	//printf("%6f,",Mechanical_Zero[2]);

//	printf("{Yaw_PID}");
//	printf("%6f,",IMU.Total_Yaw);
//	printf("%6f,",Robot_Yaw_PID.Target);
//	printf("%6f,",Robot_Yaw_PID.Output);
//	printf("%6f",Robot_Yaw_PID.Differential);
//	printf("\n");
//	
//	printf("{FlightForce}");
//	printf("%f  ,",M_y);
//	printf("%f  ,",M_x);
//	printf("%f  ,",M_z);
//	printf("%f  ",F_z);
//	printf("\n");

//	printf("{Trust}");
//	printf("%f,",Thrust[0]);
//	printf("%f",Thrust[1]);

//	printf("%f,",Rotor_Speed[0]);
//	printf("%f",Rotor_Speed[1]);
//	printf("\n");
//			
//	printf("{Tilt_Angle}");
//	printf("%f,",Tilt_Angle[0]);
//	printf("%f",Tilt_Angle[1]);
//	printf("\n");

//	printf("{Flight_Vx_PID}");
//	printf("%6f,",Flight_Vx_PID.Measure);
//	printf("%6f",Flight_Vx_PID.Target);
//	printf("\n");
//	
//	printf("{Flight_Vy_PID}");
//	printf("%6f,",Flight_Vy_PID.Measure);
//	printf("%6f",Flight_Vy_PID.Target);
//	printf("\n");

//	printf("{Flight_Vz_PID}");
//	printf("%6f,",Flight_Vz_PID.Measure);
//	printf("%6f",Flight_Vz_PID.Target);
//	printf("\n");
//	
//	printf("{wx_PID}");
//	printf("%6f,",IMU.wx);
//	printf("%6f,",IMU.wx_filted);
//	printf("%6f",Robot_Wx_PID.Target);
//	printf("\n");
//	
//	printf("{wy_PID}");
//	printf("%6f,",IMU.wy);
//	printf("%6f,",IMU.wy_filted);
//	printf("%6f",Robot_Wy_PID.Target);
//	printf("\n");
//			
//	printf("{wz_PID}");
//	printf("%6f,",IMU.wz);
//	printf("%6f,",IMU.wz_filted);
//	printf("%6f",Robot_Wz_PID.Target);
//	printf("\n");

//	printf("{ArmServo}");
//	printf("%6f,",sigma1);
//	printf("%6f,",sigma2);
//	printf("%6d,",ArmServo[1].Real_Position);
//	printf("%6d,",ArmServo[0].Real_Position);
//	printf("%6d,",ArmServo[3].Real_Position);
//	printf("%6d,",ArmServo[2].Real_Position);
//	printf("%6d,",ArmServo[1].Real_Velocity);
//	printf("%6d,",ArmServo[0].Real_Velocity);
//	printf("%6d,",ArmServo[3].Real_Velocity);
//	printf("%6d",ArmServo[2].Real_Velocity);
//	printf("\n");
    
//    printf("MotorPID:%d,%6d\n",Motor[0].Target_Velocity,Motor[0].Real_Velocity);
//  printf("{MotorPID}");
//	printf("%d,",Motor[0].Target_Velocity);
//	printf("%d,",Motor[1].Target_Velocity);
//	printf("%d,",Motor[2].Target_Velocity);
//	printf("%d",Motor[3].Target_Velocity);
//	
//	printf("%6d,",Motor[0].Real_Velocity);
//	printf("%6d,",Motor[1].Real_Velocity);
//	printf("%6d,",Motor[2].Real_Velocity);
//	printf("%6d",Motor[3].Real_Velocity);
//	printf("\n");
//		
//	printf("{CoG}");
//	printf("%f,",x_c);
//	printf("%f,",y_c);
//	printf("%f",z_c);
//	printf("\n");
//	
//	printf("{G_Troque}");
//	printf("%6f,",G_Torque[0]);
//	printf("%6f,",G_Torque[1]);
//	printf("%6f",G_Torque[2]);
//	printf("\n");
		
//	osDelay(1);
 	// printf("%6f,",l_wb);
	// printf("%6f,",dot_l_wb);
	// printf("%lld,",l_wb_time);
}

