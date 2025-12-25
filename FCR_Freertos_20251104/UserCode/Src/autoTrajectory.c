#include "autoTrajectory.h"

bool resetTrajectory = false;


void groundCrawling(void)
{
    static bool isTrajectoryRunning = true;  // 轨迹运行标志
    static uint32_t trajectoryStartTime = 0; // 轨迹启动时刻（ms）
    static float period = 0.0f;              // 正弦周期时长（s）
    
    // 正弦曲线参数
    float amplitude = 0.5f; 
    float frequency = 0.1f;   
    float linear_speed = 0.2f; 
    
    if (fabs(SBUS_SP5-(float)SBUS_Channel[7])<SBUS_Error)   // 重置开关
    {
        resetTrajectory = true;
    }

    if (resetTrajectory)     // 重置轨迹：恢复初始状态
    {
        isTrajectoryRunning = true;
        trajectoryStartTime = 0;
        resetTrajectory = false; 
    }
    
    if (isTrajectoryRunning && trajectoryStartTime == 0) 
    {
        trajectoryStartTime = board.run_time;
        period = 1.0f / frequency; 
    }
    
    float currentTime = (board.run_time - trajectoryStartTime) / 1000.0f;
    
    if (currentTime > period) 
    {
        isTrajectoryRunning = false;
        FCR.Vy = 0.0f;  
        FCR.Vw = 0.0f;   
        return; 
    }
    
    if (isTrajectoryRunning) 
    {
        float time = 2 * Pi * frequency * currentTime; 
        FCR.Vy = linear_speed;
        FCR.Vw = amplitude * sin(time); 
    }
}


void takeoffGenerate(void)
{
    
}



