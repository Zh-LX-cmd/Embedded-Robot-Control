//
// Created by lenovo on 2025/10/12.
//

#include "SmallGimbal_Task.h"
#include "SmallGimbal_Ctrl.hpp"




void SmallGimbal_Task(void const *argument)
{

    SmallGimbal_Ctrl_n::SmallGimbal_Init();
   
    SmallGimbal_Ctrl_n::SmallGimbal_Ctrl_c::GetInstance()->Limit_Calibration_Blocking();

    SmallGimbal_Ctrl_n::SmallGimbal_Ctrl_c::GetInstance()->Last_ms = 
            SmallGimbal_Ctrl_n::SmallGimbal_Ctrl_c::GetInstance()->GimbalTask_delay->GetTimeline_ms();
    //运行频率1000Hz
    while(1)
    {
        
        SmallGimbal_Ctrl_n::SmallGimbal_Ctrl_c::GetInstance()->TaskLoop();
        vTaskDelay(1);
    }

}