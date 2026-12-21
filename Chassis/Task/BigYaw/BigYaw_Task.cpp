//
// Created by lenovo on 2025/10/12.
//

#include "BigYaw_Task.h"
#include "BigYAW_Ctrl.hpp"




void BigYaw_Task(void const *argument)
{
    //运行频率1000Hz
    while(1)
    {
        BigYaw_Ctrl_n::BigYaw_Ctrl_c::GetInstance()->TaskLoop();  // 大yaw任务循环

        vTaskDelay(1);
    }

}