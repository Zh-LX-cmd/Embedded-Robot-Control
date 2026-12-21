//
// Created by lenovo on 2025/9/28.
//

#include "Task_Init.h"
#include "SmallGimbal_Ctrl.hpp"



void Task_Init(void)
{
    // 在调度器启动前预初始化 DWT，避免多个同优先级任务首次并发访问单例
    // 时触发局部静态对象构造竞态，表现为 IMU 初始化中的 Delay_s/Timeline 异常。
    (void)BSP_n::DWT_c::Get_DwtInstance();
}