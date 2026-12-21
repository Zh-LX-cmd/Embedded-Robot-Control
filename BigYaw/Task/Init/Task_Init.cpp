//
// Created by lenovo on 2025/9/28.
//

#include "Task_Init.h"
#include "BigYaw_Ctrl.hpp"



void Task_Init(void)
{
    // 初始化开始，关中断
    __disable_irq();


    BigYaw_Ctrl_n::BigYaw_Init();


    // 初始化完成,开启中断
    __enable_irq();

}