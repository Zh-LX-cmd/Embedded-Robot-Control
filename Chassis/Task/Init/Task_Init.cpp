//
// Created by lenovo on 2025/9/28.
//

#include "Task_Init.h"
#include "Chassis_Ctrl.hpp"
#include "BigYaw_Ctrl.hpp"
#include "new_Cap.hpp"



void Task_Init(void)
{
    // 初始化开始，关中断
    __disable_irq();
    // Cap_Ctrl_n::Cap_Ctrl_c::getInstance()->init();          //初始化超级电容
    Chassis_Ctrl_n::ChassisInit();


    // BigYaw_Ctrl_n::BigYaw_Init();        //初始化大YAW



    // 初始化完成,开启中断
    __enable_irq();

}