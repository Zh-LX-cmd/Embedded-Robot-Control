//
// Created by lenovo on 2025/10/12.
//

#include "BigYaw_Task.h"
#include "BigYAW_Ctrl.hpp"
#include "imu_task.h"




void BigYaw_Task(void const *argument)
{

    while(getImuPtr()->init_flag == 0 )
    {
        osDelay(10);
    }
    BigYaw_Ctrl_n::BigYaw_Ctrl_c::GetInstance()->imu = getImuPtr();
    BigYaw_Ctrl_n::BigYaw_Ctrl_c::GetInstance()->Imu_Data = BigYaw_Ctrl_n::BigYaw_Ctrl_c::GetInstance()->imu->Get_INS_Data_Point();

    BigYaw_Ctrl_n::BigYaw_Ctrl_c::GetInstance()->DM_Yaw.Init();
    BigYaw_Ctrl_n::BigYaw_Ctrl_c::GetInstance()->Actual_Angle = &BigYaw_Ctrl_n::BigYaw_Ctrl_c::GetInstance()->Imu_Data->Yaw;
    BigYaw_Ctrl_n::BigYaw_Ctrl_c::GetInstance()->Target_Angle = *BigYaw_Ctrl_n::BigYaw_Ctrl_c::GetInstance()->Actual_Angle;


    //运行频率1000Hz
    while(1)
    {
        BigYaw_Ctrl_n::BigYaw_Ctrl_c::GetInstance()->TaskLoop();  // 大yaw任务循环

        vTaskDelay(1);
    }

}