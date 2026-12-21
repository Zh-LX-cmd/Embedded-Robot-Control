//
// Created by lenovo on 2025/10/6.
//

#ifndef SENTRYCHASSISTEST_BIGYAW_CTRL_HPP
#define SENTRYCHASSISTEST_BIGYAW_CTRL_HPP

#include "dm_driver.hpp"
// 安全任务
#include "safe_task.hpp"
#include "dr16.hpp"
#include "Motor_Calc.hpp"
#include "bsp_dwt.hpp"
#include "user_maths.hpp"
#include "DM_Ctrl.hpp"

namespace BigYaw_Ctrl_n
{

    class BigYaw_Ctrl_c
    {
        public:
            bool Jian_Lu = false;                 //检录时用，遥控器模式
            bool Working = false;                 //大yaw工作状态

            float Target_Angle = 0.0f;
            float Actual_Angle = 0.0f;
            float DT7_ChangeYaw_Angle = 0.0f;

            DM_Motor_c *DM_Yaw;                   //达妙电机实例
            Motor_Calc_c Yaw_Calc;               //大yaw电机控制计算实例
            Dr16_n::dr16_c *Dr16;                          //RC指针
            BSP_n::DWT_c *Gimbal_Dwt;    //大yaw专用DWT计时器
            user_maths_c User_Maths;             //自定义数学库实例

            float Position_Error ;                //位置误差指针  目标-实际


            void Init();
            void SetWorking(bool State);

            void ChangeAngle(float Change_Yaw);
            void SetGimbalAngle(float Target_Angle);
            void TaskLoop(void);
            void MotorCalc(void);
            void MotorCtrl(void);


            static BigYaw_Ctrl_c* GetInstance();     //单例模式，返回类的唯一实例

        /*--- 角度调节灵敏度，对应的物理意义为通道值拉满1s转多少°---*/
            float Dr16_Yangle_gain = -60.0f;

        private:
            BigYaw_Ctrl_c();                 //私有化构造函数
            ~BigYaw_Ctrl_c();
            // 禁用拷贝构造和赋值运算符
            BigYaw_Ctrl_c(const BigYaw_Ctrl_c&) = delete;
            BigYaw_Ctrl_c& operator=(const BigYaw_Ctrl_c&) = delete;

    };


    void BigYaw_Init(void);

}





#endif //SENTRYCHASSISTEST_BIGYAW_CTRL_HPP