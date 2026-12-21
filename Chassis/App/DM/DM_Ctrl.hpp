//
// Created by lenovo on 2025/10/6.
//

#ifndef SENTRYCHASSISTEST_DM_CTRL_HPP
#define SENTRYCHASSISTEST_DM_CTRL_HPP

#include "dm_driver.hpp"




    //姬吧的哒喵 姬吧的ZN
    class DM_Motor_c
    {
        public:
            bool Inited = false;
            bool Debug_4310 = false;// 达妙重设零点
            uint32_t InitTime = 0;

            Motor_n::DmMotor_n::DmDriver_c::DM_ModePrame_s *Prame;   //达妙电机参数指针
            Motor_n::MotorBaseDef_n::Motor_Base_Config_t *MotorConfig; //达妙电机配置指针

            Motor_n::DmMotor_n::DmDriver_c * motor;     //达妙电机驱动实例指针
            Motor_n::MotorBaseDef_n::MotorBase_c *base_motor; //达妙电机基类指针
            float Output = 0.0f;        //电机输出值
            float Zero_Angle = 0.0f;    //0度

            // 大yaw是否有电
            // bool PowerOn = false;
            void Init(void);
            void SendCtrl(void);

            inline void AngleUpdate(float current_value);   //更新角度
            inline float GetNormalizedRadiance() const;   // const 表示函数不会修改类的任何成员变量。
            inline float GetNormalizedAngle() const;      // 获取归一化后的角度值，范围在+-180度之间
            inline void InitAngleRangeAndValue(float range_max, float current_value);


            static DM_Motor_c* GetInstance();     //单例模式，返回类的唯一实例



        private:
            DM_Motor_c();                 //私有化构造函数
            ~DM_Motor_c();
            // 禁用拷贝构造和赋值运算符
            DM_Motor_c(const DM_Motor_c&) = delete;
            DM_Motor_c& operator=(const DM_Motor_c&) = delete;

        private:
            float Range_Max = 0.0f;                //最大转动范围
            float Double_Range_Max = 0.0f;         //最大转动范围的两倍
            float Last_Value = 0.0f;               //上次的角度
            float TargetRelativeAngle = 0.0f;      //目标相对角度（还需要转多少度）
    };




#endif //SENTRYCHASSISTEST_BIGYAW_CTRL_HPP