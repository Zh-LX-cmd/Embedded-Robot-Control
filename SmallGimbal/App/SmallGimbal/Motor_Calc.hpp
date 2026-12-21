//
// Created by lenovo on 2025/10/16.
//

#ifndef SENTRYCHASSISTEST_MOTOR_CALC_HPP
#define SENTRYCHASSISTEST_MOTOR_CALC_HPP


#include "lqr_alg.hpp"
#include "Alg_PID.hpp"
#include "filter.hpp"


class Motor_Calc_c
{
public:
    bool Using_Only_I = false;
    /*LQR相关变量*/
    float K0, K1;                   //LQR的两个增益
    alg_n::Lqr_c Lqr;       //LQR控制器
    float Lqr_Out = 0.0f;           //LQR输出值

    /*PID相关变量*/
    alg_n::PID_c Pid_Speed;     //速度环PID
    alg_n::PID_c Pid_Angle;     //位置环PID
    alg_n::PID_c Only_I_Pid;    // 积分项PID
    float Pid_Out = 0.0f;               //PID输出值

    //const的作用该变量只能被赋值，不能被修改，防止该变量被误修改。
    const float *Position_Error      = nullptr;     //位置误差指针,设定-实际位置
    const float *Target_Position     = nullptr;    //目标位置指针
    const float *Actuall_Position    = nullptr;   //实际位置指针
    const float *Actuall_Speed       = nullptr;      //实际速度指针
    const float *Speed_Feedward      = nullptr;     //速度前馈指针
    float Target_Speed               = 0.0f;         //目标速度 双环算出来的

    alg_n::FirstOrderFilter_c filter;
    float Out_Limit = 0.0f;

public:
    Motor_Calc_c(float K0_,float K1_,float Out_Limit_);
    Motor_Calc_c(alg_n::PidInitConfig_t speed_pid_config,
                alg_n::PidInitConfig_t angle_pid_config,
                float Out_Limit_);
    Motor_Calc_c(float K0, float K1, float _Out_Limit,
                alg_n::PidInitConfig_t Only_I_PidInit);
    void LqrSetK(float K0, float K1);
    void GetValuePoint(const float *Target_Position_, const float *Actuall_Position_,
        const float *Actuall_Speed_);
    void GetValuePoint(const float *Position_Error_, const float *Actuall_Speed_);
    void GetSpeedFeedWard(const float *speed);
    float LqrCalc();
    float PidCalc();
    float PidCalc(float Target_Position_, float Actuall_Position_, float Actuall_Speed_);
};











#endif //SENTRYCHASSISTEST_MOTOR_CALC_HPP