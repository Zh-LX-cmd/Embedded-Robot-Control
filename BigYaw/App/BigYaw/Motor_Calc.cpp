//
// Created by lenovo on 2025/10/16.
//

#include "Motor_Calc.hpp"


/**
 * @brief Motor_Calc_c 构造函数 三个输入参数，使用LQR控制器
 * @param K0_
 * @param K1_
 * @param Out_Limit_
 */
Motor_Calc_c::Motor_Calc_c(float K0_,float K1_,float Out_Limit_):
K0(K0_),K1(K1_),Out_Limit(abs(Out_Limit_)),
Lqr(2,1,new float[2]{0.5f,1.0f}),
Only_I_Pid(),
Pid_Speed(),
Pid_Angle(),
filter(1)
{

}


/**
 * @brief Motor_Calc_c 构造函数  两个PID控制器,一个输出限幅，使用PID控制器
 * @param speed_pid_config 速度环PID参数
 * @param angle_pid_config 位置环PID参数
 * @param Out_Limit_ 输出限幅
 */

Motor_Calc_c::Motor_Calc_c(alg_n::PidInitConfig_t speed_pid_config,alg_n::PidInitConfig_t angle_pid_config,float Out_Limit_):
Pid_Speed(speed_pid_config),
Pid_Angle(angle_pid_config),
Out_Limit(abs(Out_Limit_)),
filter(1),
K0(0.0f),K1(0.0f),
Lqr(2,1,new float[2]{0.0f,0.0f}),
Only_I_Pid()
{

}


/**
 * @brief Motor_Calc_c 构造函数 仅使用I环PID控制器
 * @param K0 LQR的K0值
 * @param K1 LQR的K1值
 * @param _Out_Limit 输出限幅
 * @param Only_I_PidInit 仅I环PID参数
 */
Motor_Calc_c::Motor_Calc_c(float K0, float K1, float _Out_Limit, alg_n::PidInitConfig_t Only_I_PidInit)
:
filter(1),
K0(K0),
K1(K1),
Lqr(2, 1, new float[2]{K0, K1}),
Only_I_Pid(Only_I_PidInit),
Pid_Speed(),
Pid_Angle(),
Out_Limit(abs(_Out_Limit))
{
    Using_Only_I = true;
}




//设置LQR的K值
void Motor_Calc_c::LqrSetK(float K0, float K1)
{
    this->K0 = K0;
    this->K1 = K1;
    Lqr.lqr_data_.k[0] = K0;
    Lqr.lqr_data_.k[1] = K1;
}

/**
 * @brief 传入计算器相关数据指针,直接传入目标和实际位置速度指针
 * @param Target_Position_ 设定位置
 * @param Actuall_Position_ 实际位置
 * @param Actuall_Speed_  实际速度
 * @note  LQR计算器自动计算差值
 */
void Motor_Calc_c::GetValuePoint(const float *Target_Position_, const float *Actuall_Position_, const float *Actuall_Speed_)
{
    this->Target_Position = Target_Position_;
    this->Actuall_Position = Actuall_Position_;
    this->Actuall_Speed = Actuall_Speed_;
}

/**
 * @brief 传入计算器相关数据指针
 * @param Position_Error_ 设定位置差值
 * @param Actuall_Speed_  实际速度
 * @note  LQR将读取差值计算
 */
void Motor_Calc_c::GetValuePoint(const float *Position_Error_, const float *Actuall_Speed_)
{
    this->Position_Error = Position_Error_;
    this->Actuall_Speed = Actuall_Speed_;
}

/**
 * @brief 传入算环pid的速度环前馈
 * @param speed 补偿的前馈速度指针
 * @note  仅双环pid生效
 */
void Motor_Calc_c::GetSpeedFeedWard(const float *speed)
{
    this->Speed_Feedward = speed;
}


/**
 * @brief 调用LQR计算器
 */
float Motor_Calc_c::LqrCalc()
{
    Lqr.lqr_data_.k[0] = K0;
    Lqr.lqr_data_.k[1] = K1;

    float Difference;     //位置差值
    if (Position_Error != nullptr)
    {
        Difference = *Position_Error; //如果有位置差值则使用位置差值
    }
    else
    {
        Difference = *Target_Position - *Actuall_Position; //否则使用目标位置和实际位置的差值
    }
    //位置差 速度
    //k0     k1 阻尼
    float system_state_2[2] = {Difference, *Actuall_Speed};
    Lqr.dataUpdate(system_state_2);
    Lqr_Out = Lqr.Calc();

    if (Using_Only_I)
        Pid_Out = Only_I_Pid.Calc(Difference,0.0f);
    float Out = Lqr_Out + Pid_Out;
    if (Out > Out_Limit)
    {
        Out = Out_Limit;
    }
    else if (Out < -Out_Limit)
    {
        Out = -Out_Limit;
    }

    return filter.Calc(Out);     //目前滤波系数是1，即没有滤波
}


/**
 * @brief 调用PID计算器
 * @note  无参数
 */
float Motor_Calc_c::PidCalc(void)
{
    float Distance;
    if (Position_Error != nullptr)
    {
        Distance = *Position_Error;
    }
    else
    {
        Distance = *Target_Position - *Actuall_Position;
    }

    if (Speed_Feedward != nullptr) //加入前馈速度
        Target_Speed = Pid_Angle.Calc(Distance, 0) + *Speed_Feedward;
    else
        Target_Speed = Pid_Angle.Calc(Distance, 0);

    Pid_Out = Pid_Speed.Calc(Target_Speed, *Actuall_Speed);

    if (Pid_Out > Out_Limit)   Pid_Out = Out_Limit;
    else if (Pid_Out < -Out_Limit) Pid_Out = -Out_Limit;

    return Pid_Out;
}


/**
 * @brief 调用PID计算器
 * @param Target_Position_ 设定位置
 * @param Actuall_Position_ 实际位置
 * @param Actuall_Speed_  实际速度
 */

float Motor_Calc_c::PidCalc(float Target_Position_, float Actuall_Position_, float Actuall_Speed_)
{
    if (Speed_Feedward != nullptr) //加入前馈速度
        Target_Speed = Pid_Angle.Calc(Target_Position_, Actuall_Position_) + *Speed_Feedward;
    else
        Target_Speed = Pid_Angle.Calc(Target_Position_, Actuall_Position_);

    Pid_Out = Pid_Speed.Calc(Target_Speed, Actuall_Speed_);

    if (Pid_Out > Out_Limit)   Pid_Out = Out_Limit;
    else if (Pid_Out < -Out_Limit) Pid_Out = -Out_Limit;

    return Pid_Out;
}
