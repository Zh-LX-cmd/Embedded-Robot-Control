//
// Created by lenovo on 2025/10/6.
//

#include "BigYaw_Ctrl.hpp"
#include "Chassis_Ctrl.hpp"




namespace BigYaw_Ctrl_n
{


    /**************************************************大YAW相关成员函数***************************************************************/

    BigYaw_Ctrl_c* BigYaw_Ctrl_c::GetInstance()     //单例模式，返回类的唯一实例
    {
        static BigYaw_Ctrl_c instance;
        return &instance;
    }

    BigYaw_Ctrl_c::BigYaw_Ctrl_c()
        :Yaw_Calc(1.0f, -4.0f, 7.0f)
    {
        DM_Yaw = nullptr;
        Dr16 = nullptr;

        Target_Angle = 0.0f;
        Actual_Angle = 0.0f;
    }


    BigYaw_Ctrl_c::~BigYaw_Ctrl_c()
    {
        delete Dr16;
    }

    void BigYaw_Ctrl_c::Init()
    {
        DM_Yaw = DM_Motor_c::GetInstance();
        DM_Yaw->Init();
        Dr16 = Dr16_n::dr16_c::GetInstance();
        Gimbal_Dwt =BSP_n::DWT_c::Get_DwtInstance();
        Actual_Angle = DM_Yaw->motor->motor_data_.motor_raw_data.position * 180.0f / PI;
        Yaw_Calc.GetValuePoint(&Position_Error,&DM_Yaw->motor->motor_data_.motor_raw_data.feedback_speed);   //
        Target_Angle = Actual_Angle;
    
    }

    void BigYaw_Ctrl_c::SetWorking(bool State)
    {
        Working = State;
    }

    void BigYaw_Ctrl_c::ChangeAngle(float Change_Yaw)
    {
        Target_Angle += Change_Yaw;
    }

    void BigYaw_Ctrl_c::SetGimbalAngle(float Target_Angle)
    {
        this->Target_Angle = Target_Angle;
    }



    void BigYaw_Ctrl_c::TaskLoop(void)
    {
        static float Last_Ms = 0;
        float Now_Ms = Gimbal_Dwt->GetTimeline_ms();

        if(DM_Yaw->motor->motor_online_flag_ == true)   //电机不在线直接返回
        {
            DM_Yaw->Inited = true; //初始化完成
        }
        else
        {
            DM_Yaw->Inited = false;         // 初始化关闭
            DM_Yaw->InitTime = 0;           // 初始化时间清零
        }


        /*
           如果想要实现ms级别的控制
           一般任务周期间隔的ms是个位数级别，原先的gain精度是十位数级别，理论上后者/1000精度更高
           float NAVI_Change_Angle = (now_ms - Last_ms) * Navi_gain / 1000.0f * (Ctrl->ch[2] / 660.0f);
         */
        DT7_ChangeYaw_Angle = (Now_Ms - Last_Ms)/1000.0f*Dr16_Yangle_gain*(Dr16->dt7_data_.ch[0] / 660.0f);

        switch (Dr16->dt7_data_.s2)
        {
            case DT7_SW_UP:      //遥控器模式
                Jian_Lu = true ;
                SetWorking(true);
                break;
            case DT7_SW_DOWN:    //无力模式
                Jian_Lu = false ;
                SetWorking(false);
                break;
            case DT7_SW_MID:    //导航模式
                Jian_Lu = false ;
                SetWorking(false);
                break;
            default:            //数据有误直接无力
                Jian_Lu = false ;
                SetWorking(false);
                break;
        }
        if (Jian_Lu == true)
        {
            ChangeAngle(DT7_ChangeYaw_Angle);
        }

        MotorCalc();
        MotorCtrl();
        Last_Ms = Now_Ms;

    }

    void BigYaw_Ctrl_c::MotorCalc(void)
    {
        static uint16_t enable_flag = 0;
        enable_flag++;
        if (enable_flag > 1000)    //每1000次循环重新使能一次电机，防止掉线
        {
            enable_flag = 0;
            DM_Yaw->motor->DmMotorStateSet(Motor_n::DmMotor_n::DmDriver_c::DM_CMD_MOTOR_MODE);
        }

        Target_Angle = User_Maths.loop_fp32_constrain(Target_Angle, -180.0f, 180.0f);
        Actual_Angle = User_Maths.loop_fp32_constrain(Actual_Angle, -180.0f, 180.0f);
        Position_Error = User_Maths.float_min_distance(Target_Angle, Actual_Angle, -180.0f, 180.0f);     //计算位置误差

        if (Working)
        {
            DM_Yaw->Output = DM_Yaw->motor->PIDCalculate(&Position_Error);
            DM_Yaw->motor->SetMITData(0,0,0,0,DM_Yaw->Output);
        }
        else
        {
             DM_Yaw->motor->SetMITData(0,0,0,0,0);
        }
    }

    void BigYaw_Ctrl_c::MotorCtrl(void)
    {
        DM_Yaw->SendCtrl();
    }


    
    /* 用户层函数-------------------------------------------------------------------------------------------------*/
    /*初始化封装*/
    void BigYaw_Init(void)
    {
        BigYaw_Ctrl_c::GetInstance()->Init();
    }




}



















