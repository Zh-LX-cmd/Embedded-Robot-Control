//
// Created by lenovo on 2025/10/6.
//
#include "Chassis_Ctrl.hpp"
#include "BigYaw_Ctrl.hpp"
#include "DM_Ctrl.hpp"
#include "DM_Config.hpp"


    float gimbal_chassis_angle = 0.0f; //全局变量，存储云台与底盘之间的差角
    uint32_t DM_Receive_Count = 0; //达妙电机接收计数器

    /************************************************************大YAW回调函数*****************************************************/
    void YawCallBack(BSP_n::Fdcan_c* register_instance)
    {
        DM_Motor_c* Yaw_Instance = DM_Motor_c::GetInstance();
        Motor_n::DmMotor_n::DmDriver_c * CallBackMotor = Yaw_Instance->motor;

        // 获取CAN数据
        register_instance->GetData(CallBackMotor->rx_buffer_.data());

        CallBackMotor->ParseCANData(CallBackMotor->rx_buffer_);
        CallBackMotor->Online();
        DM_Receive_Count++; //每次接收达妙电机数据时计数器加1

        Chassis_Ctrl_n::Chassis_Ctrl_c::GetInstance()->Gimbal_Chasssis_Angle = Yaw_Instance ->motor ->motor_data_.motor_processed_data.relative_angle_180; //更新底盘的云台角度
        gimbal_chassis_angle = Chassis_Ctrl_n::Chassis_Ctrl_c::GetInstance()->Gimbal_Chasssis_Angle; //更新全局变量
        
    }

    /************************************************************大YAW回调函数******************************************************/


    /****************************************************达妙电机函数****************************************************************/
    DM_Motor_c* DM_Motor_c::GetInstance()     //单例模式，返回类的唯一实例
    {
        static DM_Motor_c instance;
        return &instance;
    }

    DM_Motor_c::DM_Motor_c()
    {
        motor = nullptr;
        Prame = nullptr;
        MotorConfig = nullptr;
        Inited = false;
    }


    DM_Motor_c::~DM_Motor_c()
    {
        delete motor;
        delete MotorConfig;
        delete Prame;
    }

    /**
     * @brief 达妙电机初始化
     */
    void DM_Motor_c::Init(void)
    {
        Prame = GetBigYawPrameConfigPtr();
        MotorConfig = GetBigYawMotorConfigPtr();
        motor = new Motor_n::DmMotor_n::DmDriver_c(*MotorConfig,*Prame);
        motor->motor_controller_.SetSpeedFeedbackPtr(&motor->motor_data_.motor_raw_data.feedback_speed);//记得放在构造函数之后或者构造函数里面
        motor->motor_controller_.SetAngleFeedbackPtr(&Zero_Angle);

        motor->SetCallback(YawCallBack);
        base_motor = &motor->get_base(); //获取基类指针
        motor->DmMotorStateSet(Motor_n::DmMotor_n::DmDriver_c::DM_CMD_MOTOR_MODE);    //电机使能

    }

    /**
     * @brief 发送达妙电机MIT模式控制
     */
    void DM_Motor_c::SendCtrl()
    {
        if (Debug_4310)
        {
            Debug_4310 = false;
            motor->DmMotorStateSet(Motor_n::DmMotor_n::DmDriver_c::DM_CMD_ZERO_POSITION);
        }
        motor->DmTransmit(1.0f, Motor_n::DmMotor_n::DmDriver_c::DM_CMD_MOTOR_MODE);
        // motor->Transmit(1.0f);
    }

    /****************************************************达妙电机函数****************************************************************/

    




    /**************************************************大YAW相关成员函数***************************************************************/

    /***************************************************回调相关计算函数****************************************************************/
    /**
     * 初始化
     * @param range_max 数值范围是±range_max
     * @param current_value 当前电机编码值
     */
    inline void DM_Motor_c::InitAngleRangeAndValue(float range_max, float current_value)
    {
        this->Range_Max = range_max;
        this->Double_Range_Max = range_max * 2;
        this->TargetRelativeAngle = current_value;
        this->Last_Value = current_value;
    }


    /**
     * 更新数值
     * @param current_value 当前电机编码值
     */
    void DM_Motor_c::AngleUpdate(float current_value)
    {
        float delta = current_value - Last_Value;
        // 增加数值
        TargetRelativeAngle += delta;
        // 溢出处理
        if (delta > Range_Max)
        {
            TargetRelativeAngle -= Double_Range_Max;
        }
        else if (delta < -Range_Max)
        {
            TargetRelativeAngle += Double_Range_Max;
        }
        Last_Value = current_value;
    }

    /**
     * 获取归一化后的弧度数值
     * @return 归一化后的弧度数值（范围是±3.14）
     */
    float DM_Motor_c::GetNormalizedRadiance() const
    {
        constexpr float double_pi = 2 * M_PI;        //constexpr 代表编译期常量,即编译期时已经计算好了
        //rasult 表示去除整圈的角度范围在+—2pi之间,计算原理是未归一化的角度-（当前值/2pi的整数部分，利用int截断小数的部分其余）*2pi
        float result = TargetRelativeAngle - static_cast<float>(static_cast<int>(TargetRelativeAngle / double_pi)) * double_pi;
        /*归一化到+-pi */
        if (result < -M_PI)
        {
            result += double_pi;
        }else if (result > M_PI)
        {
            result -= double_pi;
        }
        return result;
    }


    /**
     * 获取归一化后的角度数值
     * @return 归一化后的角度数值（范围是±180）
     */
    float DM_Motor_c::GetNormalizedAngle() const
    {
        float angle = 0;
        angle = GetNormalizedRadiance() * 180 / static_cast<float>(M_PI);
        // 转换为 180 ~ 540
        angle += 360;
        // 反转 -180 ~ 180
        angle = 360 - angle;
        return angle;
    }
    /***************************************************回调相关计算函数****************************************************************/




















