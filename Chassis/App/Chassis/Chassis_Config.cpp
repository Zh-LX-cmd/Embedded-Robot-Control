//
// Created by lenovo on 2025/9/12.
//

#include "Chassis_Config.hpp"

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

namespace MM = Motor_n::MotorBaseDef_n;


/*底盘轮电机 M3508 通用配置*/


 MM::Motor_Base_Config_t M3508_Config = MM::Motor_Base_Config_t("WheelMotor", MM::Motor_Type_euc::M3508)
    .SetControlSetting(MM::Motor_Control_Setting_t{MM::Closeloop_Type_euc::SPEED_LOOP,
                                                            MM::Motor_Reverse_Flag_eb::MOTOR_DIRECTION_NORMAL,
                                                            MM::Motor_Feedback_Source_eb::MOTOR_FEED,
                                                            MM::Motor_Feedback_Source_eb::MOTOR_FEED,
                                                            MM::Feedfoward_Type_euc::FEEDFORWARD_NONE,
                                                            MM::Motor_Feed_Reverse_Flag_eb::FEEDBACK_DIRECTION_NORMAL,
                                                            MM::Motor_Feed_Reverse_Flag_eb::FEEDBACK_DIRECTION_NORMAL})
    .SetPIDConfig( // 这个部分一定要三个PID结构体都设置，且按顺序设置
      alg_n::PidInitConfig_t{  // Angle PID
          .Kp = CHASSIS_M3508_PositionLock_Kp,
          .Ki = CHASSIS_M3508_PositionLock_Ki,
          .Kd = CHASSIS_M3508_PositionLock_Kd,
      },
      alg_n::PidInitConfig_t{  // Speed PID
          .mode = OutputFilter | StepIn | Integral_Limit,
          .max_out = Current_limit_H_3508,
          .out_filter_num = 0.5,
          .stepIn = 30,
      },
      alg_n::PidInitConfig_t{  // Current PID
        .Kp = 0.0f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .Kfa = 0.0f,
        .Kfb = 0.0f,
        .ActualValueSource = nullptr})
    .SetCANConfig(BSP_n::CanInitConfig_s{
      .fdcan_handle = &hfdcan2,
        })
    .SetMechanicalParams(MM::Motor_Data_t::Motor_Fixed_Param_t{
      .zero_offset = 0.0f,            //3508不需要
      .radius = 0.055f,          
      .ecd2length = 0.0f,
      .ratio = 268.0f/17.0f})
    .SetOutputLimit(Current_limit_H_3508, Current_limit_L_3508);



/*底盘舵电机 DM6220 通用配置*/
MM::Motor_Base_Config_t DM6220_Config = MM::Motor_Base_Config_t("WheelMotor", MM::Motor_Type_euc::DM6220)
    .SetControlSetting(MM::Motor_Control_Setting_t{MM::Closeloop_Type_euc::ANGLE_AND_SPEED_LOOP,
                                                            MM::Motor_Reverse_Flag_eb::MOTOR_DIRECTION_NORMAL,
                                                            MM::Motor_Feedback_Source_eb::MOTOR_FEED,
                                                            MM::Motor_Feedback_Source_eb::MOTOR_FEED,
                                                            MM::Feedfoward_Type_euc::FEEDFORWARD_NONE,
                                                            MM::Motor_Feed_Reverse_Flag_eb::FEEDBACK_DIRECTION_NORMAL,
                                                            MM::Motor_Feed_Reverse_Flag_eb::FEEDBACK_DIRECTION_NORMAL})
    .SetPIDConfig ( // 这个部分一定要三个PID结构体都设置，且按顺序设置
        alg_n::PidInitConfig_t  {  // Angle PID
            .mode = Integral_Limit | DerivativeFilter | StepIn | Output_Limit,
            .max_out = 50,
            .max_Ierror = 5,
            .d_filter_num = 0.5,
            .stepIn = 7,
        },
        alg_n::PidInitConfig_t{  // Speed PID
            .Kfa = 0.0f,
            .Kfb = 0.0f,
            .mode = OutputFilter  | Integral_Limit | Feedforward,
            .out_filter_num = 0.3,
        },
         alg_n::PidInitConfig_t{  // Current PID
        .Kp = 0.0f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .Kfa = 0.0f,
        .Kfb = 0.0f,
        .ActualValueSource = nullptr}
    )
    .SetCANConfig(BSP_n::CanInitConfig_s{
      .fdcan_handle = &hfdcan1,
        })
    .SetMechanicalParams(MM::Motor_Data_t::Motor_Fixed_Param_t{
      .zero_offset = 0.0f,                  //DM6220可以自己设置0点
      .radius = 0.05f,
      .ecd2length = 0.0f,
      .ratio = 1.0f})
    .SetOutputLimit(2, -2);

Motor_n::DmMotor_n::DmDriver_c::DM_ModePrame_s DM6220_PrameConfig = {
    .kp_min = DM_KP_MIN,     .kp_max = DM_KP_MAX,
    .kd_min = DM_KD_MIN,     .kd_max = DM_KD_MAX,
    .v_min = -45.0f,    .v_max = 45.0f,   // 速度范围
    .p_min = -12.56637f,   .p_max = 12.56637f,  // 位置范围
    .t_min = DM6220_T_MIN,     .t_max = DM6220_T_MAX,    // 扭矩范围
    
};





alg_n::PidInitConfig_t speedX_config = {
    .Kp = CHASSIS_PSEED_X_KP,
    .Ki = CHASSIS_PSEED_X_KI,
    .Kd = CHASSIS_PSEED_X_KD,
    .ActualValueSource = nullptr,
    .mode = OutputFilter,
    .out_filter_num = DT7_FIRST_ORDER_FILTER_num,
    .stepIn = 4,
};

alg_n::PidInitConfig_t speedY_config = {
    .Kp = CHASSIS_PSEED_Y_KP,
    .Ki = CHASSIS_PSEED_Y_KI,
    .Kd = CHASSIS_PSEED_Y_KD,
    .ActualValueSource = nullptr,
    .mode = OutputFilter,
    .out_filter_num = DT7_FIRST_ORDER_FILTER_num,
    .stepIn = 4,
};

alg_n::PidInitConfig_t Chassis_Follow_Gimbal_Config = {
    .Kp = 30.0f,
    .Ki = 0.0f,
    .Kd = 0.0f,
    .Kfa = 0,
    .Kfb = 0,
    .ActualValueSource = nullptr,
    .mode = Output_Limit | Integral_Limit ,
    .max_out = 2500,
    .max_Ierror = 800,
};


Motor_n::MotorBaseDef_n::Motor_Base_Config_t *GetM3508ConfigPtr(void)
{
    return &M3508_Config;
}

Motor_n::MotorBaseDef_n::Motor_Base_Config_t *GetDM6220ConfigPtr(void)
{
    return &DM6220_Config;
}
Motor_n::DmMotor_n::DmDriver_c::DM_ModePrame_s *GetDM6220PramePtr(void)
{
    return &DM6220_PrameConfig;
}

alg_n::PidInitConfig_t *GetChassisSpeedX(void)
{
    return &speedX_config;
}

alg_n::PidInitConfig_t *GetChassisSpeedY(void)
{
    return &speedY_config;
}

alg_n::PidInitConfig_t *GetChassisFollowGimbal(void)
{
    return &Chassis_Follow_Gimbal_Config;
}