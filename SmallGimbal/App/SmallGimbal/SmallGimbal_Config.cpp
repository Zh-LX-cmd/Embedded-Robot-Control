//
// Created by lenovo on 2025/10/6.
//

#include "SmallGimbal_Config.hpp"

namespace MM = Motor_n::MotorBaseDef_n;

Motor_n::MotorBaseDef_n::Motor_Base_Config_t GimbalPitch_Config = MM::Motor_Base_Config_t("GimbalPitch", MM::Motor_Type_euc::DM4310)
    .SetControlSetting(MM::Motor_Control_Setting_t{MM::Closeloop_Type_euc::ANGLE_AND_SPEED_LOOP,
                                                           MM::Motor_Reverse_Flag_eb::MOTOR_DIRECTION_NORMAL, 
                                                           MM::Motor_Feedback_Source_eb::MOTOR_FEED,   
                                                            MM::Motor_Feedback_Source_eb::MOTOR_FEED,
                                                           MM:: Feedfoward_Type_euc::CURRENT_AND_SPEED_FEEDFORWARD,})
    .SetPIDConfig(// 这个部分一定要三个PID结构体都设置，且按顺序设置
        alg_n::PidInitConfig_t{  // Angle PID
        .Kp = 0.8f,                     //加枪管 0.8
        .Ki = 0.005f,                      //0.02
        .Kd = 0.0f,                         //5
        .Kfa = 0.0f,
        .Kfb = 0.0f,
        .ActualValueSource = nullptr,
        .mode = DerivativeFilter |Integral_Limit |Output_Limit |Feedforward |OutputFilter,
        .max_out = 5.0f,
        .max_Ierror = 20.0f,                  //50
        .d_filter_num = 0.2f,
        .out_filter_num = 0.8,
    },
    alg_n::PidInitConfig_t{  // Speed PID
        .Kp = 1.5f,                         //1.5
        .Ki = 0.0f,
        .Kd = 0.0f,
        .Kfa = 0.0f,
        .Kfb = 0.0f,
        .ActualValueSource = nullptr,
        .mode = Output_Limit |DerivativeFilter |Feedforward |OutputFilter,
        .max_out = 4.0f,
        .out_filter_num = 0.8,
    },
    alg_n::PidInitConfig_t{  // Current PID
        .Kp = 0.0f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .Kfa = 0.0f,
        .Kfb = 0.0f,
        .ActualValueSource = nullptr})
    .SetCANConfig(BSP_n::CanInitConfig_s{
        .can_handle = &hcan2,
        .tx_id = 0xD4,  // Slave ID
        .rx_id = 0xC4,  // Master ID
        .can_module_callback = nullptr,
        .SAND_IDE = CAN_ID_STD})
    .SetMechanicalParams(MM::Motor_Data_t::Motor_Fixed_Param_t{
        .zero_offset = 0.0f,
        .radius = 0.00f,
        .ecd2length = 0.0f,
        .ratio = 0.0f})
    .SetOutputLimit(6.2f, -6.2f);

Motor_n::DmMotor_n::DmDriver_c::DM_ModePrame_s GimbalPitch_PrameConfig = {
    .kp_min = 0.0f,     .kp_max = 500.0f,
    .kd_min = 0.0f,     .kd_max = 5.0f,
    .v_min = -30.0f,    .v_max = 30.0f,   // 速度范围
    .p_min = -6.283185f,   .p_max = 6.283185f,  // 位置范围
    .t_min = -7.0f,     .t_max = 7.0f,    // 扭矩范围
    
};

Motor_n::MotorBaseDef_n::Motor_Base_Config_t GimbalYaw_Config = MM::Motor_Base_Config_t("GimbalYaw", MM::Motor_Type_euc::GM6020)
    .SetControlSetting(MM::Motor_Control_Setting_t{MM::Closeloop_Type_euc::ANGLE_AND_SPEED_LOOP,
                                                           MM::Motor_Reverse_Flag_eb::MOTOR_DIRECTION_NORMAL, 
                                                           MM::Motor_Feedback_Source_eb::MOTOR_FEED,   
                                                            MM::Motor_Feedback_Source_eb::MOTOR_FEED,
                                                           MM:: Feedfoward_Type_euc::CURRENT_AND_SPEED_FEEDFORWARD,})
    .SetPIDConfig(// 这个部分一定要三个PID结构体都设置，且按顺序设置
        alg_n::PidInitConfig_t{  // Angle PID
        .Kp = 0.85f,
        .Ki = 0.005f,
        .Kd = 0.0f,              //0
        .Kfa = 0.0f,
        .Kfb = 0.0f,
        .ActualValueSource = nullptr,
        .mode = DerivativeFilter |Integral_Limit |Output_Limit |Feedforward |OutputFilter,
        .max_out = 8.0f,
        .max_Ierror =20.0f,
        .d_filter_num = 1.0f,
        .out_filter_num = 0.8,
    },
    alg_n::PidInitConfig_t{  // Speed PID
        .Kp = 12000.0f,                        //13000
        .Ki = 0.0f,
        .Kd = 0.0f,                      //0
        .Kfa = 0.0f,
        .Kfb = 0.0f,
        .ActualValueSource = nullptr,
        .mode = Integral_Limit |Output_Limit |Feedforward |OutputFilter,
        .max_out = 22000.0f,
        .max_Ierror = 1.0f,
        .out_filter_num = 0.8,

    },
    alg_n::PidInitConfig_t{  // Current PID
        .Kp = 0.0f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .Kfa = 0.0f,
        .Kfb = 0.0f,
        .ActualValueSource = nullptr})
    .SetCANConfig(BSP_n::CanInitConfig_s{
        .can_handle = &hcan1,
        .tx_id = 0x07,  // Slave ID
        .can_module_callback = nullptr,
        .SAND_IDE = CAN_ID_STD})
    .SetMechanicalParams(MM::Motor_Data_t::Motor_Fixed_Param_t{
        .zero_offset = 0.0f,
        .radius = 0.00f,
        .ecd2length = 0.0f,
        .ratio = 1.0f})
    .SetOutputLimit(Voltage_limit_H_6020, Voltage_limit_L_6020);

Motor_n::MotorBaseDef_n::Motor_Base_Config_t LeftFire_Config = MM::Motor_Base_Config_t("LeftFire", MM::Motor_Type_euc::M3508)
    .SetControlSetting(MM::Motor_Control_Setting_t{MM::Closeloop_Type_euc::SPEED_LOOP,
                                                                        MM::Motor_Reverse_Flag_eb::MOTOR_DIRECTION_NORMAL,})
    .SetPIDConfig(// 这个部分一定要三个PID结构体都设置，且按顺序设置
        alg_n::PidInitConfig_t{  // Angle PID
        .Kp = 0.0f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .Kfa = 0.0f,
        .Kfb = 0.0f,
        .ActualValueSource = nullptr,
        .mode = Output_Limit,
        .max_out = 30.0f,
    },
    alg_n::PidInitConfig_t{  // Speed PID
        .Kp = 5.0f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .Kfa = 0.0f,
        .Kfb = 0.0f,
        .ActualValueSource = nullptr,
        .mode = Output_Limit,
        .max_out = 9000.0f,
    },
    alg_n::PidInitConfig_t{  // Current PID
        .Kp = 0.0f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .Kfa = 0.0f,
        .Kfb = 0.0f,
        .ActualValueSource = nullptr})
    .SetCANConfig(BSP_n::CanInitConfig_s{
        .can_handle = &hcan1,
        .tx_id = 0x01,  // Slave ID
        .can_module_callback = nullptr,
        .SAND_IDE = CAN_ID_STD})
    .SetMechanicalParams(MM::Motor_Data_t::Motor_Fixed_Param_t{
        .zero_offset = 0.0f,
        .radius = 0.00f,
        .ecd2length = 0.0f,
        .ratio = 1.0f})
    .SetOutputLimit(Current_limit_H_3508, Current_limit_L_3508);

    Motor_n::MotorBaseDef_n::Motor_Base_Config_t RightFire_Config = MM::Motor_Base_Config_t("RightFire", MM::Motor_Type_euc::M3508)
    .SetControlSetting(MM::Motor_Control_Setting_t{MM::Closeloop_Type_euc::SPEED_LOOP,
                                                MM::Motor_Reverse_Flag_eb::MOTOR_DIRECTION_REVERSE,})
    .SetPIDConfig(// 这个部分一定要三个PID结构体都设置，且按顺序设置
        alg_n::PidInitConfig_t{  // Angle PID
        .Kp = 0.0f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .Kfa = 0.0f,
        .Kfb = 0.0f,
        .ActualValueSource = nullptr,
        .mode = Output_Limit,
        .max_out = 30.0f,
    },
    alg_n::PidInitConfig_t{  // Speed PID
        .Kp = 5.0f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .Kfa = 0.0f,
        .Kfb = 0.0f,
        .ActualValueSource = nullptr,
        .mode = Output_Limit,
        .max_out = 9000.0f,
    },
    alg_n::PidInitConfig_t{  // Current PID
        .Kp = 0.0f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .Kfa = 0.0f,
        .Kfb = 0.0f,
        .ActualValueSource = nullptr})
    .SetCANConfig(BSP_n::CanInitConfig_s{
        .can_handle = &hcan1,
        .tx_id = 0x03,  // Slave ID
        .can_module_callback = nullptr,
        .SAND_IDE = CAN_ID_STD})
    .SetMechanicalParams(MM::Motor_Data_t::Motor_Fixed_Param_t{
        .zero_offset = 0.0f,
        .radius = 0.00f,
        .ecd2length = 0.0f,
        .ratio = 1.0f})
    .SetOutputLimit(Current_limit_H_3508, Current_limit_L_3508);

    Motor_n::MotorBaseDef_n::Motor_Base_Config_t ToggleDial_Config = MM::Motor_Base_Config_t("ToggleDial", MM::Motor_Type_euc::M2006)
    .SetControlSetting(MM::Motor_Control_Setting_t{MM::Closeloop_Type_euc::ANGLE_AND_SPEED_LOOP})
    .SetPIDConfig(// 这个部分一定要三个PID结构体都设置，且按顺序设置
        alg_n::PidInitConfig_t{  // Angle PID
        .Kp = 0.4f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .Kfa = 0.0f,
        .Kfb = 0.0f,
        .ActualValueSource = nullptr,
        .mode = Output_Limit | Integral_Limit,
        .max_out = 5000.0f,
        .max_Ierror = 1000.0f
    },
    alg_n::PidInitConfig_t{  // Speed PID
        .Kp = 20.0f,
        .Ki = 0.0f,
        .Kd = 5.0f,
        .Kfa = 0.0f,
        .Kfb = 0.0f,
        .ActualValueSource = nullptr,
        .mode = Output_Limit,
        .max_out = 9000.0f,
    },
    alg_n::PidInitConfig_t{  // Current PID
        .Kp = 0.0f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .Kfa = 0.0f,
        .Kfb = 0.0f,
        .ActualValueSource = nullptr})
    .SetCANConfig(BSP_n::CanInitConfig_s{
        .can_handle = &hcan1,
        .tx_id = 0x06,  // Slave ID
        .can_module_callback = nullptr,
        .SAND_IDE = CAN_ID_STD})
    .SetMechanicalParams(MM::Motor_Data_t::Motor_Fixed_Param_t{
        .zero_offset = 0.0f,
        .radius = 0.00f,
        .ecd2length = 0.0f,
        .ratio = 1.0f})
    .SetOutputLimit(Current_limit_H_2006, Current_limit_L_2006);



Motor_n::DmMotor_n::DmDriver_c::DM_ModePrame_s *GetGimbalPitchPrameConfigPtr(void)
{
    return &GimbalPitch_PrameConfig;
}

Motor_n::MotorBaseDef_n::Motor_Base_Config_t *GetGimbalPitchConfigPtr(void)
{
    return &GimbalPitch_Config;
}

Motor_n::MotorBaseDef_n::Motor_Base_Config_t *GetGimbalYawMotorConfigPtr(void)
{
    return &GimbalYaw_Config;
}

Motor_n::MotorBaseDef_n::Motor_Base_Config_t *GetLeftFireMotorConfigPtr(void)
{
    return &LeftFire_Config;
}
Motor_n::MotorBaseDef_n::Motor_Base_Config_t *GetRightFireMotorConfigPtr(void)
{
    return &RightFire_Config;
}
Motor_n::MotorBaseDef_n::Motor_Base_Config_t *GetToggleDialMotorConfigPtr(void)
{
    return &ToggleDial_Config;
}
