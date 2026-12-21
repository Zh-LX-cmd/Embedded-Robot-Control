//
// Created by lenovo on 2025/10/6.
//

#include "BigYaw_Config.hpp"

namespace MM = Motor_n::MotorBaseDef_n;

Motor_n::MotorBaseDef_n::Motor_Base_Config_t BigYaw_MotorConfig = MM::Motor_Base_Config_t("BigYaw", MM::Motor_Type_euc::DM4310)
    .SetControlSetting(MM::Motor_Control_Setting_t{MM::Closeloop_Type_euc::ANGLE_AND_SPEED_LOOP})
    .SetPIDConfig(// 这个部分一定要三个PID结构体都设置，且按顺序设置
        alg_n::PidInitConfig_t{  // Angle PID
        .Kp = 0.3f,
        .Ki = 0.0008f,
        .Kd = 3.0f,
        .Kfa = 0.0f,
        .Kfb = 0.0f,
        .ActualValueSource = nullptr,
        .mode = Integral_Limit | Output_Limit | DerivativeFilter,
        .max_out = 8.0f,
        .max_Ierror = 100.0f,
        .d_filter_num = 0.5f,
    },
    alg_n::PidInitConfig_t{  // Speed PID
        .Kp = 3.0f,                  //5
        .Ki = 0.0f,
        .Kd = 0.0f,
        .Kfa = 0.0f,
        .Kfb = 0.0f,
        .ActualValueSource = nullptr,
        .mode = Output_Limit | OutputFilter,
        .max_out = 7.0f,
        .out_filter_num = 0.5f,
    },
    alg_n::PidInitConfig_t{  // Current PID
        .Kp = 0.0f,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .Kfa = 0.0f,
        .Kfb = 0.0f,
        .ActualValueSource = nullptr})
    .SetCANConfig(BSP_n::CanInitConfig_s{
        .fdcan_handle = &hfdcan3,
        .tx_id = 0xD4,  // Slave ID
        .rx_id = 0xC4,  // Master ID
        .fdcan_module_callback = nullptr,
        .SAND_IDE = FDCAN_STANDARD_ID})
    .SetMechanicalParams(MM::Motor_Data_t::Motor_Fixed_Param_t{
        .zero_offset = 0.0f,
        .radius = 0.00f,
        .ecd2length = 0.0f,
        .ratio = 0.0f})
    .SetOutputLimit(7.0f, -7.0f);

Motor_n::DmMotor_n::DmDriver_c::DM_ModePrame_s BigYaw_PrameConfig = {
    .kp_min = 0.0f,     .kp_max = 500.0f,
    .kd_min = 0.0f,     .kd_max = 5.0f,
    .v_min = -40.0f,    .v_max = 40.0f,   // 速度范围
    .p_min = -6.283185f,   .p_max = 6.283185f,  // 位置范围
    .t_min = -7.0f,     .t_max = 7.0f,    // 扭矩范围
    
};

Motor_n::DmMotor_n::DmDriver_c::DM_ModePrame_s *GetBigYawPrameConfigPtr(void)
{
    return &BigYaw_PrameConfig;
}

Motor_n::MotorBaseDef_n::Motor_Base_Config_t *GetBigYawMotorConfigPtr(void)
{
    return &BigYaw_MotorConfig;
}


