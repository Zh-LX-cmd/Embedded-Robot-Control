//
// Created by lenovo on 2025/10/6.
//

#ifndef SENTRYCHASSISTEST_BIGYAW_CONFIG_HPP
#define SENTRYCHASSISTEST_BIGYAW_CONFIG_HPP

#include "dm_driver.hpp"

#define Pitch_Angle_Range 1.20f  //Pitch最低到最高1.26弧度运动范围
#define Protect_Angle 1.0f       //上下预留2°限位保护


Motor_n::DmMotor_n::DmDriver_c::DM_ModePrame_s *GetGimbalPitchPrameConfigPtr(void);
Motor_n::MotorBaseDef_n::Motor_Base_Config_t *GetGimbalPitchConfigPtr(void);
Motor_n::MotorBaseDef_n::Motor_Base_Config_t *GetGimbalYawMotorConfigPtr(void);
Motor_n::MotorBaseDef_n::Motor_Base_Config_t *GetLeftFireMotorConfigPtr(void);
Motor_n::MotorBaseDef_n::Motor_Base_Config_t *GetRightFireMotorConfigPtr(void);
Motor_n::MotorBaseDef_n::Motor_Base_Config_t *GetToggleDialMotorConfigPtr(void);



#endif //SENTRYCHASSISTEST_BIGYAW_CONFIG_HPP