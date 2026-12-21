//
// Created by lenovo on 2025/9/12.
//

#ifndef SENTRYCHASSISTEST_CHASSIS_CONFIG_HPP
#define SENTRYCHASSISTEST_CHASSIS_CONFIG_HPP

#include "motor_base_def.hpp"
#include "dm_driver.hpp"

/************遥控速度pid************/
// 9000(电机最大转速) / 660 (摇杆最大值) = 13.63

//6000 ->9.09
/* 遥控器原始拨杆转转子 ----------------------------------------------------*/
#define CHASSIS_RC_PSEED_KP 9.09f

/************导航速度pid************/
//1（米每秒）/（2*PI*0.07【R】）*60【转分钟】*（268/17.0）【减速比】
/* X方向 ----------------------------------------------------*/
#define CHASSIS_PSEED_X_KP 2150.59788f //导航控制需要改成这个值      
#define CHASSIS_PSEED_X_KI 0.0f
#define CHASSIS_PSEED_X_KD 0.0f
/* Y方向 ----------------------------------------------------*/
#define CHASSIS_PSEED_Y_KP 2150.59788f //导航控制需要改成这个值
#define CHASSIS_PSEED_Y_KI 0.0f
#define CHASSIS_PSEED_Y_KD 0.0f
/* 低通滤波比例 ----------------------------------------------*/
#define DT7_FIRST_ORDER_FILTER_num 0.01f//1.0f//0.0410f // 越小越平稳，灵敏度越低；越高输出不稳，但灵敏度更高

// 3508 自锁用的PID参数
#define CHASSIS_M3508_PositionLock_Kp 0.02f
#define CHASSIS_M3508_PositionLock_Ki 0.0f
#define CHASSIS_M3508_PositionLock_Kd 0.0f





// 机器人底盘修改的参数,单位为mm(毫米)
// 轮距 正方形:277毫米  外围直径：540 毫米的圆    轮子半径：60毫米
#define WHEEL_BASE   340.0f            // 纵向轴距(前进后退方向)
#define TRACK_WIDTH  340.0f            // 横向轮距(左右平移方向)
#define RADIUS_WHEEL 55              // 轮子半径
// 电机电流值限幅
#define MOTOR_3508_CURRENT_LIMIT 16000 //3508最大电流值
#define MOTOR_6020_CURRENT_LIMIT 22000 //6020最大电压值(6020是电压控制的)
#define MOTOR_3508_SPEED_LIMIT   9000  //3508最大速度值
#define MOTOR_6020_SPEED_LIMIT   320   //6020最大速度值







Motor_n::MotorBaseDef_n::Motor_Base_Config_t *GetM3508ConfigPtr(void);
Motor_n::MotorBaseDef_n::Motor_Base_Config_t *GetDM6220ConfigPtr(void);
Motor_n::DmMotor_n::DmDriver_c::DM_ModePrame_s *GetDM6220PramePtr(void);
alg_n::PidInitConfig_t *GetChassisSpeedX(void);
alg_n::PidInitConfig_t *GetChassisSpeedY(void);
alg_n::PidInitConfig_t *GetChassisFollowGimbal(void);




#endif //SENTRYCHASSISTEST_CHASSIS_CONFIG_HPP
