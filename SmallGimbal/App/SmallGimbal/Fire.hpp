#ifndef _FIRE_HPP
#define _FIRE_HPP

#include "SmallGimbal_Config.hpp"
#include "FrictionSpeedLimiter.hpp"
#include "dji_driver.hpp"
#include "user_maths.hpp"

typedef enum
{
    NoWork, //拨弹盘摩擦轮都不动
    Ready,  //摩擦轮动
    Shoot,  //拨弹盘动
    ShootSpeed,
    ShootPos,
    Return, //卡弹回退
}Fire_state_e;

class Fire_c
{
public:
    Fire_state_e State;

    int16_t ShootSpeed;//拨弹盘速度
    int16_t ReadySpeed;//摩擦轮速度
    int16_t JamTorqueThreshold;//卡弹堵转扭矩阈值(电流反馈阈值)
    uint16_t allowance_17mm = 0;
    uint32_t ShootNum;//发射弹丸数量
    int64_t ShootNumWhere;//位置环闭环位置
    uint16_t encoder_to_shootone ;

    bool empty_fire_flag = false;
    bool empty_fire_pending = false;         // 发射后等待检测标志
    int16_t allowance_before_shoot = 0;      // 发射前的 allowance_17mm 值

    float target_angle;//拨弹目标角度，范围0~360°
    float actuall_angle;//拨弹当前角度，范围0~360°
    float angle_error;//拨弹目标与当前的最小角差
    float angle_feedback_zero;//角度环固定反馈值，恒为0

    float shoot_step_angle;//单发对应角度步进
    float angle_arrive_threshold;//角度到位阈值
    float angle_arrive_speed_threshold;//角度到位速度阈值

    int64_t  ReturnPosition;//卡单回退位置
    uint16_t ReturnTime;//卡弹回退周期时间
    float JamCurrentOverStartTime;//堵转电流超阈值起始时间(s)，-1表示未开始计时
    float  frequency = 3.0f;//发弹频率一秒十颗

    user_maths_c User_Maths;
    FrictionSpeedLimiter_c FrictionSpeedLimiter;

    Motor_n::DjiMotor_n::DjiDriver_c *L_Motor;
    Motor_n::DjiMotor_n::DjiDriver_c *R_Motor;
    Motor_n::DjiMotor_n::DjiDriver_c *F_Motor;
    Motor_n::MotorBaseDef_n::MotorBase_c *L_Base; //左电机基类指针
    Motor_n::MotorBaseDef_n::MotorBase_c *R_Base; //右电机基类指针
    Motor_n::MotorBaseDef_n::MotorBase_c *F_Base; //拨弹盘基类指针
    BSP_n::DWT_c *Fire_delay;
    Motor_n::MotorBaseDef_n::Motor_Base_Config_t *L_Motor_Config;   //左电机配置
    Motor_n::MotorBaseDef_n::Motor_Base_Config_t *R_Motor_Config;   //右电机配置
    Motor_n::MotorBaseDef_n::Motor_Base_Config_t *F_Motor_Config;   //拨弹盘配置
    Fire_c(void);
    void Init(void);
    // void Shoot_num(uint16_t num);
    void SetReady(int16_t Val);
    void Ready(bool ToShoot);
    void Motor_Calc(void);
    void ShootOne(bool Shoot);
    void ShootSome(uint8_t ShootNum);
    void ShootContinuous_HaveInterval(void);
    void ShootSpeedMode(bool Shoot);
    void Friction_LimitSpeed(float initial_speed);
    void SyncDialAngle(void);
    void AddTargetAngle(float delta_angle);
};

#endif
