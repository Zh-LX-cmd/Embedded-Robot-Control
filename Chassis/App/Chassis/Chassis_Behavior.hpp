//
// Created by lenovo on 2025/9/15.
//

#ifndef SENTRYCHASSISTEST_CHASSIS_BEHAVIOR_HPP
#define SENTRYCHASSISTEST_CHASSIS_BEHAVIOR_HPP



/*底盘模式*/
typedef enum
{
    Chassis_Zero_Force,     // 无力模式
    Chassis_Omni_Move,      // 全向移动
    Chassis_Gyro_Spin,         //小陀螺
    Chassis_High_Spin,    //高速小陀螺
    Chassis_NAVI_Ctrl,         // 导航控制底盘
    Chassis_Normal_Bit,         //受击打
    Chassis_Follow,           //底盘跟随
    Chassis_Position_Lock,  // 底盘自锁
} Chassis_Behavior_e;

namespace AGV_Behavior_n
{
    void ChassisMotorEnable();
    void ChassisModeChangeClearPid();
    void ChassisSpeedPidCalculate();
    void ChassisDM6220SelfLock();
    void EnableChassisDM6220Staggered();
    bool AreAllMotorsOnline();
    void ChassisForwardKinematicsCalc();
    static float rpm2av(float rpm);
    Chassis_Behavior_e F_Visual_Navigation_Mode();
    void F_Chassis_Omni_Move();
    void F_Chassis_Zero_Force();
    void F_Chassis_Gyro_Spin();
    void F_Chassis_High_Spin();
    void F_Chassis_Follow();
    void F_Chassis_NAVI_Ctrl();
    void F_Chassis_Normal_Bit();

}







#endif //SENTRYCHASSISTEST_CHASSIS_BEHAVIOR_HPP
