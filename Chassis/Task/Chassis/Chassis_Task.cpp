//
// Created by lenovo on 2025/9/8.
//

#include "Chassis_Task.h"
#include "BigYaw_Ctrl.hpp"
#include "Chassis_Ctrl.hpp"


using namespace Chassis_Ctrl_n;

// uint8_t busOff ;
// uint8_t ep  ;
// uint8_t lec   ;
// uint8_t tec   ;
// uint8_t rec   ;
// uint8_t txFull;
// uint8_t txFill;


uint8_t dm_count;
uint8_t transmit_count;

uint32_t control_hz;
uint32_t transmit_hz;

void ChassisCalc_Task(void const *argument)
{
    //运行频率1000Hz
    while(1)
    {
        ChassisBehaviorChoose();     // 选择底盘模式
        ChassisModeCalculation();     // 底盘模式计算
        Motor_n::DjiMotor_n::DjiMotorControl(); // 逐个算 PID
        
        if(dm_count++ >= 1)  // 500Hz 控制达妙电机
        {
            ChassisDMControl();              // 底盘达妙电机控制
            dm_count = 0;
            control_hz++;
        }
        PowerCtrlLoop();              //功率控制
        Motor_n::DjiMotor_n::set_GiveCurrent(); // 把 PID 输出写进分组缓冲
        
        vTaskDelay(1);
    }

}

static bool died = false ; //死亡 

void ChassisComm_Task(void const *argument)
{
    //运行频率1000Hz
    while(1)
    {
        if(transmit_count++ >= 1 ) // 500Hz 发送底盘电机控制报文
        {
            if(Chassis_Ctrl_c::GetInstance()->Referee->referee_data_.Robot_Status.current_hp == 0 && 
                Chassis_Ctrl_c::GetInstance()->Referee->referee_data_.Game_Status.game_progress == 4)
            {
                died = true;
            }
            if(AGV_Behavior_n::AreAllMotorsOnline() == true && died == true)
            {
                died = false;
            }
            if(died == false)
            {
                ChassisMotorTransmit();              // 发送底盘电机控制报文
                transmit_hz++;
                transmit_count = 0;
            }
            else
            {
                AGV_Behavior_n::ChassisMotorEnable();
            }
        }
        SendChassisToGimbal();              // 发送底盘状态到云台
        USB_RX_TX();                   // 与导航通信
        vTaskDelay(1);
    }

}