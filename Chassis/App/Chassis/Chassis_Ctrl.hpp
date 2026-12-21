//
// Created by lenovo on 2025/9/9.
//

#ifndef SENTRYCHASSISTEST_CHASSIS_CTRL_HPP
#define SENTRYCHASSISTEST_CHASSIS_CTRL_HPP


#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>   // C风格

#ifdef __cplusplus
}
#endif

#include "dji_driver.hpp"
#include "Alg_PID.hpp"
#include "filter.hpp"
#include "safe_task.hpp"
#include "dr16.hpp"
#include "power_ctrl_noRLS.hpp"
#include "dm_driver.hpp"
#include "referee.hpp"
#include "DM_Ctrl.hpp"
#include "usb.hpp"
#include "Chassis_Behavior.hpp"
#include "Fire_Heat_Limit.hpp"



// 发送控制频率控制宏
#define CONTROL_SEND_HZ(HZ)\
{\
static int16_t hz = 0;\
hz++;\
if(hz < HZ)   return;\
hz = 0;\
}

// 优化后的 _Id0 结构体（总大小 7 字节）
#pragma pack(1)
struct _Id0 {
  uint64_t  ch0            : 11;
  uint64_t  BigYaw         : 11;
  uint64_t  ch4            : 11;
  uint64_t  rs2            : 2;
  uint64_t  Being_hit      : 1;
  uint64_t  Being_hit_Num  : 2;
  uint64_t  priority       : 1;
  uint64_t  shooter_heat   : 4;
  uint64_t  robot_1        : 1;
  uint64_t  robot_2        : 1;
  uint64_t  robot_3        : 1;
  uint64_t  robot_4        : 1;
  uint64_t  robot_7        : 1;
  uint64_t  is_over_fire   : 1;
  uint64_t  my_color       : 1;
  uint64_t  OutPost_state  : 1;
  uint64_t  pre_aim        : 1;
  uint64_t  pre_aim_small_device : 1;    // 0x00-不预瞄  0x01-预瞄 开符
  uint64_t  can_fire       : 1;          // 1：热量允许开火，0：热量限制开火
  uint64_t  other          : 2;
};

// 优化后的 _Id1 结构体（总大小 7 字节）
struct _Id1 {
  uint64_t rs1                 : 2;
  uint64_t ch1                 : 11;
  uint64_t Being_hit_Count     : 16;
  uint64_t game_begin          : 1;
  uint64_t reload_speed        : 16;
  uint64_t allowance_17mm      : 10; 
};

// 调整后的 Forward_data_t 联合体
typedef union {
  struct {
    uint64_t id : 8;           //占用 1 字节
    union {
      struct _Id0 id0;         // 7 字节
      struct _Id1 id1;         // 7 字节
    } data;
  } Struct;
  uint8_t u8[8];              // 总大小 8 字节
} Forward_data_t;


typedef union Chassis_Receive_BigGimbal_Info_t {
  struct {
    uint16_t ch[2];           //0 Dt7 ch2, 1 DT7 ch3
    uint8_t s[2];            //拨杆开关
    uint8_t yaw_angle[2];       // 小yaw和大yaw的相对角度
  } Struct;
  uint8_t u8[8];              // 总大小 8 字节
} Chassis_Receive_BigGimbal_Info_t;
 
#pragma pack()

typedef union
{
  struct
  {
    uint64_t ch0    : 11;
    uint64_t BigYaw : 11;
    uint64_t ch4    : 11;
    uint64_t rs1     : 2;
    uint64_t rs2     : 2;
    uint64_t Being_hit : 1;     //是否被击打  1：受击 
    uint64_t Being_hit_Num : 2; //被击打装甲板号
    uint64_t priority : 1; // 优先级
    uint64_t shooter_heat :  4; //枪管热量
    uint64_t robot_1 : 1;   //敌方是否无敌   1 无敌  0 不无敌
    uint64_t robot_2 : 1;
    uint64_t robot_3 : 1;
    uint64_t robot_4 : 1;
    uint64_t robot_7 : 1;
    uint64_t is_over_fire : 1; //是否超速射击  0 没超   1  超了
    uint64_t my_color : 1; 
    uint64_t OutPost_state :1;//敌方前哨战存活状态
    uint64_t game_begin : 1; //比赛开始标志位
    uint64_t can_fire : 1; // 1：热量允许开火，0：热量限制开火
    uint64_t other         :9;
  } Struct;
  uint8_t u8[8];
} Forward_ctrl_t; // 发给云台的遥控数据



typedef union {
  struct {
    int16_t ch[2];           //0 Dt7 ch2, 1 DT7 ch3
    uint8_t s[2];            //拨杆开关
  } Struct;
  uint8_t u8[6];              // 总大小 8 字节
} Chassis_Ctrl_Info_t;





namespace Chassis_Ctrl_n
{
    /*底盘轮组编号*/
    typedef enum{
        LF = 0,
        LB = 1,
        RB = 2,
        RF = 3,
        MotorsPerWheelGroup = 4
    }Wheel_Num_e;

    //舵轮轮组信息结构体
    /*由于路径优化之后，电机可能会反转，没有体现在外部速度上，所以调试的时候看Target_Speed*/
    typedef struct
    {
        float  Vh;               //沿轮子方向的合速度             // 3508

        float Wheel_Angle;      //轮子的角度差值，PID的error      // 6020
    }Wheel_Parameters;


    struct MIT_Calaulate
    {
        float Kp;
        float Speed;
        float position ;  //单位弧度
        float Kd;
    };


    class Chassis_Ctrl_c
    {
        public:
            Motor_n::DjiMotor_n::DjiDriver_c *AGV_Drive_Motor[MotorsPerWheelGroup];    //底盘轮驱动电机 DJI-3508
            Motor_n::DmMotor_n::DmDriver_c *AGV_Rudder_Motor[MotorsPerWheelGroup];

            Motor_n::MotorBaseDef_n::MotorBase_c *Drive_Motor[MotorsPerWheelGroup];    //底盘轮驱动电机 基类指针
            Motor_n::MotorBaseDef_n::MotorBase_c *Rudder_Motor[MotorsPerWheelGroup];   //底盘舵轮电机 基类指针

            //大Yaw电机初始化为了可以计算Gimbal_Chasssis_Angle
            DM_Motor_c *DM_Yaw;  

            //舵电机MIT计算参数，目前使用的是PID控制，之后可能会用到
            MIT_Calaulate R_Motor[MotorsPerWheelGroup];   
            //目标轮子参数结构体数组，最终给PID的数据
            Wheel_Parameters Target_Parameters[MotorsPerWheelGroup]; 

            float Rudder_Motor_Output[MotorsPerWheelGroup];         //舵轮电机输出值

            float AngleLockChanged = false; //角度自锁状态改变标志位
            //舵轮自锁时的角度
            float SelfLock_TargetAngle[MotorsPerWheelGroup] = {0.0f,0.0f,0.0f,0.0f};   
            float SelfLockError[MotorsPerWheelGroup] = {0.0f,0.0f,0.0f,0.0f}; //舵轮自锁时的实际角度
            float SelfLock_0Angle[MotorsPerWheelGroup] = {0.0f,0.0f,0.0f,0.0f};
            float Rad_Per_Second [MotorsPerWheelGroup] = {0.0f,0.0f,0.0f,0.0f}; //电机角速度  单位弧度每秒
            bool DMZero_Adjust[MotorsPerWheelGroup] = {0,0,0,0}; //调0标志位，1表示进行调0，重新设置DM零点   

            /*---------路径规划用到的参数-------*/
            double Target_Angle[MotorsPerWheelGroup];         //目标角度，未进行最优路径处理的目标角度
            float Target_Speed[MotorsPerWheelGroup];          //目标速度   仅调试时方便观看，不参与计算
            double D_Angle[MotorsPerWheelGroup];
            double Mid_Angle [MotorsPerWheelGroup];
            bool IsReverseCurrent[MotorsPerWheelGroup] = {0,0,0,0};               //电机是否反转标志   1表示现在是反向电流

            /*-----------------功率控制-------------------*/
            PowerCtrl_c *power_ctrl_tool_; //功率控制工具类指针
            PowerMode_e Power_mode;
            float wheel_speed_rad_s_[MotorsPerWheelGroup]; // 轮子速度，单位弧度每秒
            float steer_speed_rad_s_[MotorsPerWheelGroup]; // 舵轮速度，单位弧度每秒
            float wheel_torque_nm_[MotorsPerWheelGroup]; // 轮子扭矩，单位牛米
            float steer_torque_nm_[MotorsPerWheelGroup]; // 舵轮扭矩，单位牛米

            /*--------通讯相关数据---------------*/
            Dr16_n::dr16_c *DR16;                     //底盘遥控器指针
            Referee_n::referee_c *Referee ;           //裁判系统指针
            BSP_n::Fdcan_c* fdcan_to_gimbal;          // 底盘与云台通信的CAN实例指针
            Forward_ctrl_t Forward_ctrl ;             //发送给云台的遥控数据
            FireHeatLimit_c fire_heat_limit_;         //发射热量限制判定器
            navi_t navi_data;                         //导航数据
            Chassis_Ctrl_Info_t Chassis_Info;   //底盘接收到的控制讯息
            Chassis_Receive_BigGimbal_Info_t Receive_BigGimbal_Info;
            SafeTask_c *Chassis_Info_Online; 
            bool chassis_info_is_online;
            /*---------比赛决策---------*/
            BSP_n::DWT_c *dwt_time_referee;            //时间参考
            char rs2_state = 100; // 拨杆状态
            int time__ = 0;
            uint8_t game_error;                   // 比赛开始数据判断 
            bool *is_fly;                         // 无人机飞行状态指针

            uint8_t transmit_hz = 1;

            Chassis_Behavior_e Rc_Behavior ;               //上一次底盘模式

            alg_n::PID_c *Chassis_SpeedX;            //遥控器X的速度单位换算
            alg_n::PID_c *Chassis_SpeedY;            //遥控器Y的速度单位换算
            alg_n::PID_c *Chassis_Follow_Gimal;      //底盘跟随云台的pid

            alg_n::PidInitConfig_t *SpeedX_Parm;       //遥控器X的速度单位换算参数
            alg_n::PidInitConfig_t *SpeedY_Parm;       //遥控器Y的速度单位换算参数
            alg_n::PidInitConfig_t *Follow_Gimbal_Parm; //底盘跟随云台的pid参数

            Motor_n::MotorBaseDef_n::Motor_Base_Config_t *M3508_Config;   //轮电机的通用配置
            Motor_n::DmMotor_n::DmDriver_c::DM_ModePrame_s *DM6220_Parm;   //舵电机的通用参数
            Motor_n::MotorBaseDef_n::Motor_Base_Config_t *DM6220_Config;    //舵电机的通用配置

             /*原始遥控器关于底盘X和Y方向上的值*/
            float Chassis_Rc_x = 0.0f;
            float Chassis_Rc_y = 0.0f;
            /*底盘目标速度（19:1）RPM   用于计算速度  */
            float Chassis_Vx = 0.0f;    //底盘x方向速度
            float Chassis_Vy = 0.0f;
            float Chassis_Omega = 0.0f; //底盘角速度

            /*云台坐标系下的Vx和Vy     用于计算角度 */
            float Gimbal_Vx = 0.0f;
            float Gimbal_Vy = 0.0f;

            /* 正解算得到的反馈速度（由8个电机反馈反推） */
            float Feedback_Gimbal_Vx = 0.0f;
            float Feedback_Gimbal_Vy = 0.0f;
            float Feedback_Chassis_Vx = 0.0f;
            float Feedback_Chassis_Vy = 0.0f;
            float Feedback_Chassis_Omega = 0.0f; // rad/s，俯视逆时针为正

            /*云台与底盘之间的差角*/
            double Gimbal_Chasssis_Angle = 0.0f;
            float  Follow_Target_Angle = 0.0f; //底盘跟随云台时的目标角度，默认为0
            float  gyro_spin_speed = -3500;       //-3000
            float  gyro_spin_high_speed = -6000;   //-5000
            float  gyro_spin_slow_speed = -1500;    //-1500

            user_maths_c math;

            void Init();
            static Chassis_Ctrl_c* GetInstance();     //单例模式，返回类的唯一实例

        private:
            Chassis_Ctrl_c();                 //私有化构造函数
            ~Chassis_Ctrl_c();

            // 禁用拷贝构造和赋值运算符
            Chassis_Ctrl_c(const Chassis_Ctrl_c&) = delete;
            Chassis_Ctrl_c& operator=(const Chassis_Ctrl_c&) = delete;

    };

    /*内部函数，不会在ctrl文件之外使用*/
    void SwitchChassisMode(Chassis_Behavior_e behavior);

    void ChassisMotorTransmit(); //底盘电机发送函数
    void SendChassisToGimbal();
    void ChassisDMControl();

    /*外部接口函数，在TASK中使用*/
    void ChassisInit(void);
    void CorrectChassisRudderZeroOffset();
    void ChassisBehaviorChoose();
    void ChassisModeCalculation();
    void PowerCtrlLoop(void);
    void USB_RX_TX(void);


}












#endif //SENTRYCHASSISTEST_CHASSIS_CTRL_HPP
