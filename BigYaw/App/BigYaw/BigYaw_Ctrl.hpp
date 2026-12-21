//
// Created by lenovo on 2025/10/6.
//

#ifndef SENTRYCHASSISTEST_BIGYAW_CTRL_HPP
#define SENTRYCHASSISTEST_BIGYAW_CTRL_HPP

#include "dm_driver.hpp"
// 安全任务
#include "safe_task.hpp"
#include "Motor_Calc.hpp"
#include "bsp_dwt.hpp"
#include "user_maths.hpp"
#include "BMI088driver.hpp"
#include "dr16.hpp"
#include "BigYaw_Config.hpp"


/*--- 角度调节灵敏度：通道值拉满时，1s 转动的角度 --*/
#define SCANF_YAW_GAIN -60.0f   //100.0f

typedef enum{
    Encoder,
    Imu
}Closed_Loop_e;



// CAN 通信包最大为 8 字节，信息过多时采用分包发送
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
};// 56 bit

// 优化后的 _Id1 结构体（总大小 7 字节）
struct _Id1 {
  uint64_t rs1                 : 2;
  uint64_t ch1                 : 11;
  uint64_t Being_hit_Count     : 16;
  uint64_t game_begin          : 1;
  uint64_t reload_speed        : 16;
  uint64_t allowance_17mm      : 10; 
};// 56 bit


// 调整后的 Forward_data_t 联合体
typedef union {
  struct {
    uint64_t id : 8;           // 占用 1 字节
    union {
      struct _Id0 id0;         // 7 字节
      struct _Id1 id1;         // 7 字节
    } data;
  } Struct;
  uint8_t U8[8];              // 总大小 8 字节
} Forward_data_t;
#pragma pack()

typedef struct
{
    bool robot_1;
    bool robot_2;
    bool robot_3;
    bool robot_4;
    bool robot_7;
}robot_AgainstHarm_t; 

typedef struct
{
    uint8_t Shoot_Hot;
    uint16_t reload_speed;
    uint16_t allowance_17mm;
    bool    Can_Fire;// 是否允许开火
    bool    Over_Sht_Spd;// 超射速
}Gun_Info_t;

typedef struct
{
    bool    Is_Being_hit;
    uint8_t Being_hit_Num;
}Being_Hit_t;

typedef enum
{
    Navi,
    Vis,
    Navi_PreAim
}Priority_e;

typedef struct
{
    uint8_t my_color       ; 
    uint8_t OutPost_state  ;     // 敌方前哨站存活状态
    uint8_t pre_aim_small_device;
}Game_Info_t;

typedef struct
{
    int16_t             ch[4];          // 通道数组：用于遥控/导航输入
    uint8_t             s[2];           //1 3 2

    robot_AgainstHarm_t Enemy_AgainstHarm;   // 敌方车辆是否处于无敌状态
    Gun_Info_t          Gun_Info;            // 枪管热量信息
    Being_Hit_t         Being_Hit;           // 受击信息
    Game_Info_t         Game_Info;           // 对局信息
    Priority_e          Priority;           
    bool                game_begin;            // 对局开始标志
    uint16_t            GimbalScanfTime = 0;
}Ctrl_Info_t;

#pragma pack(1)  // 让编译器按 1 字节对齐
typedef union
{
    struct
    {
        union{
            float emery_offset_angle;
            uint8_t u8[4];
        }Union;
        uint8_t yaw_angle[2];
        uint8_t feed_cmd:1;
        uint8_t yaw_big_turn:1;   
        uint8_t other:6;// 占位符，32+1+7=40 bit=5 字节
    }Struct;
    uint8_t U8[7];
}BigGimbal_Receive_SmallGimbal_Info_t;

typedef union
{
    struct
    {
        uint64_t Yaw_Rangle      :1; // 0: 左，1: 右，2: 正常
        uint64_t Fire_Hot        :4; // 枪管热量值
        uint64_t Shoot_Ready     :1; // 摩擦轮准备开关状态
        uint64_t Shoot_Cmd       :1; // 射击指令
        uint64_t JianLu          :1; // 检录模式：1 手动火控，0 视觉火控
        uint64_t Woring          :1; // 工作状态：1 工作，0 不工作
        uint64_t Can_Fire        :1; // 是否开火
        uint64_t Being_Attack    :1; // 受击后启动大 Yaw 扫描
        uint64_t Navi_Mode       :1; // 导航模式
        uint64_t pre_aim_small_device :1;    // 0x00-不预瞄  0x01-预瞄 开符        
        uint64_t allowance_17mm      :16;  //允许发弹量
        uint64_t Pitch_CH              :11;//11bit
        uint64_t OutPost_Aim_In_Advance:1; // 导航前哨站预瞄模式（会同步改变扫描范围）
        uint64_t vision_manual         :1; // 视觉手动模式：1 手动，0 自动
        uint64_t reload_speed          :16;
        uint64_t manual_single_shot    :1; // 手动单发模式：1 单发，0 连发
        uint64_t robot_1_AgainstHarm :1; //敌方是否无敌 1.英雄
        uint64_t robot_2_AgainstHarm :1; // 2号工程
        uint64_t robot_3_AgainstHarm :1; // 3号步兵
        uint64_t robot_4_AgainstHarm :1; // 4号步兵
        uint64_t robot_7_AgainstHarm :1; // 7号哨兵    
    }Struct;
    uint8_t U8[8];
}BigGimbal_Send_SmallGimbal_Info_t;


typedef union {
  struct {
    uint16_t ch[2];           //0 Dt7 ch2, 1 DT7 ch3
    uint8_t s[2];            // 拨杆开关
    uint8_t yaw_angle[2];       // 小yaw和大yaw的相对角度
  } Struct;
  uint8_t U8[8];              // 总大小 8 字节
} BigGimbal_Send_Chassis_Info_t;

#pragma pack()


// 大 Yaw -> 双云台
/**
 * 1.摩擦轮设定状态
 */

// 双云台 -> 大 Yaw
/**
 * 1.摩擦轮实际状态
 * 2.射击指令
 * 3.请求拖动大 Yaw（锁定敌方车体中心，实现双云台交叉火力）
 */

 typedef enum
{
    Vision,         // 自瞄
    Navigation,      // 导航
    Navi_PreAim_and_SelfDefense
}Gimbal_Mode_e;

typedef enum
{
    Left,
    Normal,
}Yaw_Rangle_e;

namespace BigYaw_Ctrl_n
{


    // 达妙电机封装类
    class DM_Motor_c
    {
        public:
            bool Inited = false;
            bool Debug_4310 = false;// 达妙电机重设零点
            uint32_t InitTime = 0;

            Motor_n::DmMotor_n::DmDriver_c::DM_ModePrame_s *Prame;   // 达妙电机参数指针
            Motor_n::MotorBaseDef_n::Motor_Base_Config_t *MotorConfig; // 达妙电机配置指针

            Motor_n::DmMotor_n::DmDriver_c * motor;     // 达妙电机驱动实例指针
            Motor_n::MotorBaseDef_n::MotorBase_c *base_motor; // 达妙电机基类指针
            Yaw_Rangle_e Yaw_Rangle;
            float Output = 0.0f;        // 电机输出值
            float Zero_Angle = 0.0f;    // 零点角度

            // 大 Yaw 是否有电
            // bool PowerOn = false;
            void Init(void);
            void SendCtrl(void);

            inline void AngleUpdate(float current_value);   // 更新角度
            inline float GetNormalizedRadiance() const;   // const 表示函数不会修改类成员
            inline float GetNormalizedAngle() const;      // 获取归一化角度值，范围约为 -180~180
            inline void InitAngleRangeAndValue(float range_max, float current_value);

        private:
            float Range_Max = 0.0f;                // 最大转动范围
            float Double_Range_Max = 0.0f;         // 两倍最大转动范围
            float Last_Value = 0.0f;               // 上次角度值
            float TargetRelativeAngle = 0.0f;      // 目标相对角度（还需转多少度）
    };

    class BigYaw_Ctrl_c
    {
        public:
            bool Jian_Lu = false;                 // 检录时使用的遥控器模式
            bool Motor_Lock_Encoder = false;        // 电机锁定编码器
            bool Ready = false;                   // 准备
            bool Shoot = false;                   // 射击
            bool Working = false;                 // 大 Yaw 工作状态
            bool Only_Small_Can_Change_flag = false;
            bool YawBigTurn_Cooling = false;
            bool Auto_Turn_Waiting = false;       // 等待受击/全向感知目标到位，期间暂停导航角度累加

            float Target_Angle = 0.0f;
            float Auto_Turn_Target_Angle = 0.0f;  // 最近一次受击/全向感知设置的目标角度
            const float *Actual_Angle;
            float NAVI_Change_Angle = 0.0f;
            float DT7_ChangeYaw_Angle = 0.0f;
            float Scanf_ChangeYaw_Angle = 0.0f;


             /*--- 角度调节灵敏度：通道值拉满时，1s 转动的角度 --*/
            float Navi_gain = 360.0f;
            float Dr16_Yangle_gain = 120.0f;
            float Sanf_Yangle_gain = SCANF_YAW_GAIN;
            /*--- 0 号装甲板编码值 ---*/
            uint16_t Armor_Zero_Encoder = 14500;
            /*--- 0 号装甲板角度值 ---*/
            float Armor_Zero_Angle = 0;


            DM_Motor_c DM_Yaw;                   // 达妙电机实例
            Motor_Calc_c Yaw_Calc;               // 大 Yaw 电机控制计算实例
            BSP_n::DWT_c *Gimbal_Dwt;    // 大 Yaw 专用 DWT 计时器
            user_maths_c User_Maths;             // 自定义数学库实例
            BMI088Heat_c *imu;
            const INS_t* Imu_Data;                       // IMU 数据指针（只读）

            float Position_Error ;                // 位置误差（目标 - 实际）

            Dr16_n::dr16_c *DR16;                     // 底盘遥控器指针
            BSP_n::Fdcan_c *Info_with_Chassis;
            BSP_n::Fdcan_c *Info_with_SmallYaw;
            Forward_data_t Forward_data;
            Ctrl_Info_t    Ctrl_Info;
            BigGimbal_Receive_SmallGimbal_Info_t Receive_SmallGimbal_Info;  // 接收小 Yaw 数据
            BigGimbal_Send_SmallGimbal_Info_t    Send_To_SmallGimbal_Info;  // 发送给小 Yaw 的数据
            BigGimbal_Send_Chassis_Info_t        Send_To_Chassis_Info ;      // 发送给底盘的数据

            Gimbal_Mode_e Mode;
            Closed_Loop_e Closed_Loop;
            Closed_Loop_e Last_Closed_Loop;  // 上次闭环模式，用于切换闭环时重置目标角度

            /*********************** 目前还没实际用过 ****************************/

            int16_t SetSmallYaw_Ready_Speed = 5650; // 小 Yaw 预转速（联调参数）
            SafeTask_c *YawRangle_Offset_Time;     // 收到小 Yaw 偏转后，短时侧向对敌；超时回正
            SafeTask_c *Turn_to_Being_Tracked;     // 收到装甲板受击后转向受击侧，并在计时窗口内屏蔽其他方向受击
            SafeTask_c *YawBigTurn_Cooldown;       // yaw_big_turn 冷却计时
            SafeTask_c *AutoTurn_Timeout;          // 自动转向等待超时，防止导航角度累加被永久暂停

            /*********************** 目前还没实际用过 ****************************/

            void Init();
            void SetWorking(bool State);

            void ChangeAngle(float Change_Yaw);
            void SetGimbalAngle(float Target_Angle);
            void ChangeYawClosedLoop(Closed_Loop_e Set_Closed_Loop);
            bool BeingHitDetection(bool suppress_auto_response,
                                   bool &being_hit_this_cycle);                  //受击检测，返回本周期是否实际转向
            bool OmnidirectionalPerception(bool suppress_auto_response,
                                           bool being_hit_this_cycle);           //全向感知，返回本周期是否实际转向
            void TaskLoop(void);
            void MotorCalc(void);
            void MotorCtrl(void);
            void Send_to_SmallYaw(void);
            void Send_to_Chassis(void);
           


            static BigYaw_Ctrl_c* GetInstance();  // 单例模式，返回类的唯一实例


  

        private:
            BigYaw_Ctrl_c();                 // 私有化构造函数
            ~BigYaw_Ctrl_c();
            // 禁用拷贝构造和赋值运算符
            BigYaw_Ctrl_c(const BigYaw_Ctrl_c&) = delete;
            BigYaw_Ctrl_c& operator=(const BigYaw_Ctrl_c&) = delete;

    };


    void BigYaw_Init(void);

}
    static void  Chassis_Info_Receive_Deal(BSP_n::Fdcan_c *register_instance);




#endif //SENTRYCHASSISTEST_BIGYAW_CTRL_HPP
