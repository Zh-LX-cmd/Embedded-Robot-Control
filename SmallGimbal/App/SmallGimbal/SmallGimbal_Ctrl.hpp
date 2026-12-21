//
// Created by lenovo on 2025/10/6.
//

#ifndef SENTRYCHASSISTEST_SmallGimbal_CTRL_HPP
#define SENTRYCHASSISTEST_SmallGimbal_CTRL_HPP

#include "dm_driver.hpp"
// 安全任务
#include "safe_task.hpp"
#include "Motor_Calc.hpp"
#include "bsp_dwt.hpp"
#include "user_maths.hpp"
#include "Fire.hpp"
#include "BMI088driver.hpp"


namespace SmallGimbal_Ctrl_n
{
    /*--- 角度调节灵敏度，对应的物理意义为通道值拉满1s转多少°---*/        //注释里的是加枪管的重补，现在用的是不加枪管的重补
    #define SCANF_PITCH_GAIN 55.0f

    #define FITTING_COMPENSATE_ANGLE 7.4405f //拟合补偿角度5° (b)
    #define FITTING_COMPENSATE_K 1.2403f      //拟合补偿系数0.8445 (a)

    #define MAX_FIRE_DISTANCE 9.0f  // 最远开火距离9米 
    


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
            uint8_t other:6;//占位符 刚好32+1+7 = 40 = 5个u8
            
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

    #pragma pack()


    typedef struct
    {
        float pitch;
        float yaw;
    } Set_Angle_Info_t;

    typedef enum{
        Encoder,
        Imu
    }Closed_Loop_e;

    typedef struct
    {
        const float *pitch;
        const float *yaw;
    } Actuall_Angle_Info_t;
    typedef struct
    {
        float left;
        float right;
    } YawAngleLimit_t;

    typedef struct
    {
        float Up;
        float Down;
    } PitchAngleLimit_t;

    typedef enum
    {
        Left,
        Normal
    }Yaw_Rangle_e;

    typedef enum
    {
        JianLu,    //检录模式，pitch锁陀螺仪（遥控）   yaw锁编码值（平行）
        Vision,    //自瞄模式，ptich锁陀螺仪（视觉）   yaw锁陀螺仪（视觉）
        Scan,     //扫描模式，pitch锁陀螺仪（扫描）   yaw锁陀螺仪（扫描）
        Keep       //保持模式，pitch锁陀螺仪（扫描）   yaw锁编码值（劈叉）
    }Gimbal_Mode_e;


    //姬吧的哒喵 姬吧的ZN
    class DM_Motor_c
    {
        public:
            bool Inited = false;
            bool Debug_4310 = false;// 达妙重设零点
            uint32_t InitTime = 0;

            Motor_n::DmMotor_n::DmDriver_c::DM_ModePrame_s *Prame;   //达妙电机参数指针
            Motor_n::MotorBaseDef_n::Motor_Base_Config_t *MotorConfig; //达妙电机配置指针

            Motor_n::DmMotor_n::DmDriver_c * motor;     //达妙电机驱动实例指针
            Motor_n::MotorBaseDef_n::MotorBase_c *base_motor; //达妙电机基类指针

            float Output = 0.0f;        //电机输出值

            void Init(void);
            void SendCtrl(void);

            inline void AngleUpdate(float current_value);   //更新角度
            inline float GetNormalizedRadiance() const;   // const 表示函数不会修改类的任何成员变量。
            inline float GetNormalizedAngle() const;      // 获取归一化后的角度值，范围在+-180度之间
            inline void InitAngleRangeAndValue(float range_max, float current_value);
            

        private:
            float Range_Max = 0.0f;                //最大转动范围
            float Double_Range_Max = 0.0f;         //最大转动范围的两倍
            float Last_Value = 0.0f;               //上次的角度
            float TargetRelativeAngle = 0.0f;      //目标相对角度（还需要转多少度）
    };

    class SmallGimbal_Ctrl_c
    {
        public:
            // bool Jian_Lu = false;                 //检录时用，遥控器模式
            bool Working = false;                 //大yaw工作状态

            // bool ShootReady = false;
            bool ShootCmd = false;

            Fire_c Fire;
            DM_Motor_c Pitch;                   //达妙电机实例
            Motor_n::DjiMotor_n::DjiDriver_c *Yaw;
            Motor_n::MotorBaseDef_n::MotorBase_c *Yaw_Base; //达妙电机基类指针
            Motor_n::MotorBaseDef_n::Motor_Base_Config_t *Yaw_Config;   //Yaw电机配置

            float yaw_speedfeedforward_gain = 1.0;       //基于视觉yaw角速度的速度前馈增益
            float yaw_accelerationfeedforward_gain = 60.0;      //基于视觉yaw角加速度的加速度前馈增益
            float pitch_speedfeedforward_gain = 1.0;      //基于视觉pitch角速度的速度前馈增益
            float pitch_accelerationfeedforward_gain = 0.012;      //基于视觉pitch角加速度的加速度前馈增益
            float fire_scatter_err = 0.0f;                       // 散布补偿角（单位：deg），调大收紧开火窗口
            float yaw_speedfeedforward;            //基于视觉yaw角速度的速度前馈值
            float yaw_accelerationfeedforward;       //基于视觉yaw角加速度的加速度前馈值
            float pitch_speedfeedforward;          //基于视觉pitch角速度的速度前馈
            float pitch_accelerationfeedforward;       //基于视觉pitch角加速度的加速度前馈值

            BMI088Heat_c *imu;
            const INS_t* Imu_Data;                       //IMU数据指针（只读）

            SafeTask_c *Have_Visual_Com;
            SafeTask_c *Have_Pitch_Ch;

            float YAW_Lock_angle = 0;
            float YAW_Init_angle = 0;
            uint64_t YAW_Scanf_Keep_ecd = 1500;
            int16_t PitchCH = 0;
            float Zero_Angle = 0.0f;
            float reload_speed = 0.0f;
           
            Set_Angle_Info_t CtrlSetAngle;      //控制设定角度 范围-180° ~ 180°
            Set_Angle_Info_t SetAngle;          //实际设定角度 范围-180° ~ 180°
            Actuall_Angle_Info_t ActuallAngle;  //实际角度 范围-180° ~ 180°

            YawAngleLimit_t SmallYawCanChangeRange; // 小yaw距离左右限位范围
            YawAngleLimit_t SmallYawAngleLimit_Left_Emery;     // 小yaw左右限位编码值
            YawAngleLimit_t SmallYawAngleLimit_Right_Emery;     // 小yaw左右限位编码值
            YawAngleLimit_t SmallYawAngleLimit_NoEmery;     // 小yaw左右限位编码值
            YawAngleLimit_t YawAngleLimit;
            Yaw_Rangle_e    Yaw_Rangle;

            PitchAngleLimit_t PitchMotorAngleLimit;
            PitchAngleLimit_t PitchAngleLimit;
            PitchAngleLimit_t PitchCanChangeRange;
            PitchAngleLimit_t PitchEncoderAngleLimit;

            Closed_Loop_e Closed_Loop_Yaw;
            Closed_Loop_e Closed_Loop_Pitch;

            Closed_Loop_e Last_Closed_Loop_Pitch;

            user_maths_c User_Maths;             //自定义数学库实例

            BSP_n::Can_c *Info_Exchange;
            BigGimbal_Receive_SmallGimbal_Info_t Send_To_Big_Info;
            BigGimbal_Send_SmallGimbal_Info_t    Receive_Big_Info;

            Gimbal_Mode_e Mode = Scan;
            Gimbal_Mode_e Last_Mode ;
            Yaw_Rangle_e  Scanf_Rangle = Normal;
            BSP_n::DWT_c *GimbalTask_delay;

            /*拍视频用到的时间*/
            float start_time;
            float Last_ms;
            float now_ms;


            float Yaw_Position_Error ;                //位置误差指针  目标-实际
            float Pitch_Position_Error ;              //位置误差指针  目标-实际
           
            float Actuall_Pitch;
            float yaw_zero_offset = 0.0f;            // yaw 零点记录值
            float corrected_yaw = 0.0f;              // 以零点修正后的 yaw

            void Init();
            void SetWorking(bool State);
            void Limit_Calibration_Blocking(void);
            void ChangeAngle(float ChangePitch, float ChangeYaw);
            void SetGimbalAngle(float SetPitch, float SetYaw);
            void YawAngle_Range_Deal(void);
            void PitchAngle_Rang_Deal(void);
            void CalcSmallYawCanChangeRange(void);
            void SmallYawSetAngleLimit(void);
            void Calc_BigYaw_angle_close_with_emery(void);
            void SetLockAngle(float angle);
            void Send_to_BigYaw(void);
            void ChangeYawClosedLoop(Closed_Loop_e Set_Closed_Loop_Yaw);
            void ChangePitchClosedLoop(Closed_Loop_e Set_Closed_Loop_Pitch);
            void ChangleLimitAngle(Yaw_Rangle_e SetRangle_e);
            float CalcGravityCompensation();
            void CalcMinorDeviceDynamicFireWindow(float &yaw_limit, float &pitch_limit) const;
            void CalcArmorDynamicFireWindow(float &yaw_limit, float &pitch_limit) const;
            float YawSpeedFeedforwardVis(float velocity_vis);
            float YawAccelerationFeedforwardVis(float acceleration_vis);
            float PitchSpeedFeedforwardVis(float velocity_vis);
            float PitchAccelerationFeedforwardVis(float acceleration_vis);
            void UpdateFireTimeFlag();
            void TaskLoop(void);
            void MotorCalc(void);
            void MotorCtrl(void);
            static SmallGimbal_Ctrl_c* GetInstance();     //单例模式，返回类的唯一实例
        private:
            SmallGimbal_Ctrl_c();                 //私有化构造函数
            ~SmallGimbal_Ctrl_c();
            // 禁用拷贝构造和赋值运算符
            SmallGimbal_Ctrl_c(const SmallGimbal_Ctrl_c&) = delete;
            SmallGimbal_Ctrl_c& operator=(const SmallGimbal_Ctrl_c&) = delete;

    };


    void SmallGimbal_Init(void);

}





#endif //SENTRYCHASSISTEST_SmallGimbal_CTRL_HPP
