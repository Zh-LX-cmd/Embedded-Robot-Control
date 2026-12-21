//
// Created by lenovo on 2025/9/9.
//

#include "Chassis_Ctrl.hpp"
#include "Chassis_Config.hpp"
#include "Chassis_Behavior.hpp"
#include "power_ctrl_noRLS.hpp"
#include "dr16_config.hpp"
#include "stm32h7xx_hal_gpio.h"


/*PID参数设置**********************************************************/
// 3508电机的PI参数
float p_drive[4] = {12, 12, 12, 12};
float i_drive_follow[4] = {0.04, 0.04, 0.04, 0.04};
float i_drive[4] = {0.5, 0.5, 0.5, 0.5};
/// 最大积分值,越小积得越快
float max_I_dr[4] = {4000, 4000, 4000, 4000};
// 6220电机的PI参数
//  ----------------------------->>>角度环   反馈值单位度
float p_rudder_A[4] = {4,3, 3, 2.5};
float i_rudder_A[4] = {0.25, 0.2, 0.2, 0.1};
float d_rudder_A[4] = {45.0f, 30.0f, 33.0f, 25.0f};
float max_Output_A[4] = {70,70,70,70};
/// 最大积分值,越小积得越快
float max_I_ru[4] = {100, 100, 100, 150};
// ----------------------------->>>速度环   反馈值单位RPM
float p_rudder_S[4] = {0.020, 0.020, 0.020, 0.020};
float i_rudder_S[4] = {0.0, 0.00, 0.00, 0.00};
float d_rudder_S[4] = {0.0, 0.0, 0.0, 0.0};
float fa_rudder_S[4] = {0.0f, 0.0f, 0.0f, 0.0f}; //前馈KFA系数
float fb_rudder_S[4] = {0.0f, 0.0f, 0.0f, 0.0f}; //前馈KFB系数

float max_I_S[4] = {1200, 1000, 1000, 1000};

// float p_rudder_A[4] = {2.4,2.5, 2.3, 2};
// float i_rudder_A[4] = {0 ,0.4, 0.4, 0.4};
// float d_rudder_A[4] = {22.0f, 15.0f, 12.0f, 13.0f};
// float max_Output_A[4] = {50,50,50,50};
// /// 最大积分值,越小积得越快
// float max_I_ru[4] = {50, 50, 50, 50};
// // ----------------------------->>>速度环   反馈值单位RPM
// float p_rudder_S[4] = {0.03, 0.02, 0.02, 0.02};
// float i_rudder_S[4] = {0.0, 0.00, 0.00, 0.00};
// float d_rudder_S[4] = {0.02, 0.022, 0.022, 0.01};
// float fa_rudder_S[4] = {0.0f, 0.0f, 0.0f, 0.0f}; //前馈KFA系数
// float fb_rudder_S[4] = {0.0f, 0.0f, 0.0f, 0.0f}; //前馈KFB系数

// float max_I_S[4] = {1200, 1000, 1000, 1000};

// //  ----------------------------->>>角度环 反馈值单位弧度
// float p_rudder_A[4] = {15, 1, 1, 1};
// float i_rudder_A[4] = {0, 0, 0, 0};
// float d_rudder_A[4] = {0.0f, 0.0f, 0.0f, 0.0f};
// /// 最大积分值,越小积得越快
// float max_I_ru[4] = {0, 0, 0, 0};
// // ----------------------------->>>速度环 反馈值单位弧度每秒
// float p_rudder_S[4] = {0.03, 0, 0.0, 0.0};
// float i_rudder_S[4] = {0, 0, 0, 0};
// float d_rudder_S[4] = {0.0, 0.0, 0.0, 0.0};
// // ----------------------------->>>自锁环
// float p_rudder_Lock[4] = {0, 0, 0, 0};
// float i_rudder_Lock[4] = {0, 0, 0, 0};
/**********************************************************PID参数设置*/


float Calculate_Count = 0.0f; //用于计算底盘电机转速的变量
float Transmit_Count = 0.0f; //用于计算底盘电机发送频率的变量

static uint16_t debug = 0;
Forward_data_t Forward_data_id1 = {0};
Forward_data_t Forward_data_id0 = {0}; 	 	



/**
* @brief 将电机转速从RPM转换为角速度（rad/s）
*/
static float rpm2av(float rpm) { return rpm * static_cast<float>(M_PI) / 30.0f; }





namespace Chassis_Ctrl_n
{

    /// @brief 用于底盘的FDCAN双板通信,处理云台发回来的数据
    /// @param register_instance
    void fdcan_to_gimbal_callback(BSP_n::Fdcan_c *register_instance)
    {
        Chassis_Ctrl_c * chassis_instance = Chassis_Ctrl_c::GetInstance();

        memcpy(chassis_instance->Receive_BigGimbal_Info.u8 , register_instance->rx_buff_, 8);
        chassis_instance->Chassis_Info.Struct.ch[0] = chassis_instance->Receive_BigGimbal_Info.Struct.ch[0] - 660;
        chassis_instance->Chassis_Info.Struct.ch[1] = chassis_instance->Receive_BigGimbal_Info.Struct.ch[1] - 660;

        chassis_instance->Chassis_Info.Struct.s[0] = chassis_instance->Receive_BigGimbal_Info.Struct.s[0];
        chassis_instance->Chassis_Info.Struct.s[1] = chassis_instance->Receive_BigGimbal_Info.Struct.s[1];

        chassis_instance->Chassis_Info_Online->Online();
        chassis_instance->chassis_info_is_online = true;

    }

    void Chassis_Info_Disconnet()
    {
        Chassis_Ctrl_c::GetInstance()->chassis_info_is_online = false;
    }




    /**
     * @brief 发送达妙电机MIT模式控制
     * @param motor 电机指针
     * @param Zero_Adjust 零点校准标志位指针  防止勿进导致零点改变，建议用的时候再取消注释
     */
    void DMmotorSendCtrl(Motor_n::DmMotor_n::DmDriver_c *motor, bool *Zero_Adjust)
    {
        // if (*Zero_Adjust)  
        // {
        //     *Zero_Adjust = false;
        //     motor->DmMotorStateSet(Motor_n::DmMotor_n::DmDriver_c::DM_CMD_ZERO_POSITION);
        // }
        
        motor->Transmit(1.0f);
    }


    /**
     * @brief 获取底盘控制类的唯一实例
     * @return 底盘控制类指针
     * @note 单例在cpp里写会在此处创建，如果写在类里会在第一调用的地方出现，如果第一次调用时在中断或者回调里会出现问题，导致程序卡死
     */
    Chassis_Ctrl_c* Chassis_Ctrl_c::GetInstance()     //单例模式，返回类的唯一实例
    {
        static Chassis_Ctrl_c instance;
        return &instance;
    }


    /* 函数定义    ---------------------------------------------------------------------------------------------------------*/
    /***********************************************************************************************************************
     * @brief 底盘类构造函数
     *
     * @note 无
     **********************************************************************************************************************/
    Chassis_Ctrl_c::Chassis_Ctrl_c()
    {
        AGV_Drive_Motor[LF] = nullptr;
        AGV_Drive_Motor[LB] = nullptr;
        AGV_Drive_Motor[RB] = nullptr;
        AGV_Drive_Motor[RF] = nullptr;

        AGV_Rudder_Motor[LF] = nullptr;
        AGV_Rudder_Motor[LB] = nullptr;
        AGV_Rudder_Motor[RB] = nullptr;
        AGV_Rudder_Motor[RF] = nullptr;

        DR16 = nullptr;
        Referee = nullptr;
        DM_Yaw = nullptr;

        navi_data.control.speed_x = 0.0f;
        navi_data.control.speed_y = 0.0f;
        navi_data.control.speed_rz = 0.0f;
        navi_data.control.chassis_mode = 0x00;;
        navi_data.control.priority = 0x00;
        navi_data.path.intention = 0x00;

    }

    /***********************************************************************************************************************
     * @brief 底盘类析构函数
     *
     * @note 写着玩的
     **********************************************************************************************************************/

    Chassis_Ctrl_c::~Chassis_Ctrl_c()
    {
        delete AGV_Drive_Motor[LF];
        delete AGV_Drive_Motor[LB];
        delete AGV_Drive_Motor[RB];
        delete AGV_Drive_Motor[RF];

        delete AGV_Rudder_Motor[LF];
        delete AGV_Rudder_Motor[LB];
        delete AGV_Rudder_Motor[RB];
        delete AGV_Rudder_Motor[RF];

        delete DR16;
        delete Referee;
    }
    /***********************************************************************************************************************
     * @brief 底盘初始化函数
     **********************************************************************************************************************/
    void Chassis_Ctrl_c::Init()
    {
        /*底盘通用参数指针*/
        M3508_Config = GetM3508ConfigPtr();
        DM6220_Config = GetDM6220ConfigPtr();
        DM6220_Parm = GetDM6220PramePtr();

        /*遥控器X，Y方向速度的换算指针获取*/
        SpeedX_Parm = GetChassisSpeedX();
        SpeedY_Parm = GetChassisSpeedY();
        Follow_Gimbal_Parm = GetChassisFollowGimbal();

        /*创建X Y 底盘跟随云台的PID类*/
        Chassis_SpeedX = new alg_n::PID_c(*SpeedX_Parm);
        Chassis_SpeedY = new alg_n::PID_c(*SpeedY_Parm);
        Chassis_Follow_Gimal = new alg_n::PID_c(*Follow_Gimbal_Parm);

        // /*板间通信*/
        fdcan_to_gimbal = new BSP_n::Fdcan_c(&hfdcan3, 0x01, 0x02, FDCAN_STANDARD_ID, fdcan_to_gimbal_callback);
        Chassis_Info_Online = new SafeTask_c("Chassis_Info", 100, Chassis_Info_Disconnet,nullptr);
        /*底盘控制指针*/
        DR16 = Dr16_n::dr16_c::GetInstance();
        Referee = Referee_n::referee_c::GetInstance();
        DM_Yaw = DM_Motor_c::GetInstance();
        dwt_time_referee = BSP_n::DWT_c::Get_DwtInstance(); // 定时器

        /* 设置电调ID */
        M3508_Config->can_init_config.tx_id= 1;
        AGV_Drive_Motor[LF] = new Motor_n::DjiMotor_n::DjiDriver_c(*M3508_Config);
        M3508_Config->can_init_config.tx_id = 2;
        AGV_Drive_Motor[LB] = new Motor_n::DjiMotor_n::DjiDriver_c(*M3508_Config);
        M3508_Config->can_init_config.tx_id = 3;
        AGV_Drive_Motor[RB] = new Motor_n::DjiMotor_n::DjiDriver_c(*M3508_Config);
        M3508_Config->can_init_config.tx_id = 4;
        AGV_Drive_Motor[RF] = new Motor_n::DjiMotor_n::DjiDriver_c(*M3508_Config);

        DM6220_Config->can_init_config.tx_id = 0x4C;
        DM6220_Config->can_init_config.rx_id = 0x4D;
        AGV_Rudder_Motor[LF] = new Motor_n::DmMotor_n::DmDriver_c(*DM6220_Config ,*DM6220_Parm);
        DM6220_Config->can_init_config.tx_id = 0x2C;
        DM6220_Config->can_init_config.rx_id = 0x2D;
        AGV_Rudder_Motor[LB] = new Motor_n::DmMotor_n::DmDriver_c(*DM6220_Config,*DM6220_Parm);
        DM6220_Config->can_init_config.tx_id = 0x3C;
        DM6220_Config->can_init_config.rx_id = 0x3D;
        AGV_Rudder_Motor[RB] = new Motor_n::DmMotor_n::DmDriver_c(*DM6220_Config,*DM6220_Parm);
        DM6220_Config->can_init_config.tx_id = 0x1C;
        DM6220_Config->can_init_config.rx_id = 0x1D;
        AGV_Rudder_Motor[RF] = new Motor_n::DmMotor_n::DmDriver_c(*DM6220_Config,*DM6220_Parm);

        /*轮电机的PID参数设置*/
        for (int i = 0; i < 4; i++)
        {
            AGV_Drive_Motor[i]->motor_controller_.speed_PID->GetMeasure()->Kp = p_drive[i];
            AGV_Drive_Motor[i]->motor_controller_.speed_PID->GetMeasure()->Ki = i_drive[i];
            AGV_Drive_Motor[i]->motor_controller_.speed_PID->GetMeasure()->Kd = 0;
            AGV_Drive_Motor[i]->motor_controller_.speed_PID->GetMeasure()->max_Ierror = max_I_dr[i];
        }

        /*舵电机的PID参数设置*/
        for (int i = 0; i < 4; i++)
        {
            // --------------------------------------------------------------------------->>>>>角度环
            AGV_Rudder_Motor[i]->motor_controller_.angle_PID->GetMeasure()->Kp = p_rudder_A[i];
            AGV_Rudder_Motor[i]->motor_controller_.angle_PID->GetMeasure()->Ki = i_rudder_A[i];
            AGV_Rudder_Motor[i]->motor_controller_.angle_PID->GetMeasure()->Kd = d_rudder_A[i];
            AGV_Rudder_Motor[i]->motor_controller_.angle_PID->GetMeasure()->max_Ierror = max_I_ru[i];
            // --------------------------------------------------------------------------->>>>>速度环
            AGV_Rudder_Motor[i]->motor_controller_.speed_PID->GetMeasure()->Kp = p_rudder_S[i];
            AGV_Rudder_Motor[i]->motor_controller_.speed_PID->GetMeasure()->Ki = i_rudder_S[i];
            AGV_Rudder_Motor[i]->motor_controller_.speed_PID->GetMeasure()->Kd = d_rudder_S[i];
             AGV_Rudder_Motor[i]->motor_controller_.speed_PID->GetMeasure()->max_Ierror = max_I_S[i];
            AGV_Rudder_Motor[i]->motor_controller_.speed_PID->GetMeasure()->Kfa = fa_rudder_S[i];
            AGV_Rudder_Motor[i]->motor_controller_.speed_PID->GetMeasure()->Kfb = fb_rudder_S[i];
        }

        for(int i=0;i<4;i++)
        {
            /*轮电机*/
            AGV_Drive_Motor[i]->motor_controller_.SetSpeedFeedbackPtr(&AGV_Drive_Motor[i]->motor_data_.motor_raw_data.feedback_speed);  //设置速度反馈指针
            AGV_Drive_Motor[i]->motor_controller_.SetAngleFeedbackPtr(&AGV_Drive_Motor[i]->motor_data_.motor_processed_data.total_ecd);  //设置角度反馈指针
            /*舵电机*/
            AGV_Rudder_Motor[i]->motor_controller_.SetSpeedFeedbackPtr(&AGV_Rudder_Motor[i]->motor_data_.motor_raw_data.feedback_speed);  //设置速度反馈指针
            AGV_Rudder_Motor[i]->motor_controller_.SetAngleFeedbackPtr(&SelfLock_0Angle[i]);  //设置角度反馈指针
            // AGV_Rudder_Motor[i]->motor_controller_.SetSpeedFeedbackPtr(&Rad_Per_Second[i]);  //设置速度反馈指针
            // AGV_Rudder_Motor[i]->motor_controller_.SetAngleFeedbackPtr(&AGV_Rudder_Motor[i]->motor_data_.motor_raw_data.position);  //设置角度反馈指针

        }

         for(uint8_t i=0;i<MotorsPerWheelGroup;i++)
        {
            Drive_Motor[i] = &AGV_Drive_Motor[i]->get_base();
            Rudder_Motor[i] = &AGV_Rudder_Motor[i]->get_base();
        }

        /*飞机是否起飞*/
        is_fly = get_Aerial_robot_state();

        /*电机使能*/
        AGV_Behavior_n::ChassisMotorEnable();

        /*DR16初始化*/
        DR16->Dr16Init();
        /*裁判系统初始化*/
        Referee->RefereeInit();
        /*大YAW电机初始化用于计算云台与底盘之间的差角*/
        DM_Yaw->Init();

        /* ----------------------- 功率控制初始化 ------------------------------------------------- */
        std::vector<const Motor_n::MotorBaseDef_n::MotorBase_c*> motor_ = {
        &AGV_Drive_Motor[0]->get_base(), &AGV_Drive_Motor[1]->get_base(), &AGV_Drive_Motor[2]->get_base(), &AGV_Drive_Motor[3]->get_base(),
        &AGV_Rudder_Motor[0]->get_base(), &AGV_Rudder_Motor[1]->get_base(), &AGV_Rudder_Motor[2]->get_base(), &AGV_Rudder_Motor[3]->get_base()};
        std::vector<std::array<float,6>> k_list = {
        {0.958767175, 19.1773325768, -0.000410903760641, 1.190481312524, 367.716261875, 0.000072887900709},
        {0.958767175, 19.1773325768, -0.000410903760641, 1.190481312524, 367.716261875, 0.000072887900709},
        {0.958767175, 19.1773325768, -0.000410903760641, 1.190481312524, 367.716261875, 0.000072887900709},
        {0.958767175, 19.1773325768, -0.000410903760641, 1.190481312524, 367.716261875, 0.000072887900709},
        {1.213252425, -0.162637535733, 0.00054054735969, 1.12288256112, -8.97381891926, 0.00215630780016},
        {1.213252425, -0.162637535733, 0.00054054735969, 1.12288256112, -8.97381891926, 0.00215630780016},
        {1.213252425, -0.162637535733, 0.00054054735969, 1.12288256112, -8.97381891926, 0.00215630780016},
        {1.213252425, -0.162637535733, 0.00054054735969, 1.12288256112, -8.97381891926, 0.00215630780016}};   
        Motors motors_(motor_, k_list);
        // motors_.Set(0, wheel_motors_[0], k_list[0].data());            
        // motors_.Set(1, wheel_motors_[1], k_list[1].data());
        // ......
        power_ctrl_tool_ = PowerCtrl_c::GetInstance();
        power_ctrl_tool_->Init(motors_);

    }

    /* 用户层函数-------------------------------------------------------------------------------------------------*/
    /*初始化封装*/
    void ChassisInit(void)
    {
        Chassis_Ctrl_c::GetInstance()->Init();
    }

    /**
     * 底盘模式选择
     * @note 该函数需要在底盘控制任务中调用
     *       该函数会根据遥控器的开关位置选择底盘的工作模式
     *       该函数会调用SwitchChassisMode函数进行模式切换
     */
    void ChassisBehaviorChoose()
    {

        static Chassis_Behavior_e Behavior;
        //赋值此单例指针，为了不用一直调用GetInstance函数
        Chassis_Ctrl_c* chassis_instance = Chassis_Ctrl_c::GetInstance();
        /*手柄----------------------------------------------------------------------------- */

        if(chassis_instance->Chassis_Info.Struct.s[0] == DT7_SW_MID && chassis_instance->Chassis_Info.Struct.s[1] == DT7_SW_UP) // 只有s1为中位且s2为上位时才会进入遥控器模式，锁电机角度
        {
            chassis_instance->Chassis_SpeedX->GetMeasure()->Kp = CHASSIS_RC_PSEED_KP;
            chassis_instance->Chassis_SpeedY->GetMeasure()->Kp = CHASSIS_RC_PSEED_KP;
            Behavior = Chassis_Omni_Move;       //全向移动 
        }
        else if(chassis_instance->Chassis_Info.Struct.s[1] == DT7_SW_MID) // 只要s2为中位时就会进入导航视觉模式
        {
            Behavior = AGV_Behavior_n::F_Visual_Navigation_Mode();
        }
        else if(chassis_instance->Chassis_Info.Struct.s[0] == DT7_SW_MID && chassis_instance->Chassis_Info.Struct.s[1] == DT7_SW_DOWN) // 只有s1为中位且s2为下位时才会进入无力
        {
            Behavior = Chassis_Zero_Force;
        }
        else if(chassis_instance->Chassis_Info.Struct.s[0] == DT7_SW_UP && chassis_instance->Chassis_Info.Struct.s[1] == DT7_SW_UP) // 只有s1为上位且s2为中位时才会进入底盘跟随
        {
            chassis_instance->Chassis_SpeedX->GetMeasure()->Kp = CHASSIS_RC_PSEED_KP;
            chassis_instance->Chassis_SpeedY->GetMeasure()->Kp = CHASSIS_RC_PSEED_KP;
            Behavior = Chassis_Follow;           //底盘跟随云台
        }
        else if(chassis_instance->Chassis_Info.Struct.s[0] == DT7_SW_DOWN && chassis_instance->Chassis_Info.Struct.s[1] == DT7_SW_UP) // 只有s1为下位且s2为中位时才会进入小陀螺
        {
            chassis_instance->Chassis_SpeedX->GetMeasure()->Kp = CHASSIS_RC_PSEED_KP;
            chassis_instance->Chassis_SpeedY->GetMeasure()->Kp = CHASSIS_RC_PSEED_KP;
            Behavior = Chassis_Gyro_Spin;       //小陀螺
        }
        else 
        {
            Behavior = Chassis_Zero_Force;       //无力模式
        }
        

        // 防止拨杆拨到一点点，让哨兵乱撞，只有s1为中位且s2为上位时才会触发底盘自锁
        if ((((user_abs(chassis_instance->Chassis_Info.Struct.ch[0])) < 5) && ((user_abs(chassis_instance->Chassis_Info.Struct.ch[1])) < 5) &&
                 (chassis_instance->Chassis_Info.Struct.s[0] != DT7_SW_UP) && (chassis_instance->Chassis_Info.Struct.s[0] != DT7_SW_DOWN) && (chassis_instance->Chassis_Info.Struct.s[1]!= DT7_SW_MID) &&
                 (chassis_instance->Chassis_Info.Struct.s[1]!= DT7_SW_DOWN) &&
                 ((user_abs(chassis_instance->AGV_Drive_Motor[LF]->motor_data_.motor_raw_data.feedback_speed) + user_abs(chassis_instance->AGV_Drive_Motor[LB]->motor_data_.motor_raw_data.feedback_speed) + user_abs(chassis_instance->AGV_Drive_Motor[RB]->motor_data_.motor_raw_data.feedback_speed) + user_abs(chassis_instance->AGV_Drive_Motor[RF]->motor_data_.motor_raw_data.feedback_speed)) < 7500)))
        {
            Behavior = Chassis_Position_Lock; // 底盘自锁
        }
        // 遥控器失联
        if (chassis_instance->chassis_info_is_online == false || chassis_instance->Chassis_Info.Struct.s[0] == 0 || chassis_instance->Chassis_Info.Struct.s[1] == 0 ) //遥控器失联直接无力
        {
            Behavior = Chassis_Zero_Force;
        }

        chassis_instance->rs2_state = chassis_instance->Chassis_Info.Struct.s[1]; // 更新右侧拨杆值

        // 进行模式切换
        SwitchChassisMode(Behavior);
    }

    /**
     * 底盘模式切换
     * @note 该函数会根据传入的模式参数进行模式切换
     *       该函数会根据不同的模式进行不同的初始化操作
     *       该函数会调用ChassisModeChangeClearPid函数清除PID数据
     *       该函数会根据不同的模式设置不同的PID参数
     *       该函数会根据不同的模式设置不同的电机状态
     */
    void SwitchChassisMode(Chassis_Behavior_e behavior)
    {
        
        if (behavior == Chassis_Position_Lock)     //如果底盘现在要自锁
        {  
            
            if(!Chassis_Ctrl_c::GetInstance()->AngleLockChanged)
            {
                /*3508 自锁最外层变换并添加角度环   6020 位置环的反馈设置为0度，目标角度是差角，实际值直接是0  */
                for (int i = 0; i < 4; i++)
                {
                    Chassis_Ctrl_c::GetInstance()->AGV_Drive_Motor[i]->DjiMotorSelfLock();
                }
                for(uint8_t i = 0; i < MotorsPerWheelGroup; i++)
                {
                    Chassis_Ctrl_c::GetInstance()->SelfLock_TargetAngle[i] = Chassis_Ctrl_c::GetInstance()->AGV_Rudder_Motor[i]->motor_data_.motor_processed_data.relative_angle;
                }
                AGV_Behavior_n::ChassisDM6220SelfLock();
                AGV_Behavior_n::ChassisModeChangeClearPid();  // 清除PID数据
                Chassis_Ctrl_c::GetInstance()->AngleLockChanged = true;
            }
            for(uint8_t i = 0; i < MotorsPerWheelGroup; i++)
            {
                Chassis_Ctrl_c::GetInstance()->SelfLockError[i] = Chassis_Ctrl_c::GetInstance()->math.float_min_distance(
                                            Chassis_Ctrl_c::GetInstance()->SelfLock_TargetAngle[i],
                                            Chassis_Ctrl_c::GetInstance()->AGV_Rudder_Motor[i]->motor_data_.motor_processed_data.relative_angle,
                                            0.0f,360.0f); 
                Chassis_Ctrl_c::GetInstance()->Target_Parameters[i].Wheel_Angle = Chassis_Ctrl_c::GetInstance()->SelfLockError[i];
            }
        }
        if (behavior != Chassis_Ctrl_c::GetInstance()->Rc_Behavior)   //如果这次的底盘模式和哨兵现在执行的模式不一样
        {
            /*-------------------------清楚PID里的残存数据-----------------------------*/
            AGV_Behavior_n::ChassisModeChangeClearPid();  // 清除PID数据  
            //之前是自锁要解锁
            if (Chassis_Ctrl_c::GetInstance()->Rc_Behavior ==Chassis_Position_Lock)
            {
                /*3508 删除角度环、取消自锁，设置状态为Enable   6020 位置环反馈设置成NONE_FEED  */
                Chassis_Ctrl_c::GetInstance()->AngleLockChanged = false;
                for (int i = 0; i < 4; i++)
                {
                    Chassis_Ctrl_c::GetInstance()->AGV_Drive_Motor[i]->DjiMotorClearSelfLock();
                }
            }

            //之前是跟随，加上移动模式下的i drive
            if (Chassis_Ctrl_c::GetInstance()->Rc_Behavior == Chassis_Follow)
            {
                for (int i = 0; i < 4; i++)
                {
                    Chassis_Ctrl_c::GetInstance()->AGV_Drive_Motor[i]->motor_controller_.speed_PID->GetMeasure()->Ki = i_drive[i];
                }
            }

            //现在切换成跟随模式，加上跟随轮电机积分
            if (behavior ==Chassis_Follow)
            {
                for (int i = 0; i < 4; i++)
                {
                    Chassis_Ctrl_c::GetInstance()->AGV_Drive_Motor[i]->motor_controller_.speed_PID->GetMeasure()->Ki = i_drive_follow[i];
                }
            }

            if(Chassis_Ctrl_c::GetInstance()->Rc_Behavior == Chassis_Zero_Force)
            {
                AGV_Behavior_n::ChassisMotorEnable(); // 从无力切换到其他模式时重新使能电机
            }
            Chassis_Ctrl_c::GetInstance()->Rc_Behavior = behavior;
        }

        // 死亡清除积分
        if (Chassis_Ctrl_c::GetInstance()->Referee->referee_data_.Robot_Status.current_hp == 0 &&Chassis_Ctrl_c::GetInstance()->Referee->is_online_re_== true )
        {
            AGV_Behavior_n::ChassisModeChangeClearPid();  // 清除PID数据
        }
    }

    /**
     * 底盘模式计算
     * @note 该函数需要在底盘控制任务中调用
     *       该函数会根据当前的底盘模式进行不同的计算操作
     *       该函数会调用ChassisSpeedPidCalculate函数进行速度计算
     *       该函数会根据不同的模式调用不同的行为函数
     *       该函数会将计算得到的目标速度和角度发送给电机
     */
    void ChassisModeCalculation()
    {
        AGV_Behavior_n ::EnableChassisDM6220Staggered();
        
        //传入遥控器模式或导航模式下的速度值，不会同时出现
        if (Chassis_Ctrl_c::GetInstance()->Chassis_Info.Struct.s[1] == DT7_SW_MID)   //导航模式
        {
            Chassis_Ctrl_c::GetInstance()->Chassis_Rc_x =   static_cast<float>(Chassis_Ctrl_c::GetInstance()->navi_data.control.speed_y) ; // 导航 -660~660  左右
            Chassis_Ctrl_c::GetInstance()->Chassis_Rc_y =   static_cast<float>(Chassis_Ctrl_c::GetInstance()->navi_data.control.speed_x) ; // 导航 -660~660 前后
        }
        else    //遥控器模式
        {
            Chassis_Ctrl_c::GetInstance()->Chassis_Rc_x =  -static_cast<float>(Chassis_Ctrl_c::GetInstance()->Chassis_Info.Struct.ch[0]) ; // 遥控 -660~660  左右
            Chassis_Ctrl_c::GetInstance()->Chassis_Rc_y =  static_cast<float>(Chassis_Ctrl_c::GetInstance()->Chassis_Info.Struct.ch[1]) ; // 遥控 -660~660 前后
        }
        user_value_limit(Chassis_Ctrl_c::GetInstance()->Chassis_Rc_x, -660.0f, 660.0f);     //-660~660 前后
        user_value_limit(Chassis_Ctrl_c::GetInstance()->Chassis_Rc_y, -660.0f, 660.0f);

        AGV_Behavior_n::ChassisSpeedPidCalculate();    //转换为转子的速度
        switch (Chassis_Ctrl_c::GetInstance()->Rc_Behavior)
        {
            case Chassis_Zero_Force:
                AGV_Behavior_n::F_Chassis_Zero_Force();
                break;
            case Chassis_Omni_Move:
                AGV_Behavior_n::F_Chassis_Omni_Move();
                break;
            case Chassis_High_Spin:
                AGV_Behavior_n::F_Chassis_High_Spin();
                break;
            case Chassis_Gyro_Spin:
                AGV_Behavior_n::F_Chassis_Gyro_Spin();
                break;
            case Chassis_Follow:
                AGV_Behavior_n::F_Chassis_Follow();
                break;
            case Chassis_Normal_Bit:
                AGV_Behavior_n::F_Chassis_Normal_Bit();
                break;
            case Chassis_NAVI_Ctrl:      //导航控制底盘
                AGV_Behavior_n::F_Chassis_NAVI_Ctrl();
                break;
            default:
                break;
        }
     
        for (int i = 0; i < 4; i++)
        {
            Chassis_Ctrl_c::GetInstance()->AGV_Drive_Motor[i]->DjiMotorSetRef( Chassis_Ctrl_c::GetInstance()->Target_Parameters[i].Vh);
        }

        // 由轮驱+舵向共8个电机反馈，反推当前底盘速度
        AGV_Behavior_n::ChassisForwardKinematicsCalc();

    }

    void ChassisDMControl()
    {
        for (int i = 0; i < 4; i++)
        {
            if( Chassis_Ctrl_c::GetInstance()->AGV_Rudder_Motor[i]->motor_working_status_ != Motor_n::MotorBaseDef_n::Motor_Working_Status_euc::MOTOR_STOP)
            {
              
                Chassis_Ctrl_c::GetInstance()->Rudder_Motor_Output[i] = Chassis_Ctrl_c::GetInstance()->AGV_Rudder_Motor[i]->PIDCalculate(&Chassis_Ctrl_c::GetInstance()->Target_Parameters[i].Wheel_Angle);
                Chassis_Ctrl_c::GetInstance()->AGV_Rudder_Motor[i]->SetMITData(0,0,0,0,Chassis_Ctrl_c::GetInstance()->Rudder_Motor_Output[i]);
            }
            else
            {
                Chassis_Ctrl_c::GetInstance()->Rudder_Motor_Output[i] = 0;
                Chassis_Ctrl_c::GetInstance()->AGV_Rudder_Motor[i]->SetMITData(0,0,0,0,Chassis_Ctrl_c::GetInstance()->Rudder_Motor_Output[i]);
            }
        }
    }

   

    /**
     * @brief 底盘电机发送函数
     * @note 该函数需要在底盘控制任务中调用
     *       该函数会将计算得到的目标速度和角度发送给电机
     */

    void ChassisMotorTransmit()
    {
        // CONTROL_SEND_HZ(Chassis_Ctrl_c::GetInstance()->transmit_hz);
        Motor_n::DjiMotor_n::MotorTransmit();   // 统一发送
        for(uint8_t i=0;i<MotorsPerWheelGroup;i++)
        {
            DMmotorSendCtrl(Chassis_Ctrl_c::GetInstance()->AGV_Rudder_Motor[i],
                    &Chassis_Ctrl_c::GetInstance()->DMZero_Adjust[i]);
        }
    }

    /* 底盘与云台通信-------------------------------------------------------------------------------------------------*/
    /**
     * @brief 发送ID为0时数据给云台的数据
     */

    uint16_t is_bing_hit_count = 0;


    void send_data_id0_to_gimbal(Forward_data_t* data)
    {
        data->Struct.id = 0;
        data->Struct.data.id0.ch0 = Chassis_Ctrl_c::GetInstance()->Forward_ctrl.Struct.ch0;
        data->Struct.data.id0.BigYaw = (uint64_t)(Chassis_Ctrl_c::GetInstance()->navi_data.control.speed_rz * 105.095 + 660);
        data->Struct.data.id0.ch4 = Chassis_Ctrl_c::GetInstance()->Forward_ctrl.Struct.ch4;
        data->Struct.data.id0.rs2 = Chassis_Ctrl_c::GetInstance()->Forward_ctrl.Struct.rs2;
        data->Struct.data.id0.Being_hit = Chassis_Ctrl_c::GetInstance()->Forward_ctrl.Struct.Being_hit;
        data->Struct.data.id0.Being_hit_Num = Chassis_Ctrl_c::GetInstance()->Forward_ctrl.Struct.Being_hit_Num;
        data->Struct.data.id0.priority = Chassis_Ctrl_c::GetInstance()->Forward_ctrl.Struct.priority;
        data->Struct.data.id0.shooter_heat = Chassis_Ctrl_c::GetInstance()->Forward_ctrl.Struct.shooter_heat;
        data->Struct.data.id0.robot_1 = Chassis_Ctrl_c::GetInstance()->Forward_ctrl.Struct.robot_1;
        data->Struct.data.id0.robot_2 = Chassis_Ctrl_c::GetInstance()->Forward_ctrl.Struct.robot_2;
        data->Struct.data.id0.robot_3 = Chassis_Ctrl_c::GetInstance()->Forward_ctrl.Struct.robot_3;
        data->Struct.data.id0.robot_4 = Chassis_Ctrl_c::GetInstance()->Forward_ctrl.Struct.robot_4;
        data->Struct.data.id0.robot_7 = Chassis_Ctrl_c::GetInstance()->Forward_ctrl.Struct.robot_7;
        data->Struct.data.id0.my_color = Chassis_Ctrl_c::GetInstance()->Forward_ctrl.Struct.my_color;
        data->Struct.data.id0.is_over_fire = Chassis_Ctrl_c::GetInstance()->Forward_ctrl.Struct.is_over_fire;
        data->Struct.data.id0.OutPost_state = Chassis_Ctrl_c::GetInstance()->Forward_ctrl.Struct.OutPost_state;
        data->Struct.data.id0.pre_aim = Chassis_Ctrl_c::GetInstance()->navi_data.control.pre_aim;
        data->Struct.data.id0.pre_aim_small_device = Chassis_Ctrl_c::GetInstance()->navi_data.control.pre_aim_small_device;
        data->Struct.data.id0.can_fire = Chassis_Ctrl_c::GetInstance()->Forward_ctrl.Struct.can_fire;


        if(data->Struct.data.id0.Being_hit == true)
        {
            is_bing_hit_count ++;
        }

        
        // memcpy(Chassis_Ctrl_c::GetInstance()->fdcan_to_gimbal->tx_buff_, data->u8, sizeof(data->u8)); // 消息拷贝到对应实例
        // if(Chassis_Ctrl_c::GetInstance()->fdcan_to_gimbal->Transmit(1) == BSP_n::CAN_OK)
        // {
        //     debug++;
        // }	
    }

    /**
     * @brief 发送ID为1时数据给云台的数据
     */

    uint16_t Being_hit_Count = 0;
    uint16_t reload_speed = 0;
    void send_data_id1_to_gimbal(Forward_data_t* data)
    {
        data->Struct.id = 1;
        data->Struct.data.id1.rs1 = Chassis_Ctrl_c::GetInstance()->Chassis_Info.Struct.s[0];
        data->Struct.data.id1.ch1 = Chassis_Ctrl_c::GetInstance()->DR16->dt7_data_.ch[1] + 660;
        if(Forward_data_id0.Struct.data.id0.Being_hit == true)
        {
            Being_hit_Count ++;
        }
        data->Struct.data.id1.Being_hit_Count = Being_hit_Count;
        data->Struct.data.id1.game_begin = Chassis_Ctrl_c::GetInstance()->Forward_ctrl.Struct.game_begin;
        reload_speed = Chassis_Ctrl_c::GetInstance()->Referee->referee_data_.Shoot_Data.initial_speed * 100;
        data->Struct.data.id1.reload_speed = reload_speed;
        data->Struct.data.id1.allowance_17mm = Chassis_Ctrl_c::GetInstance()->Referee ->referee_data_.Bullet_Num.allowance_17mm;
        // memcpy(Chassis_Ctrl_c::GetInstance()->fdcan_to_gimbal->tx_buff_, data->u8, sizeof(data->u8)); // 消息拷贝到对应实例
        // if(Chassis_Ctrl_c::GetInstance()->fdcan_to_gimbal->Transmit(1) == BSP_n::CAN_OK)
        // {
        //     debug++;
        // }	
    }


    /**
     * @brief 发送总数据给云台
     */

    uint16_t send_id0_count = 0;
    uint16_t senf_id1_count = 0;
    uint16_t forward_id0_bing_hitcount = 0;

   void send_data_to_gimbal()
    {
        static uint8_t send_toggle = 0;
        memset(&Forward_data_id0, 0, sizeof(Forward_data_id0));
        send_data_id0_to_gimbal(&Forward_data_id0);
        memset(&Forward_data_id1, 0, sizeof(Forward_data_id1));
        send_data_id1_to_gimbal(&Forward_data_id1);


        if(Forward_data_id0.Struct.data.id0.Being_hit)
        {
            forward_id0_bing_hitcount ++;
        }

        if (send_toggle == 0)
        {
            memcpy(Chassis_Ctrl_c::GetInstance()->fdcan_to_gimbal->tx_buff_,Forward_data_id0.u8, sizeof(Forward_data_id0.u8));
            if (Chassis_Ctrl_c::GetInstance()->fdcan_to_gimbal->Transmit(1) == BSP_n::CAN_OK) 
            {
                debug++;  // 原 send_data_id0_to_gimbal 中的 debug 计数
            }
            send_id0_count++;
        }
        else
        {
            // 发送 ID1 数据
            memcpy(Chassis_Ctrl_c::GetInstance()->fdcan_to_gimbal->tx_buff_,
                Forward_data_id1.u8, sizeof(Forward_data_id1.u8));
            if (Chassis_Ctrl_c::GetInstance()->fdcan_to_gimbal->Transmit(1) == BSP_n::CAN_OK) {
                debug++;  // 原 send_data_id1_to_gimbal 中的 debug 计数
            }
            senf_id1_count++;
        }
        send_toggle ^= 1;   // 0/1翻转
    }

    /**
     * @brief 底盘发送数据给云台
     * @note 该函数需要在底盘控制任务中调用
     *       该函数会将底盘的数据发送给云台
     */
    uint16_t hit_count = 0;
    uint16_t binghit_count =0;
    uint16_t Binghit_count = 0;
    void SendChassisToGimbal()
    {
        Chassis_Ctrl_c* chassis_instance = Chassis_Ctrl_c::GetInstance();

        uint8_t is_enemy_1_wudi = 0;
        uint8_t is_enemy_2_wudi = 0;
        uint8_t is_enemy_3_wudi = 0;
        uint8_t is_enemy_4_wudi = 0;
        uint8_t is_enemy_7_wudi = 0;

        const uint8_t game_progress = chassis_instance->Referee->referee_data_.Game_Status.game_progress;
        const uint16_t self_robot_id = chassis_instance->Referee->referee_data_.Robot_Status.robot_id;
        Id13 radar_data = {};

        if (game_progress == 4 &&
            chassis_instance->Referee->is_online_re_ &&
            Get_Radar_Data(&radar_data))
        {
            for (uint8_t i = 0; i < 9; ++i)
            {
                RobotInfo robot = {};
                memcpy(&robot, &radar_data.robots[i], sizeof(robot));

                int16_t enemy_id = 0;
                if (self_robot_id == 7 && robot.id >= 101 && robot.id <= 107)
                {
                    enemy_id = robot.id - 100;
                }
                else if (self_robot_id == 107 && robot.id >= 1 && robot.id <= 7)
                {
                    enemy_id = robot.id;
                }
                else
                {
                    continue;
                }

                const uint8_t is_invincible = robot.has_invincible != 0 ? 1U : 0U;
                switch (enemy_id)
                {
                    case 1: is_enemy_1_wudi = is_invincible; break;
                    case 2: is_enemy_2_wudi = is_invincible; break;
                    case 3: is_enemy_3_wudi = is_invincible; break;
                    case 4: is_enemy_4_wudi = is_invincible; break;
                    case 7: is_enemy_7_wudi = is_invincible; break;
                    default: break;
                }
            }
        }
        else if (game_progress != 4 || !chassis_instance->Referee->is_online_re_)
        {
            Invalidate_Radar_Data();
        }

        // 超射速就判定
        static float speed = 0;
        // 两次数据一样认定该次数据无效
        if (chassis_instance->Referee->referee_data_.Shoot_Data.initial_speed != speed) // 采集到新的射速
        {
            if (chassis_instance->Referee->referee_data_.Shoot_Data.initial_speed > 24.5)
                chassis_instance->Forward_ctrl.Struct.is_over_fire = 1;
            else
                chassis_instance->Forward_ctrl.Struct.is_over_fire = 0;
        }
        speed = chassis_instance->Referee->referee_data_.Shoot_Data.initial_speed;
        // 阵营判断
        // 红方（我）
        if (chassis_instance->Referee->referee_data_.Robot_Status.robot_id == 7)
        {
            if (chassis_instance->Referee->referee_data_.Robot_HP.outpost_hp == 0)
            {
                chassis_instance->Forward_ctrl.Struct.OutPost_state = 0; // 蓝方前哨被打掉了
            }
            else if(chassis_instance->Referee->referee_data_.Robot_HP.outpost_hp != 0)
            {
                chassis_instance->Forward_ctrl.Struct.OutPost_state = 1; // 蓝方前哨没掉
            }
            chassis_instance->Forward_ctrl.Struct.my_color = 0;
        }
        // 蓝方（我）
        else if (chassis_instance->Referee->referee_data_.Robot_Status.robot_id == 107)
        {
            if (chassis_instance->Referee->referee_data_.Robot_HP.outpost_hp == 0)
            {
                chassis_instance->Forward_ctrl.Struct.OutPost_state = 0; // 红方前哨被打掉了
            }
            else if(chassis_instance->Referee->referee_data_.Robot_HP.outpost_hp != 0)
            {
                chassis_instance->Forward_ctrl.Struct.OutPost_state = 1; // 红方前哨没掉
            }
            chassis_instance->Forward_ctrl.Struct.my_color = 1;
        }
        static uint16_t current_hp = 400;
        bool being_hit = false;
        if (chassis_instance->Referee->referee_data_.Robot_Status.current_hp < current_hp && chassis_instance->Referee->referee_data_.Robot_Hurt.hurt_type == 0 && chassis_instance->Referee->is_online_re_ == true)
        {
            being_hit = true;
            hit_count ++;
        }

        if(being_hit ==true)
        {
            binghit_count ++;
        }
            
        current_hp = chassis_instance->Referee->referee_data_.Robot_Status.current_hp;
        // 飞机是否起飞
        // 起飞->不受击检测
        // 下降->受击检测
        if(*(chassis_instance->is_fly))
        {
            being_hit = false;
        }
        chassis_instance->Forward_ctrl.Struct.ch0 = chassis_instance->DR16->dt7_data_.ch[0] + 660;
        chassis_instance->Forward_ctrl.Struct.BigYaw = (uint64_t)(chassis_instance->navi_data.control.speed_rz * 105.095 + 660); // 大Yaw
        chassis_instance->Forward_ctrl.Struct.ch4 = chassis_instance->DR16->dt7_data_.ch[4] + 660;
        chassis_instance->Forward_ctrl.Struct.rs2 = chassis_instance->Chassis_Info.Struct.s[1];
        chassis_instance->Forward_ctrl.Struct.Being_hit = being_hit ? 1 : 0;
        chassis_instance->Forward_ctrl.Struct.Being_hit_Num = chassis_instance->Referee->referee_data_.Robot_Hurt.armor_id;
        chassis_instance->Forward_ctrl.Struct.priority = chassis_instance->navi_data.control.priority;
        chassis_instance->Forward_ctrl.Struct.shooter_heat =  (uint64_t)(chassis_instance->Referee->referee_data_.Power_Heat.shooter_17mm_1_barrel_heat / 20.0f);     //满热量是260，除20就是13
        chassis_instance->Forward_ctrl.Struct.robot_1 = is_enemy_1_wudi;
        chassis_instance->Forward_ctrl.Struct.robot_2 = is_enemy_2_wudi;
        chassis_instance->Forward_ctrl.Struct.robot_3 = is_enemy_3_wudi;
        chassis_instance->Forward_ctrl.Struct.robot_4 = is_enemy_4_wudi;
        chassis_instance->Forward_ctrl.Struct.robot_7 = is_enemy_7_wudi;
        chassis_instance->Forward_ctrl.Struct.game_begin = chassis_instance->Referee->referee_data_.Game_Status.game_progress == 4 ? 1 : 0;
        const Referee_n::RefereeData_t &referee_data = chassis_instance->Referee->referee_data_;
        const FireHeatLimitInput_t heat_limit_input{
            .referee_online = chassis_instance->Referee->is_online_re_ != 0U,
            .game_progress = referee_data.Game_Status.game_progress,
            .current_heat = referee_data.Power_Heat.shooter_17mm_1_barrel_heat,
            .heat_limit = referee_data.Robot_Status.shooter_heat_limit,
            .cooling_value = referee_data.Robot_Status.shooter_cooling_value,
            .cooling_buff = referee_data.Buff.cooling_buff,
        };
        chassis_instance->Forward_ctrl.Struct.can_fire =
            chassis_instance->fire_heat_limit_.Update(heat_limit_input) ? 1U : 0U;
        chassis_instance->Forward_ctrl.Struct.other = 0;

        if(chassis_instance->Forward_ctrl.Struct.Being_hit == true)
        {
            Binghit_count ++;
        }

        // debug用
        // chassis_instance->Forward_ctrl.Struct.OutPost_state = 1;
        // chassis_instance->navi_data.control.pre_aim = pre_a;
        // memcpy(chassis_instance->fdcan_to_gimbal->tx_buff, chassis_instance->Forward_ctrl.u8, sizeof(chassis_instance->Forward_ctrl.u8)); // 消息拷贝到对应实例
        // chassis_instance->fdcan_to_gimbal->ECF_Transmit(1); // 发送数据到云台
        send_data_to_gimbal();
        chassis_instance->Forward_ctrl.Struct.is_over_fire = 0;
    }


    float yaw_theta = 0.0f;

    /* USB通信数据函数-------------------------------------------------------------------------------------------------*/
    void USB_RX_TX(void)
    {
        USB_DataRecive(&Chassis_Ctrl_c::GetInstance()->navi_data);
        yaw_theta = parse_Yaw_Theta(&Chassis_Ctrl_c::GetInstance()->Receive_BigGimbal_Info);
        // 防止是因为裁判系统没发送数据导致的哨兵不移动
        static uint16_t time_game = 0;
        time_game++;
        // 10hz的发送比赛信息
        if (time_game > 100)
        {
            time_game = 0;
            Send_0x0001(&Chassis_Ctrl_c::GetInstance()->Referee->referee_data_);  //比赛进程
            Send_0x0003(&Chassis_Ctrl_c::GetInstance()->Referee->referee_data_);  //我方血量
            Send_0x0201(&Chassis_Ctrl_c::GetInstance()->Referee->referee_data_);  //当前机器人状态
            Send_0x0208(&Chassis_Ctrl_c::GetInstance()->Referee->referee_data_);  //射速和热量
            Send_0x0101(&Chassis_Ctrl_c::GetInstance()->Referee->referee_data_);  //场地事件
            Send_0x0301(&Chassis_Ctrl_c::GetInstance()->Referee->referee_data_);  //雷达站信息
            Send_0x0303(&Chassis_Ctrl_c::GetInstance()->Referee->referee_data_);  //坐标信息
            Send_Chassis_Info(Chassis_Ctrl_c::GetInstance(),yaw_theta);  //底盘信息
        }
        SerialSendCache_send();
    }






    void PowerCtrlLoop(void)
    {
        Chassis_Ctrl_c* chassis_instance = Chassis_Ctrl_c::GetInstance();


        // if(Core::Control::Power::getPowerStatus().Cap_Vol < 15 && chassis_instance->Power_mode != Core::Control::Power::Power_Mode::CHARGE_MODE) chassis_instance->Power_mode = Core::Control::Power::Power_Mode::CHARGE_MODE;
        // else if(Core::Control::Power::getPowerStatus().Cap_Vol > 21 && chassis_instance->Power_mode != Core::Control::Power::Power_Mode::RECHARGE_MODE) chassis_instance->Power_mode = Core::Control::Power::Power_Mode::RECHARGE_MODE;
        // else chassis_instance->Power_mode = Core::Control::Power::Power_Mode::RECHARGE_MODE;

        /*全新模式使用测试*/
        /* ----------------------- 功率控制：能量环 -------------------------------------------------- */

        const uint8_t referee_posture = static_cast<uint8_t>(
            chassis_instance->Referee->referee_data_.sentry.sentry_info_2_bits.posture);
        switch (referee_posture)
        {
        case 1U: // 进攻姿态
        case 2U: // 防御姿态
            chassis_instance->power_ctrl_tool_->SetPowerMode(PowerMode_e::CAPACITOR_MODE_ON);
            break;
        case 3U: // 移动姿态
        default: // 裁判姿态无效时采用保守模式
            chassis_instance->power_ctrl_tool_->SetPowerMode(PowerMode_e::CAPACITOR_MODE_OFF);
            break;
        }
        chassis_instance->power_ctrl_tool_->ReAndCapProcess();
        chassis_instance->power_ctrl_tool_->SupperCapPowerLimitUpdate();

         /* ----------------------- 功率控制：功率环 -------------------------------------------------- */


        for (int i = 0; i < MotorsPerWheelGroup; i++)
        {
            chassis_instance->wheel_speed_rad_s_[i] = chassis_instance->AGV_Drive_Motor[i]->motor_data_.motor_raw_data.feedback_speed * RPM_2_RAD_PER_SEC;
            chassis_instance->wheel_torque_nm_[i] = chassis_instance->AGV_Drive_Motor[i]->motor_controller_.GetPidOutput() * 0.0000190701904; // 电流分辨率转为电机轴扭矩;
            
            chassis_instance->steer_speed_rad_s_[i] = chassis_instance->AGV_Rudder_Motor[i]->motor_data_.motor_raw_data.feedback_speed;
            chassis_instance->steer_torque_nm_[i] = chassis_instance->Rudder_Motor_Output[i];
           
        }
        std::vector<float*> torque_cmd =  // 每个电机目标扭矩指针(牛·米)
        {
            &chassis_instance->wheel_torque_nm_[0], &chassis_instance->wheel_torque_nm_[1], &chassis_instance->wheel_torque_nm_[2], &chassis_instance->wheel_torque_nm_[3],
            &chassis_instance->steer_torque_nm_[0], &chassis_instance->steer_torque_nm_[1], &chassis_instance->steer_torque_nm_[2], &chassis_instance->steer_torque_nm_[3],
        };
        std::vector<float*> speed_rad_s = // 每个电机实时转速指针(弧度/秒)
        {
            &chassis_instance->wheel_speed_rad_s_[0], &chassis_instance->wheel_speed_rad_s_[1], &chassis_instance->wheel_speed_rad_s_[2], &chassis_instance->wheel_speed_rad_s_[3],
            &chassis_instance->steer_speed_rad_s_[0], &chassis_instance->steer_speed_rad_s_[1], &chassis_instance->steer_speed_rad_s_[2], &chassis_instance->steer_speed_rad_s_[3],
        };

        float* limited_torque = chassis_instance->power_ctrl_tool_->Calc(torque_cmd, speed_rad_s);
        for (int i = 0; i < MotorsPerWheelGroup; i++)
        {  
            
            chassis_instance->AGV_Drive_Motor[i]->give_current_ = limited_torque[i] / 0.0000190701904; // Nm转电流分辨率
        }
        for (int i = 0; i < MotorsPerWheelGroup; i++)
        {
            chassis_instance->AGV_Rudder_Motor[i]->SetMITData(0, 0, 0, 0, limited_torque[i + MotorsPerWheelGroup]);
        }

    }







}


