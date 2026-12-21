//
// Created by lenovo on 2025/10/6.
//

#include "SmallGimbal_Ctrl.hpp"
#include "SmallGimbal_Config.hpp"
#include "Vision.h"
#include "imu_task.h"



extern Visual_Rx_t Visual_Rx;
extern uint8_t Have_Com;


float Sanf_pitch_gain = SCANF_PITCH_GAIN;
float Ctrl_pitch_gain = SCANF_PITCH_GAIN;
float Sanf_NoBeing_Hit_Yangle_gain = 115.0f;
float Sanf_HaveBeing_Hit_Yangle_gain = 250.0f;

// 单位：m，开符目标等效半径，用于按距离计算动态开火窗口
float Minor_Device_Target_Radius = 0.154f ;// 能量机关半径


namespace SmallGimbal_Ctrl_n
{

    /************************************************************Pitch回调函数*****************************************************/
    void PitchCallBack(BSP_n::Can_c* register_instance)
    {
        SmallGimbal_Ctrl_c* SmallGimbal_Instance = SmallGimbal_Ctrl_c::GetInstance();
        Motor_n::DmMotor_n::DmDriver_c * CallBackMotor = SmallGimbal_Instance->Pitch.motor;

        // 获取CAN数据
        register_instance->GetData(CallBackMotor->rx_buffer_.data());

        CallBackMotor->ParseCANData(CallBackMotor->rx_buffer_);
        CallBackMotor->Online();
    }

    /************************************************************Pitch回调函数******************************************************/

    uint8_t debug_outpost = 0;
    uint8_t debug_minor_device = 0;


    /**
     * @brief 解析大YAW发来的信息，包含偏头区间
     */
    void Info_Receive_Deal(BSP_n::Can_c *register_instance)
    {
        memcpy(SmallGimbal_Ctrl_c::GetInstance()->Receive_Big_Info.U8, register_instance->rx_buff_, 8);
        
        SmallGimbal_Ctrl_c::GetInstance()->PitchCH = SmallGimbal_Ctrl_c::GetInstance()->Receive_Big_Info.Struct.Pitch_CH - 660;
        SmallGimbal_Ctrl_c::GetInstance()->Scanf_Rangle = (Yaw_Rangle_e)SmallGimbal_Ctrl_c::GetInstance()->Receive_Big_Info.Struct.Yaw_Rangle;
        SmallGimbal_Ctrl_c::GetInstance()->Fire.allowance_17mm = SmallGimbal_Ctrl_c::GetInstance()->Receive_Big_Info.Struct.allowance_17mm;
        SmallGimbal_Ctrl_c::GetInstance()->reload_speed = SmallGimbal_Ctrl_c::GetInstance()->Receive_Big_Info.Struct.reload_speed / 100.0f;

        // SmallGimbal_Ctrl_c::GetInstance()->Receive_Big_Info.Struct.OutPost_Aim_In_Advance = debug_outpost;
        // SmallGimbal_Ctrl_c::GetInstance()->Receive_Big_Info.Struct.pre_aim_small_device = debug_minor_device;

    }

    void Clear_Visual_Rx(void)
    {
        Visual_Rx.distance = -1;
    }

    void Recover_Scanf(void)
    {
        Sanf_pitch_gain = SCANF_PITCH_GAIN;
    }

    

    /****************************************************达妙电机函数****************************************************************/
    /**
     * @brief 达妙电机初始化
     */
    void DM_Motor_c::Init(void)
    {
        // MotorOnline = new Safe_task_c("YawMotor", 50, YawDisOnline, YawOnline);
        Prame = GetGimbalPitchPrameConfigPtr();
        MotorConfig = GetGimbalPitchConfigPtr();
        motor = new Motor_n::DmMotor_n::DmDriver_c(*MotorConfig,*Prame);
        motor->motor_controller_.SetSpeedFeedbackPtr(&SmallGimbal_Ctrl_c::GetInstance()->Imu_Data->Gyro[0]);//记得放在构造函数之后或者构造函数里面
        // motor->motor_controller_.SetAngleFeedbackPtr(ActuallAngle.pitch);

        motor->SetCallback(PitchCallBack);
        base_motor = &motor->get_base(); //获取基类指针
        motor->DmMotorStateSet(Motor_n::DmMotor_n::DmDriver_c::DM_CMD_MOTOR_MODE);    //电机使能

    }

    /**
     * @brief 发送达妙电机MIT模式控制
     */
    void DM_Motor_c::SendCtrl()
    {
        if (Debug_4310)
        {
            Debug_4310 = false;
            motor->DmMotorStateSet(Motor_n::DmMotor_n::DmDriver_c::DM_CMD_ZERO_POSITION);
        }
        motor->Transmit(1.0f);
    }

    /****************************************************达妙电机函数****************************************************************/

   

    /**************************************************云台相关成员函数***************************************************************/

     /**
     * @brief 板间通信函数，发送敌方方位
     */
    float kYawAngleScale = 100.0f;  // 1 LSB = 0.01 deg

    void SmallGimbal_Ctrl_c::Send_to_BigYaw(void)
    {
        static float Last_Exchange_Info = 0;
        float now_ms = GimbalTask_delay->GetTimeline_ms();
        Send_To_Big_Info.Struct.yaw_big_turn = (Visual_Rx.big_yaw_cmd == 1 ) ? 1 : 0;;
        float yaw_deg = Yaw->motor_data_.motor_processed_data.relative_angle_180;

        // 四舍五入到整数
        int32_t yaw_q = static_cast<int32_t>(
            yaw_deg * kYawAngleScale + (yaw_deg >= 0.0f ? 0.5f : -0.5f)
        );

        // 饱和到 int16_t 范围
        if (yaw_q > 32767) yaw_q = 32767;
        if (yaw_q < -32768) yaw_q = -32768;

        int16_t yaw_i16 = static_cast<int16_t>(yaw_q);

        // 小端打包：低字节在前，高字节在后
        Send_To_Big_Info.Struct.yaw_angle[0] = static_cast<uint8_t>(yaw_i16 & 0xFF);
        Send_To_Big_Info.Struct.yaw_angle[1] = static_cast<uint8_t>((yaw_i16 >> 8) & 0xFF);

        if ((now_ms - Last_Exchange_Info) > 10.0f)
        {
            memcpy(Info_Exchange->tx_buff_, Send_To_Big_Info.U8, 7);//搬运发送内容
            Info_Exchange->Transmit(5);
            Last_Exchange_Info = now_ms;
        }
    }


    SmallGimbal_Ctrl_c* SmallGimbal_Ctrl_c::GetInstance()     //单例模式，返回类的唯一实例
    {
        static SmallGimbal_Ctrl_c instance;
        return &instance;
    }

    SmallGimbal_Ctrl_c::SmallGimbal_Ctrl_c()
    {
        Pitch.motor = nullptr;
        Pitch.Prame = nullptr;
        Pitch.MotorConfig = nullptr;
        // Pitch.PowerOn = false;
        Pitch.Inited = false;
        Yaw = nullptr;
        Yaw_Base = nullptr;
        Info_Exchange = nullptr;
        GimbalTask_delay = nullptr;

        ActuallAngle.yaw     = (float*)malloc(sizeof(float));
        ActuallAngle.pitch   = (float*)malloc(sizeof(float));
        
        SetAngle.yaw = 0;
        SetAngle.pitch = 0;
        yaw_zero_offset = 0.0f;
        corrected_yaw = 0.0f;

        pitch_speedfeedforward = 0.0f;
        yaw_speedfeedforward = 0.0f;

        SmallYawAngleLimit_NoEmery.left = 20;
        SmallYawAngleLimit_NoEmery.right = -20;
        
        SmallYawAngleLimit_Left_Emery.right = YAW_Init_angle - 20;
        SmallYawAngleLimit_Left_Emery.left = YAW_Init_angle +20;

        SmallYawAngleLimit_Right_Emery.right = YAW_Init_angle - 80;
        SmallYawAngleLimit_Right_Emery.left = YAW_Init_angle+(10);

    }


    SmallGimbal_Ctrl_c::~SmallGimbal_Ctrl_c()
    {
        delete Pitch.motor;
        delete Pitch.MotorConfig;
        delete Pitch.Prame;
        delete Yaw;
        delete Yaw_Base;
        delete Info_Exchange;
        delete GimbalTask_delay;
    }

    void SmallGimbal_Ctrl_c::Init()
    {
        GimbalTask_delay =  BSP_n::DWT_c::Get_DwtInstance();
        Have_Visual_Com = new SafeTask_c("HAVE_VISUAL", 2000, Clear_Visual_Rx , nullptr);
        Have_Pitch_Ch  = new SafeTask_c("HAVE_PitchCH", 2000, Recover_Scanf , nullptr);
        Virtual_Init();
        Fire.Init();
       
        Yaw_Config = GetGimbalYawMotorConfigPtr();
        Yaw = new Motor_n::DjiMotor_n::DjiDriver_c(*Yaw_Config);
        while(getImuPtr()->init_flag == 0)
        {
            osDelay(10);
        }
        imu = getImuPtr();
        Imu_Data = imu->Get_INS_Data_Point();
         /*反馈值设定*/
        ActuallAngle.pitch = &Actuall_Pitch;
        corrected_yaw = Imu_Data->Yaw;
        ActuallAngle.yaw = &corrected_yaw;
        Pitch.Init();
        Pitch.motor->motor_controller_.SetAngleFeedbackPtr( &Zero_Angle);
        Pitch.motor->motor_controller_.SetSpeedFeedforwardPtr(&pitch_speedfeedforward);//记得放在构造函数之后或者构造函数里面
        Pitch.motor->motor_controller_.SetCurrentFeedforwardPtr(&pitch_accelerationfeedforward);
        /*设定Yaw的反馈值*/
        Yaw->motor_controller_.SetSpeedFeedbackPtr(&Imu_Data->Gyro[2]);//记得放在构造函数之后或者构造函数里面
        Yaw->motor_controller_.SetAngleFeedbackPtr( &Zero_Angle);
        Yaw->motor_controller_.SetSpeedFeedforwardPtr(&yaw_speedfeedforward);
        Yaw->motor_controller_.SetCurrentFeedforwardPtr(&yaw_accelerationfeedforward);
        Yaw->Enable();
        Yaw_Base = &Yaw->get_base();
        

        Info_Exchange = new BSP_n::Can_c(&hcan1, 0x520, 0x666, CAN_ID_STD, Info_Receive_Deal);
        Info_Exchange->SetDLC(7);
       
    }

    

    void SmallGimbal_Ctrl_c::SetWorking(bool State)
    {
        Working = State;
    }

    void SmallGimbal_Ctrl_c::ChangeAngle(float ChangePitch, float ChangeYaw)
    {
        CtrlSetAngle.pitch += ChangePitch;
        SetAngle.pitch = CtrlSetAngle.pitch;

        CtrlSetAngle.yaw += ChangeYaw;
        SetAngle.yaw = CtrlSetAngle.yaw;
    }

    void SmallGimbal_Ctrl_c::SetGimbalAngle(float SetPitch, float SetYaw)
    {
        CtrlSetAngle.pitch = SetPitch;
        SetAngle.pitch = CtrlSetAngle.pitch;

        CtrlSetAngle.yaw = SetYaw;
        SetAngle.yaw = CtrlSetAngle.yaw;
    }

    void SmallGimbal_Ctrl_c::SetLockAngle(float angle)
    {
        YAW_Lock_angle = angle;
    }

    void SmallGimbal_Ctrl_c::ChangeYawClosedLoop(Closed_Loop_e Set_Closed_Loop_Yaw)
    {
        Closed_Loop_Yaw = Set_Closed_Loop_Yaw;
    }

    void SmallGimbal_Ctrl_c::ChangePitchClosedLoop(Closed_Loop_e Set_Closed_Loop_Pitch)
    {
        Closed_Loop_Pitch = Set_Closed_Loop_Pitch;
    }

    void SmallGimbal_Ctrl_c::ChangleLimitAngle(Yaw_Rangle_e SetRangle_e)
    {
        this->Yaw_Rangle = SetRangle_e;
    }

    /**
     * @brief 角度处理到 -180°~180°
     */
    void SmallGimbal_Ctrl_c::YawAngle_Range_Deal(void)
    {
        CtrlSetAngle.yaw = User_Maths.loop_fp32_constrain(CtrlSetAngle.yaw, -180.0f, 180.0f);
        SetAngle.yaw = User_Maths.loop_fp32_constrain(SetAngle.yaw, -180.0f, 180.0f);
    }

    /**
     * @brief 俯仰角限幅
     */
    float up;
    float down;
    void SmallGimbal_Ctrl_c::PitchAngle_Rang_Deal(void)
    {
        if(Closed_Loop_Pitch == Closed_Loop_e::Imu)
        {
            //向上还能走多少度
            PitchCanChangeRange.Up = (PitchMotorAngleLimit.Up - Pitch.motor->motor_data_.motor_raw_data.position)*57.3f - Protect_Angle;
            //向下还能走多少度
            PitchCanChangeRange.Down = (Pitch.motor->motor_data_.motor_raw_data.position - PitchMotorAngleLimit.Down)*57.3f - Protect_Angle;

            PitchAngleLimit.Up = *ActuallAngle.pitch + PitchCanChangeRange.Up;
            PitchAngleLimit.Down = *ActuallAngle.pitch - PitchCanChangeRange.Down;

            if (CtrlSetAngle.pitch > PitchAngleLimit.Up)   CtrlSetAngle.pitch = PitchAngleLimit.Up;
            if (CtrlSetAngle.pitch < PitchAngleLimit.Down) CtrlSetAngle.pitch = PitchAngleLimit.Down;
            
            if (SetAngle.pitch > PitchAngleLimit.Up)   SetAngle.pitch = PitchAngleLimit.Up;
            if (SetAngle.pitch < PitchAngleLimit.Down) SetAngle.pitch = PitchAngleLimit.Down;
        }
        else
        {
            if(CtrlSetAngle.pitch > (PitchEncoderAngleLimit.Up - Protect_Angle))   CtrlSetAngle.pitch = PitchEncoderAngleLimit.Up - Protect_Angle;
            if(CtrlSetAngle.pitch < (PitchEncoderAngleLimit.Down + Protect_Angle)) CtrlSetAngle.pitch = PitchEncoderAngleLimit.Down + Protect_Angle;

            if(SetAngle.pitch > (PitchEncoderAngleLimit.Up - Protect_Angle))   SetAngle.pitch = PitchEncoderAngleLimit.Up - Protect_Angle;
            if(SetAngle.pitch < (PitchEncoderAngleLimit.Down + Protect_Angle)) SetAngle.pitch = PitchEncoderAngleLimit.Down + Protect_Angle;
        }
     
    }

    #define GM6020_ENCODER_TO_IMU 0.0439453125f //  360/8192 = 0.0439453125°
    /**
     * @brief 计算小yaw距离左右限位还能转动的范围
     * @note  目前还没考虑编码值过圈问题
     */
    void SmallGimbal_Ctrl_c::CalcSmallYawCanChangeRange(void)
    {
        switch(this->Yaw_Rangle)
        {
            case    Left:
                YawAngleLimit.left = SmallYawAngleLimit_Left_Emery.left;
                YawAngleLimit.right = SmallYawAngleLimit_Left_Emery.right;
                break;
            // case    Right:
            //     YawAngleLimit.left = SmallYawAngleLimit_Right_Emery.left;
            //     YawAngleLimit.right = SmallYawAngleLimit_Right_Emery.right;
            //     break;
            case    Normal:
                YawAngleLimit.left = SmallYawAngleLimit_NoEmery.left;
                YawAngleLimit.right = SmallYawAngleLimit_NoEmery.right;
                break;
        }

        SmallYawCanChangeRange.left =                                           
        (YawAngleLimit.left - Yaw->motor_data_.motor_processed_data.relative_angle_180);
        SmallYawCanChangeRange.right =                                          
        (Yaw->motor_data_.motor_processed_data.relative_angle_180 - YawAngleLimit.right);
    }

    void SmallGimbal_Ctrl_c::SmallYawSetAngleLimit(void)
    {
        //计算转到设定位置是否会撞限位，会的话限制一下，等待后续大yaw拖动过去
        //计算限位
        if (SmallYawCanChangeRange.left <  Yaw_Position_Error)//如果按照原先设定位置会撞左限位
        {//只能转到刚好左限位
            CtrlSetAngle.yaw = *ActuallAngle.yaw + SmallYawCanChangeRange.left;
            SetAngle.yaw = *ActuallAngle.yaw + SmallYawCanChangeRange.left;
        }
        else if (SmallYawCanChangeRange.right < -Yaw_Position_Error)//如果按照原先设定位置会撞右限位
        {//只能转到刚好右限位
            CtrlSetAngle.yaw = *ActuallAngle.yaw - SmallYawCanChangeRange.right;
            SetAngle.yaw = *ActuallAngle.yaw - SmallYawCanChangeRange.right;
        }
        //限位后设定位置，并且计算劣弧
        Yaw_Position_Error = User_Maths.float_min_distance(SetAngle.yaw, *ActuallAngle.yaw, -180.0f, 180.0f); //寻最小值
    }

    /**
     * @brief 计算左锁敌模式大YAW应该偏转多少°
     */
    float emery_yaw_angle;
    float close_angle_imu;
    int64_t close_angle_ecd;
    float Angle_Of_Emery_SmallYaw_BigYaw;
    float SmallYaw_angle_close_with_emery;
    float BigYaw_angle_close_with_emery;
    float dis_BigYaw_with_emery;
    float BigYawAngle_bise = 10.0f;
    void SmallGimbal_Ctrl_c::Calc_BigYaw_angle_close_with_emery(void)
    {
        if (Visual_Rx.distance > 0)
        {
            Send_To_Big_Info.Struct.feed_cmd = 1;

            close_angle_imu = (Visual_Rx.yaw_of_Emery_Center - *ActuallAngle.yaw);
            // close_angle_ecd = close_angle_imu/GM6020_ENCODER_TO_IMU;
            emery_yaw_angle = Yaw->motor_data_.motor_processed_data.relative_angle_180 + close_angle_imu;
            float clsoe_angle = (emery_yaw_angle - YAW_Init_angle);
            SmallYaw_angle_close_with_emery = clsoe_angle;
            Angle_Of_Emery_SmallYaw_BigYaw = 90.f + SmallYaw_angle_close_with_emery;
            
            BigYaw_angle_close_with_emery = SmallYaw_angle_close_with_emery + BigYawAngle_bise;
            // float TempAngle1 = (Angle_Of_Emery_SmallYaw_BigYaw)/57.3f;
            // float cos_TempAngle1 = arm_cos_f32(TempAngle1);
            // float sin_TempAngle1 = arm_sin_f32(TempAngle1);
            // float Len1 = Visual_Rx.distance*Visual_Rx.distance;
            // float Len2 = Dis_SmallYaw_with_BigYaw*Dis_SmallYaw_with_BigYaw;
            // float Len3 = Visual_Rx.distance*Dis_SmallYaw_with_BigYaw*cos_TempAngle1;
            // float temp2 = Len1 + Len2 - 2*Len3;
            
            // arm_sqrt_f32(temp2, &dis_BigYaw_with_emery);
            

            // float sin_TempAngle2 = sin_TempAngle1*Visual_Rx.distance/dis_BigYaw_with_emery;
            // BigYaw_angle_close_with_emery = (90.0f - asin(sin_TempAngle2)*57.3f) - BigYawAngle_bise;//转为imu方向
        }
        else
        {
            Send_To_Big_Info.Struct.feed_cmd = 0;
            BigYaw_angle_close_with_emery = 0;
        }

        Send_To_Big_Info.Struct.Union.emery_offset_angle = BigYaw_angle_close_with_emery;
    }


    uint8_t fire_time_flag = 0;

    void SmallGimbal_Ctrl_c::UpdateFireTimeFlag(void)
    { 
        static uint32_t start_ms = 0;
        static uint8_t inited = 0;

        uint32_t now = GimbalTask_delay->GetTimeline_ms();

        if(Last_Mode != Vision)
        {
            inited = 0;
        }

        if (!inited)
        {
            start_ms = now;   // 第一次进入时开始计时
            inited = 1;
        }

        uint32_t t = (now - start_ms) % 5000;   // 5s 一个周期

        if (t < 1500)          // 第1s
            fire_time_flag = 0;
        else if (t < 3500)     // 第2~4s
            fire_time_flag = 1;
        else                   // 第5s
            fire_time_flag = 0;
    }

    void SmallGimbal_Ctrl_c::CalcMinorDeviceDynamicFireWindow(float &yaw_limit, float &pitch_limit) const
    {
        // 距离异常时给一个很小的正值，避免动态窗口计算出现异常。
        float distance = user_abs(Visual_Rx.distance);
        if (distance < 0.001f)
        {
            distance = 0.001f;
        }

        float range = static_cast<float>(fabs(atan2(Minor_Device_Target_Radius, distance)) * 180.0 / M_PI);
        pitch_limit = user_max(range, 1.5f);
        yaw_limit = user_max(range, 1.5f);
    }

    void SmallGimbal_Ctrl_c::CalcArmorDynamicFireWindow(float &yaw_limit, float &pitch_limit) const
    {
        // 装甲板物理尺寸（单位：m）
        float target_W = 0.140f;  // 小装甲板默认 140mm x 140mm
        float target_H = 0.140f;

        if (Visual_Rx.armor_ID == 1)  // 大装甲板 235mm x 127mm
        {
            target_W = 0.235f;
            target_H = 0.127f;
        }

        // 距离保护，避免除零
        float d = Visual_Rx.distance > 0.001f ? Visual_Rx.distance : 1.0f;

        // 半窗计算：atan(半宽 / 距离) 转角度
        float half_angle_yaw   = atanf(target_W / (2.0f * d)) * 57.29578f;
        float half_angle_pitch = atanf(target_H / (2.0f * d)) * 57.29578f;

        yaw_limit   = half_angle_yaw   - fire_scatter_err;
        pitch_limit = half_angle_pitch - fire_scatter_err;

        // 保底最小窗口，避免远距离窗口过小导致无法开火
        if (yaw_limit   < 0.25f) yaw_limit   = 0.25f;
        if (pitch_limit < 0.25f) pitch_limit = 0.25f;
    }


    bool debug_vision = true;
    uint8_t shoot_cmd_flag = 0;
    float yaw_limit, pitch_limit;
    bool common_shoot_flag =0;

    void SmallGimbal_Ctrl_c::TaskLoop(void)
    {
        now_ms = GimbalTask_delay->GetTimeline_ms();
        corrected_yaw = User_Maths.loop_fp32_constrain(Imu_Data->Yaw - yaw_zero_offset, -180.0f, 180.0f);
        Fire.Friction_LimitSpeed(reload_speed);


        float Sanf_NoBeing_Hit_ChangeYaw_Angle = (now_ms - Last_ms)/1000.0f * Sanf_NoBeing_Hit_Yangle_gain;//未被击打时的扫描变化角度
        float Sanf_ChangePitch_Angle = (now_ms - Last_ms)/1000.0f * Sanf_pitch_gain;//被击打时的扫描变化角度
        float Ctrl_ChangePitch_Angle = (now_ms - Last_ms)/1000.0f * Ctrl_pitch_gain * (PitchCH / 660.0f);//手控变化角度
        static bool left_false_right_ture = false,up_false_down_ture = false;

        shoot_cmd_flag = Virtual_recive();
        if (Have_Com == 1)
        {
            Have_Com = 0;
            Have_Visual_Com->Online();
        } 

        Virtual_send(*ActuallAngle.pitch, 
                  *ActuallAngle.yaw, 
                  Imu_Data->Roll_calibrated,
                  reload_speed,
                  1,
                  Receive_Big_Info.Struct.OutPost_Aim_In_Advance,
                  Receive_Big_Info.Struct.pre_aim_small_device);

        Calc_BigYaw_angle_close_with_emery();
        static bool First_Into_JianLu_Mode = true;
        if (Receive_Big_Info.Struct.JianLu) {
            Mode = JianLu;
        }
        else if(Receive_Big_Info.Struct.pre_aim_small_device)
        {
            First_Into_JianLu_Mode = true;//重置标志位，下一次进入检录模式pitch会回归水平
            Mode = Scan;
            if(Visual_Rx.distance > 0) //瞄到能量机关
            {
                Mode = Vision;  
            }
        }
        else if ((Visual_Rx.distance > 0 && Visual_Rx.distance < MAX_FIRE_DISTANCE) && debug_vision) {
            First_Into_JianLu_Mode = true;//重置标志位，下一次进入检录模式pitch会回归水平
            Mode = Scan;
            if (Visual_Rx.armor_ID == 5)//前哨站没有无敌检测
                Mode = Vision;
            if (Visual_Rx.armor_ID == 1 && !Receive_Big_Info.Struct.robot_1_AgainstHarm)
                Mode = Vision;
            if (Visual_Rx.armor_ID == 2 && !Receive_Big_Info.Struct.robot_2_AgainstHarm)
                Mode = Vision;
            if (Visual_Rx.armor_ID == 3 && !Receive_Big_Info.Struct.robot_3_AgainstHarm)
                Mode = Vision;
            if (Visual_Rx.armor_ID == 4 && !Receive_Big_Info.Struct.robot_4_AgainstHarm)
                Mode = Vision;
            if (Visual_Rx.armor_ID == 7 && !Receive_Big_Info.Struct.robot_7_AgainstHarm)
                Mode = Vision;
        }
        else if (Receive_Big_Info.Struct.Being_Attack) {
            First_Into_JianLu_Mode = true;
            Mode = Scan;
        }
        else if (Receive_Big_Info.Struct.OutPost_Aim_In_Advance)
        {
            First_Into_JianLu_Mode = true;
            Mode = Scan;
        }
        else if (Visual_Rx.big_yaw_cmd )
        {
            First_Into_JianLu_Mode = true;
            Mode = Scan;
        }
        else if (Receive_Big_Info.Struct.Navi_Mode)
        {
            First_Into_JianLu_Mode = true;
            Mode = Keep;
        }
        else if (Receive_Big_Info.Struct.Yaw_Rangle == Normal) {
            First_Into_JianLu_Mode = true;
            Mode = Keep;
        }
        else {
            Mode = Scan;
            First_Into_JianLu_Mode = true;
        } 


        switch (Mode)
        {
            case JianLu:
            {
                if (First_Into_JianLu_Mode)//首次进入检录模式pitch会回归水平
                {
                    CtrlSetAngle.pitch = Pitch.motor->motor_data_.motor_processed_data.relative_angle_180;
                    SetAngle.pitch = Pitch.motor->motor_data_.motor_processed_data.relative_angle_180;
                    First_Into_JianLu_Mode = false;
                    SetGimbalAngle(SetAngle.pitch, * ActuallAngle.yaw);
                }

                SetLockAngle( YAW_Init_angle);
                ChangeYawClosedLoop(Closed_Loop_e::Encoder);
                ChangePitchClosedLoop(Closed_Loop_e::Encoder);  
                if(Last_Closed_Loop_Pitch != Closed_Loop_e::Encoder)
                {
                    CtrlSetAngle.pitch = Pitch.motor->motor_data_.motor_processed_data.relative_angle_180;
                    SetAngle.pitch = Pitch.motor->motor_data_.motor_processed_data.relative_angle_180;
                }

                ChangeAngle(Ctrl_ChangePitch_Angle, 0);//检录模式允许手控pitch角度

                ShootCmd = Receive_Big_Info.Struct.Shoot_Cmd;//检录模式手控发射
                break;
            }

            case Keep:
            {
                if (Receive_Big_Info.Struct.OutPost_Aim_In_Advance)//前哨战预瞄模式，调整pitch扫描范围
                {
                    SetLockAngle( YAW_Init_angle);//前哨战预瞄正朝前
                    if (*ActuallAngle.pitch >= 19.0f)       up_false_down_ture = true;
                    else if (*ActuallAngle.pitch <= 10.0f)   up_false_down_ture = false;
                }
                else if (Receive_Big_Info.Struct.pre_aim_small_device)//打符预瞄模式，调整pitch扫描范围
                {
                    SetLockAngle(YAW_Init_angle);
                    if (*ActuallAngle.pitch >= 19.0f)        up_false_down_ture = true;
                    else if (*ActuallAngle.pitch <= 0.0f)   up_false_down_ture = false;
                }
                else
                {
                    SetLockAngle( YAW_Init_angle);//没有前哨战劈叉大点
                    if (PitchCanChangeRange.Up < 34.0f)         up_false_down_ture = true;
                    else if (PitchCanChangeRange.Down < 1.5f)  up_false_down_ture = false;
                }
                
                if (PitchCH != 0)//遥控器有话说，这时候一般是要实验手瞄前哨站
                {
                    float SetPitch = 0;
                    if (PitchCH > 0)    SetPitch =  PitchAngleLimit.Up   * ( PitchCH/660.0f);
                    if (PitchCH < 0)    SetPitch =  PitchAngleLimit.Down * (-PitchCH/660.0f);
                    SetGimbalAngle(SetPitch, * ActuallAngle.yaw);
                    Sanf_pitch_gain = 0;//暂时屏蔽pitch扫描
                    Have_Pitch_Ch->Online();
                }

                if(Last_Closed_Loop_Pitch != Closed_Loop_e::Imu)
                {
                    CtrlSetAngle.pitch = *ActuallAngle.pitch;
                    SetAngle.pitch = *ActuallAngle.pitch;
                }
                 ChangeYawClosedLoop(Closed_Loop_e::Encoder);
                 ChangePitchClosedLoop(Closed_Loop_e::Imu);

                 ChangeAngle(Sanf_ChangePitch_Angle*(up_false_down_ture?(-1):(1)), 0);

                ShootCmd = false;//扫描模式不需要开火，如果扫描到会转为Vision模式再判断是否开火
                break;
            }

            case Vision:
            {
                uint8_t fire_enable_flag = 0;

                ChangeYawClosedLoop(Closed_Loop_e::Imu);
                ChangePitchClosedLoop(Closed_Loop_e::Imu);
                if(Last_Closed_Loop_Pitch != Closed_Loop_e::Imu)
                {
                    CtrlSetAngle.pitch = *ActuallAngle.pitch;
                    SetAngle.pitch = *ActuallAngle.pitch;
                }
                SetGimbalAngle(Visual_Rx.pitch, Visual_Rx.yaw);


                if(Receive_Big_Info.Struct.pre_aim_small_device)
                {
                    CalcMinorDeviceDynamicFireWindow(yaw_limit, pitch_limit);
                    fire_enable_flag = 1;
                }
                else
                {
                    CalcArmorDynamicFireWindow(yaw_limit, pitch_limit);
                    fire_enable_flag = Visual_Rx.fire_flag;
                }

                if ((fabs(Visual_Rx.yaw - *ActuallAngle.yaw) < yaw_limit) &&
                    (fabs(Visual_Rx.pitch - *ActuallAngle.pitch) < pitch_limit) &&
                    fire_enable_flag)
                {
                    ShootCmd = Receive_Big_Info.Struct.Shoot_Cmd;
                }
                else
                {
                    ShootCmd = false;
                }
                break;
            }

            case Scan:
            {
                 ChangeYawClosedLoop(Closed_Loop_e::Imu);
                 ChangePitchClosedLoop(Closed_Loop_e::Imu);
                
                if ( SmallYawCanChangeRange.left  < 2)   left_false_right_ture = true;
                if ( SmallYawCanChangeRange.right < 2)   left_false_right_ture = false;
                
                if (Receive_Big_Info.Struct.OutPost_Aim_In_Advance)//前哨站预瞄模式，调整pitch扫描范围
                {
                    if (*ActuallAngle.pitch >= 19.0f)       up_false_down_ture = true;
                    else if (*ActuallAngle.pitch <= 10.0f)   up_false_down_ture = false;
                }
                else if (Receive_Big_Info.Struct.pre_aim_small_device)//打符预瞄模式，调整pitch扫描范围
                {
                    if (*ActuallAngle.pitch >= 19.0f)        up_false_down_ture = true;
                    else if (*ActuallAngle.pitch <= 0.0f)   up_false_down_ture = false;
                }
                else
                {
                    if (PitchCanChangeRange.Up < 34.0f)         up_false_down_ture = true;
                    else if (PitchCanChangeRange.Down < 1.0f)  up_false_down_ture = false;
                }

                if (PitchCH != 0)//遥控器有话说，这时候一般是要实验手瞄前哨站
                {
                    float SetPitch = 0;
                    if (PitchCH > 0)    SetPitch =  PitchAngleLimit.Up   * ( PitchCH/660.0f);
                    if (PitchCH < 0)    SetPitch =  PitchAngleLimit.Down * (-PitchCH/660.0f);
                    SetGimbalAngle(SetPitch,  CtrlSetAngle.yaw);
                    Sanf_pitch_gain = 0;//暂时屏蔽pitch扫描
                    Have_Pitch_Ch->Online();
                }

                if(Last_Closed_Loop_Pitch != Closed_Loop_e::Imu)
                {
                    CtrlSetAngle.pitch = *ActuallAngle.pitch;
                    SetAngle.pitch = *ActuallAngle.pitch;
                }

                float yaw_change = Sanf_NoBeing_Hit_ChangeYaw_Angle*(left_false_right_ture?(-1):(1));
                if (Receive_Big_Info.Struct.OutPost_Aim_In_Advance)
                {
                    yaw_change /= 5.0f;//前哨站预瞄，yaw扫描速度为原来的1/5
                }

                ChangeAngle(Sanf_ChangePitch_Angle*(up_false_down_ture?(-1):(1)), yaw_change);
                ShootCmd = false;

                break;
            }
        }
        SetWorking(Receive_Big_Info.Struct.Woring);
        if (!Receive_Big_Info.Struct.Woring)
        {
            SetAngle.pitch = * ActuallAngle.pitch;
            CtrlSetAngle.pitch = * ActuallAngle.pitch;
            SetAngle.yaw = * ActuallAngle.yaw;
            CtrlSetAngle.yaw = * ActuallAngle.yaw;

        }

        ChangleLimitAngle((Yaw_Rangle_e)Receive_Big_Info.Struct.Yaw_Rangle);
        Fire.Ready(Receive_Big_Info.Struct.Shoot_Ready && Receive_Big_Info.Struct.Woring);
       

        // if(Visual_Rx.attack_mode == 0x02)    //定头
        // {
        //     Fire.ShootSpeed = 5400;
        // }
        // else
        // {
        //     Fire.ShootSpeed = 4050;
        // }

        static float last_minor_device_shoot_ms = 0.0f;
        static uint8_t last_vision_manual = 1;

        if(Mode == Vision)
        {
            if(Receive_Big_Info.Struct.pre_aim_small_device == 1)
            {
                uint8_t minor_device_shoot_flag = 0;
                common_shoot_flag = ShootCmd && (Receive_Big_Info.Struct.Fire_Hot < 8 ? 1 : 0) ;

                // common_shoot_flag = ShootCmd && Receive_Big_Info.Struct.Can_Fire;

                if(Receive_Big_Info.Struct.vision_manual)
                {
                    last_minor_device_shoot_ms = 0.0f;
                    Fire.ShootOne(common_shoot_flag);
                }
                else
                {
                    if ((last_vision_manual == 1) || (last_minor_device_shoot_ms == 0.0f))
                    {
                        last_minor_device_shoot_ms = now_ms;
                    }

                    if ((now_ms - last_minor_device_shoot_ms) >= 600.0f)
                    {
                        minor_device_shoot_flag = 1;
                        last_minor_device_shoot_ms = now_ms;
                    }

                    Fire.ShootOne(common_shoot_flag && minor_device_shoot_flag);
                }

                last_vision_manual = Receive_Big_Info.Struct.vision_manual;
            }
            else
            {
                last_minor_device_shoot_ms = 0.0f;
                last_vision_manual = 1;
                Fire.ShootSpeedMode(ShootCmd && (Receive_Big_Info.Struct.Fire_Hot < 8 ? 1 : 0) && shoot_cmd_flag);  //热量满是13 限到10
                // Fire.ShootSpeedMode(ShootCmd && Receive_Big_Info.Struct.Can_Fire  && shoot_cmd_flag);  //热量满是13 限到10
            }
        }
        else
        {
            last_minor_device_shoot_ms = 0.0f;
            last_vision_manual = 1;
            if(Receive_Big_Info.Struct.manual_single_shot == 1)
            {
                Fire.ShootOne(ShootCmd && (Receive_Big_Info.Struct.Fire_Hot < 8 ? 1 : 0));
                // Fire.ShootOne(ShootCmd && Receive_Big_Info.Struct.Can_Fire);
            }
            else 
            {
                Fire.ShootSpeedMode(ShootCmd && (Receive_Big_Info.Struct.Fire_Hot < 8?1:0) );    //连发
                // Fire.ShootSpeedMode(ShootCmd && Receive_Big_Info.Struct.Can_Fire);    //连发
            }
           
        }
        
        if (Yaw->motor_online_flag_)
        {
            MotorCalc();
            MotorCtrl();
        }
        else//可能是死亡关机了，上电后需要重新校准
        {
            Send_To_Big_Info.Struct.feed_cmd = 0;//YAW电机掉电此时的推算朝向不准
            Send_to_BigYaw();
            Limit_Calibration_Blocking();
        }

        Last_Closed_Loop_Pitch = Closed_Loop_Pitch;
        Last_Mode = Mode;

        Send_to_BigYaw();
        Last_ms = now_ms;

    }


    /**
     * @brief P轴重补 ,拟合法
     * @return GravityCompensationTorque 重力补偿扭矩
     */
    float SmallGimbal_Ctrl_c::CalcGravityCompensation(void)
    {
        float angle_diff_pitch0 = *ActuallAngle.pitch + FITTING_COMPENSATE_ANGLE;
        float GravityCompensationTorque = FITTING_COMPENSATE_K*cos(angle_diff_pitch0*DEGREE_2_RAD);//重力到转轴力臂
        return GravityCompensationTorque;
    }

    /**
     * @brief 基于视觉的yaw角速度前馈
     * @param velocity_vis 视觉测量的yaw角速度，
     * @return YawSpeedFeedforward 需要前馈的yaw轴速度
     */

    float SmallGimbal_Ctrl_c::YawSpeedFeedforwardVis(float velocity_vis)
    {
        float YawSpeedFeedforward = yaw_speedfeedforward_gain * velocity_vis;
        return YawSpeedFeedforward;
    }
    

    float SmallGimbal_Ctrl_c::YawAccelerationFeedforwardVis(float acceleration_vis)
    {
        float YawAccelerationFeedforward = yaw_accelerationfeedforward_gain * acceleration_vis;
        return YawAccelerationFeedforward;
    }


    /**
     * @brief 基于视觉的pitch角速度前馈
     * @param velocity_vis 视觉测量的pitch角速度，
     * @return PitchSpeedFeedforward 需要前馈的pitch轴速度
     */
    float SmallGimbal_Ctrl_c::PitchSpeedFeedforwardVis(float velocity_vis)
    {
        float PitchSpeedFeedforward = pitch_speedfeedforward_gain * velocity_vis;
        return PitchSpeedFeedforward;
    }


    float SmallGimbal_Ctrl_c::PitchAccelerationFeedforwardVis(float acceleration_vis)
    {
        float PitchAccelerationFeedforward = pitch_accelerationfeedforward_gain * acceleration_vis;
        return PitchAccelerationFeedforward;
    }


    /**
     * @brief 计算电机控制值
     */
    float pitch_offset = -1.5f;
    float debug_angle = 0.0f;

    void SmallGimbal_Ctrl_c::MotorCalc(void)
    {
        static uint16_t enable_flag = 0;
        enable_flag++;
        if (enable_flag > 1000)    //每1000次循环重新使能一次电机，防止掉线
        {
            enable_flag = 0;
            Pitch.motor->DmMotorStateSet(Motor_n::DmMotor_n::DmDriver_c::DM_CMD_MOTOR_MODE);
        }
        Actuall_Pitch = Imu_Data->Pitch_calibrated;

        YawAngle_Range_Deal();
        PitchAngle_Rang_Deal();
        
        CalcSmallYawCanChangeRange();   //计算小yaw左右限位

        Fire.Motor_Calc();

        if (Working)
        {
            Yaw->Enable();

            yaw_speedfeedforward = YawSpeedFeedforwardVis(Visual_Rx.yaw_vel);    //引入视觉测量的yaw角速度前馈
            yaw_accelerationfeedforward = YawAccelerationFeedforwardVis(Visual_Rx.yaw_acc); //引入视觉测量的yaw角加速度前馈
            pitch_speedfeedforward = PitchSpeedFeedforwardVis(Visual_Rx.pitch_vel);    //引入视觉测量的pitch角速度前馈
            pitch_accelerationfeedforward = PitchAccelerationFeedforwardVis(Visual_Rx.pitch_acc); //引入视觉测量的pitch角加速度前馈

            if (Closed_Loop_Yaw == Encoder)
            {
                yaw_speedfeedforward = 0;
                yaw_accelerationfeedforward = 0;
                Yaw_Position_Error = User_Maths.float_min_distance(YAW_Lock_angle, Yaw->motor_data_.motor_processed_data.relative_angle_180, -180.0f, 180.0f); //寻最小值
                Yaw->DjiMotorSetRef(Yaw_Position_Error ); 
            }
            else
            {   
                Yaw_Position_Error = User_Maths.float_min_distance(SetAngle.yaw, *ActuallAngle.yaw, -180.0f, 180.0f); //寻最小值
                SmallYawSetAngleLimit();    //小yaw范围限幅
                Yaw->DjiMotorSetRef(Yaw_Position_Error);
            }
            if (Closed_Loop_Pitch == Encoder)
            {
                pitch_speedfeedforward = 0;
                pitch_accelerationfeedforward = 0;
                Pitch_Position_Error = User_Maths.float_min_distance(SetAngle.pitch, Pitch.motor->motor_data_.motor_processed_data.relative_angle_180, -180.0f, 180.0f); //寻最小值
                Pitch.Output = Pitch.motor->PIDCalculate(&Pitch_Position_Error) + CalcGravityCompensation();
                // Pitch.Output = Pitch.motor->PIDCalculate(&Pitch_Position_Error) ;   //调重补用的
                Pitch.motor->SetMITData(0,0,0,0,Pitch.Output);
            }
            else
            {
                Pitch_Position_Error = User_Maths.float_min_distance(SetAngle.pitch, *ActuallAngle.pitch, -180.0f, 180.0f); //寻最小值
                Pitch.Output = Pitch.motor->PIDCalculate(&Pitch_Position_Error) + CalcGravityCompensation();
                Pitch.motor->SetMITData(0,0,0,0,Pitch.Output);
            }
        }
        else
        {
            Pitch.motor->motor_controller_.angle_PID->Clear();
            Pitch.motor->SetMITData(0,0,0,0,0);
            Yaw->Disable();
            Yaw->DjiMotorSetRef(0);
        }
    }

    void SmallGimbal_Ctrl_c::MotorCtrl(void) 
    {
        Pitch.SendCtrl();
        Motor_n::DjiMotor_n::DjiMotorControl(); // 逐个算 PID
        Motor_n::DjiMotor_n::set_GiveCurrent(); // 把 PID 输出写进分组缓冲
        Motor_n::DjiMotor_n::MotorTransmit();   // 统一发送
    }


    /**
     * @brief 最低限位校准
     * @note  头向下低直到堵转计时
     */
    void SmallGimbal_Ctrl_c::Limit_Calibration_Blocking(void)
    {
        uint16_t Calibration = 0;

        Pitch.motor->DmMotorStateSet(Motor_n::DmMotor_n::DmDriver_c::DM_CMD_MOTOR_MODE);    //电机使能

        Pitch.motor->SetMITData(0,0,0,0,-0.5);

        do {
            if (Pitch.motor->motor_data_.motor_raw_data.feedback_speed < 1.0f &&Pitch.motor->motor_online_flag_)
                Calibration++;
            Pitch.motor->DmMotorStateSet(Motor_n::DmMotor_n::DmDriver_c::DM_CMD_MOTOR_MODE);    //电机使能
            Pitch.SendCtrl();

            Yaw->Enable();
            Yaw_Position_Error = User_Maths.float_min_distance(0, Yaw->motor_data_.motor_processed_data.relative_angle_180, 0.0f, 360.0f); //寻最小值
            Yaw->DjiMotorSetRef(Yaw_Position_Error);
            Motor_n::DjiMotor_n::DjiMotorControl(); // 逐个算 PID
            Motor_n::DjiMotor_n::set_GiveCurrent(); // 把 PID 输出写进分组缓冲
            Motor_n::DjiMotor_n::MotorTransmit();   // 统一发送
            vTaskDelay(1);
        }while(Calibration < 1000);
        
        // InitFlag = true;

        Yaw->DjiMotorSetRef(0);
        Yaw->MotorDataClear(); //清后用累计编码值做限位
        Actuall_Pitch = Imu_Data->Pitch;
        
        PitchMotorAngleLimit.Down =Pitch.motor->motor_data_.motor_raw_data.position;     //此时PITCH电机会在机械限位的最低点
        PitchMotorAngleLimit.Up = PitchMotorAngleLimit.Down + Pitch_Angle_Range;          //最低点加可活动范围即可变为上限

        PitchEncoderAngleLimit.Down = Pitch.motor->motor_data_.motor_processed_data.relative_angle_180; //编码器角度限位
        PitchEncoderAngleLimit.Up = PitchEncoderAngleLimit.Down + Pitch_Angle_Range * 57.3f; //编码器角度限位

        yaw_zero_offset = Imu_Data->Yaw;
        corrected_yaw = 0.0f;
        CtrlSetAngle.yaw = *ActuallAngle.yaw;
        CtrlSetAngle.pitch = Actuall_Pitch;

        SetAngle.yaw = *ActuallAngle.yaw;
        SetAngle.pitch = Actuall_Pitch;
    }




    /**************************************************云台相关成员函数***************************************************************/

    /***************************************************回调相关计算函数****************************************************************/
    /**
     * 初始化
     * @param range_max 数值范围是±range_max
     * @param current_value 当前电机编码值
     */
    inline void DM_Motor_c::InitAngleRangeAndValue(float range_max, float current_value)
    {
        this->Range_Max = range_max;
        this->Double_Range_Max = range_max * 2;
        this->TargetRelativeAngle = current_value;
        this->Last_Value = current_value;
    }


    /**
     * 更新数值
     * @param current_value 当前电机编码值
     */
    void DM_Motor_c::AngleUpdate(float current_value)
    {
        float delta = current_value - Last_Value;
        // 增加数值
        TargetRelativeAngle += delta;
        // 溢出处理
        if (delta > Range_Max)
        {
            TargetRelativeAngle -= Double_Range_Max;
        }
        else if (delta < -Range_Max)
        {
            TargetRelativeAngle += Double_Range_Max;
        }
        Last_Value = current_value;
    }

    /**
     * 获取归一化后的弧度数值
     * @return 归一化后的弧度数值（范围是±3.14）
     */
    float DM_Motor_c::GetNormalizedRadiance() const
    {
        constexpr float double_pi = 2 * M_PI;        //constexpr 代表编译期常量,即编译期时已经计算好了
        //rasult 表示去除整圈的角度范围在+—2pi之间,计算原理是未归一化的角度-（当前值/2pi的整数部分，利用int截断小数的部分其余）*2pi
        float result = TargetRelativeAngle - static_cast<float>(static_cast<int>(TargetRelativeAngle / double_pi)) * double_pi;
        /*归一化到+-pi */
        if (result < -M_PI)
        {
            result += double_pi;
        }else if (result > M_PI)
        {
            result -= double_pi;
        }
        return result;
    }


    /**
     * 获取归一化后的角度数值
     * @return 归一化后的角度数值（范围是±180）
     */
        float DM_Motor_c::GetNormalizedAngle() const
    {
        float angle = 0;
        angle = GetNormalizedRadiance() * 180 / static_cast<float>(M_PI);
        // 转换为 180 ~ 540
        angle += 360;
        // 反转 -180 ~ 180
        angle = 360 - angle;
        return angle;
    }
    /***************************************************回调相关计算函数****************************************************************/

    /* 用户层函数-------------------------------------------------------------------------------------------------*/
    /*初始化封装*/
    void SmallGimbal_Init(void)
    {
        SmallGimbal_Ctrl_c::GetInstance()->Init();
    }




}



















