//
// Created by lenovo on 2025/10/6.
//

#include "BigYaw_Ctrl.hpp"
#include "BigYaw_Config.hpp"
#include "imu_task.h"

namespace
{
    constexpr bool ShouldSuppressAutoResponse(Priority_e priority, uint8_t pre_aim_small_device)
    {
        return priority == Priority_e::Navi_PreAim || pre_aim_small_device == 1;
    }

}




   

namespace BigYaw_Ctrl_n
{


    void Clear_YawOffset(void)
    {
        BigYaw_Ctrl_c::GetInstance()->DM_Yaw.Yaw_Rangle = Normal;
    }
    void Clear_AutoTurnWaiting(void)
    {
        BigYaw_Ctrl_c::GetInstance()->Auto_Turn_Waiting = false;
    }
    void Recover_Scanf(void)
    {
        BigYaw_Ctrl_c::GetInstance()->Send_To_SmallGimbal_Info.Struct.Being_Attack = 0;

        BigYaw_Ctrl_c::GetInstance()->Only_Small_Can_Change_flag = false;
        BigYaw_Ctrl_c::GetInstance()->Sanf_Yangle_gain = SCANF_YAW_GAIN;
    }

    void Recover_YawBigTurn(void)
    {
        BigYaw_Ctrl_c::GetInstance()->YawBigTurn_Cooling = false;
        BigYaw_Ctrl_c::GetInstance()->Sanf_Yangle_gain = SCANF_YAW_GAIN;
    }


    uint16_t hit_count = 0;
    uint16_t last_being_hit_count = 0;

    static void  Chassis_Info_Receive_Deal(BSP_n::Fdcan_c *register_instance)
    {
        BigYaw_Ctrl_c * bigyaw_instance = BigYaw_Ctrl_c::GetInstance();
        memcpy(bigyaw_instance->Forward_data.U8, register_instance->rx_buff_, 8);//后续上场将加上通信掉线检测

        if (bigyaw_instance->Forward_data.Struct.id == 0)//分包接收
        {
            //敌方免伤信息
            bigyaw_instance->Ctrl_Info.Enemy_AgainstHarm.robot_1 = bigyaw_instance->Forward_data.Struct.data.id0.robot_1 == 1? true:false;
            bigyaw_instance->Ctrl_Info.Enemy_AgainstHarm.robot_2 = bigyaw_instance->Forward_data.Struct.data.id0.robot_2 == 1? true:false;
            bigyaw_instance->Ctrl_Info.Enemy_AgainstHarm.robot_3 = bigyaw_instance->Forward_data.Struct.data.id0.robot_3 == 1? true:false;
            bigyaw_instance->Ctrl_Info.Enemy_AgainstHarm.robot_4 = bigyaw_instance->Forward_data.Struct.data.id0.robot_4 == 1? true:false;
            bigyaw_instance->Ctrl_Info.Enemy_AgainstHarm.robot_7 = bigyaw_instance->Forward_data.Struct.data.id0.robot_7 == 1? true:false;
            //枪管热量信息
            bigyaw_instance->Ctrl_Info.Gun_Info.Shoot_Hot  = bigyaw_instance->Forward_data.Struct.data.id0.shooter_heat;
            bigyaw_instance->Ctrl_Info.Gun_Info.Over_Sht_Spd = bigyaw_instance->Forward_data.Struct.data.id0.is_over_fire == 1? true:false;
            bigyaw_instance->Ctrl_Info.Gun_Info.Can_Fire = bigyaw_instance->Forward_data.Struct.data.id0.can_fire == 1? true:false;
            //受击信息
            bigyaw_instance->Ctrl_Info.Being_Hit.Being_hit_Num = bigyaw_instance->Forward_data.Struct.data.id0.Being_hit_Num;

            //优先级模式信息
            if (bigyaw_instance->Forward_data.Struct.data.id0.pre_aim == 1)//前哨站预瞄模式
            {
                bigyaw_instance->Ctrl_Info.Priority = Priority_e::Navi_PreAim;
            }
            else if (bigyaw_instance->Forward_data.Struct.data.id0.priority == 1)// 优先级1: 视觉优先 0:导航优先
            {
                bigyaw_instance->Ctrl_Info.Priority = Priority_e::Vis;
            }
            else
            {
                bigyaw_instance->Ctrl_Info.Priority = Priority_e::Navi;
            }     
      
            //对局信息
            bigyaw_instance->Ctrl_Info.Game_Info.my_color = bigyaw_instance->Forward_data.Struct.data.id0.my_color;
            bigyaw_instance->Ctrl_Info.Game_Info.OutPost_state = bigyaw_instance->Forward_data.Struct.data.id0.OutPost_state;
            bigyaw_instance->Ctrl_Info.Game_Info.pre_aim_small_device = bigyaw_instance->Forward_data.Struct.data.id0.pre_aim_small_device;
            //遥控信息
            bigyaw_instance->Ctrl_Info.ch[0] = bigyaw_instance->Forward_data.Struct.data.id0.ch0-660;
            bigyaw_instance->Ctrl_Info.ch[2] = bigyaw_instance->Forward_data.Struct.data.id0.BigYaw-660;
            bigyaw_instance->Ctrl_Info.ch[3] = bigyaw_instance->Forward_data.Struct.data.id0.ch4-660;
            bigyaw_instance->Ctrl_Info.s[1]  = bigyaw_instance->Forward_data.Struct.data.id0.rs2;
        }
        else
        {
            bigyaw_instance->Ctrl_Info.s[0]  = bigyaw_instance->Forward_data.Struct.data.id1.rs1;
            bigyaw_instance->Ctrl_Info.ch[1] = bigyaw_instance->Forward_data.Struct.data.id1.ch1 - 660;
            if(bigyaw_instance->Forward_data.Struct.data.id1.Being_hit_Count > last_being_hit_count)
            {
                bigyaw_instance->Ctrl_Info.Being_Hit.Is_Being_hit = true ;
            }
            else
            {
                bigyaw_instance->Ctrl_Info.Being_Hit.Is_Being_hit = false;
            }
            bigyaw_instance->Ctrl_Info.game_begin = bigyaw_instance->Forward_data.Struct.data.id1.game_begin == 1? true:false;
            bigyaw_instance->Ctrl_Info.Gun_Info.reload_speed = bigyaw_instance->Forward_data.Struct.data.id1.reload_speed;
            bigyaw_instance->Ctrl_Info.Gun_Info.allowance_17mm = bigyaw_instance->Forward_data.Struct.data.id1.allowance_17mm;
            last_being_hit_count = bigyaw_instance->Forward_data.Struct.data.id1.Being_hit_Count;
        }

        if (bigyaw_instance->Ctrl_Info.Gun_Info.Over_Sht_Spd && bigyaw_instance->SetSmallYaw_Ready_Speed > 4000)
        {
            bigyaw_instance->Ctrl_Info.Gun_Info.Over_Sht_Spd = false;
            bigyaw_instance->SetSmallYaw_Ready_Speed -= 50;
        }

        if( bigyaw_instance->Ctrl_Info.Being_Hit.Is_Being_hit == true)
        {
            hit_count++;
        }
        
    }




    void SmallYaw_Info_Receive_Deal(BSP_n::Fdcan_c *register_instance)
    {
        memcpy(BigYaw_Ctrl_c::GetInstance()->Receive_SmallGimbal_Info.U8, register_instance->rx_buff_, 7);

        if (BigYaw_Ctrl_c::GetInstance()->Receive_SmallGimbal_Info.Struct.feed_cmd)
        {
            if (BigYaw_Ctrl_c::GetInstance()->DM_Yaw.Yaw_Rangle == Normal)    BigYaw_Ctrl_c::GetInstance()->DM_Yaw.Yaw_Rangle = Left;
            if (BigYaw_Ctrl_c::GetInstance()->DM_Yaw.Yaw_Rangle == Left)    BigYaw_Ctrl_c::GetInstance()->YawRangle_Offset_Time->Online();
        }
    }




    /************************************************************大YAW回调函数*****************************************************/
    void YawCallBack(BSP_n::Fdcan_c* register_instance)
    {
        BigYaw_Ctrl_c* BigYaw_Instance = BigYaw_Ctrl_c::GetInstance();
        Motor_n::DmMotor_n::DmDriver_c * CallBackMotor = BigYaw_Instance->DM_Yaw.motor;

        // 获取CAN数据
        register_instance->GetData(CallBackMotor->rx_buffer_.data());

        CallBackMotor->ParseCANData(CallBackMotor->rx_buffer_);
        CallBackMotor->Online();
    }

    /************************************************************大YAW回调函数******************************************************/


    /****************************************************达妙电机函数****************************************************************/
    /**
     * @brief 达妙电机初始化
     */
    void DM_Motor_c::Init(void)
    {
        Prame = GetBigYawPrameConfigPtr();
        MotorConfig = GetBigYawMotorConfigPtr();
        motor = new Motor_n::DmMotor_n::DmDriver_c(*MotorConfig,*Prame);
        motor->motor_controller_.SetSpeedFeedbackPtr(&BigYaw_Ctrl_c::GetInstance()->Imu_Data->Gyro[2]);//记得放在构造函数之后或者构造函数里面
        motor->motor_controller_.SetAngleFeedbackPtr(&Zero_Angle);
        motor->SetCallback(YawCallBack);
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

    /**************************************************大YAW相关成员函数***************************************************************/

    BigYaw_Ctrl_c* BigYaw_Ctrl_c::GetInstance()     //单例模式，返回类的唯一实例
    {
        static BigYaw_Ctrl_c instance;
        return &instance;
    }



    BigYaw_Ctrl_c::BigYaw_Ctrl_c()
        :Yaw_Calc(1.0f, -4.0f, 7.0f)
    {
        DM_Yaw.motor = nullptr;
        DM_Yaw.Prame = nullptr;
        DM_Yaw.MotorConfig = nullptr;
        DM_Yaw.Inited = false;

        DR16 = nullptr;
        YawBigTurn_Cooldown = nullptr;
        AutoTurn_Timeout = nullptr;

        Target_Angle = 0.0f;
    }


    BigYaw_Ctrl_c::~BigYaw_Ctrl_c()
    {
        delete DM_Yaw.motor;
        delete DM_Yaw.MotorConfig;
        delete DM_Yaw.Prame;

        delete DR16;
    }

    void BigYaw_Ctrl_c::Init()
    {
       
        Gimbal_Dwt =BSP_n::DWT_c::Get_DwtInstance();
                /*底盘控制指针*/
        DR16 = Dr16_n::dr16_c::GetInstance();
        /*DR16初始化*/
        DR16->Dr16Init();

        Turn_to_Being_Tracked = new SafeTask_c("Turn_Tracking", 1000, Recover_Scanf,nullptr);
        YawBigTurn_Cooldown = new SafeTask_c("YawBigTurn_Cooldown", 1000, Recover_YawBigTurn,nullptr);
        YawRangle_Offset_Time = new SafeTask_c("Yaw_Offset", 2000, Clear_YawOffset,nullptr);
        AutoTurn_Timeout = new SafeTask_c("AutoTurn_Timeout", 2000, Clear_AutoTurnWaiting,nullptr);
        Info_with_Chassis = new BSP_n::Fdcan_c(&hfdcan3, 0x02, 0x01, FDCAN_STANDARD_ID, Chassis_Info_Receive_Deal);
        Info_with_SmallYaw = new BSP_n::Fdcan_c(&hfdcan1, 0x666, 0x520, FDCAN_STANDARD_ID, SmallYaw_Info_Receive_Deal);
        Info_with_Chassis->SetDLC(8);
        Info_with_SmallYaw->SetDLC(8);

        ChangeYawClosedLoop(Closed_Loop_e::Encoder);

        memset(Forward_data.U8, 0, sizeof(Forward_data_t));
        memset(&Ctrl_Info, 0, sizeof(Ctrl_Info_t));
    }

    void BigYaw_Ctrl_c::SetWorking(bool State)
    {
        Working = State;
    }

    void BigYaw_Ctrl_c::ChangeAngle(float Change_Yaw)
    {
        Target_Angle += Change_Yaw;
    }

    void BigYaw_Ctrl_c::SetGimbalAngle(float Target_Angle)
    {
        this->Target_Angle = Target_Angle;
    }

    void BigYaw_Ctrl_c::ChangeYawClosedLoop(Closed_Loop_e Set_Closed_Loop)
    {
        Closed_Loop = Set_Closed_Loop;
    }


    uint16_t debug_is_being_hit_count = 0; 
    static float LostBeing_hit_Angle_close_with_BigYaw = 0;
    float Being_hit_Angle_close_with_BigYaw = 0;
    float Being_hit_Angle = 0;

    /**
     * @brief 受击检测
     * @return 本周期是否因受击实际执行转向
     */
    bool BigYaw_Ctrl_c::BeingHitDetection(bool suppress_auto_response,
                                          bool &being_hit_this_cycle)
    {
        if (suppress_auto_response)
        {
            Ctrl_Info.Being_Hit.Is_Being_hit = false;//前哨站或打符模式丢弃受击事件
        }

        being_hit_this_cycle = Ctrl_Info.Being_Hit.Is_Being_hit;
        bool auto_turn_this_cycle = false;
        if (!suppress_auto_response && Ctrl_Info.Being_Hit.Is_Being_hit)//被击打
        {
            debug_is_being_hit_count ++;
            //这一段基于达妙电机

            Ctrl_Info.Being_Hit.Is_Being_hit = false;
            //达妙电机
            Being_hit_Angle_close_with_BigYaw = User_Maths.float_min_distance(Armor_Zero_Angle, DM_Yaw.base_motor->motor_data_.motor_raw_data.position, -6.283185, 6.283185)*360.0f/6.283185f;
            Being_hit_Angle_close_with_BigYaw = User_Maths.loop_fp32_constrain(Being_hit_Angle_close_with_BigYaw + 90.0f * Ctrl_Info.Being_Hit.Being_hit_Num, -180.0f, 180.0f);
            Being_hit_Angle = Being_hit_Angle_close_with_BigYaw + *Actual_Angle;
            //计算受击方位

            //要么距离上次被打的位置足够小，要么是近期第一次被揍
            if (abs(LostBeing_hit_Angle_close_with_BigYaw - Being_hit_Angle) < 150.0f || !Only_Small_Can_Change_flag)
            {
                //小yaw转向受击方位
                if (DM_Yaw.Yaw_Rangle == Normal)//只有小yaw没识别到敌人情况下才扭过去
                {
                    Turn_to_Being_Tracked->Online();
                    Send_To_SmallGimbal_Info.Struct.Being_Attack = 1;
                    Only_Small_Can_Change_flag = true;//屏蔽相差大角度方位受击，防止两面受击发癫
                    Sanf_Yangle_gain = 0.0f;//近期屏蔽扫描
                    SetGimbalAngle(Being_hit_Angle);
                    auto_turn_this_cycle = true;
                    LostBeing_hit_Angle_close_with_BigYaw = Being_hit_Angle;
                }
            }
        }

        return auto_turn_this_cycle;
    }

    /**
     * @brief 全向感知
     */
    bool BigYaw_Ctrl_c::OmnidirectionalPerception(bool suppress_auto_response, bool being_hit_this_cycle)
    {
        static bool yaw_big_turn_enable_last = false;
        bool auto_turn_this_cycle = false;

        const bool yaw_big_turn_enable =
            (Receive_SmallGimbal_Info.Struct.yaw_big_turn == 1) &&
            (DM_Yaw.Yaw_Rangle == Normal);
        const bool yaw_big_turn_rising = yaw_big_turn_enable && !yaw_big_turn_enable_last;
        if (!suppress_auto_response && yaw_big_turn_rising && !YawBigTurn_Cooling && !being_hit_this_cycle)
        {
            Turn_to_Being_Tracked->Online();
            YawBigTurn_Cooling = true;
            YawBigTurn_Cooldown->Online();
            Sanf_Yangle_gain = 0.0f;//近期屏蔽扫描
            SetGimbalAngle(*Actual_Angle + 179.5f);
            auto_turn_this_cycle = true;
        }
        yaw_big_turn_enable_last = yaw_big_turn_enable;
        return auto_turn_this_cycle;
    }

    void BigYaw_Ctrl_c::TaskLoop(void)
    {
        static float Last_Ms = 0;
        static bool First_Into_JianLu_Mode = true;
        float Now_Ms = Gimbal_Dwt->GetTimeline_ms();
        static uint8_t cnt = 0;    

        /*
           如果想要实现ms级别的控制
           一般任务周期间隔的ms是个位数级别，原先的gain精度是十位数级别，理论上后者/1000精度更高
           float NAVI_Change_Angle = (now_ms - Last_ms) * Navi_gain / 1000.0f * (Ctrl_Info.ch[2] / 660.0f);
         */
        NAVI_Change_Angle = (Now_Ms - Last_Ms)/1000.0f * Navi_gain * ( Ctrl_Info.ch[2] / 660.0f);  //导航改变大YAW的角度
        DT7_ChangeYaw_Angle = (Now_Ms - Last_Ms)/1000.0f*Dr16_Yangle_gain*(- DR16->dt7_data_.ch[0] / 660.0f);  //dT7改变角度
        Scanf_ChangeYaw_Angle =  -(Now_Ms - Last_Ms)/1000.0f * Sanf_Yangle_gain;//手操

        // Ctrl_Info.Priority = DebugPriority;
        if (Ctrl_Info.Priority == Priority_e::Vis)
        {
            Mode = Vision;//视觉优先
            Send_To_SmallGimbal_Info.Struct.Navi_Mode = 0;
            Send_To_SmallGimbal_Info.Struct.OutPost_Aim_In_Advance  =0;
        }   
        else if (Ctrl_Info.Priority == Priority_e::Navi)
        {
            Send_To_SmallGimbal_Info.Struct.Navi_Mode = 1;
            Send_To_SmallGimbal_Info.Struct.OutPost_Aim_In_Advance  =0;
            Mode = Navigation;//导航优先    
        }                      
        else if (Ctrl_Info.Priority == Priority_e::Navi_PreAim)
        {
            Mode = Navi_PreAim_and_SelfDefense;
            Send_To_SmallGimbal_Info.Struct.Navi_Mode = 1;
            Send_To_SmallGimbal_Info.Struct.OutPost_Aim_In_Advance  =1;//仅左头做前哨站自瞄
        }

        Send_To_SmallGimbal_Info.Struct.manual_single_shot = 0;

        if(DR16->dt7_data_.s1 == DT7_SW_UP && DR16->dt7_data_.s2 == DT7_SW_UP)      //底盘跟随模式 需要大YAW锁陀螺仪
        {
            Jian_Lu = true ;     //遥控器
            Motor_Lock_Encoder = false;    //电机锁陀螺仪
            Send_To_SmallGimbal_Info.Struct.Woring = 1;   //有力
            Send_To_SmallGimbal_Info.Struct.manual_single_shot = 1;
            SetWorking(true);       //有力
        }
        else if(DR16->dt7_data_.s1 == DT7_SW_DOWN && DR16->dt7_data_.s2 == DT7_SW_UP)    //底盘小陀螺 需要大Yaw锁陀螺仪
        {
            Jian_Lu = true;
            Motor_Lock_Encoder = false;  //电机锁陀螺仪
            Send_To_SmallGimbal_Info.Struct.Woring = 1;   //有力
            SetWorking(true);
        }
        else if(DR16->dt7_data_.s1 == DT7_SW_MID && DR16->dt7_data_.s2 == DT7_SW_UP)    //自锁打弹模式 需要大Yaw锁编码器
        {
            Jian_Lu = true ;
            Motor_Lock_Encoder = true;  //电机编码器
            Send_To_SmallGimbal_Info.Struct.Woring = 1;   //有力
            SetWorking(true);
        }
        else if(DR16->dt7_data_.s2 == DT7_SW_MID )    //导航模式
        {
            Jian_Lu = false ;
            Motor_Lock_Encoder = false;  //电机锁陀螺仪
            Send_To_SmallGimbal_Info.Struct.Woring = 1;   //有力
            SetWorking(true);
        }
        else      //其他直接无力
        {
            Jian_Lu = false ;
            Motor_Lock_Encoder = false;  //电机锁陀螺仪
            Send_To_SmallGimbal_Info.Struct.Woring = 0;   //无力
            Target_Angle = *Actual_Angle;
            SetWorking(false);
        }

        if(DR16->is_online_== false)
        {
            Jian_Lu = false ;
            SetWorking(false);
        }

        if (Jian_Lu == true)
        {
            if(Motor_Lock_Encoder == true)
            {
                if(First_Into_JianLu_Mode == true)
                {
                    while(DM_Yaw.motor->motor_online_flag_ == false)
                    {
                        DM_Yaw.motor->DmMotorStateSet(Motor_n::DmMotor_n::DmDriver_c::DM_CMD_MOTOR_MODE);
                        vTaskDelay(1);
                    }//等待电机在线
                    Target_Angle = DM_Yaw.motor->motor_data_.motor_processed_data.relative_angle_180;
                    First_Into_JianLu_Mode = false;
                }
                ChangeYawClosedLoop(Closed_Loop_e::Encoder);
                if(Last_Closed_Loop != Closed_Loop_e::Encoder)
                {
                    Target_Angle = DM_Yaw.motor->motor_data_.motor_processed_data.relative_angle_180;
                }
            }
            else
            {
                ChangeYawClosedLoop(Closed_Loop_e::Imu);
                if(Last_Closed_Loop != Closed_Loop_e::Imu)
                {
                    Target_Angle = *Actual_Angle;
                }
            }
            ChangeAngle(DT7_ChangeYaw_Angle);    
        }
        else
        {
            const bool suppress_auto_response = ShouldSuppressAutoResponse(
                Ctrl_Info.Priority,
                Ctrl_Info.Game_Info.pre_aim_small_device);

            ChangeYawClosedLoop(Closed_Loop_e::Imu);
            if(Last_Closed_Loop != Closed_Loop_e::Imu)
            {
                Target_Angle = *Actual_Angle;
            }

            bool being_hit_this_cycle = false;
            const bool being_hit_auto_turn = BeingHitDetection(
                suppress_auto_response,
                being_hit_this_cycle);
            const bool omnidirectional_auto_turn = OmnidirectionalPerception(
                suppress_auto_response,
                being_hit_this_cycle);
            if (being_hit_auto_turn || omnidirectional_auto_turn)
            {
                Auto_Turn_Waiting = true;
                Auto_Turn_Target_Angle = Target_Angle;
                AutoTurn_Timeout->Online();
            }

            if (Auto_Turn_Waiting)
            {
                const float auto_turn_angle_error = User_Maths.float_min_distance(
                    Auto_Turn_Target_Angle,
                    *Actual_Angle,
                    -180.0f,
                    180.0f);
                if (auto_turn_angle_error > -1.0f && auto_turn_angle_error < 1.0f)
                {
                    Auto_Turn_Waiting = false;
                }
            }

            switch (Mode)
            {
                case Navi_PreAim_and_SelfDefense:
                {
                    // if ( DM_Yaw.Yaw_Rangle == Right)//禁止右偏头
                    //      DM_Yaw.Yaw_Rangle = Normal;
                }
                case Vision:

                    if ( DM_Yaw.Yaw_Rangle == Left)
                        SetGimbalAngle(*Actual_Angle 
                                        + Receive_SmallGimbal_Info.Struct.Union.emery_offset_angle
                                            );
                    else 
                    {
                        ChangeAngle(DT7_ChangeYaw_Angle);
                        if (Ctrl_Info.game_begin && !Auto_Turn_Waiting)
                            ChangeAngle(NAVI_Change_Angle);
                    }
                    break;
                case Navigation:
                    if ( DM_Yaw.Yaw_Rangle == Left)
                         SetGimbalAngle(*Actual_Angle 
                                         + Receive_SmallGimbal_Info.Struct.Union.emery_offset_angle
                                            );
                    else 
                    {
                        ChangeAngle(DT7_ChangeYaw_Angle);
                        if (Ctrl_Info.game_begin && !Auto_Turn_Waiting)
                            ChangeAngle(NAVI_Change_Angle);
                    }
                        
                    break;
                
                default:
                    break;
            }
        }


        static bool Reset = true;
        if (DR16->dt7_data_.ch[4] > -100) Reset = true; //拨杆回中
        else if (DR16->dt7_data_.ch[4] < -600 && Reset)
        {
            Reset = false;
            Ready = !Ready;//摩擦轮开关状态切换
        }
        if (DR16->dt7_data_.ch[4] > 600)  Shoot = true;
        else                    Shoot = false;

        if (Jian_Lu) {//检录
            Send_To_SmallGimbal_Info.Struct.Shoot_Ready = Ready;   //摩擦轮手控
            Send_To_SmallGimbal_Info.Struct.JianLu = 1;         //置0开火由ShootCmd位控制
            Send_To_SmallGimbal_Info.Struct.Shoot_Cmd = Shoot;     //遥控器拨轮控制
            Send_To_SmallGimbal_Info.Struct.vision_manual = 0; 

        } else {
            Send_To_SmallGimbal_Info.Struct.JianLu  = 0;     //开火由视觉接控 不由Shoot_Cmd接控

            if(DR16->dt7_data_.s1 == DT7_SW_UP && DR16->dt7_data_.s2 == DT7_SW_MID)
            {
                //在家调车，备场区验证自瞄颜色用这个，防止自瞄锁上自动开火
                Send_To_SmallGimbal_Info.Struct.Shoot_Ready  = Ready;   //开局摩擦轮常闭
                Send_To_SmallGimbal_Info.Struct.Shoot_Cmd  = Shoot;     //遥控器拨轮控制
                Send_To_SmallGimbal_Info.Struct.vision_manual = 1; 
            }
            else
            {
                //比赛用这个，自瞄锁上就开射
                Send_To_SmallGimbal_Info.Struct.Shoot_Ready  = 1;   //开局摩擦轮常闭
                Send_To_SmallGimbal_Info.Struct.Shoot_Cmd  = 1;     //遥控器拨轮控制
                Send_To_SmallGimbal_Info.Struct.vision_manual = 0;
            }
        }

        Last_Closed_Loop = Closed_Loop;

        Send_to_SmallYaw();
       
        if (++cnt >= 2)
        {
            cnt = 0;
            Send_to_Chassis();
        }
        MotorCalc();
        MotorCtrl();
        Last_Ms = Now_Ms;

    }

    /**
     * @brief 发送给小yaw控制信息
     */
    bool debug_outpost = false;
    void BigYaw_Ctrl_c::Send_to_SmallYaw(void)
    {
        //转发扫描范围
        Send_To_SmallGimbal_Info.Struct.Yaw_Rangle =  DM_Yaw.Yaw_Rangle;


        //转发对局信息
        Send_To_SmallGimbal_Info.Struct.pre_aim_small_device  = Ctrl_Info.Game_Info.pre_aim_small_device;

        //转发枪管热量
        Send_To_SmallGimbal_Info.Struct.Fire_Hot = Ctrl_Info.Gun_Info.Shoot_Hot; 
        //转发开火状态
        Send_To_SmallGimbal_Info.Struct.Can_Fire  = Ctrl_Info.Gun_Info.Can_Fire == 1? true:false;//1代表开火 0代表关火


        Send_To_SmallGimbal_Info.Struct.allowance_17mm = Ctrl_Info.Gun_Info.allowance_17mm ;

        Send_To_SmallGimbal_Info.Struct.Pitch_CH = DR16->dt7_data_.ch[1] + 660;

        Send_To_SmallGimbal_Info.Struct.reload_speed = Ctrl_Info.Gun_Info.reload_speed;


        Send_To_SmallGimbal_Info.Struct.robot_1_AgainstHarm = Ctrl_Info.Enemy_AgainstHarm.robot_1;
        Send_To_SmallGimbal_Info.Struct.robot_2_AgainstHarm = Ctrl_Info.Enemy_AgainstHarm.robot_2;
        Send_To_SmallGimbal_Info.Struct.robot_3_AgainstHarm = Ctrl_Info.Enemy_AgainstHarm.robot_3;
        Send_To_SmallGimbal_Info.Struct.robot_4_AgainstHarm = Ctrl_Info.Enemy_AgainstHarm.robot_4;
        Send_To_SmallGimbal_Info.Struct.robot_7_AgainstHarm = Ctrl_Info.Enemy_AgainstHarm.robot_7;

        memcpy(Info_with_SmallYaw->tx_buff_, Send_To_SmallGimbal_Info.U8, 8);

        Info_with_SmallYaw->Transmit(1);
    }


    /**
     * @brief 发送给Chassis控制信息
     */

     float debug_yaw_angle = 0;

    void BigYaw_Ctrl_c::Send_to_Chassis(void)
    {
        Send_To_Chassis_Info.Struct.ch[0] = DR16->dt7_data_.ch[2] + 660;
        Send_To_Chassis_Info.Struct.ch[1] = DR16->dt7_data_.ch[3] + 660;

        Send_To_Chassis_Info.Struct.s[0] = DR16->dt7_data_.s1;
        Send_To_Chassis_Info.Struct.s[1] = DR16->dt7_data_.s2;

        // uint8_t low  = Receive_SmallGimbal_Info.Struct.yaw_angle[0] ;
        // uint8_t high = Receive_SmallGimbal_Info.Struct.yaw_angle[1];

        // // 先拼成 uint16_t，避免位运算时符号扩展问题
        // uint16_t raw_u16 = static_cast<uint16_t>(low)
        //                 | (static_cast<uint16_t>(high) << 8);

        // // 按协议解释为有符号值
        // int16_t raw_i16 = static_cast<int16_t>(raw_u16);

	    // debug_yaw_angle =  static_cast<float>(raw_i16) / 100.0f; // 假设协议规定的单位是 0.01 度

    
        Send_To_Chassis_Info.Struct.yaw_angle[0] = Receive_SmallGimbal_Info.Struct.yaw_angle[0];
        Send_To_Chassis_Info.Struct.yaw_angle[1] = Receive_SmallGimbal_Info.Struct.yaw_angle[1];


        memcpy(Info_with_Chassis->tx_buff_, Send_To_Chassis_Info.U8,8);
        Info_with_Chassis->Transmit(1);
    }

    void BigYaw_Ctrl_c::MotorCalc(void)
    {
        static uint16_t enable_flag = 0;
        enable_flag++;
        if (enable_flag > 1000)    //每1000次循环重新使能一次电机，防止掉线
        {
            enable_flag = 0;
            DM_Yaw.motor->DmMotorStateSet(Motor_n::DmMotor_n::DmDriver_c::DM_CMD_MOTOR_MODE);
        }

        if (Closed_Loop == Encoder)
        {
            Target_Angle = User_Maths.loop_fp32_constrain(Target_Angle, -180.0f, 180.0f);
            Position_Error = User_Maths.float_min_distance(Target_Angle, DM_Yaw.motor->motor_data_.motor_processed_data.relative_angle_180, -180.0f, 180.0f);     //计算位置误差
        }
        else
        {
            Target_Angle = User_Maths.loop_fp32_constrain(Target_Angle, -180.0f, 180.0f);
            Position_Error = User_Maths.float_min_distance(Target_Angle, *Actual_Angle, -180.0f, 180.0f);     //计算位置误差
        }

        if (Working)
        {
            DM_Yaw.Output = DM_Yaw.motor->PIDCalculate(&Position_Error);
            DM_Yaw.motor->SetMITData(0,0,0,0,DM_Yaw.Output);

        }
        else
        {
             DM_Yaw.motor->SetMITData(0,0,0,0,0);
        }
    }

    void BigYaw_Ctrl_c::MotorCtrl(void)
    {
        DM_Yaw.SendCtrl();
    }







    /**************************************************大YAW相关成员函数***************************************************************/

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
    void BigYaw_Init(void)
    {
        BigYaw_Ctrl_c::GetInstance()->Init();
    }




}



















