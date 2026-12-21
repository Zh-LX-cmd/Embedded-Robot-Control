#include "Fire.hpp"
#include "bsp_dwt.hpp"
#include <cmath>


#define Encoder_To_ShootNum 36864 //8192*36/8    = 45度 = 36864   4096 = 5度   28672 35度
#define Tight_Encoder 12288     //15度

constexpr float kJamDetectHoldTime_s = 0.2f; //堵转电流连续超阈值判定时间
Fire_c::Fire_c(void)
:
ReadySpeed(5975), // 6000 注意要改
ShootSpeed(4050),   //10hz = 2700    15 hz 4050   20 hz 5400
JamTorqueThreshold(8800), //卡弹堵转扭矩阈值
ShootNum(0),        //发射弹丸数量
encoder_to_shootone(Encoder_To_ShootNum),
target_angle(0.0f),
actuall_angle(0.0f),
angle_error(0.0f),
angle_feedback_zero(0.0f),
shoot_step_angle(45.0f),
angle_arrive_threshold(500),
angle_arrive_speed_threshold(50.0f),
ReturnPosition(0),  //卡单回退位置
ReturnTime(0),      //卡弹回退周期时间
JamCurrentOverStartTime(-1.0f),
ShootNumWhere(0),
State(NoWork)
{

} 

void Fire_c::Init(void)
{
    L_Motor_Config = GetLeftFireMotorConfigPtr();
    R_Motor_Config = GetRightFireMotorConfigPtr();
    F_Motor_Config = GetToggleDialMotorConfigPtr();
    L_Motor = new Motor_n::DjiMotor_n::DjiDriver_c(*L_Motor_Config);
    R_Motor = new Motor_n::DjiMotor_n::DjiDriver_c(*R_Motor_Config);
    F_Motor = new Motor_n::DjiMotor_n::DjiDriver_c(*F_Motor_Config);

    L_Base = &L_Motor->get_base();
    R_Base = &R_Motor->get_base();
    F_Base = &F_Motor->get_base();

    F_Motor->Enable();
    L_Motor->Enable();
    R_Motor->Enable();

    F_Motor->DjiMotorSetRef(0);
    L_Motor->DjiMotorSetRef(0);
    R_Motor->DjiMotorSetRef(0);

    Fire_delay =  BSP_n::DWT_c::Get_DwtInstance();
    // F_Motor->motor_controller_.SetAngleFeedbackPtr(&angle_feedback_zero);

    // if (F_Motor->motor_data_.motor_fixed_param.encoder_resolution != 0 &&
    //     F_Motor->motor_data_.motor_fixed_param.ratio != 0.0f)
    // {
    //     shoot_step_angle = static_cast<float>(Encoder_To_ShootNum) /
    //                        F_Motor->motor_data_.motor_fixed_param.encoder_resolution *
    //                        360.0f /
    //                        F_Motor->motor_data_.motor_fixed_param.ratio ;
    // }

    SyncDialAngle();
}

/**
 *@brief 设置摩擦轮状态
 *@param ToShoot 开射
 **/
void Fire_c::Ready(bool ToReady)
{
    if (!ToReady)
    {
        State = NoWork;
    }
    else
    {
        if (State == NoWork)
            State = Fire_state_e::Ready;
    }
}

uint16_t return_time = 100;
int16_t  return_current = 3000;
void Fire_c::Motor_Calc(void)
{
    switch (State)
    {
        case Fire_state_e::NoWork:
            R_Motor->DjiMotorSetRef(0);
            L_Motor->DjiMotorSetRef(0);

            F_Motor->motor_controller_.motor_setting.close_loop_type = Motor_n::MotorBaseDef_n::Closeloop_Type_euc::OPEN_LOOP;
            F_Motor->DjiMotorSetRef(0);

            ReturnTime = 0;
            JamCurrentOverStartTime = -1.0f;
            ShootNumWhere = F_Motor->motor_data_.motor_processed_data.total_ecd;
            SyncDialAngle();
        break;

        case Fire_state_e::ShootSpeed:
            L_Motor->DjiMotorSetRef(ReadySpeed);
            R_Motor->DjiMotorSetRef(ReadySpeed);

            F_Motor->motor_controller_.motor_setting.close_loop_type = Motor_n::MotorBaseDef_n::Closeloop_Type_euc::SPEED_LOOP;
            F_Motor->DjiMotorSetRef(ShootSpeed);

            R_Motor->Enable();
            L_Motor->Enable();
            F_Motor->Enable();
            //卡弹检测
            //堵转回馈电流 > JamTorqueThreshold 且持续0.2s
            ReturnTime = 0;
            if (F_Motor->motor_data_.motor_raw_data.force_feedback > JamTorqueThreshold)
            {
                const float now_s = Fire_delay->GetTimeline_s();
                if (JamCurrentOverStartTime < 0.0f)
                {
                    JamCurrentOverStartTime = now_s;
                }
                else if ((now_s - JamCurrentOverStartTime) >= kJamDetectHoldTime_s)
                {
                    State = Fire_state_e::Return;
                    ReturnTime = return_time;//80ms 回退时间
                    JamCurrentOverStartTime = -1.0f;
                }
            }
            else
            {
                JamCurrentOverStartTime = -1.0f;
            }
            ShootNumWhere =F_Motor->motor_data_.motor_processed_data.total_ecd;
            SyncDialAngle();
        break;

        case Fire_state_e::ShootPos:
            L_Motor->DjiMotorSetRef(ReadySpeed);
            R_Motor->DjiMotorSetRef(ReadySpeed);

            F_Motor->motor_controller_.motor_setting.close_loop_type = Motor_n::MotorBaseDef_n::Closeloop_Type_euc::ANGLE_AND_SPEED_LOOP;
            // actuall_angle = F_Motor->motor_data_.motor_processed_data.relative_angle;
            // angle_error = User_Maths.float_min_distance(target_angle, actuall_angle, 0.0f, 360.0f);
            F_Motor->DjiMotorSetRef(ShootNumWhere);
            
            R_Motor->Enable();
            L_Motor->Enable();
            F_Motor->Enable();

            // R_Motor->Disable();
            // L_Motor->Disable();
            // F_Motor->Disable();

            // //到位检测
            // //到位切换Ready，跑速度环，因为位置环到位会震荡
            // if (fabsf(angle_error) < angle_arrive_threshold &&
            //     fabsf(F_Motor->motor_data_.motor_processed_data.speed) < angle_arrive_speed_threshold)
            // {
            //     State = Fire_state_e::Ready;
            //     SyncDialAngle();
            // }

            // if (empty_fire_pending)
            // {
            //     if (fabs(ShootNumWhere - F_Motor->motor_data_.motor_processed_data.total_ecd ) < angle_arrive_threshold) 
            //     {
            //         // 如果发射前后允许发弹量没有变化，则视为空发
            //         if(allowance_17mm == allowance_before_shoot)
            //         {
            //             empty_fire_flag = true ; 
            //         }
            //         else
            //         {
            //             empty_fire_flag = false ;
            //         }

            //         empty_fire_pending = false;
            //     }

            // }

            
            //卡弹检测
            //堵转回馈电流 > JamTorqueThreshold 且持续0.2s
            ReturnTime = 0;
            if (F_Motor->motor_data_.motor_raw_data.force_feedback > JamTorqueThreshold)
            {
                const float now_s = Fire_delay->GetTimeline_s();
                if (JamCurrentOverStartTime < 0.0f)
                {
                    JamCurrentOverStartTime = now_s;
                }
                else if ((now_s - JamCurrentOverStartTime) >= kJamDetectHoldTime_s)
                {
                    State = Fire_state_e::Return;
                    ReturnTime = return_time;//80ms 回退时间
                    JamCurrentOverStartTime = -1.0f;
                }
            }
            else
            {
                JamCurrentOverStartTime = -1.0f;
            }
        break;

        case Fire_state_e::Ready:
            L_Motor->DjiMotorSetRef(ReadySpeed);
            R_Motor->DjiMotorSetRef(ReadySpeed);

            F_Motor->motor_controller_.motor_setting.close_loop_type = Motor_n::MotorBaseDef_n::Closeloop_Type_euc::SPEED_LOOP;
            F_Motor->DjiMotorSetRef(0);

            R_Motor->Enable();
            L_Motor->Enable();
            F_Motor->Enable();

            ReturnTime = 0;
            JamCurrentOverStartTime = -1.0f;
            ShootNumWhere = F_Motor->motor_data_.motor_processed_data.total_ecd;
            SyncDialAngle();
        break;

        case Fire_state_e::Return:
            F_Motor->motor_controller_.motor_setting.close_loop_type = Motor_n::MotorBaseDef_n::Closeloop_Type_euc::OPEN_LOOP;

            F_Motor->DjiMotorSetRef(-return_current);

            R_Motor->Enable();
            L_Motor->Enable();
            F_Motor->Enable();

            ShootNumWhere = F_Motor->motor_data_.motor_processed_data.total_ecd;
            JamCurrentOverStartTime = -1.0f;
            SyncDialAngle();
            
            if (--ReturnTime == 0)  
                State = Fire_state_e::Ready;
    }
    
  
        
}

/**
 * @brief 有开火间隔的连发
 */
void Fire_c::ShootContinuous_HaveInterval(void)
{
    static float Last_Shoot_Time = 0;
    
    if (Fire_delay->GetTimeline_s() - Last_Shoot_Time > 1.0f/frequency)
    {
        if (State != Fire_state_e::Return && State != Fire_state_e::NoWork)
        {
            AddTargetAngle(shoot_step_angle);
            State = Fire_state_e::ShootPos;
            Last_Shoot_Time = Fire_delay->GetTimeline_s();
        }
    }
}

/**
 * @brief 打一颗
 * @param ShootNum 是否击打
 * @note  在输入 否击打 后 输入 击打 才能打出一颗
 */
bool ShootRisingEdge = false;

uint16_t shoot_count = 0;
void Fire_c::ShootOne(bool Shoot)
{
    static bool LastShoot = false;
    ShootRisingEdge = (Shoot == true) && (LastShoot == false);

    LastShoot = Shoot;

    if (!ShootRisingEdge)  return;

    if (State == Fire_state_e::NoWork)    return;//没开摩擦轮

    if (State == Fire_state_e::Return)    return;//卡弹回退中

    if (ShootRisingEdge)
    {
        // AddTargetAngle(shoot_step_angle);


        // // 记录发射前允许发弹量，并记下期望的编码器值以便后续到位检测
        // allowance_before_shoot = allowance_17mm; // 假定 allowance_17mm 为类/全局可访问变量
        // empty_fire_pending = true; // 开始等待比较

        //   // 根据上一发是否为空发选择本次转角（在推进期望编码器值之前设置）
        // // 如果上一发是空发，走回退/小步（Tight_Encoder），否则走正常大步（Encoder_To_ShootNum）

        // if(empty_fire_flag == true)
        // {
        //     encoder_to_shootone = Tight_Encoder ;
        //     empty_fire_flag = false;
        // }
        // else
        // {
        //     encoder_to_shootone = Encoder_To_ShootNum;
        // }

        ShootNumWhere += encoder_to_shootone;
        State = Fire_state_e::ShootPos;
        shoot_count++;
    }
}

/**
 * @brief 打一梭
 * @param ShootNum 发射颗数
 * @note  无冷却
 */
void Fire_c::ShootSome(uint8_t ShootNum)
{
    if (State == Fire_state_e::NoWork)  return;//没开摩擦轮

    if (State == Fire_state_e::Return)  return;//卡弹回退中

    AddTargetAngle(shoot_step_angle * ShootNum);
    State = Fire_state_e::ShootPos;
}

/**
 * @brief 打一颗
 * @param ShootNum 是否击打
 * @note  在输入 否击打 后 输入 击打 才能打出一颗
 */
void Fire_c::ShootSpeedMode(bool Shoot)
{
    if (State == Fire_state_e::NoWork)  return;//没开摩擦轮

    if (State == Fire_state_e::Return)  return;//卡弹回退中

    if (abs(L_Motor->motor_data_.motor_raw_data.feedback_speed) < 3000.0f)
    {
        State = Fire_state_e::Ready;
        return;
    }

    State = Shoot == true?Fire_state_e::ShootSpeed:Fire_state_e::Ready;
}

void Fire_c::SetReady(int16_t Val)
{
    ReadySpeed = Val;
}

void Fire_c::Friction_LimitSpeed(float initial_speed)
{
    FrictionSpeedLimiter.Update(allowance_17mm, initial_speed, ReadySpeed);
}

void Fire_c::SyncDialAngle(void)
{
    actuall_angle = F_Motor->motor_data_.motor_processed_data.relative_angle;
    target_angle = actuall_angle;
    angle_error = 0.0f;
}

void Fire_c::AddTargetAngle(float delta_angle)
{
    target_angle = User_Maths.loop_fp32_constrain(target_angle + delta_angle, 0.0f, 360.0f);
}
