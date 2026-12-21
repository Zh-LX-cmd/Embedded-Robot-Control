//
// Created by lenovo on 2025/9/15.
//

#include "Chassis_Behavior.hpp"
#include "Chassis_Ctrl.hpp"
#include "Chassis_Config.hpp"

using namespace Chassis_Ctrl_n;

namespace AGV_Behavior_n
{
    /***************************************************** 哨兵哨兵底盘用户层文件****************************************************
*                                                     数学解算文件❤❤❤                                                      */

    //速度合成  舵轮解算核心速度代码
    void Calculate_FourWheel_Vh(Wheel_Parameters *Target, float VX, float VY, float VW)
    {
        Target[LF].Vh = sqrt(pow(VX + VW * 0.707107f, 2) + pow(VY - VW * 0.707107f, 2)); // 左前
        Target[LB].Vh = sqrt(pow(VX - VW * 0.707107f, 2) + pow(VY - VW * 0.707107f, 2)); // 左后
        Target[RB].Vh = sqrt(pow(VX - VW * 0.707107f, 2) + pow(VY + VW * 0.707107f, 2)); // 右后
        Target[RF].Vh = sqrt(pow(VX + VW * 0.707107f, 2) + pow(VY + VW * 0.707107f, 2)); // 右前
    }

    void Calculate_FourWheel_Angle(double *target_angle, float VX, float VY, float VW)
    {
        target_angle[LF] = atan2(-(VX + VW * 0.707107f), (VY - VW * 0.707107f)) * 57.29577951308232f; // 左前
        target_angle[LB] = atan2(-(VX - VW * 0.707107f), (VY - VW * 0.707107f)) * 57.29577951308232f; // 左后
        target_angle[RB] = atan2(-(VX - VW * 0.707107f), (VY + VW * 0.707107f)) * 57.29577951308232f; // 右后
        target_angle[RF] = atan2(-(VX + VW * 0.707107f), (VY + VW * 0.707107f)) * 57.29577951308232f; // 右前
    }


    void Angle_to_0_360(double *angle)
    {
        for (int i = 0; i < 4; i++)
        {
            if (angle[i] < 0)
            {
                angle[i] += 360.0f;
            }
            else if (angle[i] >= 360.0f)
            {
                angle[i] -= 360.0f;
            }
        }
    }

    // 将角度差值进行180度回环处理
    double Angle_Reduce_0_180(double D_value)
    {
        while (D_value > 180)
        {
            D_value -= 360;
        }
        while (D_value < -180)
        {
            D_value += 360;
        }
        return D_value;
    }

    // 选择角度调整的最佳路径
    double Angle_Reduce_0_90(double D_value)
    {
        if (D_value > 90)
        {
            D_value = D_value - 180;
        }

        if (D_value < -90)
        {
            D_value = D_value + 180;
        }
        return D_value;
    }

    /**
     * @brief DJI 电机正反向转换函数
     * @note 正转变成反转 反转变成正转
    */
    void DJIMotorDirectionTurn(Motor_n::DjiMotor_n::DjiDriver_c *motor_instance)
    {
        if(motor_instance->motor_controller_.motor_setting.motor_reverse_flag == Motor_n::MotorBaseDef_n::Motor_Reverse_Flag_eb::MOTOR_DIRECTION_NORMAL)
        {
            motor_instance->motor_controller_.motor_setting.motor_reverse_flag = Motor_n::MotorBaseDef_n::Motor_Reverse_Flag_eb::MOTOR_DIRECTION_REVERSE;
        }
        else
        {
            motor_instance->motor_controller_.motor_setting.motor_reverse_flag = Motor_n::MotorBaseDef_n::Motor_Reverse_Flag_eb::MOTOR_DIRECTION_NORMAL;
        }

    }

    void ChassisMotorEnable()
    {
        Chassis_Ctrl_c* chassis_instance = Chassis_Ctrl_c::GetInstance();
        chassis_instance->AGV_Drive_Motor[LF]->Enable();
        chassis_instance->AGV_Drive_Motor[LB]->Enable();
        chassis_instance->AGV_Drive_Motor[RB]->Enable();
        chassis_instance->AGV_Drive_Motor[RF]->Enable();
        chassis_instance->AGV_Rudder_Motor[LF]->Enable();
        chassis_instance->AGV_Rudder_Motor[LB]->Enable();
        chassis_instance->AGV_Rudder_Motor[RB]->Enable();
        chassis_instance->AGV_Rudder_Motor[RF]->Enable();
    }

    void ChassisModeChangeClearPid()
    {
        Chassis_Ctrl_c* chassis_instance = Chassis_Ctrl_c::GetInstance();
        for (int i = 0; i < 4; i++)
        {

            chassis_instance->AGV_Drive_Motor[i]->motor_controller_.angle_PID->Clear();
            chassis_instance->AGV_Rudder_Motor[i]->motor_controller_.angle_PID->Clear();

            chassis_instance->AGV_Drive_Motor[i]->motor_controller_.speed_PID->Clear();
            chassis_instance->AGV_Rudder_Motor[i]->motor_controller_.speed_PID->Clear();
        }
        chassis_instance->Chassis_SpeedX->Clear();
        chassis_instance->Chassis_SpeedY->Clear();
        chassis_instance->Chassis_Follow_Gimal->Clear();
    }

    void ChassisDM6220SelfLock()
    {
        Chassis_Ctrl_c* chassis_instance = Chassis_Ctrl_c::GetInstance();

        for(uint8_t i = 0; i < MotorsPerWheelGroup; i++)
        {
            chassis_instance->AGV_Rudder_Motor[i]->MotorDataClear();
            chassis_instance->AGV_Rudder_Motor[i]->motor_working_status_ = Motor_n::MotorBaseDef_n::Motor_Working_Status_euc::MOTOR_SELF_LOCK;
        }
    }

    void EnableChassisDM6220Staggered()
    {
        static uint16_t enable_flag = 0;
        enable_flag++;
        if (enable_flag % 250 == 0)   // 每250次触发一次
        {
            switch (enable_flag / 250) {
                case 1: // 第1个250次：使能左前电机
                    Chassis_Ctrl_c::GetInstance()->AGV_Rudder_Motor[LF]->Enable();
                    break;
                case 2: // 第2个250次：使能左后电机
                    Chassis_Ctrl_c::GetInstance()->AGV_Rudder_Motor[LB]->Enable();
                    break;
                case 3: // 第3个250次：使能右后电机
                    Chassis_Ctrl_c::GetInstance()->AGV_Rudder_Motor[RB]->Enable();
                    break;
                case 4: // 第4个250次：使能右前电机，并重置计数器
                    Chassis_Ctrl_c::GetInstance()->AGV_Rudder_Motor[RF]->Enable();
                    enable_flag = 0;
                    break;
                default:
                    // 正常情况下不会执行到这里
                    break;
            }
        }
    }

    static bool all_motor_online_flag = false ; 
    bool AreAllMotorsOnline()
    {
        Chassis_Ctrl_c* chassis_instance = Chassis_Ctrl_c::GetInstance();
        

        if(chassis_instance->AGV_Drive_Motor[LF]->motor_online_flag_ == true && chassis_instance->AGV_Drive_Motor[LB]->motor_online_flag_ == true && chassis_instance->AGV_Drive_Motor[RB]->motor_online_flag_ == true && chassis_instance->AGV_Drive_Motor[RF]->motor_online_flag_ == true
            && chassis_instance->AGV_Rudder_Motor[LF]->motor_online_flag_ == true && chassis_instance->AGV_Rudder_Motor[LB]->motor_online_flag_ == true && chassis_instance->AGV_Rudder_Motor[RB]->motor_online_flag_ == true && chassis_instance->AGV_Rudder_Motor[RF]->motor_online_flag_ == true )
        {
            all_motor_online_flag = true;
        }
        else
        {
            all_motor_online_flag = false ; 
        }

        return all_motor_online_flag ; 

    }




    void ramp_limit(float *input, float *last_num, float step)
    {
        float delta = *input - *last_num;
        if (fabsf(delta) > step)
        {
            *input = *last_num + (delta > 0.0f ? step : -step);
        }
        *last_num = *input;
    }

    static void WheelSpeedAngleToVec(float wheel_speed, float wheel_angle_deg, float *vx_component, float *vy_component)
    {
        const float angle_rad = wheel_angle_deg * 0.01745329252f;
        *vx_component = -wheel_speed * sinf(angle_rad);
        *vy_component =  wheel_speed * cosf(angle_rad);
    }

    /**
     * @brief 舵轮底盘正解算：由8个电机反馈值反推底盘速度
     * @note 轮驱电机线速度反馈单位为m/s；舵向电机反馈角度单位为度
     * @note 输出同时给出云台坐标系与底盘坐标系速度，单位均为m/s
     */
    void ChassisForwardKinematicsCalc()
    {
        Chassis_Ctrl_c *chassis_instance = Chassis_Ctrl_c::GetInstance();

        float wheel_vx_sum = 0.0f;
        float wheel_vy_sum = 0.0f;
        float rotational_velocity_sum = 0.0f;

        const float half_wheelbase_m = WHEEL_BASE * 0.0005f;
        const float half_track_width_m = TRACK_WIDTH * 0.0005f;

        for (int i = 0; i < MotorsPerWheelGroup; i++)
        {
            const float drive_speed_feedback_mps = chassis_instance->AGV_Drive_Motor[i]->motor_data_.motor_processed_data.linear_speed;
            const float rudder_angle_feedback = chassis_instance->AGV_Rudder_Motor[i]->motor_data_.motor_processed_data.relative_angle;

            float vx_component = 0.0f;
            float vy_component = 0.0f;
            WheelSpeedAngleToVec(drive_speed_feedback_mps, rudder_angle_feedback, &vx_component, &vy_component);

            wheel_vx_sum += vx_component;
            wheel_vy_sum += vy_component;

            float wheel_x_m = 0.0f; // 向左为正
            float wheel_y_m = 0.0f; // 向前为正
            switch (i)
            {
            case LF:
                wheel_x_m = half_track_width_m;
                wheel_y_m = half_wheelbase_m;
                break;
            case LB:
                wheel_x_m = half_track_width_m;
                wheel_y_m = -half_wheelbase_m;
                break;
            case RB:
                wheel_x_m = -half_track_width_m;
                wheel_y_m = -half_wheelbase_m;
                break;
            case RF:
                wheel_x_m = -half_track_width_m;
                wheel_y_m = half_wheelbase_m;
                break;
            default:
                break;
            }
            rotational_velocity_sum += wheel_y_m * vx_component - wheel_x_m * vy_component;
        }

        chassis_instance->Feedback_Gimbal_Vx = wheel_vx_sum * 0.25f;
        chassis_instance->Feedback_Gimbal_Vy = wheel_vy_sum * 0.25f;

        const float gimbal_chassis_angle_rad = static_cast<float>(chassis_instance->Gimbal_Chasssis_Angle) * 0.01745329252f;
        const float sin_theta = sinf(gimbal_chassis_angle_rad);
        const float cos_theta = cosf(gimbal_chassis_angle_rad);

        // 反旋转回到底盘坐标系
        chassis_instance->Feedback_Chassis_Vx = chassis_instance->Feedback_Gimbal_Vx * cos_theta - chassis_instance->Feedback_Gimbal_Vy * sin_theta;
        chassis_instance->Feedback_Chassis_Vy = chassis_instance->Feedback_Gimbal_Vx * sin_theta + chassis_instance->Feedback_Gimbal_Vy * cos_theta;

        const float rotational_denominator = MotorsPerWheelGroup *
            (half_wheelbase_m * half_wheelbase_m + half_track_width_m * half_track_width_m);
        chassis_instance->Feedback_Chassis_Omega = rotational_denominator > 0.0f
            ? rotational_velocity_sum / rotational_denominator
            : 0.0f;
    }



    /**
     * @brief 底盘速度PID计算函数
     * @note 根据输入的值计算底盘的目标速度
     * @note 跟据遥控器模式和导航模式不同的转换系数，最后转换为转子的速度
     */
    void ChassisSpeedPidCalculate()
    {
        Chassis_Ctrl_c *chassis_instance = Chassis_Ctrl_c::GetInstance();
        chassis_instance->Chassis_Vx = chassis_instance->Chassis_SpeedX->Calc(chassis_instance->Chassis_Rc_x,0);
        chassis_instance->Chassis_Vy = chassis_instance->Chassis_SpeedY->Calc(chassis_instance->Chassis_Rc_y,0);

        static float last_vx = 0.0f;
        static float last_vy = 0.0f;

        ramp_limit(&chassis_instance->Chassis_Vx, &last_vx, 14.0f);
        ramp_limit(&chassis_instance->Chassis_Vy, &last_vy, 14.0f);
                
    }

    Chassis_Behavior_e F_Visual_Navigation_Mode()
    {
        Chassis_Ctrl_c *chassis_instance = Chassis_Ctrl_c::GetInstance();
        static Chassis_Behavior_e Behavior;
        static bool is_navi_on = 0;
        // 裁判系统数据混乱判断条件
        if (chassis_instance->rs2_state == DT7_SW_UP || chassis_instance->rs2_state == DT7_SW_DOWN) // 切换到导航模式开始计时
        {
            is_navi_on = 1;
        }
        if (chassis_instance->Referee->referee_data_.Game_Status.game_progress != 4 && is_navi_on == 1)
        {
            // 受击检测
            static uint16_t current_HP_referee = 400;
            bool being_hit_referee = false;
            if (chassis_instance->Referee->referee_data_.Robot_Status.current_hp < current_HP_referee && chassis_instance->Referee->referee_data_.Robot_Hurt.hurt_type == 0)
                being_hit_referee = true;
            current_HP_referee = chassis_instance->Referee->referee_data_.Robot_Status.current_hp;
            // 受击次数检测
            static uint8_t bit_num = 0;
            if (being_hit_referee == true)
            {
                bit_num++;
                // 受击大于4次认定强制启动
                if (bit_num > 4)
                {
                    bit_num = 0;
                    chassis_instance->game_error = 9;
                }
            }
        }

        //导航模式
        chassis_instance->Chassis_SpeedX->GetMeasure()->Kp = CHASSIS_PSEED_X_KP;  
        chassis_instance->Chassis_SpeedY->GetMeasure()->Kp = CHASSIS_PSEED_X_KP;
        
        if (chassis_instance->navi_data.control.chassis_mode == Chassis_Omni_Move)// 0x01 -> 全向移动
        {
            Behavior = Chassis_Omni_Move; // 全向移动
        }
        else if (chassis_instance->navi_data.control.chassis_mode == Chassis_Gyro_Spin)// 0x02 -> 小陀螺
        {
            Behavior = Chassis_Gyro_Spin; // 小陀螺
        }
        else if (chassis_instance->navi_data.control.chassis_mode == Chassis_High_Spin) // 0x03 -> 原地高速小陀螺
        {
            Behavior = Chassis_High_Spin; // 原地高速
        }
        else if (chassis_instance->navi_data.control.chassis_mode == Chassis_NAVI_Ctrl) // 0x04 -> 导航控制底盘
        {
            Behavior = Chassis_NAVI_Ctrl; // 导航控制底盘
        }
        else if (chassis_instance->navi_data.control.chassis_mode == Chassis_Normal_Bit) // 0x05 -> 受伤小陀螺
        {
            Behavior = Chassis_Normal_Bit; // 原地高速
        }
        // 接收到了错误的模式，直接原地不动了
        else
        {
            chassis_instance->navi_data.control.speed_x = 0.0f;
            chassis_instance->navi_data.control.speed_y = 0.0f;
            Behavior = Chassis_Omni_Move; 
        }

        return Behavior;
    }


    /**
     *  无力模式
     *  直接将电机关闭，设定值也为0
     */
    void F_Chassis_Zero_Force()
    {
        Chassis_Ctrl_c *chassis_instance = Chassis_Ctrl_c::GetInstance();
        for (int i = 0; i < MotorsPerWheelGroup; i++)
        {
            chassis_instance->AGV_Drive_Motor[i]->Disable();     //只是关了标志位
            // chassis_instance->AGV_Rudder_Motor[i]->Disable();
            //这里关闭标志位，之后在计算时检测标志位，如果是停止状态则直接写0
            chassis_instance->AGV_Rudder_Motor[i]->motor_working_status_ = Motor_n::MotorBaseDef_n::Motor_Working_Status_euc::MOTOR_STOP; 
            chassis_instance->AGV_Drive_Motor[i]->DjiMotorSetRef(0);   //设定值为0，即无力
        }

    }


    /**
     *  全向移动模式，无底盘旋转
     *  无旋转角速度，实现坐标转换
     */
    void F_Chassis_Omni_Move()
    {

        Chassis_Ctrl_c* chassis_instance = Chassis_Ctrl_c::GetInstance();

        //将底盘的速度通过旋转矩阵转换为云台坐标系下的速度，本质上是向量转换此时大小暗含方向
        chassis_instance->Gimbal_Vx = chassis_instance->Chassis_Vy * chassis_instance->math.sin_calculate(chassis_instance->Gimbal_Chasssis_Angle) + chassis_instance->Chassis_Vx * chassis_instance->math.cos_calculate(chassis_instance->Gimbal_Chasssis_Angle);
        chassis_instance->Gimbal_Vy = chassis_instance->Chassis_Vy * chassis_instance->math.cos_calculate(chassis_instance->Gimbal_Chasssis_Angle) - chassis_instance->Chassis_Vx * chassis_instance->math.sin_calculate(chassis_instance->Gimbal_Chasssis_Angle);

        Calculate_FourWheel_Vh(chassis_instance->Target_Parameters, chassis_instance->Gimbal_Vx, chassis_instance->Gimbal_Vy, 0);
        //通过云台坐标系下的速度计算各个轮子的目标角度，完成坐标系的转换
        Calculate_FourWheel_Angle(chassis_instance->Target_Angle, chassis_instance->Gimbal_Vx, chassis_instance->Gimbal_Vy, 0);

        Angle_to_0_360(chassis_instance->Target_Angle);       //转化为0~360

        for (int i = 0; i < 4; i++)
        {
            //用差角（error）当作目标输入，这样可实现最佳路径转动
            chassis_instance->D_Angle[i] = chassis_instance->Target_Angle[i] - chassis_instance->AGV_Rudder_Motor[i]->motor_data_.motor_processed_data.relative_angle;

            //差角进行180度回环处理，过零处理防止跳变
            chassis_instance->D_Angle[i] = Angle_Reduce_0_180( chassis_instance->D_Angle[i]);
            
            //差角进行90度优化处理，选择最佳路径，用这个角度判断是否需要反转
            chassis_instance->Mid_Angle[i] = Angle_Reduce_0_90(chassis_instance->D_Angle[i]);

            //如果当前电机之前没有反转，但是角度不一样，说明现在需要反转
            if (chassis_instance->IsReverseCurrent[i] == false && chassis_instance->D_Angle[i] != chassis_instance->Mid_Angle[i])    
            {
                chassis_instance->IsReverseCurrent[i] = true;
                DJIMotorDirectionTurn( chassis_instance->AGV_Drive_Motor[i]);
            }

            //如果当前电机之前是反向电流，但是角度一样，说明现在不需要反转
            if (chassis_instance->IsReverseCurrent[i] == true && chassis_instance->D_Angle[i] == chassis_instance->Mid_Angle[i])     
            {
                chassis_instance->IsReverseCurrent[i] = false;
                 DJIMotorDirectionTurn( chassis_instance->AGV_Drive_Motor[i]);
            }

            //最终给PID的参数，这里加上当前的绝对角度，变成目标角度，是因为框架的需求，PID计算的是目标值而不是差值
            chassis_instance->Target_Parameters[i].Wheel_Angle = chassis_instance->Mid_Angle[i] ;     
            if (chassis_instance->AGV_Drive_Motor[i]->motor_controller_.motor_setting.motor_reverse_flag == Motor_n::MotorBaseDef_n::Motor_Reverse_Flag_eb::MOTOR_DIRECTION_REVERSE)
            {
                chassis_instance->Target_Speed[i] = -chassis_instance->Target_Parameters[i].Vh;   //速度反转 仅调试时方便观看，不参与计算
            }
            else
            {
                chassis_instance->Target_Speed[i] = chassis_instance->Target_Parameters[i].Vh;   //速度正转 仅调试时方便观看，不参与计算
            }

           

        }

    }



    /**
     *  低速小陀螺模式，既有旋转又有移动
     *  有旋转角速度，实现坐标转换
     */
    void F_Chassis_Gyro_Spin()
    {

        Chassis_Ctrl_c* chassis_instance = Chassis_Ctrl_c::GetInstance();
        chassis_instance->Chassis_Omega = chassis_instance->gyro_spin_slow_speed;
        
        //将底盘的速度通过旋转矩阵转换为云台坐标系下的速度，本质上是向量转换此时大小暗含方向
        chassis_instance->Gimbal_Vx = chassis_instance->Chassis_Vy * chassis_instance->math.sin_calculate(chassis_instance->Gimbal_Chasssis_Angle) + chassis_instance->Chassis_Vx * chassis_instance->math.cos_calculate(chassis_instance->Gimbal_Chasssis_Angle);
        chassis_instance->Gimbal_Vy = chassis_instance->Chassis_Vy * chassis_instance->math.cos_calculate(chassis_instance->Gimbal_Chasssis_Angle) - chassis_instance->Chassis_Vx * chassis_instance->math.sin_calculate(chassis_instance->Gimbal_Chasssis_Angle);

        Calculate_FourWheel_Vh(chassis_instance->Target_Parameters,  chassis_instance->Gimbal_Vx, chassis_instance->Gimbal_Vy, chassis_instance->Chassis_Omega);
        //通过云台坐标系下的速度计算各个轮子的目标角度，完成坐标系的转换
        Calculate_FourWheel_Angle(chassis_instance->Target_Angle, chassis_instance->Gimbal_Vx, chassis_instance->Gimbal_Vy, chassis_instance->Chassis_Omega);

        Angle_to_0_360(chassis_instance->Target_Angle);       //转化为0~360

        for (int i = 0; i < 4; i++)
        {
            //用差角（error）当作目标输入，这样可实现最佳路径转动
            chassis_instance->D_Angle[i] = chassis_instance->Target_Angle[i] - chassis_instance->AGV_Rudder_Motor[i]->motor_data_.motor_processed_data.relative_angle;

            //差角进行180度回环处理，过零处理防止跳变
            chassis_instance->D_Angle[i] = Angle_Reduce_0_180( chassis_instance->D_Angle[i]);
            
            //差角进行90度优化处理，选择最佳路径，用这个角度判断是否需要反转
            chassis_instance->Mid_Angle[i] = Angle_Reduce_0_90(chassis_instance->D_Angle[i]);

            //如果当前电机之前没有反转，但是角度不一样，说明现在需要反转
            if (chassis_instance->IsReverseCurrent[i] == false && chassis_instance->D_Angle[i] != chassis_instance->Mid_Angle[i])    
            {
                chassis_instance->IsReverseCurrent[i] = true;
                DJIMotorDirectionTurn( chassis_instance->AGV_Drive_Motor[i]);
            }

            //如果当前电机之前是反向电流，但是角度一样，说明现在不需要反转
            if (chassis_instance->IsReverseCurrent[i] == true && chassis_instance->D_Angle[i] == chassis_instance->Mid_Angle[i])     
            {
                chassis_instance->IsReverseCurrent[i] = false;
                 DJIMotorDirectionTurn( chassis_instance->AGV_Drive_Motor[i]);
            }

            //最终给PID的参数，这里加上当前的绝对角度，变成目标角度，是因为框架的需求，PID计算的是目标值而不是差值
            chassis_instance->Target_Parameters[i].Wheel_Angle = chassis_instance->Mid_Angle[i];
            if (chassis_instance->AGV_Drive_Motor[i]->motor_controller_.motor_setting.motor_reverse_flag == Motor_n::MotorBaseDef_n::Motor_Reverse_Flag_eb::MOTOR_DIRECTION_REVERSE)
            {
                chassis_instance->Target_Speed[i] = -chassis_instance->Target_Parameters[i].Vh;   //速度反转 仅调试时方便观看，不参与计算
            }
            else
            {
                chassis_instance->Target_Speed[i] = chassis_instance->Target_Parameters[i].Vh;   //速度正转 仅调试时方便观看，不参与计算
            }

        }

    }



    /**
     *  高速小陀螺模式，既有旋转又有移动
     *  有旋转角速度，实现坐标转换
     */
    void F_Chassis_High_Spin()
    {

        Chassis_Ctrl_c* chassis_instance = Chassis_Ctrl_c::GetInstance();
        chassis_instance->Chassis_Omega = chassis_instance->gyro_spin_high_speed;
        
        //将底盘的速度通过旋转矩阵转换为云台坐标系下的速度，本质上是向量转换此时大小暗含方向
        chassis_instance->Gimbal_Vx = chassis_instance->Chassis_Vy * chassis_instance->math.sin_calculate(chassis_instance->Gimbal_Chasssis_Angle) + chassis_instance->Chassis_Vx * chassis_instance->math.cos_calculate(chassis_instance->Gimbal_Chasssis_Angle);
        chassis_instance->Gimbal_Vy = chassis_instance->Chassis_Vy * chassis_instance->math.cos_calculate(chassis_instance->Gimbal_Chasssis_Angle) - chassis_instance->Chassis_Vx * chassis_instance->math.sin_calculate(chassis_instance->Gimbal_Chasssis_Angle);

        Calculate_FourWheel_Vh(chassis_instance->Target_Parameters,  chassis_instance->Gimbal_Vx, chassis_instance->Gimbal_Vy, chassis_instance->Chassis_Omega);
        //通过云台坐标系下的速度计算各个轮子的目标角度，完成坐标系的转换
        Calculate_FourWheel_Angle(chassis_instance->Target_Angle, chassis_instance->Gimbal_Vx, chassis_instance->Gimbal_Vy, chassis_instance->Chassis_Omega);

        Angle_to_0_360(chassis_instance->Target_Angle);       //转化为0~360

        for (int i = 0; i < 4; i++)
        {
            //用差角（error）当作目标输入，这样可实现最佳路径转动
            chassis_instance->D_Angle[i] = chassis_instance->Target_Angle[i] - chassis_instance->AGV_Rudder_Motor[i]->motor_data_.motor_processed_data.relative_angle;

            //差角进行180度回环处理，过零处理防止跳变
            chassis_instance->D_Angle[i] = Angle_Reduce_0_180( chassis_instance->D_Angle[i]);
            
            //差角进行90度优化处理，选择最佳路径，用这个角度判断是否需要反转
            chassis_instance->Mid_Angle[i] = Angle_Reduce_0_90(chassis_instance->D_Angle[i]);

            //如果当前电机之前没有反转，但是角度不一样，说明现在需要反转
            if (chassis_instance->IsReverseCurrent[i] == false && chassis_instance->D_Angle[i] != chassis_instance->Mid_Angle[i])    
            {
                chassis_instance->IsReverseCurrent[i] = true;
                DJIMotorDirectionTurn( chassis_instance->AGV_Drive_Motor[i]);
            }

            //如果当前电机之前是反向电流，但是角度一样，说明现在不需要反转
            if (chassis_instance->IsReverseCurrent[i] == true && chassis_instance->D_Angle[i] == chassis_instance->Mid_Angle[i])     
            {
                chassis_instance->IsReverseCurrent[i] = false;
                 DJIMotorDirectionTurn( chassis_instance->AGV_Drive_Motor[i]);
            }

            //最终给PID的参数，这里加上当前的绝对角度，变成目标角度，是因为框架的需求，PID计算的是目标值而不是差值
            chassis_instance->Target_Parameters[i].Wheel_Angle = chassis_instance->Mid_Angle[i];
            if (chassis_instance->AGV_Drive_Motor[i]->motor_controller_.motor_setting.motor_reverse_flag == Motor_n::MotorBaseDef_n::Motor_Reverse_Flag_eb::MOTOR_DIRECTION_REVERSE)
            {
                chassis_instance->Target_Speed[i] = -chassis_instance->Target_Parameters[i].Vh;   //速度反转 仅调试时方便观看，不参与计算
            }
            else
            {
                chassis_instance->Target_Speed[i] = chassis_instance->Target_Parameters[i].Vh;   //速度正转 仅调试时方便观看，不参与计算
            }

        }

    }

    /**
     *  中速小陀螺模式，无受伤时
     *  有旋转角速度，实现坐标转换
     */
    void F_Chassis_Normal_Bit()
    {

        Chassis_Ctrl_c* chassis_instance = Chassis_Ctrl_c::GetInstance();
        chassis_instance->Chassis_Omega = chassis_instance->gyro_spin_speed;
        
        //将底盘的速度通过旋转矩阵转换为云台坐标系下的速度，本质上是向量转换此时大小暗含方向
        chassis_instance->Gimbal_Vx = chassis_instance->Chassis_Vy * chassis_instance->math.sin_calculate(chassis_instance->Gimbal_Chasssis_Angle) + chassis_instance->Chassis_Vx * chassis_instance->math.cos_calculate(chassis_instance->Gimbal_Chasssis_Angle);
        chassis_instance->Gimbal_Vy = chassis_instance->Chassis_Vy * chassis_instance->math.cos_calculate(chassis_instance->Gimbal_Chasssis_Angle) - chassis_instance->Chassis_Vx * chassis_instance->math.sin_calculate(chassis_instance->Gimbal_Chasssis_Angle);

        Calculate_FourWheel_Vh(chassis_instance->Target_Parameters,  chassis_instance->Gimbal_Vx, chassis_instance->Gimbal_Vy, chassis_instance->Chassis_Omega);
        //通过云台坐标系下的速度计算各个轮子的目标角度，完成坐标系的转换
        Calculate_FourWheel_Angle(chassis_instance->Target_Angle, chassis_instance->Gimbal_Vx, chassis_instance->Gimbal_Vy, chassis_instance->Chassis_Omega);

        Angle_to_0_360(chassis_instance->Target_Angle);       //转化为0~360

        for (int i = 0; i < 4; i++)
        {
            //用差角（error）当作目标输入，这样可实现最佳路径转动
            chassis_instance->D_Angle[i] = chassis_instance->Target_Angle[i] - chassis_instance->AGV_Rudder_Motor[i]->motor_data_.motor_processed_data.relative_angle;

            //差角进行180度回环处理，过零处理防止跳变
            chassis_instance->D_Angle[i] = Angle_Reduce_0_180( chassis_instance->D_Angle[i]);
            
            //差角进行90度优化处理，选择最佳路径，用这个角度判断是否需要反转
            chassis_instance->Mid_Angle[i] = Angle_Reduce_0_90(chassis_instance->D_Angle[i]);

            //如果当前电机之前没有反转，但是角度不一样，说明现在需要反转
            if (chassis_instance->IsReverseCurrent[i] == false && chassis_instance->D_Angle[i] != chassis_instance->Mid_Angle[i])    
            {
                chassis_instance->IsReverseCurrent[i] = true;
                DJIMotorDirectionTurn( chassis_instance->AGV_Drive_Motor[i]);
            }

            //如果当前电机之前是反向电流，但是角度一样，说明现在不需要反转
            if (chassis_instance->IsReverseCurrent[i] == true && chassis_instance->D_Angle[i] == chassis_instance->Mid_Angle[i])     
            {
                chassis_instance->IsReverseCurrent[i] = false;
                 DJIMotorDirectionTurn( chassis_instance->AGV_Drive_Motor[i]);
            }

            //最终给PID的参数，这里加上当前的绝对角度，变成目标角度，是因为框架的需求，PID计算的是目标值而不是差值
            chassis_instance->Target_Parameters[i].Wheel_Angle = chassis_instance->Mid_Angle[i];
            if (chassis_instance->AGV_Drive_Motor[i]->motor_controller_.motor_setting.motor_reverse_flag == Motor_n::MotorBaseDef_n::Motor_Reverse_Flag_eb::MOTOR_DIRECTION_REVERSE)
            {
                chassis_instance->Target_Speed[i] = -chassis_instance->Target_Parameters[i].Vh;   //速度反转 仅调试时方便观看，不参与计算
            }
            else
            {
                chassis_instance->Target_Speed[i] = chassis_instance->Target_Parameters[i].Vh;   //速度正转 仅调试时方便观看，不参与计算
            }

        }

    }



    /**
     *  底盘跟随模式，底盘跟随云台旋转
     *  有旋转角速度，实现坐标转换
     */
    float follow_err = 0;
    void F_Chassis_Follow()
    {

        Chassis_Ctrl_c* chassis_instance = Chassis_Ctrl_c::GetInstance();

        float follow_target = chassis_instance->Follow_Target_Angle;   // 你想跟随的相对角度，例如 30°
        follow_err = Angle_Reduce_0_180(chassis_instance->Gimbal_Chasssis_Angle - follow_target);

        // PID输入误差，目标给0（等价于让误差收敛到0）
        chassis_instance->Chassis_Omega = chassis_instance->Chassis_Follow_Gimal->Calc(follow_err, 0);
    
        //将底盘的速度通过旋转矩阵转换为云台坐标系下的速度，本质上是向量转换此时大小暗含方向
        chassis_instance->Gimbal_Vx = chassis_instance->Chassis_Vy * chassis_instance->math.sin_calculate(chassis_instance->Gimbal_Chasssis_Angle) + chassis_instance->Chassis_Vx * chassis_instance->math.cos_calculate(chassis_instance->Gimbal_Chasssis_Angle);
        chassis_instance->Gimbal_Vy = chassis_instance->Chassis_Vy * chassis_instance->math.cos_calculate(chassis_instance->Gimbal_Chasssis_Angle) - chassis_instance->Chassis_Vx * chassis_instance->math.sin_calculate(chassis_instance->Gimbal_Chasssis_Angle);

        Calculate_FourWheel_Vh(chassis_instance->Target_Parameters, chassis_instance->Gimbal_Vx, chassis_instance->Gimbal_Vy, chassis_instance->Chassis_Omega);
        //通过云台坐标系下的速度计算各个轮子的目标角度，完成坐标系的转换
        Calculate_FourWheel_Angle(chassis_instance->Target_Angle, chassis_instance->Gimbal_Vx, chassis_instance->Gimbal_Vy, chassis_instance->Chassis_Omega);

        Angle_to_0_360(chassis_instance->Target_Angle);       //转化为0~360

        for (int i = 0; i < 4; i++)
        {
            //用差角（error）当作目标输入，这样可实现最佳路径转动
            chassis_instance->D_Angle[i] = chassis_instance->Target_Angle[i] - chassis_instance->AGV_Rudder_Motor[i]->motor_data_.motor_processed_data.relative_angle;

            //差角进行180度回环处理，过零处理防止跳变
            chassis_instance->D_Angle[i] = Angle_Reduce_0_180( chassis_instance->D_Angle[i]);
            
            //差角进行90度优化处理，选择最佳路径，用这个角度判断是否需要反转
            chassis_instance->Mid_Angle[i] = Angle_Reduce_0_90(chassis_instance->D_Angle[i]);

            //如果当前电机之前没有反转，但是角度不一样，说明现在需要反转
            if (chassis_instance->IsReverseCurrent[i] == false && chassis_instance->D_Angle[i] != chassis_instance->Mid_Angle[i])    
            {
                chassis_instance->IsReverseCurrent[i] = true;
                DJIMotorDirectionTurn( chassis_instance->AGV_Drive_Motor[i]);
            }

            //如果当前电机之前是反向电流，但是角度一样，说明现在不需要反转
            if (chassis_instance->IsReverseCurrent[i] == true && chassis_instance->D_Angle[i] == chassis_instance->Mid_Angle[i])     
            {
                chassis_instance->IsReverseCurrent[i] = false;
                 DJIMotorDirectionTurn( chassis_instance->AGV_Drive_Motor[i]);
            }

            //最终给PID的参数，这里加上当前的绝对角度，变成目标角度，是因为框架的需求，PID计算的是目标值而不是差值
            chassis_instance->Target_Parameters[i].Wheel_Angle = chassis_instance->Mid_Angle[i] ;     
            if (chassis_instance->AGV_Drive_Motor[i]->motor_controller_.motor_setting.motor_reverse_flag == Motor_n::MotorBaseDef_n::Motor_Reverse_Flag_eb::MOTOR_DIRECTION_REVERSE)
            {
                chassis_instance->Target_Speed[i] = -chassis_instance->Target_Parameters[i].Vh;   //速度反转 仅调试时方便观看，不参与计算
            }
            else
            {
                chassis_instance->Target_Speed[i] = chassis_instance->Target_Parameters[i].Vh;   //速度正转 仅调试时方便观看，不参与计算
            }
        }
    }

     /**
     *  导航控制底盘 底盘完全由导航控制，通过发送角度实现底盘在map坐标系实现固定
     *  导航控制平移加旋转
     */


    void F_Chassis_NAVI_Ctrl()
    {

        Chassis_Ctrl_c* chassis_instance = Chassis_Ctrl_c::GetInstance();
 
        chassis_instance->Chassis_Omega = - chassis_instance->Chassis_Follow_Gimal->Calc(chassis_instance->navi_data.control.follow_angle,0);
    
        //将底盘的速度通过旋转矩阵转换为云台坐标系下的速度，本质上是向量转换此时大小暗含方向
        chassis_instance->Gimbal_Vx = chassis_instance->Chassis_Vy * chassis_instance->math.sin_calculate(chassis_instance->Gimbal_Chasssis_Angle) + chassis_instance->Chassis_Vx * chassis_instance->math.cos_calculate(chassis_instance->Gimbal_Chasssis_Angle);
        chassis_instance->Gimbal_Vy = chassis_instance->Chassis_Vy * chassis_instance->math.cos_calculate(chassis_instance->Gimbal_Chasssis_Angle) - chassis_instance->Chassis_Vx * chassis_instance->math.sin_calculate(chassis_instance->Gimbal_Chasssis_Angle);

        Calculate_FourWheel_Vh(chassis_instance->Target_Parameters, chassis_instance->Gimbal_Vx, chassis_instance->Gimbal_Vy, chassis_instance->Chassis_Omega);
        //通过云台坐标系下的速度计算各个轮子的目标角度，完成坐标系的转换
        Calculate_FourWheel_Angle(chassis_instance->Target_Angle, chassis_instance->Gimbal_Vx, chassis_instance->Gimbal_Vy, chassis_instance->Chassis_Omega);

        Angle_to_0_360(chassis_instance->Target_Angle);       //转化为0~360

        for (int i = 0; i < 4; i++)
        {
            //用差角（error）当作目标输入，这样可实现最佳路径转动
            chassis_instance->D_Angle[i] = chassis_instance->Target_Angle[i] - chassis_instance->AGV_Rudder_Motor[i]->motor_data_.motor_processed_data.relative_angle;

            //差角进行180度回环处理，过零处理防止跳变
            chassis_instance->D_Angle[i] = Angle_Reduce_0_180( chassis_instance->D_Angle[i]);
            
            //差角进行90度优化处理，选择最佳路径，用这个角度判断是否需要反转
            chassis_instance->Mid_Angle[i] = Angle_Reduce_0_90(chassis_instance->D_Angle[i]);

            //如果当前电机之前没有反转，但是角度不一样，说明现在需要反转
            if (chassis_instance->IsReverseCurrent[i] == false && chassis_instance->D_Angle[i] != chassis_instance->Mid_Angle[i])    
            {
                chassis_instance->IsReverseCurrent[i] = true;
                DJIMotorDirectionTurn( chassis_instance->AGV_Drive_Motor[i]);
            }

            //如果当前电机之前是反向电流，但是角度一样，说明现在不需要反转
            if (chassis_instance->IsReverseCurrent[i] == true && chassis_instance->D_Angle[i] == chassis_instance->Mid_Angle[i])     
            {
                chassis_instance->IsReverseCurrent[i] = false;
                 DJIMotorDirectionTurn( chassis_instance->AGV_Drive_Motor[i]);
            }

            //最终给PID的参数，这里加上当前的绝对角度，变成目标角度，是因为框架的需求，PID计算的是目标值而不是差值
            chassis_instance->Target_Parameters[i].Wheel_Angle = chassis_instance->Mid_Angle[i] ;     
            if (chassis_instance->AGV_Drive_Motor[i]->motor_controller_.motor_setting.motor_reverse_flag == Motor_n::MotorBaseDef_n::Motor_Reverse_Flag_eb::MOTOR_DIRECTION_REVERSE)
            {
                chassis_instance->Target_Speed[i] = -chassis_instance->Target_Parameters[i].Vh;   //速度反转 仅调试时方便观看，不参与计算
            }
            else
            {
                chassis_instance->Target_Speed[i] = chassis_instance->Target_Parameters[i].Vh;   //速度正转 仅调试时方便观看，不参与计算
            }

           

        }

    }


}

