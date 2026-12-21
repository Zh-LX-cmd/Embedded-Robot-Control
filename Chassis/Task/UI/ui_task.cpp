extern "C"
{

#include "freertos.h"
#include "task.h"
#include "ui_task.h"
#include "queue.h"
#include "semphr.h"
#include "timers.h"
}
#include "rm_cilent_ui.hpp"
#include "Chassis_Ctrl.hpp"

typedef struct
{
	uint8_t  intention;
	uint16_t start_position_x;
	uint16_t start_position_y;
	int8_t delta_x[49];
	int8_t delta_y[49];
	uint16_t sender_id;
} map_data_t;

uint32_t Auto_Send = 0;
uint32_t Posture = 0;
uint32_t Pre_Posture = 0;
uint32_t Ui_Send_Count = 0;
uint8_t Ui_Send_Slot = 0;
map_data_t Path_Data;

// 路径发送调试数据，坐标及增量单位：dm
map_data_t map_data = {
	3U,                                                        // 移动到目标点
	44U,                                                       // 起点 x：4.4 m
	69U,                                                       // 起点 y：6.9 m
	{8, 20, 17, 5, -10, -13, -19, -5, 19, 17, 17, 13, 6, -2, -2, 6},
	{-7, -3, 3, -11, -15, -8, 0, -8, -6, 1, 2, 9, 16, 16, 19, 30},
	7U                                                         // 红方哨兵 ID；蓝方哨兵调试时改为 107
};

/**
 * @brief      UI 显示任务
 * @param[in]  argument 任务参数（未使用）
 * @retval     void
 * @attention  负责发送哨兵复活/姿态指令与路径信息
 */

uint32_t ui_count = 0;

void UI_Task(void const *argument)
{
	while(1)
	{
		Chassis_Ctrl_n::Chassis_Ctrl_c* chassis_instance = Chassis_Ctrl_n::Chassis_Ctrl_c::GetInstance();

		if(chassis_instance->navi_data.control.posture == 1)
		{
			Posture =  SENTRY_POSTURE_OFFENSIVE ; // 1: 进攻姿态
		}
		else if(chassis_instance->navi_data.control.posture == 2)
		{
			Posture =  SENTRY_POSTURE_DEFENSIVE ; // 2: 防守姿态
		}
		else if(chassis_instance->navi_data.control.posture == 4)
		{
			Posture = SENTRY_POSTURE_ENHANCED_OFFENSIVE; // 4: 强化进攻姿态
		}
		else if(chassis_instance->navi_data.control.posture == 5)
		{
			Posture = SENTRY_POSTURE_ENHANCED_DEFENSIVE; // 5: 强化防守姿态
		}
		else if(chassis_instance->navi_data.control.posture == 6)
		{
			Posture = SENTRY_POSTURE_ENHANCED_MOVING; // 6: 强化移动姿态
		}
		else
		{
			Posture =  SENTRY_POSTURE_MOVING ; // 3: 移动态
		}

		if (++Ui_Send_Count >= 50)
		{
			Ui_Send_Count = 0;
			Ui_Send_Slot ^= 1U;

			if (Ui_Send_Slot == 0U)
			{
				if(chassis_instance->Referee->referee_data_.Robot_Status.current_hp == 0 &&
				   chassis_instance->Referee->is_online_re_ == true)
				{
					// 复活优先：满足条件时发送复活指令
					Auto_Send = SENTRY_RESET_CONFIRM;
					Auto_sentry_cmd_Send(Auto_Send);
				}
				else if(chassis_instance->navi_data.control.pre_aim_small_device == 1 &&
						chassis_instance->Referee->referee_data_.Event_Data.energy_small == 0)
				{
					// 导航请求开符且小能量机关未激活时，发送能量机关激活确认
					Auto_Send = SENTRY_ENERGY_ACTIVATE_CONFIRM;
					Auto_sentry_cmd_Send(Auto_Send);
				}
				else
				{
					// 直接转发导航姿态
					Auto_Send = Posture;
					Auto_sentry_cmd_Send(Auto_Send);
				}
			}
			else
			{
				// 路径时隙以 10 Hz 发送
				Path_Calculate();
				Auto_Robot_Path_Send(Path_Data.intention, Path_Data.start_position_x, Path_Data.start_position_y,
												Path_Data.delta_x, Path_Data.delta_y, Path_Data.sender_id);
			}
		}
		Pre_Posture = Posture;
		ui_count ++;
		vTaskDelay(1);
	}

}

void Path_Calculate(void)
{
	Chassis_Ctrl_n::Chassis_Ctrl_c* chassis_instance = Chassis_Ctrl_n::Chassis_Ctrl_c::GetInstance();
	Path_Data.start_position_x = chassis_instance->navi_data.path.start_position_x;
	Path_Data.start_position_y = chassis_instance->navi_data.path.start_position_y;

	Path_Data.intention = chassis_instance->navi_data.path.intention;
	Path_Data.sender_id = chassis_instance->Referee->referee_data_.Robot_Status.robot_id;
	memset(Path_Data.delta_x, 0, sizeof(Path_Data.delta_x));
	memset(Path_Data.delta_y, 0, sizeof(Path_Data.delta_y));
	for (int i = 0; i < 16; i++)
	{
		Path_Data.delta_x[i] = chassis_instance->navi_data.path.delta_x[i];
		Path_Data.delta_y[i] = chassis_instance->navi_data.path.delta_y[i];
	}
	for (int i = 16; i < 49; i++)
	{
		Path_Data.delta_x[i] = 0;
		Path_Data.delta_y[i] = 0;
	}

	// Path_Data.start_position_x = map_data.start_position_x;
	// Path_Data.start_position_y = map_data.start_position_y;

	// Path_Data.intention = map_data.intention;
	// Path_Data.sender_id = chassis_instance->Referee->referee_data_.Robot_Status.robot_id;
	// memset(Path_Data.delta_x, 0, sizeof(Path_Data.delta_x));
	// memset(Path_Data.delta_y, 0, sizeof(Path_Data.delta_y));
	// for (int i = 0; i < 16; i++)
	// {
	// 	Path_Data.delta_x[i] = map_data.delta_x[i];
	// 	Path_Data.delta_y[i] = map_data.delta_y[i];
	// }
	// for (int i = 16; i < 49; i++)
	// {
	// 	Path_Data.delta_x[i] = 0;
	// 	Path_Data.delta_y[i] = 0;
	// }


}
