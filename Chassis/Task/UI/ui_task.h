/**
  *****************************东莞理工学院ACE实验室*****************************
  * @file       ui_task.h
  * @brief      UI任务相关定义
  * @note       合并版本
  * @history
  *
  @verbatim   v1.0
  ==============================================================================

  ==============================================================================
  @endverbatim
  *****************************东莞理工学院ACE实验室*****************************
*/

#ifndef __UI_TASK_HPP
#define __UI_TASK_HPP

// ================= 哨兵机器人复活控制宏定义 =================
// Bit 0: 哨兵机器人是否确认复活
#define SENTRY_RESET_DENY      (0 << 0)  // 0: 确认不复活
#define SENTRY_RESET_CONFIRM   (1 << 0)  // 1: 确认复活

// ================= 哨兵机器人姿态宏定义 =================
// Bit 21-23: 哨兵姿态指令
#define SENTRY_POSTURE_OFFENSIVE            (1U << 21)  // 1: 进攻姿态
#define SENTRY_POSTURE_DEFENSIVE            (2U << 21)  // 2: 防守姿态
#define SENTRY_POSTURE_MOVING               (3U << 21)  // 3: 移动姿态
#define SENTRY_POSTURE_ENHANCED_OFFENSIVE   (4U << 21)  // 4: 强化进攻姿态
#define SENTRY_POSTURE_ENHANCED_DEFENSIVE   (5U << 21)  // 5: 强化防守姿态
#define SENTRY_POSTURE_ENHANCED_MOVING      (6U << 21)  // 6: 强化移动姿态

// ================= 哨兵机器人能量机关激活宏定义 =================
// Bit 24: 是否确认使能量机关进入正在激活状态
#define SENTRY_ENERGY_ACTIVATE_DENY         (0U << 24)  // 0: 不确认激活
#define SENTRY_ENERGY_ACTIVATE_CONFIRM      (1U << 24)  // 1: 确认激活

#ifdef __cplusplus
extern "C" {
#endif

void UI_Task(void const *argument);
void Path_Calculate(void);

#ifdef __cplusplus
}
#endif

#endif
