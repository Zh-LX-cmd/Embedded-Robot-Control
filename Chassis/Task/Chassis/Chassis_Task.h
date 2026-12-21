//
// Created by lenovo on 2025/9/8.
//

#ifndef SENTRYCHASSISTEST_CHASSIS_TASK_H
#define SENTRYCHASSISTEST_CHASSIS_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

    #include "FreeRTOS.h"
    #include "task.h"

    void ChassisCalc_Task(void const *argument);
    void ChassisComm_Task(void const *argument);

#ifdef __cplusplus
}
#endif











#endif //SENTRYCHASSISTEST_CHASSIS_TASK_H