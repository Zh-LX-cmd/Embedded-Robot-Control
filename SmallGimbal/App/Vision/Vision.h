#ifndef VISION_H
#define VISION_H

#include "visual_config.h"
#include "fifo.h"


#ifdef __cplusplus
void imu_Init();
extern "C" {
#endif
void Virtual_Init(void);
uint8_t Virtual_recive(void);
void Virtual_send(float Pitch, float Yaw, float Roll, float reload_speed, uint8_t attack_color , uint8_t is_outpost ,uint8_t activate_minor_device);

#ifdef __cplusplus
}
#endif







#endif