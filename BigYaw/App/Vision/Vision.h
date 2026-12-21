#ifndef VISION_H
#define VISION_H

#include "visual_config.h"
#include "fifo.h"

void Virtual_Init(void);
void Virtual_recive(void);
void Virtual_send(float Pitch, float Yaw, float Roll);

#endif