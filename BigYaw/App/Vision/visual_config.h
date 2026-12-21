#ifndef __VISUAL_CONFIG_H
#define __VISUAL_CONFIG_H

#include "fifo.h"

typedef __attribute__((packed)) struct
{
    uint8_t header;
    uint8_t detect_color;
    uint8_t reset_tracker;
    uint8_t reserved;
    float bullet_speed;
    float Roll;
    float Pitch;
    float Yaw;
    float aim_x;
    float aim_y;
    float aim_z;
    uint8_t trailer;
} Visual_Tx_t;

typedef __attribute__((packed)) struct
{
    uint8_t header;
    uint8_t fire_flag;
    float pitch;
    float yaw;
    float distance;
    uint8_t armor_nums;
    uint8_t trailer;
} Visual_Rx_t;

typedef struct 
{
    uint8_t send_buff[33];
    Visual_Tx_t tx_buff;
    Visual_Rx_t rx_buff;
    fifo_s_t *usb_fifo;
} Visual_Config;


#endif
