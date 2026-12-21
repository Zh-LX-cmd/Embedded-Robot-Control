#ifndef __VISUAL_CONFIG_H
#define __VISUAL_CONFIG_H

#include "fifo.h"

#pragma pack(1)
typedef struct
{
    uint8_t header;
    uint8_t detect_color;
    uint8_t reset_tracker;
    uint8_t mode;               //1是自瞄模式  4是前哨战预瞄模式
    uint8_t fired;
    uint8_t is_aiming; 
    float bullet_speed;
    float Roll;
    float Pitch;
    float Yaw;
    uint8_t trailer;
} Visual_Tx_t;

typedef struct
{
    uint8_t header;
    uint8_t fire_flag;
    float pitch;
    float pitch_vel;
    float pitch_acc;
    float yaw;
    float yaw_vel;
    float yaw_acc;
    float distance;
    float yaw_of_Emery_Center;//朝向敌方旋转中心的yaw角度
    uint8_t attack_mode;  //定头=2 摆头=1
    uint8_t armor_ID;
    uint8_t armor_nums ;
    uint8_t big_yaw_cmd; //全向感知标志位
    uint8_t trailer;
} Visual_Rx_t;

typedef struct 
{
    uint8_t send_buff[36];
    Visual_Tx_t tx_buff;
    Visual_Rx_t rx_buff;
    fifo_s_t *usb_fifo;
} Visual_Config;
#pragma pack()


#endif
