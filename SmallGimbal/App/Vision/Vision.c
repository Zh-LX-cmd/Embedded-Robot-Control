//视觉任务，现在无需电控下位机进行弹道解算，保证通讯稳定不单开任务
#include "Vision.h"
#include "fifo.h"
#include "usbd_cdc_if.h"

fifo_s_t* usb_info = NULL;
Visual_Rx_t Visual_Rx;
Visual_Tx_t Visual_Tx;
float Send_Pitch_Compeny = 0.0f;
uint8_t Have_Com = 0;
uint8_t debug_attack = 1;// 0打红 1打蓝 

void Virtual_Init()
{
    memset(&Visual_Rx, 0, sizeof(Visual_Rx_t));
    memset(&Visual_Tx, 0, sizeof(Visual_Tx_t));
    Visual_Rx.distance = -1.0f;
    usb_info = fifo_s_create(96);
}


uint16_t count ;

uint8_t Virtual_recive(void)
{
    static uint8_t cmd_flag = 0;
	if(fifo_s_isempty(usb_info) != 1)
	{
		static uint8_t read_buff[39];
		fifo_s_gets(usb_info, read_buff, 39);
		if(read_buff[0] == 0xFF && read_buff[38] == 0xFE)
        {
            memcpy(&Visual_Rx.header, &read_buff[0], 2);
            memcpy(&Visual_Rx.pitch, &read_buff[2], 32);
            memcpy(&Visual_Rx.attack_mode, &read_buff[34], 5);
            Have_Com = 1;
            count++;
            if (count >= 30) 
            {
                cmd_flag = 1;
            } 
            else 
            {
                cmd_flag = 0;
            }
        }
        else
        {
            count = 0;
            cmd_flag  = 0;
        }
	}
    return cmd_flag;
}

/**
 * @brief 发送视觉信息
 * @param attack_color 0打红 1打蓝
 * @param is_outpost 0自瞄模式 1前哨战预瞄模式
 * @param activate_minor_device 0不开小符  1开小符
 */

void Virtual_send(float Pitch, float Yaw, float Roll, float reload_speed, uint8_t attack_color , uint8_t is_outpost ,uint8_t activate_minor_device)
{
    static uint8_t send_buff[23];
    Visual_Tx.header = 0xFF;
    Visual_Tx.trailer = 0xFE;
    Visual_Tx.Roll = Roll;
    Visual_Tx.Pitch = Pitch + Send_Pitch_Compeny;
    Visual_Tx.Yaw = Yaw;
    Visual_Tx.detect_color = attack_color;
    if(is_outpost == 1)           //前哨战预瞄模式 发4
    {
        Visual_Tx.mode = 4;
    }
    else if (activate_minor_device)  //开小符模式 发2
    {
        Visual_Tx.mode = 2;
    }
    else                           //自瞄模式 发1
    {
        Visual_Tx.mode = 1;
    }
    Visual_Tx.reset_tracker = 0;
    Visual_Tx.bullet_speed = reload_speed;
    Visual_Tx.fired = 0;
    memcpy(&send_buff, &Visual_Tx.header, 23);
    CDC_Transmit_FS(send_buff, sizeof(send_buff));
}
