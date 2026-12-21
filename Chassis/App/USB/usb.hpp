#ifndef __USBB_H_
#define __USBB_H_

#ifdef __cplusplus
extern "C"
{
#endif
#include "main.h"
#include <stdarg.h>
#include "usb_device.h"
#include "usbd_core.h"
#include "usbd_desc.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include <stdbool.h>




#ifdef __cplusplus
}
#endif

#include "referee_config.hpp"

typedef union Chassis_Receive_BigGimbal_Info_t Chassis_Receive_BigGimbal_Info_t;
namespace Chassis_Ctrl_n
{
    class Chassis_Ctrl_c;
}


void SerialSendCache_write(uint8_t *data, uint32_t size);
void SerialSendCache_send();


typedef struct
{
    int16_t id;
    int16_t x;
    int16_t y;
    int16_t has_invincible;
} RobotInfo;


struct Control_t 
{
    float speed_x;
    float speed_y;
    float speed_rz;     //大YAW的旋转速度
    float follow_angle; //跟随角度，单位为度

    uint8_t chassis_mode; // 0 底盘不跟随云台  1小陀螺  2高速小陀螺 3跟随模式
    uint8_t priority;    // 优先级   0x00-导航优先  0x01-视觉优先
    uint8_t pre_aim;     // 0x00-不预瞄  0x01-预瞄
    uint8_t pre_aim_small_device ; // 0x00-不预瞄  0x01-预瞄
    uint8_t posture;      //姿态切换
    uint8_t pitch_up_flag; // 0x00-2度且允许收腿检测  0x01-2度并关闭收腿检测  0x02-抬pitch并关闭收腿检测
} __attribute__((__packed__));

struct Path_t 
{
    uint8_t  intention;         // 0x00-表示不管该路径数据  0x01-到目标点攻击  0x02-到目标点防守  0x03-移动到目标点
    uint16_t start_position_x;  // 路径起点x轴坐标
    uint16_t start_position_y;  // 路径起点y轴坐标
    int8_t  delta_x[16];       // 路径点x轴增量数组，单位：dm  49
    int8_t  delta_y[16];       // 路径点y轴增量数组，单位：dm
} __attribute__((__packed__));

struct RecievePacket
{
    uint8_t head;
    uint8_t id;
    union Data
    {
        struct Control_t control;
        struct Path_t path;
    } __attribute__((__packed__)) data;
    uint8_t end;
} __attribute__((__packed__)); // 接收数据包

struct navi_t 
{
    struct Control_t control;
    struct Path_t path;
} __attribute__((__packed__)); // 导航模式的数据

typedef struct __attribute__((__packed__))
{
    float yaw_theta;
} Id0;

typedef struct __attribute__((__packed__))
{
    uint8_t game_progress;      // 当前比赛阶段
    uint16_t stage_remain_time; // 当前阶段剩余时间
} Id1;

typedef struct __attribute__((__packed__))
{
    uint16_t ally_1_robot_HP;  
    uint16_t ally_2_robot_HP;  
    uint16_t ally_3_robot_HP;  
    uint16_t ally_4_robot_HP;  
    int16_t  damage_difference;;  
    uint16_t ally_7_robot_HP;  
    uint16_t ally_outpost_HP;  
    uint16_t ally_base_HP;
    uint16_t enemy_outpost_HP; 
    uint16_t enemy_base_HP;
} Id2;

typedef struct __attribute__((__packed__))
{
    uint32_t event_data;
} Id3;

typedef struct __attribute__((__packed__))
{
    uint8_t robot_id;
    uint8_t robot_level;
    uint16_t current_HP;
    uint16_t maximum_HP;
    uint16_t shooter_barrel_cooling_value;
    uint16_t shooter_barrel_heat_limit;
    uint16_t chassis_power_limit;
} Id4;

typedef struct __attribute__((__packed__))
{
    float reserved;
    uint16_t buffer_energy;
    uint16_t shooter_17mm_1_barrel_heat;
    // uint16_t shooter_17mm_2_barrel_heat;
} Id5;

typedef struct __attribute__((__packed__))
{
    uint16_t projectile_allowance_17mm;
    uint16_t remaining_gold_coin;
    uint16_t shooter_17mm_1_barrel_heat;
    uint8_t posture ;
} Id6;

typedef struct __attribute__((__packed__))
{
    uint32_t rfid_status;
} Id7;

typedef struct __attribute__((__packed__))
{
    float target_position_x;
    float target_position_y;
} Id8;

typedef struct __attribute__((__packed__))
{
    bool tracking;
    uint8_t id;
    float x;
    float y;
    float z;
    float radius_1;
    float radius_2;
} Id9;

typedef struct __attribute__((__packed__))
{
    uint8_t recovery_buff;
    uint16_t cooling_buff;
    uint8_t defence_buff;
    uint8_t vulnerability_buff;
    uint16_t attack_buff;
    uint8_t remaining_energy;
} Id11;

typedef struct __attribute__((__packed__))
{
    float Gimbal_Chasssis_Angle ; 
    float Chassis_Vx;            //底盘正解算 Vx
    float Chassis_Vy;            //底盘正解算 Vy
    float yaw_theta ;            //大小yaw的差角
    float Chassis_Omega;         //底盘正解算角速度，rad/s，俯视逆时针为正
    float power;                 //底盘功率，W
} Id12;

typedef struct __attribute__((__packed__))
{
    RobotInfo robots[9];   // 9个机器人

    int16_t drone_has_takenoff;     // 无人机起飞
    int16_t outpost_has_destroyed; // 前哨站击毁
} Id13;

typedef struct __attribute__((__packed__))
{
    float d1;
    float d2;
    float d3;
    float d4;
    float d5;
} Id10;

// 定义 navi_send_t 结构体
typedef struct __attribute__((__packed__))
{
    uint8_t header;
    uint8_t id;
    union
    {
        Id0 id0;
        Id1 id1;
        Id2 id2;
        Id3 id3;
        Id4 id4;
        Id5 id5;
        Id6 id6;
        Id7 id7;
        Id8 id8;
        Id9 id9;
        Id10 id10;
        Id11 id11;
        Id12 id12;
        Id13 id13;
    } data;
    uint8_t end;
} navi_send_t;

// 函数声明
void VCP_Status(void);
void usb_printf(const char *format, ...);
void USB_DataRecive(struct navi_t *data);
//无人机是否起飞
bool* get_Aerial_robot_state();
// 获取最近一次有效的雷达机器人信息
bool Get_Radar_Data(Id13 *radar_data);
// 使已保存的雷达机器人信息失效
void Invalidate_Radar_Data();
// 大小yaw差脚不需要进行二次封装
void USB_DataSend_YawTheta(float yaw_theta);
// 一层封装的数据
void USB_DataSend_0x0001(Id1 id1);
void USB_DataSend_0x0003(Id2 id2);
void USB_DataSend_0x0101(Id3 id3);
void USB_DataSend_0x0201(Id4 id4);
void USB_DataSend_0x0202(Id5 id5);
void USB_DataSend_0x0204(Id11 id11);
void USB_DataSend_0x0208(Id6 id6);
void USB_DataSend_0x0209(Id7 id7);
void USB_DataSend_0x0303(Id8 id8);
void USB_DataSend(Referee_n::RefereeData_t *AUTO_REFEREE);


float parse_Yaw_Theta(Chassis_Receive_BigGimbal_Info_t *big_gimbal_info);
/// @brief  发送数据给导航
/// @param AUTO_REFEREE 二次封装的数据
void Send_0x0001(Referee_n::RefereeData_t *AUTO_REFEREE);
void Send_0x0003(Referee_n::RefereeData_t *AUTO_REFEREE);
void Send_0x0101(Referee_n::RefereeData_t *AUTO_REFEREE);
void Send_0x0201(Referee_n::RefereeData_t *AUTO_REFEREE);
void Send_0x0202(Referee_n::RefereeData_t *AUTO_REFEREE);
void Send_0x0204(Referee_n::RefereeData_t *AUTO_REFEREE);
void Send_0x0208(Referee_n::RefereeData_t *AUTO_REFEREE);
void Send_0x0209(Referee_n::RefereeData_t *AUTO_REFEREE);
void Send_0x0301(Referee_n::RefereeData_t *AUTO_REFEREE);
void Send_0x0303(Referee_n::RefereeData_t *AUTO_REFEREE);
void Send_debug(float debug,float debug_cap_limit,float debug_power_limit,float debug_cap);
void Send_Chassis_Info(Chassis_Ctrl_n::Chassis_Ctrl_c *chassis_instance , float yaw_theta);
#endif
