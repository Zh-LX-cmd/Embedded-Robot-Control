/*************************** Dongguan-University of Technology -ACE**************************
 * @file    usb.cpp
 * @author  study-sheep
 * @version V1.0
 * @date    2024/12/9
 * @brief
 ********************************************************************************************
 *
 ************************** Dongguan-University of Technology -ACE***************************/
#include "usb.hpp"
#include "Chassis_Ctrl.hpp"
#include "FreeRTOS.h"
#include "task.h"

extern VcpRx_t temp1;
// 用来计数
// 这个没有接收到数据停下来
int Receive_count = 0;
//  USB HAL层的数据
extern USBD_HandleTypeDef hUsbDeviceHS;
extern uint8_t UserTxBufferHS[APP_TX_DATA_SIZE];
extern uint8_t UserRxBufferHS[APP_RX_DATA_SIZE];

uint8_t SerialSendCache_cache[2048];
uint32_t SerialSendCache_size_cache = 0;

void SerialSendCache_write(uint8_t *data, uint32_t size)
{
	// 防止内存越界
	if (size + SerialSendCache_size_cache >= 2048)
	{
		return;
	}
	// 把数据拷贝到缓冲区
	memcpy(SerialSendCache_cache + SerialSendCache_size_cache, data, size);
	SerialSendCache_size_cache += size;
}

void SerialSendCache_send()
{
	if (SerialSendCache_size_cache == 0)
	{
		return;
	}
	// 把缓冲区的数据一起发送出去
	CDC_Transmit_HS(SerialSendCache_cache, SerialSendCache_size_cache);
	SerialSendCache_size_cache = 0;
}

// VcpRx_t temp1 = {
// 		.rxlen = 0,
// 		.flag = 0};
// // 发送给导航数据的数组
// 识别USB工作状态函数
void VCP_Status(void)
{
	static uint8_t old_status = 0;
	if (hUsbDeviceHS.dev_state != old_status)
	{
		if (hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED)
			printf("连接成功\r\n");
		else if (hUsbDeviceHS.dev_state == USBD_STATE_SUSPENDED)
			printf("断开成功\r\n");
		old_status = hUsbDeviceHS.dev_state;
	}
}

// USB打印输出函数
void usb_printf(const char *format, ...)
{
	va_list args;
	uint32_t length;
	va_start(args, format);
	length = vsnprintf((char *)UserTxBufferHS, APP_TX_DATA_SIZE, (char *)format, args);
	va_end(args);
	CDC_Transmit_HS(UserTxBufferHS, length);
}

void USB_DataRecive(navi_t *data)
{
	Receive_count++;
	if (temp1.flag)
	{
		temp1.flag = 0;
		temp1.rxlen = 0;
		RecievePacket recieve_packet;
		memcpy(reinterpret_cast<uint8_t *>(&recieve_packet), UserRxBufferHS, sizeof(recieve_packet));
		if (recieve_packet.head == 0xFF && recieve_packet.end == 0xFE)
		{
			if (recieve_packet.id == 0)
			{
				data->control = recieve_packet.data.control;
			}
			else if (recieve_packet.id == 1)
			{
				data->path = recieve_packet.data.path;
			}
		}
		// memset(UserRxBufferHS, 0, APP_RX_DATA_SIZE);
		USBD_CDC_SetRxBuffer(&hUsbDeviceHS, UserRxBufferHS);
		USBD_CDC_ReceivePacket(&hUsbDeviceHS);
	}
	// 超过0.25s没接收到数据直接置0，并且底盘直接自旋
	if (Receive_count > 250)
	{
		Receive_count = 251;
		// 数据清零处理
		data->control.speed_x = 0;
		data->control.speed_y = 0;
		data->control.speed_rz = 0;
		data->control.follow_angle = 0;
		data->control.priority = 0;    //默认导航优先 0
		data->control.pre_aim = 0;     //不预瞄
		data->control.chassis_mode = Chassis_Omni_Move; // 0x02 -> 原地高速小陀螺
		data->control.posture = 3;     //移动
	}
}

// USB发送 -> 发给导航的数据
// 子发送函数
void USB_DataSend_YawTheta(float yaw_theta)
{
	navi_send_t data;
	data.header = 0xFF;
	data.id = 0;
	memset(&data.data, 0, sizeof(data.data));
	data.data.id0.yaw_theta = yaw_theta;
	data.end = 0xFE;
	SerialSendCache_write((uint8_t *)&data, sizeof(navi_send_t));
}

void USB_DataSend_0x0001(Id1 id1)
{
	navi_send_t data;
	data.header = 0xFF;
	data.id = 0x01;
	memset(&data.data, 0, sizeof(data.data));
	data.data.id1 = id1;
	// 如果出现数据错误，开始改数据
	if (Chassis_Ctrl_n::Chassis_Ctrl_c::GetInstance()->game_error == 9)
	{
		data.data.id1.game_progress = 9;
	}
	data.end = 0xFE;
	SerialSendCache_write((uint8_t *)&data, sizeof(navi_send_t));
}

void USB_DataSend_0x0003(Id2 id2)
{
	navi_send_t data;
	data.header = 0xFF;
	data.id = 2;
	memset(&data.data, 0, sizeof(data.data));
	data.data.id2 = id2;
	data.end = 0xFE;
	SerialSendCache_write((uint8_t *)&data, sizeof(navi_send_t));
}

void USB_DataSend_0x0101(Id3 id3)
{
	navi_send_t data;
	data.header = 0xFF;
	data.id = 3;
	memset(&data.data, 0, sizeof(data.data));
	data.data.id3 = id3;
	data.end = 0xFE;
	SerialSendCache_write((uint8_t *)&data, sizeof(navi_send_t));
}

void USB_DataSend_0x0201(Id4 id4)
{
	navi_send_t data;
	data.header = 0xFF;
	data.id = 4;
	memset(&data.data, 0, sizeof(data.data));
	data.data.id4 = id4;
	data.end = 0xFE;
	SerialSendCache_write((uint8_t *)&data, sizeof(navi_send_t));
}

void USB_DataSend_0x0202(Id5 id5)
{
	navi_send_t data;
	data.header = 0xFF;
	data.id = 5;
	memset(&data.data, 0, sizeof(data.data));
	data.data.id5 = id5;
	data.end = 0xFE;
	SerialSendCache_write((uint8_t *)&data, sizeof(navi_send_t));
}

void USB_DataSend_0x0204(Id11 id11)
{
	navi_send_t data;
	data.header = 0xFF;
	data.id = 11;
	memset(&data.data, 0, sizeof(data.data));
	data.data.id11 = id11;
	data.end = 0xFE;
	SerialSendCache_write((uint8_t *)&data, sizeof(navi_send_t));
}

void USB_DataSend_0x0208(Id6 id6)
{
	navi_send_t data;
	data.header = 0xFF;
	data.id = 6;
	memset(&data.data, 0, sizeof(data.data));
	data.data.id6 = id6;
	data.end = 0xFE;
	SerialSendCache_write((uint8_t *)&data, sizeof(navi_send_t));
}

void USB_DataSend_0x0209(Id7 id7)
{
	navi_send_t data;
	data.header = 0xFF;
	data.id = 7;
	memset(&data.data, 0, sizeof(data.data));
	data.data.id7 = id7;
	data.end = 0xFE;
	SerialSendCache_write((uint8_t *)&data, sizeof(navi_send_t));
}

void USB_DataSend_0x0301(Id13 id13)
{
	navi_send_t data;
	data.header = 0xFF;
	data.id = 13;
	memset(&data.data, 0, sizeof(data.data));
	data.data.id13 = id13;
	data.end = 0xFE;
	SerialSendCache_write((uint8_t *)&data, sizeof(navi_send_t));
}

void USB_DataSend_0x0303(Id8 id8)
{
	navi_send_t data;
	data.header = 0xFF;
	data.id = 8;
	memset(&data.data, 0, sizeof(data.data));
	data.data.id8 = id8;
	data.end = 0xFE;
	SerialSendCache_write((uint8_t *)&data, sizeof(navi_send_t));
}

// 发给导航实时的底盘信息
void USB_DataSend_Chassis(Id12 id12)
{
	navi_send_t data;
	data.header = 0xFF;
	data.id = 12;
	memset(&data.data, 0, sizeof(data.data));
	data.data.id12 = id12;
	data.end = 0xFE;
	SerialSendCache_write((uint8_t *)&data, sizeof(navi_send_t));
}


float kYawAngleScale = 100.0f;
float yaw_theta = 0.0f;
float parse_Yaw_Theta(Chassis_Receive_BigGimbal_Info_t *big_gimbal_info)
{
	uint8_t low  = big_gimbal_info->Struct.yaw_angle[0] ;
	uint8_t high = big_gimbal_info->Struct.yaw_angle[1];

	// 先拼成 uint16_t，避免位运算时符号扩展问题
	uint16_t raw_u16 = static_cast<uint16_t>(low)
					| (static_cast<uint16_t>(high) << 8);

	// 按协议解释为有符号值
	int16_t raw_i16 = static_cast<int16_t>(raw_u16);



	yaw_theta = static_cast<float>(raw_i16) / kYawAngleScale;
	return yaw_theta;

}



// 发送封装函数
void Send_0x0001(Referee_n::RefereeData_t *AUTO_REFEREE)
{
	Id1 data;
	data.game_progress = AUTO_REFEREE->Game_Status.game_progress;
	data.stage_remain_time = AUTO_REFEREE->Game_Status.stage_remain_time;
	USB_DataSend_0x0001(data);
}

uint16_t ally_1_hp = 0;
uint16_t ally_3_hp = 0;
uint16_t ally_7_hp = 0;
uint16_t enemy_outpost_hp = 0;

void Send_0x0003(Referee_n::RefereeData_t *AUTO_REFEREE)
{
	Id2 data;
	data.ally_1_robot_HP = AUTO_REFEREE->Robot_HP.hero_hp;
	data.ally_2_robot_HP = AUTO_REFEREE->Robot_HP.engineer_hp;
	data.ally_3_robot_HP = AUTO_REFEREE->Robot_HP.standard3_hp;
	data.ally_4_robot_HP = AUTO_REFEREE->Robot_HP.standard4_hp;
	data.damage_difference = AUTO_REFEREE->Robot_HP.damage_difference;
	data.ally_7_robot_HP = AUTO_REFEREE->Robot_HP.sentry_hp;
	data.ally_outpost_HP = AUTO_REFEREE->Robot_HP.outpost_hp;
	data.ally_base_HP = AUTO_REFEREE->Robot_HP.base_hp;
	data.enemy_outpost_HP = AUTO_REFEREE->Robot_HP.enemy_outpost_HP;
	data.enemy_base_HP = AUTO_REFEREE->Robot_HP.enemy_base_HP;


	// data.enemy_outpost_HP = enemy_outpost_hp ;
	// data.ally_1_robot_HP = ally_1_hp;
	// data.ally_3_robot_HP = ally_3_hp;
	// data.ally_7_robot_HP = ally_7_hp;
	
	USB_DataSend_0x0003(data);
}

uint32_t event_data = 7; 
/********场地事件调试用******/
// 补给区状态 (bit2)
#define SUPPLY_AREA_OCCUPIED       (1U << 2)   // 己方补给区已占领
#define SUPPLY_AREA_NOT_OCCUPIED   (0U << 2)   // 己方补给区未占领

// 中心增益点状态 (bit23-24)
#define CENTER_GAIN_NONE            (0U << 23)  // 中心增益点未被占领
#define CENTER_GAIN_SELF            (1U << 23)  // 中心增益点被己方占领
#define CENTER_GAIN_OPPONENT        (2U << 23)  // 中心增益点被对方占领
#define CENTER_GAIN_BOTH            (3U << 23)  // 中心增益点被双方占领

// 小能量机关状态 (bit3-4)
#define SMALL_ENERGY_INACTIVE        (0U << 3)   // 小能量机关未激活
#define SMALL_ENERGY_ACTIVE          (1U << 3)   // 小能量机关已激活
#define SMALL_ENERGY_ACTIVATING      (2U << 3)   // 小能量机关正在激活

// 大能量机关状态 (bit5-6)
#define LARGE_ENERGY_INACTIVE        (0U << 5)   // 大能量机关未激活
#define LARGE_ENERGY_ACTIVE          (1U << 5)   // 大能量机关已激活
#define LARGE_ENERGY_ACTIVATING      (2U << 5)   // 大能量机关正在激活

void Send_0x0101(Referee_n::RefereeData_t *AUTO_REFEREE)
{
	Id3 data;
	memcpy(&data.event_data, &AUTO_REFEREE->Event_Data, sizeof(data.event_data));
	
	// switch(event_data)
	// {
	// 	case 1:
	// 		data.event_data = SUPPLY_AREA_NOT_OCCUPIED; // 补给区未被己方占领
	// 		break;
	// 	case 2:
	// 		data.event_data = SUPPLY_AREA_OCCUPIED;    // 补给区被己方占领
	// 		break;
	// 	case 3:
	// 		data.event_data = CENTER_GAIN_NONE;     // 中心增益点未被占领
	// 		break;
	// 	case 4:
	// 		data.event_data = CENTER_GAIN_SELF; // 中心增益点被己方占领
	// 		break;
	// 	case 5:
	// 		data.event_data = CENTER_GAIN_OPPONENT; // 中心增益点被对方占领
	// 		break;
	// 	case 6:
	// 		data.event_data = CENTER_GAIN_BOTH; // 中心增益点被双方占领
	// 		break;
	// 	case 7:
	// 		data.event_data = SMALL_ENERGY_INACTIVE; // 小能量机关未激活
	// 		break;
	// 	case 8:
	// 		data.event_data = SMALL_ENERGY_ACTIVE; // 小能量机关已激活
	// 		break;
	// 	case 9:
	// 		data.event_data = SMALL_ENERGY_ACTIVATING; // 小能量机关正在激活
	// 		break;
	// }
	USB_DataSend_0x0101(data);
}

void Send_0x0201(Referee_n::RefereeData_t *AUTO_REFEREE)
{
	Id4 data;
	data.robot_id = AUTO_REFEREE->Robot_Status.robot_id;
	data.robot_level = AUTO_REFEREE->Robot_Status.robot_level;
	data.current_HP = AUTO_REFEREE->Robot_Status.current_hp;
	// data.current_HP = ally_7_hp ;    //调试时候用
	data.maximum_HP = AUTO_REFEREE->Robot_Status.maximum_hp;
	data.shooter_barrel_cooling_value = AUTO_REFEREE->Robot_Status.shooter_cooling_value;
	data.shooter_barrel_heat_limit = AUTO_REFEREE->Robot_Status.shooter_heat_limit;
	data.chassis_power_limit = AUTO_REFEREE->Robot_Status.chassis_power_limit;
	USB_DataSend_0x0201(data);
}

void Send_0x0202(Referee_n::RefereeData_t *AUTO_REFEREE)
{
	Id5 data;
	data.reserved = 0x00;
	data.buffer_energy = AUTO_REFEREE->Power_Heat.buffer_energy;
	data.shooter_17mm_1_barrel_heat = AUTO_REFEREE->Power_Heat.shooter_17mm_1_barrel_heat;

	USB_DataSend_0x0202(data);
}

void Send_0x0204(Referee_n::RefereeData_t *AUTO_REFEREE)
{
	Id11 data;
	data.recovery_buff = AUTO_REFEREE->Buff.recovery_buff;
	data.cooling_buff = AUTO_REFEREE->Buff.cooling_buff;
	data.defence_buff = AUTO_REFEREE->Buff.defence_buff;
	data.vulnerability_buff = AUTO_REFEREE->Buff.vulnerability_buff;
	data.attack_buff = AUTO_REFEREE->Buff.attack_buff;
	data.remaining_energy = AUTO_REFEREE->Buff.remaining_energy;
	USB_DataSend_0x0204(data);
}


uint16_t projectile_allowance_17mm = 0;

static constexpr uint8_t GetSentryPosture(uint8_t posture, bool posture_enhanced)
{
	switch (posture)
	{
	case 1U: // 进攻姿态
		return posture_enhanced ? 4U : 1U;
	case 2U: // 防御姿态
		return posture_enhanced ? 5U : 2U;
	case 3U: // 移动姿态
		return posture_enhanced ? 6U : 3U;
	default:
		return 3U; // 裁判数据无效时默认发送移动姿态
	}
}

void Send_0x0208(Referee_n::RefereeData_t *AUTO_REFEREE)
{
	Id6 data;

	data.projectile_allowance_17mm = AUTO_REFEREE->Bullet_Num.allowance_17mm;
	data.remaining_gold_coin = AUTO_REFEREE->Bullet_Num.remaining_gold;
	data.shooter_17mm_1_barrel_heat = AUTO_REFEREE->Power_Heat.shooter_17mm_1_barrel_heat;
	data.posture = GetSentryPosture(
		static_cast<uint8_t>(AUTO_REFEREE->sentry.sentry_info_2_bits.posture),
		AUTO_REFEREE->sentry.sentry_info_2_bits.posture_enhanced != 0U);


	// data.projectile_allowance_17mm = projectile_allowance_17mm;    调试时候用

	USB_DataSend_0x0208(data);
}

void Send_0x0209(Referee_n::RefereeData_t *AUTO_REFEREE)
{
	Id7 data;
	data.rfid_status = *((uint32_t *)&AUTO_REFEREE->RFID_Status);
	USB_DataSend_0x0209(data);
}

static bool Aerial_robot_fly = 0; // 无人机飞行状态

int16_t debug_id0 = 0;
int16_t debug_x0 = 0;
int16_t debug_y0 = 0;

int16_t debug_id1 = 0;
int16_t debug_x1 = 0;
int16_t debug_y1 = 0;

Id13 data; // 发送雷达数据给导航
static bool radar_data_valid = false;
static TickType_t radar_data_last_receive_tick = 0;
static constexpr TickType_t RADAR_DATA_TIMEOUT_TICKS = pdMS_TO_TICKS(1000U);
static constexpr uint16_t RADAR_DATA_CMD_ID = 0x0207U;

static constexpr bool RadarDataHasTimedOut(TickType_t now_tick,
											TickType_t last_receive_tick,
											TickType_t timeout_ticks)
{
	return (now_tick - last_receive_tick) > timeout_ticks;
}

static_assert(!RadarDataHasTimedOut(1500U, 500U, 1000U));
static_assert(RadarDataHasTimedOut(1501U, 500U, 1000U));

bool Get_Radar_Data(Id13 *radar_data)
{
	if (radar_data == nullptr || !radar_data_valid)
	{
		return false;
	}
	if (RadarDataHasTimedOut(xTaskGetTickCount(),
							  radar_data_last_receive_tick,
							  RADAR_DATA_TIMEOUT_TICKS))
	{
		radar_data_valid = false;
		return false;
	}

	memcpy(radar_data, &data, sizeof(*radar_data));
	return true;
}

void Invalidate_Radar_Data()
{
	radar_data_valid = false;
}

void Send_0x0301(Referee_n::RefereeData_t *AUTO_REFEREE)
{
	volatile uint8_t *interaction_data =
		reinterpret_cast<volatile uint8_t *>(&AUTO_REFEREE->Interact_Data);
	const uint16_t data_cmd_id =
		static_cast<uint16_t>(interaction_data[0]) |
		(static_cast<uint16_t>(interaction_data[1]) << 8U);

	if (data_cmd_id == RADAR_DATA_CMD_ID)
	{
		// 清除低字节作为已读取标记；下一包到达时裁判系统会重新写入完整命令 ID。
		interaction_data[0] = 0U;
		memcpy(&data, AUTO_REFEREE->Interact_Data.payload, sizeof(data));
		radar_data_last_receive_tick = xTaskGetTickCount();
		radar_data_valid = true;
		// data.robots[0].id = debug_id0;
		// data.robots[0].x = debug_x0;
		// data.robots[0].y = debug_y0;
		// data.robots[1].id = debug_id1;
		// data.robots[1].x = debug_x1;
		// data.robots[1].y = debug_y1;


		Aerial_robot_fly = data.drone_has_takenoff ? 1 : 0; // 更新无人机飞行状态
	}

	USB_DataSend_0x0301(data);
}

void Send_Chassis_Info(Chassis_Ctrl_n::Chassis_Ctrl_c *chassis_instance , float yaw_theta)
{
	Id12 data;
	data.Gimbal_Chasssis_Angle = static_cast<float>(chassis_instance->Gimbal_Chasssis_Angle);
	data.Chassis_Vx = chassis_instance->Feedback_Chassis_Vy;
	data.Chassis_Vy = chassis_instance->Feedback_Chassis_Vx;
	data.yaw_theta = yaw_theta;
	data.Chassis_Omega = chassis_instance->Feedback_Chassis_Omega;
	data.power = Cap_Ctrl_n::Cap_Ctrl_c::getInstance()->cap_data.Chassis_Power;
	USB_DataSend_Chassis(data);
}

bool* get_Aerial_robot_state()
{
	return &Aerial_robot_fly;
}


float debug_target_position_x = 0.0f;
float debug_target_position_y = 0.0f;

void Send_0x0303(Referee_n::RefereeData_t *AUTO_REFEREE)
{
	static float last_target_position_x = 0.0f;
	static float last_target_position_y = 0.0f;
	Id8 data = {};
	const float target_position_x = AUTO_REFEREE->map_download_.target_position_x;
	const float target_position_y = AUTO_REFEREE->map_download_.target_position_y;
	const bool target_is_valid = target_position_x != 0.0f || target_position_y != 0.0f;

	if (AUTO_REFEREE->Game_Status.game_progress != 4U)
	{
		if (target_is_valid)
		{
			last_target_position_x = target_position_x;
			last_target_position_y = target_position_y;
		}
	}
	else if (target_is_valid &&
			 (target_position_x != last_target_position_x ||
			  target_position_y != last_target_position_y))
	{
		data.target_position_x = target_position_x;
		data.target_position_y = target_position_y;
		last_target_position_x = target_position_x;
		last_target_position_y = target_position_y;
	}


	USB_DataSend_0x0303(data);
}

void USB_DataSend_debug(Id10 id10)
{
	navi_send_t data;
	data.header = 0xFF;
	data.id = 10;
	memset(&data.data, 0, sizeof(data.data));
	data.data.id10 = id10;
	data.end = 0xFE;
	SerialSendCache_write((uint8_t *)&data, sizeof(navi_send_t));
}

void Send_debug(float debug,float debug_cap_limit,float debug_power_limit,float debug_cap)
{
	Id10 data;
	data.d1 = debug;
	data.d2 = debug_cap_limit;
	data.d3 = debug_power_limit;
	data.d4 = debug_cap;
	USB_DataSend_debug(data);
}




