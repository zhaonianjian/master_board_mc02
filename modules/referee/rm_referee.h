#ifndef RM_REFEREE_H
#define RM_REFEREE_H

#include "usart.h"
#include "referee_protocol.h"
#include "robot_def.h"
#include "bsp_usart.h"
#include "FreeRTOS.h"

extern uint8_t UI_Seq;

#define TEMP 0
#define LAST 1
#define SINGLE 0
#define CTRL 1
#define SHIFT 2

#pragma pack(1)
typedef struct
{
	uint8_t Robot_Color;		// 机器人颜色
	uint16_t Robot_ID;			// 本机器人ID
	uint16_t Cilent_ID;			// 本机器人对应的客户端ID
	uint16_t Receiver_Robot_ID; // 机器人车间通信时接收者的ID，必须和本机器人同颜色
} referee_id_t;

// 此结构体包含裁判系统接收数据以及UI绘制与机器人车间通信的相关信息
typedef struct
{
	referee_id_t referee_id;

	xFrameHeader FrameHeader; // 接收到的帧头信息
	uint16_t CmdID;
	game_status_t GameState;						  // 0x0001
	game_result_t GameResult;						  // 0x0002
	game_robot_HP_t GameRobotHP;					  // 0x0003
	event_data_t EventData;							  // 0x0101
	referee_warning_t RefereeWarning;				  // 0x0104
	dart_info_t DartInfo;							  // 0x0105
	robot_status_t GameRobotState;					  // 0x0201
	power_heat_data_t PowerHeatData;				  // 0x0202
	robot_pos_t GameRobotPos;						  // 0x0203
	buff_t BuffMusk;								  // 0x0204
	hurt_data_t RobotHurt;							  // 0x0206
	shoot_data_t ShootData;							  // 0x0207
	projectile_allowance_t ProjectileAllowance;		  // 0x0208
	rfid_status_t RFIDStatus;						  // 0x0209
	dart_client_cmd_t DartClientCmd;				  // 0x020A
	ground_robot_position_t GroundRobotPosition;	  // 0x020B
	radar_mark_data_t RadarMarkData;				  // 0x020C
	sentry_info_t SentryInfo;						  // 0x020D
	radar_info_t RadarInfo;							  // 0x020E
	map_command_t MapCommand;						  // 0x0303
	map_robot_data_t MapRobotData;					  // 0x0305
	map_data_t MapData;								  // 0x0307
	custom_info_t CustomInfo;						  // 0x0308

	// 自定义交互数据的接收
	Communicate_ReceiveData_t ReceiveData;			  // 0x0301

	uint8_t init_flag;

} referee_info_t;

// 图传链路控制数据
typedef struct
{
	// 图传链路键鼠数据
	key_mouse_t KeyMouseRaw;
	key_mouse_t KeyMouseData[2][3];

	uint8_t key_count[3][16];

	uint8_t CtrlDataIsUpdate;

	// 2027: 图传链路只剩 0x0310(机器人→终端)/0x0311(终端→机器人)
	uint8_t CustomTerminalData[60]; // 0x0311 数据段
	uint16_t CustomTerminalDataLen; // 实际收到的 0x0311 数据长度

} ImgTrans_info_t;

// 模式是否切换标志位，0为未切换，1为切换，static定义默认为0
typedef struct
{
	uint32_t chassis_flag : 1;
	uint32_t gimbal_flag : 1;
	uint32_t shoot_flag : 1;
	uint32_t lid_flag : 1;
	uint32_t friction_flag : 1;
	uint32_t Power_flag : 1;
} Referee_Interactive_Flag_t;

// 此结构体包含UI绘制与机器人车间通信的需要的其他非裁判系统数据
typedef struct
{
	Referee_Interactive_Flag_t Referee_Interactive_Flag;
	// 为UI绘制以及交互数据所用
	chassis_mode_e chassis_mode;			 // 底盘模式
	gimbal_mode_e gimbal_mode;				 // 云台模式
	shoot_mode_e shoot_mode;				 // 发射模式设置
	friction_mode_e friction_mode;			 // 摩擦轮关闭
	lid_mode_e lid_mode;					 // 弹舱盖打开
	Chassis_Power_Data_s Chassis_Power_Data; // 功率控制

	// 上一次的模式，用于flag判断
	chassis_mode_e chassis_last_mode;
	gimbal_mode_e gimbal_last_mode;
	shoot_mode_e shoot_last_mode;
	friction_mode_e friction_last_mode;
	lid_mode_e lid_last_mode;
	Chassis_Power_Data_s Chassis_last_Power_Data;

} Referee_Interactive_info_t;

#pragma pack()

/**
 * @brief 裁判系统通信初始化,该函数会初始化裁判系统串口,开启中断
 *
 * @param referee_usart_handle 串口handle,C板一般用串口6
 * @return referee_info_t* 返回裁判系统反馈的数据,包括热量/血量/状态等
 */
referee_info_t *RefereeInit(UART_HandleTypeDef *referee_usart_handle);

/**
 * @brief UI绘制和交互数的发送接口,由UI绘制任务和多机通信函数调用
 * @note 内部包含了一个实时系统的延时函数,这是因为裁判系统接收CMD数据至高位10Hz
 *
 * @param send 发送数据首地址
 * @param tx_len 发送长度
 */
void RefereeSend(uint8_t *send, uint16_t tx_len);

/**
 * @brief 图传链路裁判系统通信初始化,该函数会初始化图传链路串口,开启中断
 *
 * @param ImgTrans_usart_handle 串口handle,参考工程用串口1(921600)
 * @return ImgTrans_info_t* 返回图传链路的数据,包括自定义控制器和键鼠数据
 */
ImgTrans_info_t *ImgTransInit(UART_HandleTypeDef *ImgTrans_usart_handle);

#endif // !REFEREE_H
