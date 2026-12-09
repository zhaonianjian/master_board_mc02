/**
 * @file referee_protocol.h
 * @author kidneygood (you@domain.com)
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
 */

#ifndef referee_protocol_H
#define referee_protocol_H

#include "stdint.h"

/****************************宏定义部分****************************/

#define KeyMouse_SOF 0xA9 // 键鼠起始字节
#define REFEREE_SOF 0xA5 // 起始字节,协议固定为0xA5
#define Robot_Red 0
#define Robot_Blue 1
#define Communicate_Data_LEN 5 // 自定义交互数据长度，该长度决定了我方发送和他方接收，自定义交互数据协议更改时只需要更改此宏定义即可

#pragma pack(1)

/****************************通信协议格式****************************/

/* 通信协议格式偏移，枚举类型,代替#define声明 */
typedef enum
{
	FRAME_HEADER_Offset = 0,
	CMD_ID_Offset = 5,
	DATA_Offset = 7,
} JudgeFrameOffset_e;

/* 通信协议长度 */
typedef enum
{
	LEN_HEADER = 5, // 帧头长
	LEN_CMDID = 2,	// 命令码长度
	LEN_TAIL = 2,	// 帧尾CRC16

	LEN_CRC8 = 4, // 帧头CRC8校验长度=帧头+数据长+包序号
} JudgeFrameLength_e;

/****************************帧头****************************/
/****************************帧头****************************/

/* 帧头偏移 */
typedef enum
{
	SOF = 0,		 // 起始位
	DATA_LENGTH = 1, // 帧内数据长度,根据这个来获取数据长度
	SEQ = 3,		 // 包序号
	CRC8 = 4		 // CRC8
} FrameHeaderOffset_e;

/* 帧头定义 */
typedef struct
{
	uint8_t SOF;
	uint16_t DataLength;
	uint8_t Seq;
	uint8_t CRC8;
} xFrameHeader;

/****************************cmd_id命令码说明****************************/
/****************************cmd_id命令码说明****************************/

/* 命令码ID,用来判断接收的是什么数据 (RoboMaster 2027 通信协议 V1.0.0 表 1-5) */
typedef enum
{
	ID_game_state = 0x0001,				 // 比赛状态数据
	ID_game_result = 0x0002,			 // 比赛结果数据
	ID_game_robot_HP = 0x0003,			 // 机器人血量数据
	ID_event_data = 0x0101,				 // 场地事件数据
	ID_referee_warning = 0x0104,		 // 裁判警告数据
	ID_dart_info = 0x0105,				 // 飞镖发射相关数据
	ID_game_robot_state = 0x0201,		 // 机器人性能体系数据
	ID_power_heat_data = 0x0202,		 // 实时底盘缓冲能量和射击热量数据
	ID_game_robot_pos = 0x0203,			 // 机器人位置数据
	ID_buff_musk = 0x0204,				 // 机器人增益数据
	ID_robot_hurt = 0x0206,				 // 伤害状态数据
	ID_shoot_data = 0x0207,				 // 实时射击数据
	ID_projectile_allowance = 0x0208,	 // 允许发弹量与剩余金币数
	ID_rfid_status = 0x0209,			 // 机器人 RFID 模块状态
	ID_dart_client_cmd = 0x020A,		 // 飞镖选手端指令数据
	ID_ground_robot_position = 0x020B,	 // 地面机器人位置数据
	ID_radar_mark_data = 0x020C,		 // 雷达标记进度数据
	ID_sentry_info = 0x020D,			 // 哨兵自主决策信息同步
	ID_radar_info = 0x020E,				 // 雷达自主决策信息同步
	ID_student_interactive = 0x0301,	 // 机器人间交互数据
	ID_map_command = 0x0303,			 // 选手端小地图交互数据
	ID_map_robot_data = 0x0305,			 // 选手端小地图接收雷达数据
	ID_map_data = 0x0307,				 // 选手端小地图接收路径数据
	ID_custom_info = 0x0308,			 // 选手端小地图接收机器人数据
	ID_robot_custom_data_2 = 0x0310,	 // 机器人→自定义终端(图传链路)
	ID_robot_custom_data = 0x0311,		 // 自定义终端→机器人(图传链路)
} CmdID_e;

/* 命令码数据段长,根据官方协议来定义长度，还有自定义数据长度 */
typedef enum
{
	LEN_game_state = 11,						 // 0x0001
	LEN_game_result = 1,						 // 0x0002
	LEN_game_robot_HP = 24,						 // 0x0003
	LEN_event_data = 8,							 // 0x0101
	LEN_referee_warning = 3,					 // 0x0104
	LEN_dart_info = 3,							 // 0x0105
	LEN_game_robot_state = 17,					 // 0x0201
	LEN_power_heat_data = 14,					 // 0x0202
	LEN_game_robot_pos = 12,					 // 0x0203
	LEN_buff_musk = 7,							 // 0x0204
	LEN_robot_hurt = 7,							 // 0x0206
	LEN_shoot_data = 7,							 // 0x0207
	LEN_projectile_allowance = 8,				 // 0x0208
	LEN_rfid_status = 6,						 // 0x0209
	LEN_dart_client_cmd = 6,					 // 0x020A
	LEN_ground_robot_position = 40,				 // 0x020B
	LEN_radar_mark_data = 2,					 // 0x020C
	LEN_sentry_info = 14,						 // 0x020D
	LEN_radar_info = 8,							 // 0x020E
	LEN_student_interactive = 118,				 // 0x0301, 内容数据段最大 112
	LEN_map_command = 12,						 // 0x0303
	LEN_map_robot_data = 48,					 // 0x0305
	LEN_map_data = 105,							 // 0x0307
	LEN_custom_info = 34,						 // 0x0308
	LEN_receive_data = 6 + Communicate_Data_LEN, // 0x0301 中我方可用的自定义数据
} JudgeDataLength_e;

/****************************接收数据的详细说明****************************/
/****************************接收数据的详细说明****************************/

/* ID: 0x0001  Byte: 11    比赛状态数据 */
typedef struct
{
	uint8_t game_type : 4;    // bit0-3 比赛类型
	uint8_t game_progress : 4; // bit4-7 当前比赛阶段
	uint16_t stage_remain_time; // 当前阶段剩余时间, 单位: 秒
	uint64_t SyncTimeStamp;     // UNIX 时间, NTP 同步后生效
} game_status_t;

/* ID: 0x0002  Byte:  1    比赛结果数据 */
typedef struct
{
	uint8_t winner; // 0 平局, 1 红方胜, 2 蓝方胜
} game_result_t;

/* ID: 0x0003  Byte: 24    机器人血量数据 */
typedef struct
{
	uint16_t ally_1_robot_HP;      // 己方 1 号重装
	uint16_t reserved;             // 保留位
	uint16_t ally_3_robot_HP;      // 己方 3 号步兵
	uint16_t ally_4_robot_HP;      // 己方 4 号步兵
	int16_t damage_difference;     // 己方全队总伤害 - 对方全队总伤害
	uint16_t ally_7_robot_HP;      // 己方 7 号哨兵
	uint16_t outpost_R_HP;         // R 前哨血量
	uint16_t ally_base_HP;         // 己方基地血量
	uint16_t outpost_B_HP;         // B 前哨血量
	uint16_t enemy_base_HP;        // 对方基地血量
	uint16_t ally_control_degree;  // 己方累计控制度
	uint16_t enemy_control_degree; // 对方累计控制度
} game_robot_HP_t;

/* ID: 0x0101  Byte:  8    场地事件数据 */
typedef struct
{
	uint32_t event_data;
	uint32_t event_data_2;
} event_data_t;

/* ID: 0x0104  Byte:  3    裁判警告数据 */
typedef struct
{
	uint8_t level;               // 1 双方黄牌, 2 黄牌, 3 红牌, 4 判负
	uint8_t offending_robot_id;  // 违规机器人 ID, 判负/双方黄牌时为 0
	uint8_t count;               // 对应判罚等级的违规次数
} referee_warning_t;

/* ID: 0x0105  Byte:  3    飞镖发射相关数据 */
typedef struct
{
	uint8_t dart_remaining_time; // 己方飞镖发射剩余时间, 单位: 秒
	uint16_t dart_info;          // bit0-2 最近击中目标; bit3-5 对方被击中次数; bit6-8 当前选定目标
} dart_info_t;

/* ID: 0X0201  Byte: 17    机器人性能体系数据 */
typedef struct
{
	uint8_t robot_id;
	uint8_t robot_level;
	uint16_t current_HP;
	uint16_t maximum_HP;
	uint16_t shooter_barrel_cooling_value; // 射击热量每秒冷却值
	uint16_t shooter_barrel_heat_limit;    // 射击热量上限
	uint16_t chassis_power_limit;          // 底盘功率上限
	float bullet_speed_limit;              // 射击初速度上限
	uint8_t power_management_gimbal_output : 1;
	uint8_t power_management_chassis_output : 1;
	uint8_t power_management_shooter_output : 1;
} robot_status_t;

/* ID: 0X0202  Byte: 14    实时底盘缓冲能量和射击热量数据
 * ! 2027 起前 8 字节为保留位, 不再提供电压/电流/瞬时功率 */
typedef struct
{
	uint16_t reserved0;
	uint16_t reserved1;
	float reserved2;
	uint16_t buffer_energy;            // 缓冲能量, 单位: J
	uint16_t shooter_17mm_barrel_heat; // 17mm 射击热量
	uint16_t shooter_42mm_barrel_heat; // 42mm 射击热量
} power_heat_data_t;

/* ID: 0x0203  Byte: 12    机器人位置数据 */
typedef struct
{
	float x;
	float y;
	float angle; // 测速模块朝向, 单位: 度, 正北为 0
} robot_pos_t;

/* ID: 0x0204  Byte:  7    机器人增益数据 */
typedef struct
{
	uint8_t recovery_buff;      // 回血增益, 百分比
	uint16_t cooling_buff;      // 热量冷却增益具体值, x/s
	uint8_t defence_buff;       // 防御增益, 百分比
	uint8_t vulnerability_buff; // 负防御增益, 百分比
	uint16_t attack_buff;       // 攻击增益, 百分比
} buff_t;

/* ID: 0x0206  Byte:  7    伤害状态数据 */
typedef struct
{
	uint8_t armor_id : 4;           // 装甲模块/测速模块 ID
	uint8_t HP_deduction_reason : 4; // 扣血原因
	uint16_t hit_sequence;          // 命中事件序号
	int16_t hit_position_x;         // 命中位置 x, 单位: mm
	int16_t hit_position_y;         // 命中位置 y, 单位: mm
} hurt_data_t;

/* ID: 0x0207  Byte:  7    实时射击数据 */
typedef struct
{
	uint8_t bullet_type;        // 1: 17mm, 2: 42mm
	uint8_t shooter_number;     // 1: 17mm 发射机构, 3: 42mm 发射机构
	uint8_t launching_frequency; // 弹丸射速, 单位: Hz
	float initial_speed;        // 弹丸初速度, 单位: m/s
} shoot_data_t;

/* ID: 0x0208  Byte:  8    允许发弹量与剩余金币数 */
typedef struct
{
	uint16_t projectile_allowance_17mm;     // 17mm 允许发弹量
	uint16_t projectile_allowance_42mm;     // 42mm 允许发弹量
	uint16_t remaining_gold_coin;           // 剩余金币数
	uint16_t projectile_allowance_fortress; // 堡垒增益点提供的储备允许发弹量
} projectile_allowance_t;

/* ID: 0x0209  Byte:  6    机器人 RFID 模块状态 */
typedef struct
{
	uint32_t rfid_status;   // bit0-31 各增益点 RFID 卡检测状态
	uint16_t rfid_status_2; // bit0-8 对方地形跨越增益点检测状态
} rfid_status_t;

/* ID: 0x020A  Byte:  6    飞镖选手端指令数据 */
typedef struct
{
	uint8_t dart_launch_opening_status; // 1 关闭, 2 正在开启/关闭, 0 已开启
	uint8_t reserved;
	uint16_t target_change_time;    // 切换击打目标时的比赛剩余时间, 单位: 秒
	uint16_t latest_launch_cmd_time; // 最后一次确定发射指令时的比赛剩余时间, 单位: 秒
} dart_client_cmd_t;

/* ID: 0x020B  Byte: 40    地面机器人位置数据 */
typedef struct
{
	float heavyengineer_x;
	float heavyengineer_y;
	float reserved0;
	float reserved1;
	float standard_3_x;
	float standard_3_y;
	float standard_4_x;
	float standard_4_y;
	float reserved2;
	float reserved3;
} ground_robot_position_t;

/* ID: 0x020C  Byte:  2    雷达标记进度数据 */
typedef struct
{
	uint16_t mark_progress; // bit0-5 对方易伤情况, bit6-15 己方特殊标识情况
} radar_mark_data_t;

/* ID: 0x020D  Byte: 14    哨兵自主决策信息同步 */
typedef struct
{
	uint32_t sentry_info;   // 兑换发弹量/次数/复活相关
	uint16_t sentry_info_2; // 脱战状态/可兑换数/姿态
	uint64_t sentry_info_3; // 各姿态剩余持续时间
} sentry_info_t;

/* ID: 0x020E  Byte:  8    雷达自主决策信息同步 */
typedef struct
{
	uint8_t radar_info;   // 双倍易伤/加密等级/密钥修改权限
	uint8_t radar_info_2; // 装甲加固区域状态
	uint16_t fortify_center_x;
	uint16_t fortify_center_y;
	uint16_t fortify_radius;
} radar_info_t;

/****************************机器人交互数据****************************/
/****************************机器人交互数据****************************/
/* 发送的内容数据段最大为 113 检测是否超出大小限制?实际上图形段不会超，数据段最多30个，也不会超*/
/* 交互数据头结构 */
typedef struct
{
	uint16_t data_cmd_id; // 由于存在多个内容 ID，但整个cmd_id 上行频率最大为 10Hz，请合理安排带宽。注意交互部分的上行频率
	uint16_t sender_ID;
	uint16_t receiver_ID;
} ext_student_interactive_header_data_t;

/* 机器人id (RoboMaster 2027 通信协议 V1.0.0 附录二) */
typedef enum
{
	// 红方机器人ID
	RobotID_RHeavy = 1,      // 重装
	RobotID_RStandard1 = 3,  // 步兵
	RobotID_RStandard2 = 4,
	RobotID_RStandard3 = 5,
	RobotID_RAerial = 6,     // 空中
	RobotID_RSentry = 7,     // 哨兵
	RobotID_RDart = 8,       // 飞镖
	RobotID_RRadar = 9,      // 雷达
	RobotID_RBase = 10,      // 基地
	RobotID_ROutpost = 11,   // R 前哨
	// 蓝方机器人ID
	RobotID_BHeavy = 101,
	RobotID_BStandard1 = 103,
	RobotID_BStandard2 = 104,
	RobotID_BStandard3 = 105,
	RobotID_BAerial = 106,
	RobotID_BSentry = 107,
	RobotID_BDart = 108,
	RobotID_BRadar = 109,
	RobotID_BBase = 110,
	RobotID_BOutpost = 111,
} Robot_ID_e;

/* 交互数据ID */
typedef enum
{
	UI_Data_ID_Del = 0x100,
	UI_Data_ID_Draw1 = 0x101,
	UI_Data_ID_Draw2 = 0x102,
	UI_Data_ID_Draw5 = 0x103,
	UI_Data_ID_Draw7 = 0x104,
	UI_Data_ID_DrawChar = 0x110,

	/* 自定义交互数据部分 */
	Communicate_Data_ID = 0x0200,

} Interactive_Data_ID_e;
/* 交互数据长度 */
typedef enum
{
	Interactive_Data_LEN_Head = 6,
	UI_Operate_LEN_Del = 2,
	UI_Operate_LEN_PerDraw = 15,
	UI_Operate_LEN_DrawChar = 15 + 30,

	/* 自定义交互数据部分 */
	// Communicate_Data_LEN = 5,

} Interactive_Data_Length_e;

/****************************自定义交互数据****************************/
/*
	学生机器人间通信 cmd_id 0x0301，内容 ID:0x0200~0x02FF
	自定义交互数据 机器人间通信：0x0301。
	发送频率：上限 10Hz
*/
// 自定义交互数据协议，可更改，更改后需要修改最上方宏定义数据长度的值
typedef struct
{
	uint8_t data[Communicate_Data_LEN]; // 数据段,n需要小于113
} robot_interactive_data_t;

// 机器人交互信息_发送
typedef struct
{
	xFrameHeader FrameHeader;
	uint16_t CmdID;
	ext_student_interactive_header_data_t datahead;
	robot_interactive_data_t Data; // 数据段
	uint16_t frametail;
} Communicate_SendData_t;
// 机器人交互信息_接收
typedef struct
{
	ext_student_interactive_header_data_t datahead;
	robot_interactive_data_t Data; // 数据段
} Communicate_ReceiveData_t;

/****************************UI交互数据****************************/

/* 图形数据 */
typedef struct
{
	uint8_t graphic_name[3];
	uint32_t operate_tpye : 3;
	uint32_t graphic_tpye : 3;
	uint32_t layer : 4;
	uint32_t color : 4;
	uint32_t start_angle : 9;
	uint32_t end_angle : 9;
	uint32_t width : 10;
	uint32_t start_x : 11;
	uint32_t start_y : 11;
	uint32_t radius : 10;
	uint32_t end_x : 11;
	uint32_t end_y : 11;
} Graph_Data_t;

typedef struct
{
	Graph_Data_t Graph_Control;
	uint8_t show_Data[30];
} String_Data_t; // 打印字符串数据

/* 删除操作 */
typedef enum
{
	UI_Data_Del_NoOperate = 0,
	UI_Data_Del_Layer = 1,
	UI_Data_Del_ALL = 2, // 删除全部图层，后面的参数已经不重要了。
} UI_Delete_Operate_e;

/* 图形配置参数__图形操作 */
typedef enum
{
	UI_Graph_ADD = 1,
	UI_Graph_Change = 2,
	UI_Graph_Del = 3,
} UI_Graph_Operate_e;

/* 图形配置参数__图形类型 */
typedef enum
{
	UI_Graph_Line = 0,		// 直线
	UI_Graph_Rectangle = 1, // 矩形
	UI_Graph_Circle = 2,	// 整圆
	UI_Graph_Ellipse = 3,	// 椭圆
	UI_Graph_Arc = 4,		// 圆弧
	UI_Graph_Float = 5,		// 浮点型
	UI_Graph_Int = 6,		// 整形
	UI_Graph_Char = 7,		// 字符型

} UI_Graph_Type_e;

/* 图形配置参数__图形颜色 */
typedef enum
{
	UI_Color_Main = 0, // 红蓝主色
	UI_Color_Yellow = 1,
	UI_Color_Green = 2,
	UI_Color_Orange = 3,
	UI_Color_Purplish_red = 4, // 紫红色
	UI_Color_Pink = 5,
	UI_Color_Cyan = 6, // 青色
	UI_Color_Black = 7,
	UI_Color_White = 8,

} UI_Graph_Color_e;

/****************************小地图交互数据****************************/
/* ID: 0x0303  Byte: 12    选手端小地图交互数据 */
typedef struct
{
	float target_position_x; // 目标位置 x, 单位: m
	float target_position_y; // 目标位置 y, 单位: m
	uint8_t cmd_keyboard;    // 云台手按下的键盘通用键值, 无按键为 0
	uint8_t target_robot_id; // 对方机器人 ID, 发送坐标时为 0
	uint16_t cmd_source;     // 信息来源 ID
} map_command_t;

/* ID: 0x0305  Byte: 48    选手端小地图接收雷达数据 */
typedef struct
{
	uint16_t opponent_heavyengineer_position_x;
	uint16_t opponent_heavyengineer_position_y;
	uint16_t reserved0;
	uint16_t reserved1;
	uint16_t opponent_infantry_3_position_x;
	uint16_t opponent_infantry_3_position_y;
	uint16_t opponent_infantry_4_position_x;
	uint16_t opponent_infantry_4_position_y;
	uint16_t reserved2;
	uint16_t reserved3;
	uint16_t opponent_sentry_position_x;
	uint16_t opponent_sentry_position_y;
	uint16_t ally_heavy_position_x;
	uint16_t ally_heavy_position_y;
	uint16_t reserved4;
	uint16_t reserved5;
	uint16_t ally_infantry_3_position_x;
	uint16_t ally_infantry_3_position_y;
	uint16_t ally_infantry_4_position_x;
	uint16_t ally_infantry_4_position_y;
	uint16_t reserved6;
	uint16_t reserved7;
	uint16_t ally_sentry_position_x;
	uint16_t ally_sentry_position_y;
} map_robot_data_t;

/* ID: 0x0307  Byte: 105    选手端小地图接收路径数据 */
typedef struct
{
	uint8_t intention;       // 1 到目标点攻击, 2 防守, 3 移动
	uint16_t start_position_x;
	uint16_t start_position_y;
	int8_t delta_x[49];
	int8_t delta_y[49];
	uint16_t sender_id;
} map_data_t;

/* ID: 0x0308  Byte: 34    选手端小地图接收机器人数据 */
typedef struct
{
	uint16_t sender_id;
	uint16_t receiver_id;
	uint8_t user_data[30]; // UTF-16 编码
} custom_info_t;

/****************************自定义终端图传链路数据****************************/
/* ID: 0x0310  Byte: 300    机器人→自定义终端 */
typedef struct
{
	uint8_t data[300];
} robot_custom_data_2_t;

/* ID: 0x0311  Byte: 60     自定义终端→机器人 */
typedef struct
{
	uint8_t data[60];
} robot_custom_data_t;

/****************************键鼠图传链路数据****************************/
typedef struct // 0x304图传链路键盘鼠标
{
	int16_t mouse_x;
	int16_t mouse_y;
	int16_t mouse_z;
	uint8_t left_button_down : 2;
	uint8_t right_button_down : 2;
	uint8_t mid_button_down : 2;
	uint8_t reserved : 2;

	uint16_t w : 1;     // 0
	uint16_t s : 1;     // 1
	uint16_t d : 1;     // 2
	uint16_t a : 1;     // 3
	uint16_t shift : 1; // 4
	uint16_t ctrl : 1;  // 5
	uint16_t q : 1;     // 6
	uint16_t e : 1;     // 7
	uint16_t r : 1;     // 8
	uint16_t f : 1;     // 9
	uint16_t g : 1;     // 10
	uint16_t z : 1;     // 11
	uint16_t x : 1;     // 12
	uint16_t c : 1;     // 13
	uint16_t v : 1;     // 14
	uint16_t b : 1;     // 15

	uint16_t CRC_Check; // 保留字节
} key_mouse_t;

typedef struct
{
	uint16_t key1 : 1;
	uint16_t key2 : 1;
	uint16_t key3 : 1;
	uint16_t key4 : 1;
	uint16_t key5 : 1;
	uint16_t key6 : 1;
	uint16_t key7 : 1;
	uint16_t key8 : 1;
	uint16_t key9 : 1;
	uint16_t key10 : 1;
	uint16_t key11 : 1;
	uint16_t reserved : 5;
} KeyPadData_t;

#pragma pack()

#endif
