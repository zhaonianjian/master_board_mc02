/**
 * @file rm_referee.C
 * @author kidneygood (you@domain.com)
 * @brief
 * @version 0.1
 * @date 2022-11-18
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "rm_referee.h"
#include "string.h"
#include "crc_ref.h"
#include "bsp_usart.h"
#include "task.h"
#include "daemon.h"
#include "bsp_log.h"
#include "cmsis_os.h"

#define RE_RX_BUFFER_SIZE 255u // 裁判系统接收缓冲区大小

static USARTInstance *referee_usart_instance; // 裁判系统串口实例
static DaemonInstance *referee_daemon;		  // 裁判系统守护进程
static referee_info_t referee_info;			  // 裁判系统数据

static USARTInstance *ImgTrans_usart_instance; // 图传链路串口实例
static DaemonInstance *ImgTrans_daemon;		  // 图传链路守护进程
static ImgTrans_info_t ImgTrans_info;		  // 图传链路控制数据

/**
 * @brief 处理图传链路选手端键鼠数据,根据ctrl和shift键的状态将键鼠数据分类存储到不同的变量中,并统计按键按下次数
 */
static void HandleKeyMouseData()
{
	if (ImgTrans_info.KeyMouseRaw.ctrl && !ImgTrans_info.KeyMouseRaw.shift) // 仅ctrl键按下
		ImgTrans_info.KeyMouseData[TEMP][CTRL] = ImgTrans_info.KeyMouseRaw;
	else
		memset(&ImgTrans_info.KeyMouseData[TEMP][CTRL], 0, sizeof(key_mouse_t));

	if (ImgTrans_info.KeyMouseRaw.shift && !ImgTrans_info.KeyMouseRaw.ctrl) // 仅shift键按下
		ImgTrans_info.KeyMouseData[TEMP][SHIFT] = ImgTrans_info.KeyMouseRaw;
	else
		memset(&ImgTrans_info.KeyMouseData[TEMP][SHIFT], 0, sizeof(key_mouse_t));

	if (!ImgTrans_info.KeyMouseRaw.shift && !ImgTrans_info.KeyMouseRaw.ctrl) // ctrl和shift键都不按下
		ImgTrans_info.KeyMouseData[TEMP][SINGLE] = ImgTrans_info.KeyMouseRaw;
	else
		memset(&ImgTrans_info.KeyMouseData[TEMP][SINGLE], 0, sizeof(key_mouse_t));

	uint64_t keys_temp, keys_last;

	for (uint8_t i = 0; i < 3; i++)
	{
		// 不能直接访问位域地址，因此访问前3字节地址，后面的变量使用都偏移3个字节
		memcpy(&keys_temp, &ImgTrans_info.KeyMouseData[TEMP][i].mouse_z, 5);
		memcpy(&keys_last, &ImgTrans_info.KeyMouseData[LAST][i].mouse_z, 5);

		for (uint64_t j = 0, k = 0x1000000; j < 16; k <<= 1, j++)
		{
			// 如果当前按键按下且上次未按下，则计数加1
			// 若按键一直按下，则不增加计数，这样可以避免按键长按时计数多次的问题
			if ((keys_temp & k) && !(keys_last & k))
				ImgTrans_info.key_count[i][j]++;
		}
	}

	memcpy(&ImgTrans_info.KeyMouseData[LAST], &ImgTrans_info.KeyMouseData[TEMP], 3 * sizeof(key_mouse_t));
}

/* 协议字段长度与实收长度取较小值, 防止结构体小于协议长度时越界 */
#define REFEREE_COPY(dst, len)                                                          \
	do                                                                                  \
	{                                                                                   \
		uint16_t _copy_len = (data_len) < (uint16_t)(len) ? (data_len) : (uint16_t)(len); \
		memcpy(&(dst), buff + DATA_Offset, _copy_len);                                  \
	} while (0)

/**
 * @brief  读取裁判数据,中断中读取保证速度
 * @param  buff: 读取到的裁判系统原始数据
 * @retval 是否对正误判断做处理
 * @attention  在此判断帧头和CRC校验,无误再写入数据，不重复判断帧头
 */
static void JudgeReadData(uint8_t *buff)
{
	uint16_t judge_length; // 统计一帧数据长度
	uint16_t data_len;	   // data 段长度
	if (buff == NULL)	   // 空数据包，则不作任何处理
		return;

	// 写入帧头数据(5-byte),用于判断是否开始存储裁判数据
	memcpy(&referee_info.FrameHeader, buff, LEN_HEADER);
	// 2027: data_length 为 2 字节小端
	data_len = (uint16_t)(buff[DATA_LENGTH] | (buff[DATA_LENGTH + 1] << 8));

	// 判断帧头数据(0)是否为0xA5
	if (buff[SOF] == REFEREE_SOF)
	{
		// 帧头CRC8校验
		if (Verify_CRC8_Check_Sum(buff, LEN_HEADER) == TRUE)
		{
			// 统计一帧数据长度(byte),用于CRC16校验
			judge_length = data_len + LEN_HEADER + LEN_CMDID + LEN_TAIL;
			// 帧尾CRC16校验
			if (Verify_CRC16_Check_Sum(buff, judge_length) == TRUE)
			{
				// 2个8位拼成16位int
				referee_info.CmdID = (buff[6] << 8 | buff[5]);
				// 解析数据命令码,将数据拷贝到相应结构体中(注意拷贝数据的长度)
				// 第8个字节开始才是数据 data=7
				switch (referee_info.CmdID)
				{
				case ID_game_state: // 0x0001
					REFEREE_COPY(referee_info.GameState, LEN_game_state);
					break;
				case ID_game_result: // 0x0002
					REFEREE_COPY(referee_info.GameResult, LEN_game_result);
					break;
				case ID_game_robot_HP: // 0x0003
					REFEREE_COPY(referee_info.GameRobotHP, LEN_game_robot_HP);
					break;
				case ID_event_data: // 0x0101
					REFEREE_COPY(referee_info.EventData, LEN_event_data);
					break;
				case ID_referee_warning: // 0x0104
					REFEREE_COPY(referee_info.RefereeWarning, LEN_referee_warning);
					break;
				case ID_dart_info: // 0x0105
					REFEREE_COPY(referee_info.DartInfo, LEN_dart_info);
					break;
				case ID_game_robot_state: // 0x0201
					REFEREE_COPY(referee_info.GameRobotState, LEN_game_robot_state);
					break;
				case ID_power_heat_data: // 0x0202
					REFEREE_COPY(referee_info.PowerHeatData, LEN_power_heat_data);
					break;
				case ID_game_robot_pos: // 0x0203
					REFEREE_COPY(referee_info.GameRobotPos, LEN_game_robot_pos);
					break;
				case ID_buff_musk: // 0x0204
					REFEREE_COPY(referee_info.BuffMusk, LEN_buff_musk);
					break;
				case ID_robot_hurt: // 0x0206
					REFEREE_COPY(referee_info.RobotHurt, LEN_robot_hurt);
					break;
				case ID_shoot_data: // 0x0207
					REFEREE_COPY(referee_info.ShootData, LEN_shoot_data);
					break;
				case ID_projectile_allowance: // 0x0208
					REFEREE_COPY(referee_info.ProjectileAllowance, LEN_projectile_allowance);
					break;
				case ID_rfid_status: // 0x0209
					REFEREE_COPY(referee_info.RFIDStatus, LEN_rfid_status);
					break;
				case ID_dart_client_cmd: // 0x020A
					REFEREE_COPY(referee_info.DartClientCmd, LEN_dart_client_cmd);
					break;
				case ID_ground_robot_position: // 0x020B
					REFEREE_COPY(referee_info.GroundRobotPosition, LEN_ground_robot_position);
					break;
				case ID_radar_mark_data: // 0x020C
					REFEREE_COPY(referee_info.RadarMarkData, LEN_radar_mark_data);
					break;
				case ID_sentry_info: // 0x020D
					REFEREE_COPY(referee_info.SentryInfo, LEN_sentry_info);
					break;
				case ID_radar_info: // 0x020E
					REFEREE_COPY(referee_info.RadarInfo, LEN_radar_info);
					break;
				case ID_student_interactive: // 0x0301
					REFEREE_COPY(referee_info.ReceiveData, sizeof(Communicate_ReceiveData_t));
					break;
				case ID_map_command: // 0x0303
					REFEREE_COPY(referee_info.MapCommand, LEN_map_command);
					break;
				case ID_map_robot_data: // 0x0305
					REFEREE_COPY(referee_info.MapRobotData, LEN_map_robot_data);
					break;
				case ID_map_data: // 0x0307
					REFEREE_COPY(referee_info.MapData, LEN_map_data);
					break;
				case ID_custom_info: // 0x0308
					REFEREE_COPY(referee_info.CustomInfo, LEN_custom_info);
					break;
				case ID_robot_custom_data: // 0x0311 图传链路: 自定义终端→机器人
					{
						uint16_t n = data_len < (uint16_t)sizeof(ImgTrans_info.CustomTerminalData)
										 ? data_len
										 : (uint16_t)sizeof(ImgTrans_info.CustomTerminalData);
						memcpy(ImgTrans_info.CustomTerminalData, buff + DATA_Offset, n);
						ImgTrans_info.CustomTerminalDataLen = n;
					}
					break;
				}
			}
		}
		// 首地址加帧长度,指向CRC16下一字节,用来判断是否为0xA5,从而判断一个数据包是否有多帧数据
		if (*(buff + LEN_HEADER + LEN_CMDID + data_len + LEN_TAIL) == REFEREE_SOF)
		{ // 如果一个数据包出现了多帧数据,则再次调用解析函数,直到所有数据包解析完毕
			JudgeReadData(buff + LEN_HEADER + LEN_CMDID + data_len + LEN_TAIL);
		}
	}
	else if ((buff[0] == KeyMouse_SOF) && (buff[1] == 0x53))
	{ // 图传链路键鼠数据, 载荷从第 10 字节开始, 11 字节
		memcpy(&ImgTrans_info.KeyMouseRaw, (buff + 10), 11);
		HandleKeyMouseData();
	}
}

/*裁判系统串口接收回调函数,解析数据 */
static void RefereeRxCallback()
{
	DaemonReload(referee_daemon);
	JudgeReadData(referee_usart_instance->recv_buff);
}
// 裁判系统丢失回调函数,重新初始化裁判系统串口
static void RefereeLostCallback(void *arg)
{
	USARTServiceInit(referee_usart_instance);
	LOGWARNING("[rm_ref] lost referee data");
}

/* 裁判系统通信初始化 */
referee_info_t *RefereeInit(UART_HandleTypeDef *referee_usart_handle)
{
	USART_Init_Config_s conf;
	conf.module_callback = RefereeRxCallback;
	conf.usart_handle = referee_usart_handle;
	conf.recv_buff_size = RE_RX_BUFFER_SIZE; // mx 255(u8)
	referee_usart_instance = USARTRegister(&conf);

	Daemon_Init_Config_s daemon_conf = {
		.callback = RefereeLostCallback,
		.owner_id = referee_usart_instance,
		.reload_count = 30, // 0.3s没有收到数据,则认为丢失,重启串口接收
	};
	referee_daemon = DaemonRegister(&daemon_conf);

	return &referee_info;
}

/* 图传链路串口接收回调函数,解析键鼠数据 */
static void ImgTransRxCallback()
{
	DaemonReload(ImgTrans_daemon);
	JudgeReadData(ImgTrans_usart_instance->recv_buff);
}

/* 图传链路丢失回调函数,重新初始化图传链路串口 */
static void ImgTransLostCallback(void *arg)
{
	USARTServiceInit(ImgTrans_usart_instance);
	LOGWARNING("[img_trans] lost img trans data");
}

/* 图传链路裁判系统通信初始化 */
ImgTrans_info_t *ImgTransInit(UART_HandleTypeDef *ImgTrans_usart_handle)
{
	USART_Init_Config_s conf;
	conf.module_callback = ImgTransRxCallback;
	conf.usart_handle = ImgTrans_usart_handle;
	conf.recv_buff_size = RE_RX_BUFFER_SIZE; // max 255(u8)
	ImgTrans_usart_instance = USARTRegister(&conf);

	Daemon_Init_Config_s daemon_conf = {
		.callback = ImgTransLostCallback,
		.owner_id = ImgTrans_usart_instance,
		.reload_count = 30, // 0.3s没有收到数据,则认为丢失,重启串口接收
	};
	ImgTrans_daemon = DaemonRegister(&daemon_conf);

	return &ImgTrans_info;
}

/**
 * @brief 裁判系统数据发送函数
 * @param
 */
void RefereeSend(uint8_t *send, uint16_t tx_len)
{
	USARTSend(referee_usart_instance, send, tx_len, USART_TRANSFER_DMA);
	osDelay(115);
}
