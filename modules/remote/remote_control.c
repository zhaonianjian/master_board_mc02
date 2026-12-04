/**
 * @file remote_control.c
 * @author DJI 2016
 * @author modified by neozng
 * @brief  遥控器模块,当前只支持天地飞 ET08A + RF206S 接收机(W.BUS 协议)
 * @version beta
 * @date 2022-11-01
 *
 * @copyright Copyright (c) 2016 DJI corp
 * @copyright Copyright (c) 2022 HNU YueLu EC all rights reserved
 *
 */
#include "remote_control.h"
#include "string.h"
#include "bsp_usart.h"
#include "memory.h"
#include "stdlib.h"
#include "daemon.h"
#include "bsp_log.h"

/* 是否校验帧首尾字节。
 * 移植自参考工程 Engineer_arm 的 RemoteControlRxCallback——那边用
 * (recv_buff[0]==0x0F && recv_buff[24]==0x00) 区分 DR16(18字节) 与 ET08A(25字节)。
 * 本工程只用 ET08A,这里改用作完整性校验:收到半帧或干扰字节时不喂狗,
 * 让 daemon 报"遥控器离线",而不是把垃圾数据当有效摇杆值静默使用。
 * ! 若上电后遥控器一直判离线,说明你手里这台固件的首尾字节不是 0x0F/0x00,
 *   把这里改成 0 关掉校验再试。 */
#define RC_FRAME_VALIDATE 1

// 摇杆有效范围阈值,绝对值超过它就认为收到的是无效值,置0(671 兼容 ET08A)
#define RC_JOYSTICK_LIMIT 671

// 遥控器数据
static RC_ctrl_t rc_ctrl[2];     //[0]:当前数据TEMP,[1]:上一次的数据LAST.用于按键持续按下和切换的判断
static uint8_t rc_init_flag = 0; // 遥控器初始化标志位

// 遥控器拥有的串口实例,因为遥控器是单例,所以这里只有一个,就不封装了
static USARTInstance *rc_usart_instance;
static DaemonInstance *rc_daemon_instance;

/**
 * @brief 矫正遥控器摇杆的值,绝对值超过 RC_JOYSTICK_LIMIT 的认为是无效值,置0
 *
 * @note 只作用于 rc 结构体最前面连续的 5 个字段(4个摇杆轴 + 拨轮),
 *       所以这几个字段在 RC_ctrl_t 里的顺序不能动。
 */
static void RectifyRCjoystick()
{
    for (uint8_t i = 0; i < 5; ++i)
        if (abs(*(&rc_ctrl[TEMP].rc.rocker_l_ + i)) > RC_JOYSTICK_LIMIT)
            *(&rc_ctrl[TEMP].rc.rocker_l_ + i) = 0;
}

/**
 * @brief 天地飞 ET08A 遥控器数据解析(W.BUS 协议)
 *
 * @note 移植自参考工程 Engineer_arm/modules/remote/remote_control.c 的 wbus_to_rc()。
 *       W.BUS 帧长 25 字节:byte[0]=0x0F,byte[1..22] 是 16 个 11bit 通道(低位在前),
 *       byte[23]=flags,byte[24]=0x00。
 *       ET08A 是 8 通道发射机,只用通道 0~7(ch0~3 = J1~J4,ch4~7 = SA~SD)。
 *
 * @param sbus_buf 接收buffer
 */
static void wbus_to_rc(const uint8_t *sbus_buf)
{
    // 解出全部 16 个通道,直接解算时减去偏置
    rc_ctrl[TEMP].rc.ch[0] = (((sbus_buf[1] >> 0) | (sbus_buf[2] << 8)) & 0x07ff) - RC_CH_VALUE_OFFSET;
    rc_ctrl[TEMP].rc.ch[1] = (((sbus_buf[2] >> 3) | (sbus_buf[3] << 5)) & 0x07ff) - RC_CH_VALUE_OFFSET;
    rc_ctrl[TEMP].rc.ch[2] = (((sbus_buf[3] >> 6) | (sbus_buf[4] << 2) | (sbus_buf[5] << 10)) & 0x07ff) - RC_CH_VALUE_OFFSET;
    rc_ctrl[TEMP].rc.ch[3] = (((sbus_buf[5] >> 1) | (sbus_buf[6] << 7)) & 0x07ff) - RC_CH_VALUE_OFFSET;
    rc_ctrl[TEMP].rc.ch[4] = (((sbus_buf[6] >> 4) | (sbus_buf[7] << 4)) & 0x07ff) - RC_CH_VALUE_OFFSET;
    rc_ctrl[TEMP].rc.ch[5] = (((sbus_buf[7] >> 5) | (sbus_buf[8] << 1) | (sbus_buf[9] << 9)) & 0x07ff) - RC_CH_VALUE_OFFSET;
    rc_ctrl[TEMP].rc.ch[6] = (((sbus_buf[9] >> 2) | (sbus_buf[10] << 6)) & 0x07ff) - RC_CH_VALUE_OFFSET;
    rc_ctrl[TEMP].rc.ch[7] = (((sbus_buf[10] >> 5) | (sbus_buf[11] << 7)) & 0x07ff) - RC_CH_VALUE_OFFSET;
    rc_ctrl[TEMP].rc.ch[8] = (((sbus_buf[12] >> 0) | (sbus_buf[13] << 8)) & 0x07ff) - RC_CH_VALUE_OFFSET;
    rc_ctrl[TEMP].rc.ch[9] = (((sbus_buf[13] >> 3) | (sbus_buf[14] << 5)) & 0x07ff) - RC_CH_VALUE_OFFSET;
    rc_ctrl[TEMP].rc.ch[10] = (((sbus_buf[14] >> 6) | (sbus_buf[15] << 2) | (sbus_buf[16] << 10)) & 0x07ff) - RC_CH_VALUE_OFFSET;
    rc_ctrl[TEMP].rc.ch[11] = (((sbus_buf[16] >> 1) | (sbus_buf[17] << 7)) & 0x07ff) - RC_CH_VALUE_OFFSET;
    rc_ctrl[TEMP].rc.ch[12] = (((sbus_buf[17] >> 4) | (sbus_buf[18] << 4)) & 0x07ff) - RC_CH_VALUE_OFFSET;
    rc_ctrl[TEMP].rc.ch[13] = (((sbus_buf[18] >> 7) | (sbus_buf[19] << 1) | (sbus_buf[20] << 9)) & 0x07ff) - RC_CH_VALUE_OFFSET;
    rc_ctrl[TEMP].rc.ch[14] = (((sbus_buf[20] >> 2) | (sbus_buf[21] << 6)) & 0x07ff) - RC_CH_VALUE_OFFSET;
    rc_ctrl[TEMP].rc.ch[15] = (((sbus_buf[21] >> 5) | (sbus_buf[22] << 3)) & 0x07ff) - RC_CH_VALUE_OFFSET;

    // 命名映射,ET08A 只用通道 0~7。
    // ! J3/J4 与 DBUS 的映射是反的:ch2 是左摇杆竖直、ch3 才是左摇杆水平。
    //   这是 ET08A 的通道顺序,不是笔误,沿用参考工程。
    rc_ctrl[TEMP].rc.rocker_r_ = rc_ctrl[TEMP].rc.ch[0]; // J1
    rc_ctrl[TEMP].rc.rocker_r1 = rc_ctrl[TEMP].rc.ch[1]; // J2
    rc_ctrl[TEMP].rc.rocker_l1 = rc_ctrl[TEMP].rc.ch[2]; // J3
    rc_ctrl[TEMP].rc.rocker_l_ = rc_ctrl[TEMP].rc.ch[3]; // J4
    rc_ctrl[TEMP].rc.switch_SA = rc_ctrl[TEMP].rc.ch[4]; // SA
    rc_ctrl[TEMP].rc.switch_SB = rc_ctrl[TEMP].rc.ch[5]; // SB
    rc_ctrl[TEMP].rc.switch_SC = rc_ctrl[TEMP].rc.ch[6]; // SC
    rc_ctrl[TEMP].rc.switch_SD = rc_ctrl[TEMP].rc.ch[7]; // SD

    RectifyRCjoystick();

    // ET08A 没有鼠标和键盘,key/mouse 不解析,保持 daemon 掉线时的全 0 状态。

    memcpy(&rc_ctrl[LAST], &rc_ctrl[TEMP], sizeof(RC_ctrl_t)); // 保存上一次的数据
}

/**
 * @brief 对 wbus_to_rc 的简单封装,用于注册到bsp_usart的回调函数中
 *
 */
static void RemoteControlRxCallback()
{
    const uint8_t *buf = rc_usart_instance->recv_buff;

#if RC_FRAME_VALIDATE
    // 不是完整的 W.BUS 帧就不喂狗,让 daemon 判它离线,避免用垃圾数据静默控制
    if (buf[0] != RC_FRAME_START || buf[RC_FRAME_SIZE - 1] != RC_FRAME_END)
        return;
#endif

    DaemonReload(rc_daemon_instance); // 先喂狗
    wbus_to_rc(buf);                  // 进行协议解析
}

/**
 * @brief 遥控器离线的回调函数,注册到守护进程中,串口掉线时调用
 *
 */
static void RCLostCallback(void *id)
{
    memset(rc_ctrl, 0, sizeof(rc_ctrl)); // 清空遥控器数据
    USARTServiceInit(rc_usart_instance); // 尝试重新启动接收
    LOGWARNING("[rc] remote control lost");
}

RC_ctrl_t *RemoteControlInit(UART_HandleTypeDef *rc_usart_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = RemoteControlRxCallback;
    conf.usart_handle = rc_usart_handle;
    conf.recv_buff_size = RC_FRAME_SIZE;
    rc_usart_instance = USARTRegister(&conf);

    // 进行守护进程的注册,用于定时检查遥控器是否正常工作
    Daemon_Init_Config_s daemon_conf = {
        .reload_count = 10, // 100ms未收到数据视为离线,遥控器的接收频率实际上是1000/14Hz(大约70Hz)
        .callback = RCLostCallback,
        .owner_id = NULL, // 只有1个遥控器,不需要owner_id
    };
    rc_daemon_instance = DaemonRegister(&daemon_conf);

    rc_init_flag = 1;
    return rc_ctrl;
}

uint8_t RemoteControlIsOnline()
{
    if (rc_init_flag)
        return DaemonIsOnline(rc_daemon_instance);
    return 0;
}
