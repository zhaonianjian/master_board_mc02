/**
 * @file remote_control.h
 * @author DJI 2016
 * @author modified by neozng
 * @brief  遥控器模块定义头文件
 * @version beta
 * @date 2022-11-01
 *
 * @note 当前实现只支持天地飞 ET08A 发射机 + RF206S 接收机(W.BUS 协议),
 *       原 DJI DR16(DBUS,18字节)解析已移除。
 *
 * @copyright Copyright (c) 2016 DJI corp
 * @copyright Copyright (c) 2022 HNU YueLu EC all rights reserved
 *
 */
#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H

#include <stdint.h>
#include "main.h"
#include "usart.h"

// 用于遥控器数据读取,遥控器数据是一个大小为2的数组
#define LAST 1
#define TEMP 0

// 获取按键操作
#define KEY_PRESS 0
#define KEY_STATE 1
#define KEY_PRESS_WITH_CTRL 1
#define KEY_PRESS_WITH_SHIFT 2

// 检查接收值是否出错
#define RC_CH_VALUE_MIN ((uint16_t)364)
#define RC_CH_VALUE_OFFSET ((uint16_t)1024)
#define RC_CH_VALUE_MAX ((uint16_t)1684)

/* ----------------------- RC Switch Definition----------------------------- */
#define RC_SW_UP ((uint16_t)1)   // 开关向上时的值
#define RC_SW_MID ((uint16_t)3)  // 开关中间时的值
#define RC_SW_DOWN ((uint16_t)2) // 开关向下时的值
// 三个判断开关状态的宏,下面这套只对 DJI DR16 成立(开关在报文里就是 1/2/3 的档位码)
// #define switch_is_down(s) (s == RC_SW_DOWN)
// #define switch_is_mid(s) (s == RC_SW_MID)
// #define switch_is_up(s) (s == RC_SW_UP)

// 天地飞 ET08A 的 SA~SD 是 11 位模拟量(解析时已减掉 RC_CH_VALUE_OFFSET,
// 即拨到两端约为 ±660、居中约为 0),没有固定档位码,改用阈值判断。
// 沿用参考工程 Engineer_arm 的定义:正值(>10)= 向下,负值(<-10)= 向上。
#define switch_is_down(s) (s > 10)
#define switch_is_mid(s) ((s >= -10) && (s <= 10))
#define switch_is_up(s) (s < -10)

/* ----------------------- W.BUS Frame Definition -------------------------- */
// 天地飞 ET08A 走 W.BUS(即 Futaba SBUS),一帧固定 25 字节
#define RC_FRAME_SIZE 25u
#define RC_FRAME_START 0x0F // 帧首字节
#define RC_FRAME_END 0x00   // 帧尾字节

/* ----------------------- PC Key Definition-------------------------------- */
// 对应key[x][0~16],获取对应的键;例如通过key[KEY_PRESS][Key_W]获取W键是否按下,后续改为位域后删除
#define Key_W 0
#define Key_S 1
#define Key_D 2
#define Key_A 3
#define Key_Shift 4
#define Key_Ctrl 5
#define Key_Q 6
#define Key_E 7
#define Key_R 8
#define Key_F 9
#define Key_G 10
#define Key_Z 11
#define Key_X 12
#define Key_C 13
#define Key_V 14
#define Key_B 15

/* ----------------------- Data Struct ------------------------------------- */
// 待测试的位域结构体,可以极大提升解析速度
typedef union
{
    struct // 用于访问键盘状态
    {
        uint16_t w : 1;
        uint16_t s : 1;
        uint16_t d : 1;
        uint16_t a : 1;
        uint16_t shift : 1;
        uint16_t ctrl : 1;
        uint16_t q : 1;
        uint16_t e : 1;
        uint16_t r : 1;
        uint16_t f : 1;
        uint16_t g : 1;
        uint16_t z : 1;
        uint16_t x : 1;
        uint16_t c : 1;
        uint16_t v : 1;
        uint16_t b : 1;
    };
    uint16_t keys; // 用于memcpy而不需要进行强制类型转换
} Key_t;

// @todo 当前结构体嵌套过深,需要进行优化
typedef struct
{
    struct
    {
        // 前 5 个字段必须连续:RectifyRCjoystick() 用 &rocker_l_ + i 遍历它们取值
        int16_t rocker_l_; // 左水平
        int16_t rocker_l1; // 左竖直
        int16_t rocker_r_; // 右水平
        int16_t rocker_r1; // 右竖直
        int16_t dial;      // 侧边拨轮

        // ! 天地飞 ET08A 的 SA~SD 是 11 位模拟量(已减 RC_CH_VALUE_OFFSET),
        //   拨到两端约 ±660、居中约 0,判断档位要自己取阈值。
        int16_t switch_SA; // SA开关
        int16_t switch_SB; // SB开关
        int16_t switch_SC; // SC开关
        int16_t switch_SD; // SD开关

        // ET08A 全部 16 个通道的原始值(已减偏置,**未经整流**)。
        // ET08A 是 8 通道发射机,只用到通道 0~7,即 ch[0~3]=J1~J4、ch[4~7]=SA~SD,
        // 与上面那些命名字段是同一份数据(命名的那份更"干净",滤过超范围的抖动)。
        // 通道 8~15 是留给你确认拨轮之类附加控件挂在哪个通道上的:拨动它,看 ch[8]~ch[15] 哪个在变。
        int16_t ch[16];

        // ! 下面两个只有 DJI DR16 会填。ET08A 解析不写它们,恒为 0,
        //   switch_is_up/mid/down(switch_left/right) 这套判断在 ET08A 下永远不成立。
        uint8_t switch_left;  // 左侧开关
        uint8_t switch_right; // 右侧开关
    } rc;
    struct
    {
        int16_t x;
        int16_t y;
        uint8_t press_l;
        uint8_t press_r;
    } mouse;

    Key_t key[3]; // 改为位域后的键盘索引,空间减少8倍,速度增加16~倍

    uint8_t key_count[3][16];
} RC_ctrl_t;

/* ------------------------- Internal Data ----------------------------------- */

/**
 * @brief 初始化遥控器,该函数会将遥控器注册到串口
 *
 * @attention 注意分配正确的串口硬件,遥控器在C板上使用USART3
 *
 */
RC_ctrl_t *RemoteControlInit(UART_HandleTypeDef *rc_usart_handle);

/**
 * @brief 检查遥控器是否在线,若尚未初始化也视为离线
 *
 * @return uint8_t 1:在线 0:离线
 */
uint8_t RemoteControlIsOnline();

#endif
