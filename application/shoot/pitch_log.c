/**
 * @file    pitch_log.c
 * @brief   Pitch 轴数据记录, 通过 USB CDC(虚拟串口)以 ASCII CSV 输出
 *
 * 用途: 重力前馈 tau_g = A*sin(theta) + B*cos(theta) + C 的系数辨识。
 * 采集方法见 tools/pitch_gravity.py。
 */
#include "pitch_log.h"

#include <stdio.h>

#include "main.h"
#include "usb_device.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"

#include "pitch_ctrl.h"

/* usb_device.c 里定义的全局句柄, 头文件没有 extern 声明 */
extern USBD_HandleTypeDef hUsbDeviceHS;

void PitchLogTask(void)
{
    static char buf[128];
    static uint8_t div;
    PitchCtrlState_s s;
    USBD_CDC_HandleTypeDef *hcdc;
    int len;

    /* 200Hz -> 100Hz。先分频再查 USB, 少做无用功 */
    if ((++div & 1u) != 0u)
        return;

    /* ! CDC_Transmit_HS 内部会直接解引用 pClassData, USB 未枚举时调用会 HardFault。
     *   所以先判 dev_state 和 pClassData, 再判上一帧是否已经发完(TxState)。
     *   buf 是 static 的: CDC 把它的地址交给 USB 栈, 发送完成前不能改写,
     *   TxState != 0 时直接丢帧即可。 */
    if (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED)
        return;

    hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceHS.pClassData;
    if (hcdc == NULL || hcdc->TxState != 0u)
        return;

    PitchCtrlGetState(&s);

    /* 浮点一律乘 1000 当整数打, 避免依赖 printf 的浮点支持 */
    len = snprintf(buf, sizeof(buf), "%lu,%d,%d,%d,%d,%d,%d,%d\r\n",
                   (unsigned long)HAL_GetTick(),
                   (int)(s.angle * 1000.0f),
                   (int)(s.speed * 1000.0f),
                   (int)(s.torque_fb * 1000.0f),
                   (int)(s.torque_cmd * 1000.0f),
                   (int)s.temp_mos,
                   (int)s.temp_rotor,
                   (int)s.enabled);

    if (len > 0 && len < (int)sizeof(buf))
        (void)CDC_Transmit_HS((uint8_t *)buf, (uint16_t)len);
}
