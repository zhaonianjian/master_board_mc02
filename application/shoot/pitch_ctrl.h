#ifndef PITCH_CTRL_H
#define PITCH_CTRL_H

#include "robot_def.h"

/* Pitch 轴控制(移植自 master_board-Cboard 的 gimbal.c 控制链)
 *
 * 控制链: 摇杆积分 -> OnlineTraj 平滑 -> 位置 P 环 -> STA 超螺旋 -> 重力前馈 -> 力矩
 * 由 ShootTask() 以 200Hz(5ms) 调用, 与发射系统解耦。
 */

/* 注册 Pitch 电机并初始化控制器. 在 ShootInit() 里调用一次 */
void PitchCtrlInit(void);

/* 每周期控制. cmd 为 shoot_cmd 主题收到的命令, 只使用 pitch_stick / pitch_enable */
void PitchCtrlTask(const Shoot_Ctrl_Cmd_s *cmd);

/* 供数据记录用的一帧状态. 单位: rad / rad/s / N*m, 温度 ℃ */
typedef struct
{
    float angle;       /* 实际角度(编码器坐标系) */
    float speed;       /* 实际角速度 */
    float torque_fb;   /* 电机反馈力矩 */
    float torque_cmd;  /* 本拍下发的力矩(含重力前馈) */
    uint8_t temp_mos;
    uint8_t temp_rotor;
    uint8_t enabled;   /* 1 = 电机处于使能态 */
} PitchCtrlState_s;

/* 读取当前状态快照. 电机未初始化时输出全 0 */
void PitchCtrlGetState(PitchCtrlState_s *out);

#endif /* PITCH_CTRL_H */
