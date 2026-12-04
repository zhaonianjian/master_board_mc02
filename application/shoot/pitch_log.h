#ifndef PITCH_LOG_H
#define PITCH_LOG_H

/* Pitch 轴数据记录: 通过 USB CDC 以 ASCII CSV 输出, 用于重力前馈系数辨识。
 *
 * 由 ShootTask() 以 200Hz 调用, 内部 2 分频 -> 100Hz 输出。
 * USB 未枚举或上一帧未发完时直接丢帧, 不会阻塞控制。
 *
 * 输出格式(以 \r\n 结尾, 浮点已乘 1000 转为整数):
 *   t_ms, angle_mrad, speed_mrad_s, torque_fb_mNm, torque_cmd_mNm,
 *   temp_mos, temp_rotor, enabled
 */
void PitchLogTask(void);

#endif /* PITCH_LOG_H */
