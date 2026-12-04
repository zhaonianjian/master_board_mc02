#ifndef TRAJECTORY_ONLINE_H
#define TRAJECTORY_ONLINE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file   trajectory_online.h
 * @brief  单轴在线平滑参考生成器 (限速 / 限加速度, 带 jerk 感知的制动包络)
 *
 * 和 trajectory_scurve.c 的 SCurveTrajectory 是两套东西:
 *
 *   SCurveTrajectory —— 点到点预规划。SCurveSetTarget() 把起点速度/加速度
 *                       强制写成 0, 一段跑完才允许换目标。适合离散位姿序列
 *                       (自动动作 / 路径点)。
 *
 *   OnlineTraj       —— 逐周期递推的在线滤波器。目标可以每个周期都变,
 *                       换目标时位置和速度连续(q/qd 是 C0 的), 每周期
 *                       速度变化不超过 amax*dt, 不会出现参考速度阶跃。
 *                       加速度不保证连续 —— 它只是内部量, 不下发给电机。
 *                       适合从板持续跟随主板发来的目标角。
 *
 * 典型用法 (每控制周期):
 *   OnlineTrajSetTarget(&t, target);   // 每周期都调也没关系
 *   OnlineTrajUpdate(&t, dt);
 *   DMMotorSMCSetRef(motor, t.q, t.qd);
 */
typedef struct
{
    float q;   /**< 平滑后的参考位置 (rad) */
    float qd;  /**< 平滑后的参考速度 (rad/s) */
    float qdd; /**< 本周期的参考加速度 (rad/s^2), 仅供调试观察, 不下发给电机 */

    float target; /**< 最新目标位置 (rad) */

    float vmax; /**< 最大速度 (rad/s) */
    float amax; /**< 最大加速度 (rad/s^2) */
    float jmax; /**< 最大加加速度 (rad/s^3) */

    float kp; /**< 位置误差 -> 期望速度 (1/s) */
    float kv; /**< 速度误差 -> 期望加速度 (1/s) */
} OnlineTraj;

/** @brief 初始化并复位到 q0。限幅/增益填 <=0 时会被换成安全默认值。 */
void OnlineTrajInit(OnlineTraj *t, float q0,
                    float vmax, float amax, float jmax,
                    float kp, float kv);

/** @brief 就地复位到 q0: q=q0, qd=qdd=0, target=q0。进入跟随模式时调用。 */
void OnlineTrajReset(OnlineTraj *t, float q0);

/** @brief 更新目标。每周期调用; 目标是 NaN 时忽略(保持上一个目标)。 */
void OnlineTrajSetTarget(OnlineTraj *t, float target);

/** @brief 推进一个周期。dt 单位为秒, <=0 或 NaN 时不动。 */
void OnlineTrajUpdate(OnlineTraj *t, float dt);

static inline float OnlineTrajPosition(const OnlineTraj *t)
{
    return t->q;
}

static inline float OnlineTrajVelocity(const OnlineTraj *t)
{
    return t->qd;
}

#ifdef __cplusplus
}
#endif

#endif /* TRAJECTORY_ONLINE_H */
