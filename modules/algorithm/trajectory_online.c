/**
 * @file   trajectory_online.c
 * @brief  单轴在线平滑参考生成器 — 实现
 *
 * 每个周期做四件事:
 *   1) 由位置误差生成期望速度, 同时受 vmax 和"刹得住"两个约束;
 *   2) 速度误差 -> 期望加速度 (一阶跟随, kv = 1/tau), 限 amax;
 *   3) 梯形积分出新的 q/qd;
 *   4) 越界保护: 本周期若会冲过目标, 直接停在目标上。
 */
#include "trajectory_online.h"
#include <math.h>

/* 到位判定: 小于这些值就直接贴到目标, 免得在 1e-5 量级上无限爬行 */
#define ONLINE_EPS_POS 1.0e-4f
#define ONLINE_EPS_VEL 1.0e-3f

/* 速度环是显式欧拉: qd_new = qd + kv*(v_ref-qd)*dt。
 * 稳定条件 0 < kv*dt < 2, 临界阻尼附近建议 <=1。
 * 正常运行时 kv*dt 远小于 1(本工程 kv=40~100, dt≈7ms -> 0.28~0.7);
 * 但任务被阻塞/打断点时 dt 可能到几十 ms, kv=100 时 kv*dt 会超过 2,
 * 参考速度会发散或来回抖。超过这个门限时本拍改用等效 dt = 1/kv 积分,
 * 等价于只在这一拍把 kv 降下来, 不改配置、不影响正常周期。 */
#define ONLINE_KV_DT_MAX 1.0f

static float online_clampf(float v, float lo, float hi)
{
    if (v < lo)
        return lo;
    if (v > hi)
        return hi;
    return v;
}

/**
 * @brief 给定剩余距离 d, 返回"从现在开始减速, 恰好停在目标"的最大速度。
 *
 * 只限加速度时是 sqrt(2*a*d); 但这里还限加加速度 —— 加速度本身要从 0
 * 爬到 amax, 爬升这段时间也在走距离。带 jerk 的制动距离:
 *
 *     d_stop(v) ≈ v^2/(2a) + v*a/(2j)
 *
 * 令 d_stop(v)=d 反解:
 *
 *     v = a * ( sqrt( b^2 + 2d/a ) - b ),   b = a/(2j)
 *
 */
static float online_braking_speed(float d, float amax, float jmax)
{
    float b;

    if (d <= 0.0f)
        return 0.0f;

    b = amax / (2.0f * jmax);
    return amax * (sqrtf(b * b + 2.0f * d / amax) - b);
}

void OnlineTrajInit(OnlineTraj *t, float q0,
                    float vmax, float amax, float jmax,
                    float kp, float kv)
{
    if (t == NULL)
        return;

    /* 参数兜底: 0 或负数会让下面的除法和限幅失效 */
    if (!(vmax > 0.0f))
        vmax = 0.1f;
    if (!(amax > 0.0f))
        amax = 0.1f;
    if (!(jmax > 0.0f))
        jmax = 0.1f;
    if (!(kp > 0.0f))
        kp = 1.0f;
    if (!(kv > 0.0f))
        kv = 1.0f;

    t->vmax = vmax;
    t->amax = amax;
    t->jmax = jmax;
    t->kp = kp;
    t->kv = kv;

    OnlineTrajReset(t, q0);
}

void OnlineTrajReset(OnlineTraj *t, float q0)
{
    if (t == NULL)
        return;

    t->q = q0;
    t->qd = 0.0f;
    t->qdd = 0.0f;
    t->target = q0;
}

void OnlineTrajSetTarget(OnlineTraj *t, float target)
{
    if (t == NULL)
        return;

    /* NaN 会顺着下面所有比较传播, 把参考整个打成 NaN。忽略它, 保持上一个目标。 */
    if (target != target)
        return;

    t->target = target;
}

void OnlineTrajUpdate(OnlineTraj *t, float dt)
{
    float e;
    float d;
    float dir;
    float v_ref;
    float v_brake;
    float a_cmd;  //加速度
    float qd_new; //速度
    float q_new;  //角度
    float dt_i;

    if (t == NULL)
        return;
    if (!(dt > 0.0f))
        return;

    e = t->target - t->q;
    d = fabsf(e);

    /* 已经到位: 直接贴住, 不再产生微小速度 */
    if (d < ONLINE_EPS_POS && fabsf(t->qd) < ONLINE_EPS_VEL)
    {
        t->q = t->target;
        t->qd = 0.0f;
        t->qdd = 0.0f;
        return;
    }

    dir = (e >= 0.0f) ? 1.0f : -1.0f;

    /* 1) 期望速度 = min(比例项, vmax, 制动允许速度) */
    v_ref = t->kp * d;
    if (v_ref > t->vmax)
        v_ref = t->vmax;

    v_brake = online_braking_speed(d, t->amax, t->jmax);
    if (v_ref > v_brake)
        v_ref = v_brake;

    v_ref *= dir;

    /* 2) 速度误差 -> 加速度, 限幅。
     * kv = 1/tau 是速度跟随的时间常数: kv=100 对应 10ms. 越大越"硬".
     * 这里刻意不做 jmax 斜率限制, 原因见文件头。
     * kv 大 → τ 小 → 速度跟得紧、响应硬、容易抖。
       kv 小 → τ 大 → 速度跟得软、平滑、但有滞后 */
    a_cmd = t->kv * (v_ref - t->qd);
    a_cmd = online_clampf(a_cmd, -t->amax, t->amax);

    /* 3) 梯形积分。
     * dt 过大时按等效 dt 积分, 保证本拍 kv*dt 不超过稳定门限(见文件头宏)。 */
    dt_i = dt;
    if (t->kv * dt_i > ONLINE_KV_DT_MAX)
        dt_i = ONLINE_KV_DT_MAX / t->kv;

    qd_new = t->qd + a_cmd * dt_i;
    q_new = t->q + 0.5f * (t->qd + qd_new) * dt_i;

    /* 4) 过冲保护(最后一道保险, 正常不应触发): 直接停在目标上 */
    if ((t->target - q_new) * e < 0.0f)
    {
        q_new = t->target;
        qd_new = 0.0f;
        a_cmd = 0.0f;
    }

    t->q = q_new;
    t->qd = qd_new;
    t->qdd = a_cmd;
}
