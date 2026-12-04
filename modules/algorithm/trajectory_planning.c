/**
 ******************************************************************************
 * @file	 trajectory_planning.c
 * @author  li hao
 * @version V1.0
 * @date    2026/4/10
 * @brief
 */
#include "trajectory_planning.h"
#include <arm_math.h>
#include "bsp_dwt.h"

/*
 * 反推一段轨迹的运动时间 T.
 *
 * ! 下面两个常数是"平均速度",不是"峰值速度",名字里的 max 是历史遗留.
 *   五次多项式 rest-to-rest 的峰值速度是平均速度的 1.875 倍(三次曲线是 1.5 倍),
 *   所以实际峰值 ≈ 1.875 * max_diff / T. 以 max_diff = 2.0rad 为例:
 *   T = 2.0/1.8 + 0.1 = 1.21s,峰值约 3.10 rad/s —— 是名义值 1.8 的 1.72 倍.
 *   +0.1 的缓冲对大位移还能摊薄一点,位移越小超出越多.
 *
 *   要真正把峰值限到某个值 v_peak,得用 T = 1.875 * max_diff / v_peak,
 *   但那会让每段动作时长增加约 70%(1.21s -> 2.08s),是能直接感觉到的变化.
 *   改之前先用示波器看几段动作的 measure.speed 峰值,确认现在实际跑到多少再说.
 */
float compute_segment_time(float *q1, float *q2)
{
    float max_diff = 0.0f;

    for (int i = 0; i < DOF; i++)
    {
        float diff = fabs(q2[i] - q1[i]);
        if (diff > max_diff)
            max_diff = diff;
    }

    float v_avg = 0;
    if (max_diff < 0.8f) // 如果关节移动较小，降低速度以提高控制精度
    {
        v_avg = 0.5f;
    }
    else
    {
        v_avg = 1.8f; // 平均关节速度(rad/s),峰值是它的 1.875 倍
    }

    return max_diff / v_avg + 0.1f;  // 留一点缓冲
}

/**
 * @brief  初始化五次多项式轨迹规划
 *
 * @param traj: 轨迹规划参数结构体
 * @param p0: 初始位置
 * @param pf: 末端位置
 * @param T: 运动总时间
 * @note  初始速度取自结构体里上一次分段结束时的速度(首段为 0),末端速度固定为 0,
 *        两端加速度固定为 0
 */
void QuinticTrajectory_Init(QuinticTrajectory *traj,
                          float* p0, float* pf,
                          float T)
{
    if (T <= 0)
        return;

    traj->T  = T;
    traj->t  = 0.0f;

    for (uint8_t i = 0; i < DOF; i++)
    {
        float h = pf[i] - p0[i]; // 本段位移
        float T2 = T*T;
        float T3 = T2*T;

        // 中心差分计算末端速度，保证连续性
        traj->p_prev[i] = traj->p_curr[i];
        traj->p_curr[i] = p0[i];   // traj->p_next[i];
        traj->p_next[i] = pf[i];
        traj->v0[i] = traj->vel[i];//(traj->p_next - traj->p_prev) / (2.0f * T);
        traj->vf[i] = 0.0f;// 末段速度固定为 0,所以每段都是"静止->静止". 想让途经点不停止,
                           // 就把这里改成 ((traj->p_next[i] - traj->p_curr[i]) / T)

        /* 五次多项式系数. 由 Craig 的通式代入 acc0 = accf = 0 化简得到:
         *   a_3 = ( 20h - (8vf+12v0)T - (3acc0-accf)T^2) / (2T^3)  ->  ( 10h - 6v0*T) / T^3
         *   a_4 = (-30h + (14vf+16v0)T + (3acc0-2accf)T^2) / (2T^4) ->  (-15h + 8v0*T) / T^4
         *   a_5 = ( 12h -  6(vf+ v0)T - (  acc0-accf)T^2) / (2T^5)  ->  (  6h - 3v0*T) / T^5
         * 通式里的 v0 项保留: 当前每段都是静止->静止所以 v0 恒为 0, 但 Init 的语义是
         * 从任意初速出发, 砍掉就不是通式了 */
        traj->a_0[i] = p0[i];
        traj->a_1[i] = traj->v0[i];
        traj->a_2[i] = 0.0f; // = acc0/2, 加速度边界固定为 0
        traj->a_3[i] = ( 10.0f*h - 6.0f*traj->v0[i]*T) / T3;
        traj->a_4[i] = (-15.0f*h + 8.0f*traj->v0[i]*T) / (T3*T);
        traj->a_5[i] = (  6.0f*h - 3.0f*traj->v0[i]*T) / (T3*T2);

        // 初始化当前输出位置和速度
        traj->pos[i] = p0[i];
        traj->acc[i] = 0.0f; // a(0) = 2*a_2 = 0
    }

    traj->is_active = 1; // 轨迹有效
}

void QuinticTrajectory_Update(QuinticTrajectory *traj)
{
    traj->dt = DWT_GetDeltaT(&traj->DWT_CNT);

    if (!traj->is_active)
        return;

    traj->t += traj->dt;//dt;

    if (traj->t > traj->T)
    {
        traj->t = traj->T;
        traj->is_active = 0; // 轨迹完成，设置为无效
    }

    float t = traj->t;
    float t2 = t*t;
    float t3 = t2*t;
    float t4 = t3*t;
    float t5 = t4*t;

    for (uint8_t i = 0; i < DOF; i++)
    {
        traj->pos[i] = traj->a_0[i]
                + traj->a_1[i]*t
                + traj->a_2[i]*t2
                + traj->a_3[i]*t3
                + traj->a_4[i]*t4
                + traj->a_5[i]*t5;

        traj->vel[i] = traj->a_1[i]
                + 2.0f*traj->a_2[i]*t
                + 3.0f*traj->a_3[i]*t2
                + 4.0f*traj->a_4[i]*t3
                + 5.0f*traj->a_5[i]*t4;

        traj->acc[i] = 2.0f*traj->a_2[i]
                + 6.0f*traj->a_3[i]*t
                + 12.0f*traj->a_4[i]*t2
                + 20.0f*traj->a_5[i]*t3;
    }
}
