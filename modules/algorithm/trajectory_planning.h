/**
 ******************************************************************************
 * @file	 trajectory_planning.h
 * @author  li hao
 * @version V1.0
 * @date    2026/4/10
 * @brief
 ******************************************************************************
 * @attention
 *
 ******************************************************************************
 */
#ifndef _TRAJECTORY_PLANNING_H
#define _TRAJECTORY_PLANNING_H

#include "main.h"

#define DOF 5 // 需要进行规划的自由度

/**
 * @brief  五次多项式轨迹规划结构体
 *
 * 边界条件一共 6 个: p(0)=p0, p(T)=pf, v(0)=v0, v(T)=vf, a(0)=0, a(T)=0
 * 多出来的两个加速度约束就是五次项的来源(三次曲线只有前 4 个条件)。
 *
 * 两端加速度取 0 有两个好处:
 *   1. 三次曲线的加速度在 t=0 处从 0 阶跃到 6h/T^2、在 t=T 处再阶跃回 0,
 *      对力矩控制的关节就是每个途经点一次的力矩冲击; 五次曲线两端 acc 都是 0,
 *      所以加速度在途经点处天然连续, 阶跃消失。
 *   2. 峰值加速度反而更低: 三次是 6h/T^2, 五次是 5.77h/T^2(峰值在 t=0.211T)。
 * 代价是峰值速度略高: 三次是 1.5h/T, 五次是 1.875h/T。
 *
 * 注意 a_2 恒为 0(a_2 = a(0)/2), 保留它只是为了让 a_0~a_5 与多项式的次数一一对应。
 *
 * @param  is_active: 轨迹是否有效
 * @param  T: 运动总时间，插值周期
 * @param  t: 当前插值分段的运动时间
 * @param  v0, vf: 分段两端的速度边界
 * @param  a_0 ~ a_5: 多项式系数
 * @param  pos: 当前输出位置 p_des
 * @param  vel: 当前输出速度 v_des，不输出
 * @param  acc: 当前输出加速度 a_des，不输出
 */
typedef struct {
    uint8_t is_active; // 轨迹是否有效

    float p_prev[DOF];   // 上次更新的目标位置
    float p_curr[DOF];   // 当前目标位置
    float p_next[DOF];   // 下次目标位置

    float dt;
    uint32_t DWT_CNT;

    float T;        // 运动总时间，插值周期
    float t;        // 当前插值分段的运动时间

    float v0[DOF], vf[DOF];   // 对应速度

    float a_0[DOF], a_1[DOF], a_2[DOF], a_3[DOF], a_4[DOF], a_5[DOF]; // 多项式系数

    float pos[DOF];  // 当前输出位置 p_des
    float vel[DOF];  // 当前速度 v_des，不输出
    float acc[DOF];  // 当前加速度 a_des，不输出
} QuinticTrajectory;

void QuinticTrajectory_Init(QuinticTrajectory *traj,
                            float* p0, float* pf,
                            float T);

void QuinticTrajectory_Update(QuinticTrajectory *traj);

float compute_segment_time(float *q1, float *q2);

#endif // _TRAJECTORY_PLANNING_H
