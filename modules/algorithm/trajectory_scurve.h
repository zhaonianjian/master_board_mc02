#ifndef TRAJECTORY_SCURVE_H
#define TRAJECTORY_SCURVE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif


/* ============================================================
 * 7-Segment Jerk-Limited S-Curve Trajectory
 *
 * Segment:
 *
 *       1      2      3      4      5      6      7
 *
 * jerk: +J     0     -J      0     -J      0     +J
 *
 * accel:
 *        /-----\            /-----\
 *       /       \          /       \
 * ------         ------------         ------
 *
 * velocity:
 *        /-------------\
 *       /               \
 * -----/                 \-----
 *
 * 适用于：
 * 1. 单关节点到点运动
 * 2. 起点速度 = 0
 * 3. 起点加速度 = 0
 * 4. 终点速度 = 0
 * 5. 终点加速度 = 0
 *
 * 后续可以在此基础上扩展真正的在线 OTG。
 * ============================================================ */


/* -------------------- 状态 -------------------- */

typedef enum
{
    SCURVE_IDLE = 0,
    SCURVE_RUNNING,
    SCURVE_FINISHED
} SCurveState;


/* -------------------- 轨迹结构体 -------------------- */

typedef struct
{
    /* 当前状态 */
    float q;
    float qd;
    float qdd;

    /* 起点 */
    float q_start;

    /* 目标 */
    float target;

    /* 运动方向 */
    float direction;

    /* 限制 */
    float vmax;
    float amax;
    float jmax;

    /* 实际轨迹参数 */
    float Tj;
    float Ta;
    float Tv;

    /* 峰值 */
    float v_peak;
    float a_peak;

    /* 总时间 */
    float duration;

    /* 当前时间 */
    float time;

    /* 时间缩放系数 k, 用于多轴同步, 见 SCurveSyncGroup()
     *
     * 求值时按 q(t) = q_原(t/k) 计算, 也就是把整段轨迹等比放慢。
     * 几何路径不变, 而 qd/qdd/jerk 分别变成 1/k、1/k^2、1/k^3,
     * 全都变小, 所以放慢后不可能突破 vmax/amax/jmax。
     *
     * 单轴用时恒为 1.0f。必须 >= 1.0f: 小于 1 是加速, 会超限。
     * ! 结构体若是 static / memset 得到全 0, 这里是 0, 求值时会除零。
     *   calculate_state() 内部按 (time_scale > 0 ? time_scale : 1.0f) 取值。
     */
    float time_scale;

    /* 状态 */
    SCurveState state;

} SCurveTrajectory;


/* ============================================================
 * 初始化
 * ============================================================ */

void SCurveInit(
    SCurveTrajectory *traj,
    float q_init,
    float vmax,
    float amax,
    float jmax);


/* ============================================================
 * 设置目标位置
 *
 * 注意：
 * 这一版严格7段S曲线以“当前速度/加速度为0”为
 * 点到点轨迹起点。
 *
 * 如果当前正在运动：
 * 建议先让当前轨迹结束，再设置新的目标。
 * ============================================================ */

void SCurveSetTarget(
    SCurveTrajectory *traj,
    float target);


/* ============================================================
 * 多轴同步
 *
 * 把 n 个单轴 S 曲线拉到同一个到达时刻。
 *
 * 用法（顺序不能反）：
 *
 *   for (i = 0; i < n; i++)
 *   {
 *       SCurveInit(&traj[i], q[i], vmax, amax, jmax);
 *       SCurveSetTarget(&traj[i], target[i]);
 *   }
 *   SCurveSyncGroup(traj, n);   // 必须在 SetTarget 之后
 *
 * 原理：
 * SCurveSetTarget() 已经算好每轴自己的 duration。本函数取其中最大值
 * 作为共同到达时刻，给每轴设 time_scale = duration_max / duration，
 * 于是求值按 q(t) = q_原(t/k) 进行。
 *
 * 只放慢不加速（k >= 1），所以：
 *   1. 各轴几何路径不变, 只是最慢的那轴原样、其余等比放慢;
 *   2. qd/qdd/jerk 变为 1/k、1/k^2、1/k^3, 全部变小,
 *      不会突破调用方设定的 vmax/amax/jmax;
 *   3. 与五次曲线"所有关节共用一个 T"的行为一致。
 *
 * 只处理处于 SCURVE_RUNNING 的轴，IDLE/FINISHED 的跳过。
 * ============================================================ */

void SCurveSyncGroup(
    SCurveTrajectory *traj,
    uint8_t n);


/* ============================================================
 * 更新轨迹
 *
 * dt:
 * 控制周期，例如：
 *
 * 3 ms  -> 0.003f
 * 1 ms  -> 0.001f
 * ============================================================ */

void SCurveUpdate(
    SCurveTrajectory *traj,
    float dt);


/* ============================================================
 * 判断是否完成
 *
 * 只有 SCURVE_FINISHED 才返回 1。
 * ! SCurveStop() 之后状态是 SCURVE_IDLE，这里返回 0。
 *   想判断"还有没有运动"，用 SCurveIsActive()。
 * ============================================================ */

uint8_t SCurveIsFinished(
    const SCurveTrajectory *traj);


/* ============================================================
 * 判断是否正在产生运动
 *
 * 只有 SCURVE_RUNNING 返回 1。
 * 停止、完成、未启动都返回 0。
 * ============================================================ */

uint8_t SCurveIsActive(
    const SCurveTrajectory *traj);


/* ============================================================
 * 强制停止
 *
 * 就地停下：qd/qdd 清零，并把 target 改写成当前位置，
 * 使结构体保持自洽（target == q）。
 *
 * 注意：
 * 1. 这是参考值阶跃归零，不是"S曲线减速停止"。调用时机械臂
 *    若正在运动，下游 SMC 的 edot 会有一个 -v_peak 的阶跃。
 *    要平顺停车，应让轨迹自己走到 target，或交给 SMC 去刹。
 * 2. 状态置为 SCURVE_IDLE，SCurveIsFinished() 会返回 0。
 * ============================================================ */

void SCurveStop(
    SCurveTrajectory *traj);


/* ============================================================
 * 获取当前位置
 * ============================================================ */

static inline float SCurveGetPosition(
    const SCurveTrajectory *traj)
{
    return traj->q;
}


/* ============================================================
 * 获取速度
 * ============================================================ */

static inline float SCurveGetVelocity(
    const SCurveTrajectory *traj)
{
    return traj->qd;
}


/* ============================================================
 * 获取加速度
 * ============================================================ */

static inline float SCurveGetAcceleration(
    const SCurveTrajectory *traj)
{
    return traj->qdd;
}


/* ============================================================
 * 获取总时间
 * ============================================================ */

static inline float SCurveGetDuration(
    const SCurveTrajectory *traj)
{
    return traj->duration;
}


#ifdef __cplusplus
}
#endif

#endif