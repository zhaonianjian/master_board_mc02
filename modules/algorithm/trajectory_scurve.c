#include "trajectory_scurve.h"

#include <math.h>
#include <stddef.h>


/* ============================================================
 * 内部工具
 * ============================================================ */

static float scurve_abs(float x)
{
    return (x >= 0.0f) ? x : -x;
}


static float scurve_sign(float x)
{
    if (x > 0.0f)
        return 1.0f;

    if (x < 0.0f)
        return -1.0f;

    return 0.0f;
}


/* ------------------------------------------------------------
 * 限幅参数兜底
 *
 * ! 兜底值必须写回结构体, 不能只改局部变量.
 *   calculate_profile() 是把 jmax/amax/vmax 读进局部变量 J/A/V 再规划的,
 *   而 calculate_state() 求值时是直接读 traj->jmax / traj->a_peak 的.
 *   如果兜底只改了局部 J, 规划用 J=1、求值用 jmax=0, 两边 jerk 不一致:
 *   第1段 jerk 输出恒为 0(前 Tj 秒不动), 后面几段 qdd0 取的是规划算出的
 *   非零 a_peak, 而 (1/6)*(-J)*dt^3 项因 J=0 消失 —— 加速度不再斜坡变化,
 *   变成恒定 ±a_peak. 结果是轨迹形状错误、终点对不上 target.
 *
 *   实测: vmax=2, amax=6, jmax=0, 位移 0.5rad -> 求值跑到 0.625(超调 25%),
 *   随后 SCurveUpdate() 在 time>=duration 处把 q 强行置成 target,
 *   终点出现 0.125rad 的位置跳变.
 *
 *   调用方若想用别的默认值, 请在 SCurveInit 之前把
 *   vmax/amax/jmax 显式设成想要的值, 而不要传 0 表示"不限".
 * ------------------------------------------------------------ */

#define SCURVE_FALLBACK_VMAX (1.0f)
#define SCURVE_FALLBACK_AMAX (1.0f)
#define SCURVE_FALLBACK_JMAX (1.0f)


static void scurve_fix_limits(SCurveTrajectory *traj)
{
    if (traj->jmax <= 0.0f)
        traj->jmax = SCURVE_FALLBACK_JMAX;

    if (traj->amax <= 0.0f)
        traj->amax = SCURVE_FALLBACK_AMAX;

    if (traj->vmax <= 0.0f)
        traj->vmax = SCURVE_FALLBACK_VMAX;
}


/* ============================================================
 * 对一个恒定 jerk 的时间段进行积分
 *
 * 初始：
 *
 * q0
 * qd0
 * qdd0
 *
 * jerk = j
 *
 * 输出：
 *
 * q
 * qd
 * qdd
 *
 * 数学关系：
 *
 * qdd = qdd0 + j*t
 *
 * qd = qd0 + qdd0*t + 0.5*j*t?
 *
 * q  = q0 + qd0*t + 0.5*qdd0*t?
 *             + 1/6*j*t?
 * ============================================================ */

static void integrate_jerk(
    float q0,
    float qd0,
    float qdd0,
    float jerk,
    float t,
    float *q,
    float *qd,
    float *qdd)
{
    float t2;
    float t3;

    t2 = t * t;
    t3 = t2 * t;

    *qdd = qdd0 + jerk * t;

    *qd =
        qd0
        + qdd0 * t
        + 0.5f * jerk * t2;

    *q =
        q0
        + qd0 * t
        + 0.5f * qdd0 * t2
        + (1.0f / 6.0f) * jerk * t3;
}


/* ============================================================
 * 根据位移计算7段S曲线参数
 *
 * 对称轨迹：
 *
 * 1: +J
 * 2:  0
 * 3: -J
 * 4:  0
 * 5: -J
 * 6:  0
 * 7: +J
 *
 * 初速度 = 0
 * 初加速度 = 0
 * 末速度 = 0
 * 末加速度 = 0
 * ============================================================ */

static void calculate_profile(
    SCurveTrajectory *traj)
{
    float distance;

    float J;
    float A;
    float V;

    float Tj_max;

    float distance_to_amax;
    float distance_to_vmax;

    float Tj;
    float Ta;
    float Tv;

    float sqrt_term;


    distance = scurve_abs(traj->target - traj->q_start);


    /* --------------------------------------------------------
     * 参数保护
     *
     * 先兜底再读局部变量: 兜底会写回结构体, 而 calculate_state()
     * 求值时读的就是结构体里这几个值, 两边必须一致.
     * -------------------------------------------------------- */

    scurve_fix_limits(traj);

    J = traj->jmax;
    A = traj->amax;
    V = traj->vmax;


    /* --------------------------------------------------------
     * Jerk达到最大加速度所需要的时间
     *
     * A = J*Tj
     *
     * Tj = A/J
     * -------------------------------------------------------- */

    Tj_max = A / J;


    /* --------------------------------------------------------
     * 情况1：
     *
     * 不达到最大加速度
     *
     * Ta = 0
     *
     * 总位移：
     *
     * D = 2*J*Tj?
     *
     * 因此：
     *
     * Tj = (D/(2J))^(1/3)
     * -------------------------------------------------------- */

    distance_to_amax =
        2.0f * J * Tj_max * Tj_max * Tj_max;


    if (distance <= distance_to_amax)
    {
        Tj = powf(
            distance / (2.0f * J),
            1.0f / 3.0f);

        Ta = 0.0f;

        Tv = 0.0f;

        traj->Tj = Tj;
        traj->Ta = Ta;
        traj->Tv = Tv;

        traj->a_peak = J * Tj;

        traj->v_peak = J * Tj * Tj;

        traj->duration =
            4.0f * Tj;

        return;
    }


    /* --------------------------------------------------------
     * 情况2：
     *
     * 达到最大加速度
     *
     * 先判断是否能够达到最大速度。
     *
     * Tj = A/J
     *
     * 如果没有恒速段：
     *
     * D =
     *
     * A*(Ta? + 3*Tj*Ta + 2*Tj?)
     *
     * -------------------------------------------------------- */

    Tj = Tj_max;


    /*
     * 如果要达到Vmax：
     *
     * V = A*(Ta + Tj)
     *
     * 所以：
     *
     * Ta = V/A - Tj
     */

    if (V / A > Tj)
    {
        Ta = V / A - Tj;
    }
    else
    {
        /*
         * Vmax太低，
         * 甚至达不到amax。
         *
         * 这种情况实际上变成
         * 纯jerk限制。
         */

        Tj = sqrtf(V / J);
        Ta = 0.0f;

        distance_to_vmax =
            2.0f * J * Tj * Tj * Tj;

        if (distance <= distance_to_vmax)
        {
            traj->Tj = Tj;
            traj->Ta = 0.0f;
            traj->Tv = 0.0f;

            traj->a_peak = J * Tj;
            traj->v_peak = J * Tj * Tj;

            traj->duration = 4.0f * Tj;

            return;
        }

        /*
         * 达到Vmax后进入恒速。
         */
        traj->Tj = Tj;
        traj->Ta = 0.0f;
        traj->v_peak = V;
        traj->a_peak = J * Tj;

        traj->Tv =
            (distance - distance_to_vmax) / V;

        traj->duration =
            4.0f * Tj + traj->Tv;

        return;
    }


    /* --------------------------------------------------------
     * 计算达到Vmax时所需要的位移
     * -------------------------------------------------------- */

    distance_to_vmax =
        A *
        (
            Ta * Ta
            + 3.0f * Tj * Ta
            + 2.0f * Tj * Tj
        );


    /* --------------------------------------------------------
     * 情况3：
     *
     * 达到amax
     * 达到vmax
     * 并且存在恒速段
     * -------------------------------------------------------- */

    if (distance > distance_to_vmax)
    {
        Tv =
            (distance - distance_to_vmax) / V;

        traj->Tj = Tj;
        traj->Ta = Ta;
        traj->Tv = Tv;

        traj->a_peak = A;
        traj->v_peak = V;

        traj->duration =
            4.0f * Tj
            + 2.0f * Ta
            + Tv;

        return;
    }


    /* --------------------------------------------------------
     * 情况4：
     *
     * 达到amax
     * 但达不到vmax
     *
     * Tv = 0
     *
     * 根据：
     *
     * D/A = Ta? + 3*Tj*Ta + 2*Tj?
     *
     * 求Ta：
     *
     * Ta? + 3*Tj*Ta
     * + 2*Tj? - D/A = 0
     *
     * -------------------------------------------------------- */

    sqrt_term =
        sqrtf(
            Tj * Tj
            + 4.0f * distance / A
        );

    Ta =
        (-3.0f * Tj + sqrt_term)
        / 2.0f;


    if (Ta < 0.0f)
        Ta = 0.0f;


    Tv = 0.0f;


    traj->Tj = Tj;
    traj->Ta = Ta;
    traj->Tv = Tv;

    traj->a_peak = A;

    traj->v_peak =
        A * (Ta + Tj);

    traj->duration =
        4.0f * Tj
        + 2.0f * Ta;

}


/* ============================================================
 * 初始化
 * ============================================================ */

void SCurveInit(
    SCurveTrajectory *traj,
    float q_init,
    float vmax,
    float amax,
    float jmax)
{
    if (traj == NULL)
        return;


    traj->q = q_init;
    traj->qd = 0.0f;
    traj->qdd = 0.0f;

    traj->q_start = q_init;

    traj->target = q_init;

    traj->direction = 0.0f;

    traj->vmax = scurve_abs(vmax);
    traj->amax = scurve_abs(amax);
    traj->jmax = scurve_abs(jmax);

    /* 0 是无效限幅, 取反也还是 0, 这里就地兜底并写回 */
    scurve_fix_limits(traj);

    traj->Tj = 0.0f;
    traj->Ta = 0.0f;
    traj->Tv = 0.0f;

    traj->v_peak = 0.0f;
    traj->a_peak = 0.0f;

    traj->duration = 0.0f;

    traj->time = 0.0f;

    /* 单轴默认不缩放; 多轴同步由 SCurveSyncGroup() 改写 */
    traj->time_scale = 1.0f;

    traj->state = SCURVE_IDLE;
}


/* ============================================================
 * 设置目标
 * ============================================================ */

void SCurveSetTarget(
    SCurveTrajectory *traj,
    float target)
{
    float distance;


    if (traj == NULL)
        return;


    traj->target = target;

    distance =
        scurve_abs(target - traj->q);


    /* --------------------------------------------------------
     * 已经在目标位置
     * -------------------------------------------------------- */

    if (distance < 1.0e-6f)
    {
        traj->q = target;
        traj->qd = 0.0f;
        traj->qdd = 0.0f;

        traj->q_start = target;

        traj->direction = 0.0f;

        traj->Tj = 0.0f;
        traj->Ta = 0.0f;
        traj->Tv = 0.0f;

        traj->duration = 0.0f;
        traj->time = 0.0f;

        /* 新规划, 上一次的多轴同步缩放作废 */
        traj->time_scale = 1.0f;

        traj->state = SCURVE_FINISHED;

        return;
    }


    /* --------------------------------------------------------
     * 当前点作为新的起点
     * -------------------------------------------------------- */

    traj->q_start = traj->q;

    traj->direction =
        scurve_sign(
            target - traj->q_start
        );


    /*
     * 严格7段轨迹要求：
     *
     * 起点速度 = 0
     * 起点加速度 = 0
     *
     * 所以设置新目标时将状态归零。
     *
     * 后面做在线OTG时，
     * 会把这里升级成：
     *
     * 当前q
     * 当前qd
     * 当前qdd
     *
     * 连续接轨。
     */

    traj->qd = 0.0f;
    traj->qdd = 0.0f;


    traj->time = 0.0f;

    /* 新规划, 上一次的多轴同步缩放作废。多轴场景下需要在本函数
     * 全部调完之后再调一次 SCurveSyncGroup() 重新同步。 */
    traj->time_scale = 1.0f;

    calculate_profile(traj);


    traj->state = SCURVE_RUNNING;
}


/* ============================================================
 * 根据当前时间计算7段轨迹
 *
 * ! 这是"原始"求值: 它已按 time_scale 把时间 t 除过 k, 但输出的
 *   qd/qdd 还停留在原始尺度上, 需要调用方再除 k、k^2。
 *   不要直接调它, 用下面的 calculate_state() 包装。
 * ============================================================ */

static void calculate_state_raw(
    SCurveTrajectory *traj)
{
    float t;

    float Tj;
    float Ta;
    float Tv;

    float t1;
    float t2;
    float t3;
    float t4;
    float t5;
    float t6;

    float q;
    float qd;
    float qdd;

    float q0;
    float qd0;
    float qdd0;

    float jerk;

    float k;


    /* 多轴同步: q(t) = q_原(t/k), k 由 SCurveSyncGroup() 设定。
     * time_scale 为 0 说明结构体是 static / memset 出来的全零,
     * 那样会除零, 所以按 1.0f 处理。
     * qd/qdd 的 1/k、1/k^2 缩放不在这里做, 由外层包装统一处理。 */
    k = (traj->time_scale > 0.0f) ? traj->time_scale : 1.0f;

    t = traj->time / k;

    Tj = traj->Tj;
    Ta = traj->Ta;
    Tv = traj->Tv;


    t1 = Tj;
    t2 = t1 + Ta;
    t3 = t2 + Tj;

    t4 = t3 + Tv;

    t5 = t4 + Tj;
    t6 = t5 + Ta;


    /* --------------------------------------------------------
     * 防止浮点误差
     * -------------------------------------------------------- */

    if (t <= 0.0f)
    {
        traj->q = traj->q_start;
        traj->qd = 0.0f;
        traj->qdd = 0.0f;

        return;
    }


    /* --------------------------------------------------------
     * Segment 1
     *
     * +J
     * -------------------------------------------------------- */

    if (t <= t1)
    {
        q0 = 0.0f;
        qd0 = 0.0f;
        qdd0 = 0.0f;

        jerk = traj->jmax;

        integrate_jerk(
            q0,
            qd0,
            qdd0,
            jerk,
            t,
            &q,
            &qd,
            &qdd
        );

        traj->q =
            traj->q_start
            + traj->direction * q;

        traj->qd =
            traj->direction * qd;

        traj->qdd =
            traj->direction * qdd;

        return;
    }


    /* --------------------------------------------------------
     * Segment 2
     *
     * 0 jerk
     * +amax
     * -------------------------------------------------------- */

    q0 = traj->jmax * Tj * Tj * Tj / 6.0f;

    qd0 =
        0.5f * traj->jmax * Tj * Tj;

    qdd0 =
        traj->a_peak;


    if (t <= t2)
    {
        float dt;

        dt = t - t1;

        q =
            q0
            + qd0 * dt
            + 0.5f * qdd0 * dt * dt;

        qd =
            qd0
            + qdd0 * dt;

        qdd =
            qdd0;

        traj->q =
            traj->q_start
            + traj->direction * q;

        traj->qd =
            traj->direction * qd;

        traj->qdd =
            traj->direction * qdd;

        return;
    }


    /* --------------------------------------------------------
     * Segment 3
     *
     * -J
     * -------------------------------------------------------- */

    {
        float dt;

        dt = t - t2;

        q =
            q0
            + qd0 * Ta
            + 0.5f * qdd0 * Ta * Ta;

        qd =
            qd0
            + qdd0 * Ta;

        qdd =
            qdd0;


        integrate_jerk(
            q,
            qd,
            qdd,
            -traj->jmax,
            dt,
            &q,
            &qd,
            &qdd
        );


        traj->q =
            traj->q_start
            + traj->direction * q;

        traj->qd =
            traj->direction * qd;

        traj->qdd =
            traj->direction * qdd;

        if (t <= t3)
            return;
    }


    /* --------------------------------------------------------
     * Segment 4
     *
     * 恒速
     * -------------------------------------------------------- */

    {
        float q3;
        float v3;
        float dt;

        q3 =
            traj->a_peak *
            (
                Tj * Tj
                + 1.5f * Tj * Ta
                + 0.5f * Ta * Ta
            );

        v3 =
            traj->v_peak;

        if (t <= t4)
        {
            dt = t - t3;

            q =
                q3
                + v3 * dt;

            qd =
                v3;

            qdd =
                0.0f;

            traj->q =
                traj->q_start
                + traj->direction * q;

            traj->qd =
                traj->direction * qd;

            traj->qdd =
                0.0f;

            return;
        }
    }


    /* --------------------------------------------------------
     * Segment 5
     *
     * -J
     * -------------------------------------------------------- */

    {
        float q4;
        float v4;
        float dt;

        q4 =
            traj->a_peak *
            (
                Tj * Tj
                + 1.5f * Tj * Ta
                + 0.5f * Ta * Ta
            )
            + traj->v_peak * Tv;

        v4 =
            traj->v_peak;

        dt = t - t4;


        integrate_jerk(
            q4,
            v4,
            0.0f,
            -traj->jmax,
            dt,
            &q,
            &qd,
            &qdd
        );


        traj->q =
            traj->q_start
            + traj->direction * q;

        traj->qd =
            traj->direction * qd;

        traj->qdd =
            traj->direction * qdd;

        if (t <= t5)
            return;
    }


    /* --------------------------------------------------------
     * Segment 6
     *
     * 恒定负加速度
     * -------------------------------------------------------- */

    {
        float q5;
        float v5;
        float dt;

        /*
         * Segment5结束：
         *
         * acceleration = -a_peak
         */

        q5 =
            traj->q_start * 0.0f;

        /*
         * 为避免重复复杂表达式，
         * 重新从Segment4末端计算Segment5末端。
         */

        {
            float q4;
            float v4;
            float qtmp;
            float vtmp;
            float atmp;

            q4 =
                traj->a_peak *
                (
                    Tj * Tj
                    + 1.5f * Tj * Ta
                    + 0.5f * Ta * Ta
                )
                + traj->v_peak * Tv;

            v4 =
                traj->v_peak;

            integrate_jerk(
                q4,
                v4,
                0.0f,
                -traj->jmax,
                Tj,
                &qtmp,
                &vtmp,
                &atmp
            );

            q5 = qtmp;
            v5 = vtmp;
        }


        if (t <= t6)
        {
            dt = t - t5;

            q =
                q5
                + v5 * dt
                - 0.5f * traj->a_peak * dt * dt;

            qd =
                v5
                - traj->a_peak * dt;

            qdd =
                -traj->a_peak;


            traj->q =
                traj->q_start
                + traj->direction * q;

            traj->qd =
                traj->direction * qd;

            traj->qdd =
                traj->direction * qdd;

            return;
        }
    }


    /* --------------------------------------------------------
     * Segment 7
     *
     * +J
     *
     * 最后把加速度从 -amax 拉回 0
     * 同时速度从 0 保持到0
     * -------------------------------------------------------- */

    {
        float q5;
        float v5;
        float q6;
        float v6;

        float dt;

        float q4;
        float v4;

        float qtmp;
        float vtmp;
        float atmp;


        q4 =
            traj->a_peak *
            (
                Tj * Tj
                + 1.5f * Tj * Ta
                + 0.5f * Ta * Ta
            )
            + traj->v_peak * Tv;

        v4 =
            traj->v_peak;


        integrate_jerk(
            q4,
            v4,
            0.0f,
            -traj->jmax,
            Tj,
            &qtmp,
            &vtmp,
            &atmp
        );

        q5 = qtmp;
        v5 = vtmp;


        q6 =
            q5
            + v5 * Ta
            - 0.5f * traj->a_peak * Ta * Ta;

        v6 =
            v5
            - traj->a_peak * Ta;


        dt = t - t6;


        integrate_jerk(
            q6,
            v6,
            -traj->a_peak,
            traj->jmax,
            dt,
            &q,
            &qd,
            &qdd
        );


        traj->q =
            traj->q_start
            + traj->direction * q;

        traj->qd =
            traj->direction * qd;

        traj->qdd =
            traj->direction * qdd;
    }
}


/* ============================================================
 * 根据当前时间计算7段轨迹（含多轴同步缩放）
 *
 * 时间已在 calculate_state_raw() 里除过 k, 这里补上速度/加速度的
 * 链式法则因子:
 *
 *   q(t) = q_原(t/k)
 *   qd (t) = qd_原(t/k) / k
 *   qdd(t) = qdd_原(t/k) / k^2
 *
 * k >= 1 时 qd/qdd 只会变小, 所以不会突破 vmax/amax/jmax。
 * ============================================================ */

static void calculate_state(
    SCurveTrajectory *traj)
{
    float k;

    calculate_state_raw(traj);

    k = (traj->time_scale > 0.0f) ? traj->time_scale : 1.0f;

    if (k != 1.0f)
    {
        traj->qd /= k;
        traj->qdd /= (k * k);
    }
}


/* ============================================================
 * 更新
 * ============================================================ */

void SCurveUpdate(
    SCurveTrajectory *traj,
    float dt)
{
    if (traj == NULL)
        return;


    if (traj->state != SCURVE_RUNNING)
        return;


    if (dt <= 0.0f)
        return;


    traj->time += dt;


    /* --------------------------------------------------------
     * 到达终点
     * -------------------------------------------------------- */

    if (traj->time >= traj->duration)
    {
        traj->time = traj->duration;

        calculate_state(traj);


        /*
         * 强制修正最终状态，
         * 消除浮点误差。
         */

        traj->q = traj->target;
        traj->qd = 0.0f;
        traj->qdd = 0.0f;

        traj->state = SCURVE_FINISHED;

        return;
    }


    calculate_state(traj);
}


/* ============================================================
 * 是否完成
 * ============================================================ */

uint8_t SCurveIsFinished(
    const SCurveTrajectory *traj)
{
    if (traj == NULL)
        return 1U;


    return
        (traj->state == SCURVE_FINISHED) ? 1U : 0U;
}


/* ============================================================
 * 是否正在产生运动
 * ============================================================ */

uint8_t SCurveIsActive(
    const SCurveTrajectory *traj)
{
    if (traj == NULL)
        return 0U;


    return
        (traj->state == SCURVE_RUNNING) ? 1U : 0U;
}


/* ============================================================
 * 停止
 * ============================================================ */

void SCurveStop(
    SCurveTrajectory *traj)
{
    if (traj == NULL)
        return;


    traj->qd = 0.0f;
    traj->qdd = 0.0f;

    /* 就地停下: 目标改写成当前位置, 让结构体保持自洽(target == q),
     * 否则 traj->target 会一直指向那个已经被放弃的目标,
     * 下次谁读它就会以为还要往那儿走. */
    traj->target = traj->q;
    traj->q_start = traj->q;

    traj->direction = 0.0f;

    traj->Tj = 0.0f;
    traj->Ta = 0.0f;
    traj->Tv = 0.0f;

    traj->v_peak = 0.0f;
    traj->a_peak = 0.0f;

    traj->duration = 0.0f;
    traj->time = 0.0f;

    /* 多轴同步缩放一并作废 */
    traj->time_scale = 1.0f;

    /* ! 是 IDLE 不是 FINISHED: SCurveIsFinished() 只认 FINISHED,
     *   停止后它会返回 0. 调用方如果靠 IsFinished() 判断"不再有运动",
     *   请一并判 state, 或改用下面的 SCurveIsActive().
     *
     * ! 这里 qd/qdd 是硬清零, 属于参考值阶跃. 若调用时机械臂正在运动,
     *   下游 SMC 看到的 edot 会有一个 -v_peak 的阶跃. 想平顺停车,
     *   应该是让 S 曲线自己走到 target, 或者由 SMC 去刹. */
    traj->state = SCURVE_IDLE;
}


/* ============================================================
 * 多轴同步
 *
 * 把所有处于 SCURVE_RUNNING 的轴拉到同一个到达时刻 T*, 即各轴
 * duration 的最大值。每轴设 time_scale = T* / duration, 于是
 * 求值按 q(t) = q_原(t/k) 进行。
 *
 * 只放慢不加速(k >= 1), 所以:
 *   - 几何路径不变(各轴位置序列不变, 只是最慢的轴原样、其余等比放慢);
 *   - qd/qdd/jerk 变成 1/k、1/k^2、1/k^3, 全部变小, 不会突破限幅。
 *
 * ! 必须在各轴的 SCurveSetTarget() 之后调用: duration 是
 *   calculate_profile() 在 SetTarget 里算出来的。
 * ! 之后若再对某轴调 SCurveSetTarget(), 该轴的 time_scale 会被复位
 *   成 1.0, 需要重新调本函数同步。
 * ============================================================ */

void SCurveSyncGroup(
    SCurveTrajectory *traj,
    uint8_t n)
{
    float T;

    uint8_t i;


    if (traj == NULL || n == 0)
        return;


    /* 取最长的 duration 作为共同到达时刻 */

    T = 0.0f;

    for (i = 0; i < n; i++)
    {
        if (!SCurveIsActive(&traj[i]))
            continue;

        if (traj[i].duration > T)
            T = traj[i].duration;
    }

    if (T <= 0.0f)
        return;


    /* 其余轴等比放慢到同一个 duration。最慢的那轴 k = 1, 不变。 */

    for (i = 0; i < n; i++)
    {
        if (!SCurveIsActive(&traj[i]))
            continue;

        if (traj[i].duration <= 0.0f)
            continue;

        traj[i].time_scale = T / traj[i].duration;

        traj[i].duration = T;
    }
}
