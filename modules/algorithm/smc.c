/**
 ******************************************************************************
 * @file	 smc.c
 * @brief	滑模控制器定义
 ******************************************************************************
 */
#include "smc.h"
#include "math.h"

/* 本文件属于算法层,不引motor_def.h,所以不用那边的LIMIT_MIN_MAX */
static float SMCClamp(float x, float min, float max)
{
    return fminf(fmaxf(x, min), max);
}

/***********************************************************************************************************************
 * @brief 边界层饱和函数
 *
 * sat(x / phi)
 *
 * |x| >  phi : 输出 ±1
 * |x| <= phi : 输出 x/phi
 *
 * 用边界层代替 sign(s),降低滑模控制的抖振
 **********************************************************************************************************************/
static float SMCSat(float x, float phi)
{
    if (phi <= 0.0f) // 退化成符号函数
    {
        if (x > 0.0f)
            return 1.0f;
        else if (x < 0.0f)
            return -1.0f;
        else
            return 0.0f;
    }

    if (x > phi)
        return 1.0f;

    if (x < -phi)
        return -1.0f;

    return x / phi;
}

/***********************************************************************************************************************
 * @brief 初始化滑模控制器
 **********************************************************************************************************************/
void SMCInit(SMCInstance *smc, SMC_Init_Config_s *config)
{
    if (smc == NULL || config == NULL)
        return;

    smc->lambda = config->lambda;
    smc->Ks = config->Ks;
    smc->phi = config->phi;
    smc->torque_limit = config->torque_limit;

    smc->Ki = (config->Ki > 0.0f) ? config->Ki : 0.0f;
    smc->i_limit = (config->i_limit > 0.0f) ? config->i_limit : 0.0f;

    smc->d_lpf_rc = (config->d_lpf_rc > 0.0f) ? config->d_lpf_rc : 0.0f;

    /* 目标是0,等调用方拿到有效反馈后再用SMCSetRef设,理由见头文件 */
    smc->angle_ref = 0.0f;
    smc->speed_ref = 0.0f;

    SMCReset(smc);

    /* 先起一次计时:第一次SMCCalculate如果拿到cnt=0,会算出从开机到现在的dt,
     * 积分项和低通都会被这个巨大的dt带跑一次(与PIDInit的做法一致) */
    smc->dt = 0.0f;
    DWT_GetDeltaT(&smc->dwt_cnt);
}

/***********************************************************************************************************************
 * @brief 设置目标值
 **********************************************************************************************************************/
void SMCSetRef(SMCInstance *smc, float angle_ref, float speed_ref)
{
    if (smc == NULL)
        return;

    smc->angle_ref = angle_ref;
    smc->speed_ref = speed_ref;
}

/***********************************************************************************************************************
 * @brief 设置积分项
 **********************************************************************************************************************/
void SMCSetIntegral(SMCInstance *smc, float Ki, float i_limit)
{
    if (smc == NULL)
        return;

    smc->Ki = (Ki > 0.0f) ? Ki : 0.0f;
    smc->i_limit = (i_limit > 0.0f) ? i_limit : 0.0f;
    smc->i_term = 0.0f;
}

/***********************************************************************************************************************
 * @brief 设置前馈力矩(重力补偿等)
 * @note  每周期写一次. 停止/失能时SMCReset会清零,调用方不必单独清
 **********************************************************************************************************************/
void SMCSetFeedforward(SMCInstance *smc, float ff_torque)
{
    if (smc == NULL)
        return;

    smc->ff_torque = ff_torque;
}

/***********************************************************************************************************************
 * @brief 清空控制器内部状态,不动配置和目标值
 **********************************************************************************************************************/
void SMCReset(SMCInstance *smc)
{
    if (smc == NULL)
        return;

    smc->s = 0.0f;
    smc->error = 0.0f;
    smc->error_dot = 0.0f;
    smc->torque_out = 0.0f;
    smc->i_term = 0.0f;
    smc->d_filt = 0.0f;

    /* 前馈也要清:它是"每周期重新写入"的量,留着上一次的值会在
     * 重新使能的第一拍带着一个没人负责的力矩冲出去 */
    smc->ff_torque = 0.0f;
}

/***********************************************************************************************************************
 * @brief 滑模控制计算
 *
 * e      = angle_ref - measure_angle
 * edot   = speed_ref - measure_speed      (滤波后)
 * s      = edot + lambda * e
 * tau    = Ks * sat(s / phi) + i_term + clamp(ff_torque, ±torque_limit)
 *
 * 说明:
 * 1. 不考虑动力学模型,重力/摩擦由 Ks(切换增益)覆盖,常值部分再由积分项消掉.
 *    若调用方用 ff_torque 把重力接走(见SMCSetFeedforward),Ks 就只需要盖
 *    摩擦+模型误差,可以取得比"盖住最大重力矩"小得多
 * 2. torque_limit 是安全钳位,必须 >= Ks + i_limit,否则会把切换增益削掉
 * 3. ff_torque 故意加在钳位之外(否则重力会被当成超调削掉),它自己单独按
 *    torque_limit 限幅,所以模型算错时的最坏输出是 2*torque_limit
 **********************************************************************************************************************/
float SMCCalculate(SMCInstance *smc, float measure_angle, float measure_speed)
{
    float e;
    float edot;
    float s;
    float torque;
    float ff;

    if (smc == NULL)
        return 0.0f;

    /* 控制周期由DWT实测,不写死调用方的任务周期(与PIDCalculate一致) */
    smc->dt = DWT_GetDeltaT(&smc->dwt_cnt);

    /* 位置误差 / 速度误差 */
    e = smc->angle_ref - measure_angle;
    edot = smc->speed_ref - measure_speed;

    /* 速度误差一阶低通:边界层内等效 Kd = Ks/phi,反馈的量化噪声会被它放大,
     * 不滤波就可能顶满整个切换增益 -> 抖振/啸叫 */
    if (smc->d_lpf_rc > 0.0f && smc->dt > 0.0f)
    {
        float alpha = smc->dt / (smc->d_lpf_rc + smc->dt);
        smc->d_filt += alpha * (edot - smc->d_filt);
        edot = smc->d_filt;
    }
    else
    {
        smc->d_filt = edot;
    }

    /* 滑模面 */
    s = edot + smc->lambda * e;

    /* 积分项:只在线性区(|s|<phi)内积分.边界层外是切换段,那时候还在积分
     * 会和大误差一起把积分撑满,退出饱和时产生过冲;
     * 积分项自身限幅是最基本的抗积分饱和 */
    if (smc->phi > 0.0f && s < smc->phi && s > -smc->phi)
        smc->i_term += smc->Ki * e * smc->dt;

    smc->i_term = SMCClamp(smc->i_term, -smc->i_limit, smc->i_limit);

    /* 滑模控制输出(切换项 + 积分项) */
    torque = smc->Ks * SMCSat(s, smc->phi) + smc->i_term;

    /* 安全钳位 */
    torque = SMCClamp(torque, -smc->torque_limit, smc->torque_limit);

    /* 前馈力矩(重力补偿)加在钳位之外:
     * 它是被控对象上的常值载荷,不是控制动作,被钳位削掉就等于让手臂自己掉下来。
     * 但也不能不设上限 —— 模型参数写错时它可能是个很大的数,所以单独按
     * torque_limit 再夹一次,最坏情况输出 2*torque_limit(打包时DM_T_MAX再夹一次) */
    ff = SMCClamp(smc->ff_torque, -smc->torque_limit, smc->torque_limit);
    torque += ff;

    /* 保存调试数据 */
    smc->error = e;
    smc->error_dot = edot;
    smc->s = s;
    smc->torque_out = torque;

    return torque;
}
