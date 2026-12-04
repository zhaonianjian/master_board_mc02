/**
 ******************************************************************************
 * @file	 smc.h
 * @brief	滑模控制器(Sliding Mode Controller)
 *
 * 与controller.c里的PID并列的另一种调节器,不含任何电机相关知识:
 * 输入"两个反馈量 + 两个参考量",输出一个控制量。放在这里是为了让所有
 * 输出力矩的电机(DM/RS/LK...)共用同一份实现,而不是各驱动各抄一遍。
 *
 * @note 输出的量纲由使用者解释:对达妙/灵足就是力矩(N*m),对以电流为
 *       输出的电机则需要自行乘一个电流-力矩系数。
 ******************************************************************************
 */
#ifndef _SMC_H
#define _SMC_H

#include "main.h"
#include "stdint.h"
#include "bsp_dwt.h"

/**
 * @brief 滑模控制器实例
 *
 * 控制律:
 *   e    = angle_ref - angle
 *   edot = speed_ref - speed      (滤波后)
 *   s    = edot + lambda * e
 *   tau  = Ks * sat(s / phi) + i_term + ff_torque
 *
 * 边界层内(sat退化成线性)等价于一个PD:
 *   Kp_eq = Ks*lambda/phi, Kd_eq = Ks/phi
 * 所以调参时可以直接按"等效PD增益"去理解: phi越小越硬也越容易抖。
 *
 * 注意 Ks 是"要盖过扰动上界(重力矩+摩擦+惯性项)"的量,不是限幅;
 * 真正的输出上限是 Ks + i_limit + ff_torque, torque_limit 只是安全钳位。
 *
 * ! Ks 不可跨机构复用: 它要能盖住该机构的最大重力矩,换一条臂就得重测。
 *
 * ff_torque 是给重力补偿留的加法前馈口(由 SMCSetFeedforward 每周期写入):
 * 重力矩交给它, Ks 就只需要盖"摩擦 + 模型误差"这个小得多的量, 切换增益小了
 * 抖振也跟着小 —— 这是加这一项的全部意义。没有前馈时它保持 0, 控制律退化成
 * 上面那条不含它的式子, 行为与加这个口之前完全一致。
 */
typedef struct
{
    /* ---------------- 配置项 ---------------- */
    float lambda;       // 滑模面参数 λ,决定误差收敛时间常数 1/λ
    float Ks;           // 切换增益 Ks,必须大于扰动上界
    float phi;          // 边界层厚度 φ,越大越线性越不抖,但线性区增益越低
    float torque_limit; // 输出安全限幅,应当 >= Ks + i_limit,否则会削掉切换增益
    float Ki;           // 积分增益,0=关闭积分(纯滑模)
    float i_limit;      // 积分项限幅(抗积分饱和)
    float d_lpf_rc;     // 速度误差低通 RC=1/(2*pi*fc),0=不滤波

    /* ---------------- 运行状态 ---------------- */
    float angle_ref; // 目标角度 rad
    float speed_ref; // 目标速度 rad/s

    /* 前馈力矩(如机械臂重力补偿),由应用层每周期用 SMCSetFeedforward 写入.
     * 单位与输出量纲一致(力矩型电机即 N*m),符号也与输出一致。
     *
     * ! 只加在滑模输出之外, 不参与 Ks*sat 的安全钳位: 重力是被控对象的常值
     *   载荷, 不是控制动作, 让钳位去吃它等于让手臂自己掉下来。
     *   它自己单独按 torque_limit 限幅(SMCCalculate 里), 所以模型写错也伤不到
     *   电机: 输出绝对值不会超过 2*torque_limit, 打包时还会被 DM_T_MAX 再夹一次。 */
    float ff_torque;

    float s;          // 当前滑模面
    float error;      // 当前位置误差
    float error_dot;  // 当前速度误差(已滤波)
    float torque_out; // 本次输出(含积分项,已限幅)
    float i_term;     // 积分项累加值

    float d_filt; // 速度误差低通状态量
    float dt;     // 本次控制周期,由DWT实测

    uint32_t dwt_cnt; // DWT计时用
} SMCInstance;

/**
 * @brief 初始化配置。抗积分饱和相关的两个量在这里给,
 *        也可以初始化后再用SMCSetIntegral打开/调整
 */
typedef struct
{
    float lambda;
    float Ks;
    float phi;
    float torque_limit;
    float Ki;      // 0=关闭积分
    float i_limit; // 0=关闭积分,建议取Ks量级
    float d_lpf_rc;
} SMC_Init_Config_s;

/**
 * @brief 初始化滑模控制器,清空全部运行状态
 *
 * @note 这里不设置目标值:初始化时往往一帧反馈都还没收到,此时读到的反馈
 *       必然是0,直接当目标会让执行器一使能就朝零位甩过去。目标由调用方
 *       在拿到有效反馈之后再通过SMCSetRef设置。
 *
 * @param smc    SMC实例指针
 * @param config 初始化配置
 */
void SMCInit(SMCInstance *smc, SMC_Init_Config_s *config);

/**
 * @brief 设置目标值。可以在运行中随时调用,不会清积分
 *
 * @param angle_ref 目标角度 rad
 * @param speed_ref 目标速度 rad/s
 */
void SMCSetRef(SMCInstance *smc, float angle_ref, float speed_ref);

/**
 * @brief 设置积分项(消静态误差),Ki=0即关闭
 *
 * @param Ki      积分增益
 * @param i_limit 积分项限幅,建议取Ks量级
 */
void SMCSetIntegral(SMCInstance *smc, float Ki, float i_limit);

/**
 * @brief 设置前馈力矩(重力补偿等),单位与输出量纲一致
 *
 * @note 这是"每周期写、不求值就沿用上一次"的语义, 和 angle_ref 不同:
 *       前馈来自模型计算, 模型算不出来的时候(比如 GravityCompCalculate
 *       传入 NULL)它会输出 0, 所以调用方每个控制周期都应当写一次。
 *       停止/失能时 SMCReset 会把它清零, 不需要单独处理。
 *
 * @param ff_torque 前馈力矩, 0 = 关闭前馈
 */
void SMCSetFeedforward(SMCInstance *smc, float ff_torque);

/**
 * @brief 清空控制器内部状态(s/误差/积分/低通),不动配置和目标值。
 *        停止/失能时应当调用,避免重新使能时带着旧的积分冲出去。
 */
void SMCReset(SMCInstance *smc);

/**
 * @brief 滑模控制计算
 *
 * @param smc            SMC实例指针
 * @param measure_angle  角度反馈 rad
 * @param measure_speed  速度反馈 rad/s
 * @return float         控制量(对力矩型电机即 N*m,已按torque_limit限幅)
 */
float SMCCalculate(SMCInstance *smc, float measure_angle, float measure_speed);

#endif /* _SMC_H */
