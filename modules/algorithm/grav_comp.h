/**
 * @file   grav_comp.h
 * @brief  机械臂静态重力补偿模块 — 接口声明
 *
 * 封装 Matrix_and_Robotics_on_STM32 的 6 轴串联机械臂 (SerialLink6) 与
 * 逆动力学 (rne), 计算机械臂在静止构型下克服各关节自重所需的补偿力矩,
 * 供上层作为前馈叠加到电机输出.
 *
 * 原理:
 *   rne(q, qv=0, qa=0, he=0) 在无运动输入时, 输出即为纯静态重力矩
 *   (牛顿-欧拉反向递推中的 m·g 项) = 各关节的"保持力矩".
 *
 * 坐标系约定 (重要):
 *   - 库固定重力为基座系 [0,0,-9.81] (沿基座 -Z 向下), 而基座 z 轴 = 第一关节轴.
 *     因此**模型的第一个关节轴永远与重力平行(竖直), 其重力矩恒为 0** — 这是物理事实.
 *   - 若你的 J2 是俯仰关节(轴水平), 它不能作为模型的第一关节, 否则库算不出它的重力矩.
 *     正确做法: 把竖直轴关节 (如 J1 小yaw) 作为模型第一关节 (即 J1~J6 模型),
 *     再用第一连杆的 alpha=±π/2 把 J2 的轴转成水平, 使 J2 及之后各关节得到正确的重力矩.
 *   - 若 J2 本身就是竖直轴(yaw), 则 J2~J7 模型可直接使用, J2 的重力矩本来即为 0.
 *   - 角度: rad; 力矩: N·m; 质量: kg; 长度: m
 *
 * 每关节支持独立 enable / gain (gain 可为负, 用于适配电机安装方向),
 * 实际输出 = enable ? gain * 库输出 : 0
 *
 * @note 仅依赖 robotics_wrapper.h (需加 -Imodules/Matrix_and_Robotics_on_STM32),
 *       不耦合任何电机/业务模块; 一次 Calculate 约等于一次 rne,
 *       适合放在电机控制任务内调用, 不建议在中断服务函数里使用.
 */
#ifndef GRAV_COMP_H
#define GRAV_COMP_H

#include <stdint.h>
#include "robotics_wrapper.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 每关节补偿配置 */
typedef struct
{
    uint8_t enable; /**< 1=启用该关节补偿, 0=该关节输出0 */
    float   gain;   /**< 增益系数 (可为负以适配电机方向), 默认1.0 */
} grav_comp_joint_cfg_s;

/** 重力补偿器不透明句柄, 内部结构定义在 grav_comp.c */
typedef struct GravityCompensator GravityCompensator;

/**
 * @brief 创建重力补偿器
 * @param links 6 个连杆参数 (DH + 动力学), 按 基座→末端 顺序填写,
 *              第一个必须是竖直轴关节 (如 J1 小yaw), 见顶部"坐标系约定"
 * @param cfgs  每关节补偿配置 (长度 6); 传 NULL 则全部默认 enable=0, gain=1
 * @return 补偿器句柄; 参数非法或内存不足返回 NULL
 * @note  使用完毕必须调用 GravityCompDeinit 释放
 */
GravityCompensator *GravityCompInit(const robotics_link_params_c links[6],
                                    const grav_comp_joint_cfg_s cfgs[6]);

/** @brief 销毁补偿器, 释放内存 */
void GravityCompDeinit(GravityCompensator *gc);

/**
 * @brief 计算静态重力补偿力矩
 * @param gc   补偿器句柄
 * @param q    关节角数组 (长度 6, 单位 rad)
 * @param tau  输出补偿力矩 (长度 6, 单位 N·m), 已按每关节 enable/gain 处理
 * @note  指针非法时输出全 0
 */
void GravityCompCalculate(GravityCompensator *gc, const float q[6], float tau[6]);

/** @brief 运行时修改某关节增益 (joint: 0~5, 越界忽略) */
void GravityCompSetGain(GravityCompensator *gc, uint8_t joint, float gain);

/** @brief 运行时修改某关节使能 (joint: 0~5, 越界忽略; enable: 0/1) */
void GravityCompSetEnable(GravityCompensator *gc, uint8_t joint, uint8_t enable);

#ifdef __cplusplus
}
#endif

#endif /* GRAV_COMP_H */
