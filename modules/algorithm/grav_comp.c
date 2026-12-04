/**
 * @file   grav_comp.c
 * @brief  机械臂静态重力补偿模块 — 实现
 *
 * 实现思路: 内部持有一个 SerialLink6 句柄, Calculate 时以
 *   rne(q, qv=0, qa=0, he=0) 求出纯静态重力矩, 再按每关节 enable/gain 输出.
 *
 * 见 grav_comp.h 的坐标系约定与单位说明.
 */
#include "grav_comp.h"

#include <stdlib.h>
#include <string.h>

struct GravityCompensator
{
    void *serial_link;            /* SerialLink6 句柄 (由 robotics_wrapper 分配) */
    grav_comp_joint_cfg_s cfg[6]; /* 每关节补偿配置 */
};

GravityCompensator *GravityCompInit(const robotics_link_params_c links[6],
                                    const grav_comp_joint_cfg_s cfgs[6])
{
    GravityCompensator *gc;
    int i;

    if (links == NULL)
        return NULL;

    gc = (GravityCompensator *)malloc(sizeof(GravityCompensator));
    if (gc == NULL)
        return NULL;

    gc->serial_link = robotics_serial_link6_create(links);
    if (gc->serial_link == NULL)
    {
        free(gc);
        return NULL;
    }

    if (cfgs != NULL)
    {
        memcpy(gc->cfg, cfgs, sizeof(gc->cfg));
    }
    else
    {
        for (i = 0; i < 6; i++)
        {
            gc->cfg[i].enable = 0;
            gc->cfg[i].gain   = 1.0f;
        }
    }

    return gc;
}

void GravityCompDeinit(GravityCompensator *gc)
{
    if (gc == NULL)
        return;

    if (gc->serial_link != NULL)
        robotics_serial_link6_destroy(gc->serial_link);

    free(gc);
}

void GravityCompCalculate(GravityCompensator *gc, const float q[6], float tau[6])
{
    static const float zeros[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    float tau_raw[6];
    int i;

    if (tau == NULL)
        return;

    if (gc == NULL || q == NULL)
    {
        memset(tau, 0, 6 * sizeof(float));
        return;
    }

    /* qv=qa=he=0 → rne 输出即纯静态重力矩 (保持力矩) */
    robotics_serial_link6_rne(gc->serial_link, q, zeros, zeros, zeros, tau_raw);

    for (i = 0; i < 6; i++)
    {
        tau[i] = gc->cfg[i].enable ? gc->cfg[i].gain * tau_raw[i] : 0.0f;
    }
}

void GravityCompSetGain(GravityCompensator *gc, uint8_t joint, float gain)
{
    if (gc == NULL || joint >= 6)
        return;
    gc->cfg[joint].gain = gain;
}

void GravityCompSetEnable(GravityCompensator *gc, uint8_t joint, uint8_t enable)
{
    if (gc == NULL || joint >= 6)
        return;
    gc->cfg[joint].enable = enable ? 1u : 0u;
}
