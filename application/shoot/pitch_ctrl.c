/**
 * @file    pitch_ctrl.c
 * @brief   Pitch 轴控制: 摇杆积分 -> 在线平滑 -> 位置 P -> STA -> 重力前馈
 *
 * 力矩下发: 电机配置为 OPEN_LOOP(两个环都不启用), DMMotorTask 不做任何闭环,
 * 直接把 DMMotorSetRef() 写入的值当 MIT 帧的力矩字段发出去。
 */
#include "pitch_ctrl.h"

#include <math.h>
#include <string.h>

#include "dmmotor.h"
#include "daemon.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "user_lib.h"
#include "trajectory_online.h"
#include "controller.h"

/* ---------------- 电机 ---------------- */
#define PITCH_CAN (&hcan2)
#define PITCH_TX_ID 6u /* hcan2 上与 DJI(1/2/3)、拨盘(5) 不冲突 */
/* 摇杆方向. 台架发现"推杆方向与机构运动方向相反"时改成 -1.0f。
 * ! 只作用在摇杆->目标角这一级, 绝不能去翻最后的力矩: 位置/速度环是在
 *   编码器坐标系里闭合的, DM 的正力矩就是 +编码器方向, 只翻输出会变成正反馈。 */
#define PITCH_DIR_SIGN (+1.0f)

/* ---------------- 在线参考平滑 ---------------- */
#define PITCH_ONLINE_VMAX 8.0f   /* rad/s */
#define PITCH_ONLINE_AMAX 30.0f  /* rad/s^2 */
#define PITCH_ONLINE_JMAX 800.0f /* rad/s^3 */
#define PITCH_ONLINE_KP 20.0f    /* 1/s */
#define PITCH_ONLINE_KV 40.0f    /* 1/s */

/* ---------------- 位置 P 环 (输入 rad, 输出 rad/s) ---------------- */
#define PITCH_ANGLE_KP 20.0f
#define PITCH_ANGLE_KI 0.5f
#define PITCH_ANGLE_MAX 15.0f /* 速度参考限幅 rad/s */

/* ---------------- STA 超螺旋速度内环 ---------------- */
/* ! C 板内环跑 1kHz, 本工程 200Hz, k1 先取 C 板的 30%, k2 先关 */
#define PITCH_STA_K1 1.0f   /* 力矩 ≈ k1·sqrt(速度误差); 0.3 时上限只有 ~1.2N*m */
#define PITCH_STA_K2 0.5f
#define PITCH_STA_PHI 0.2f  /* 边界层 rad/s */
#define PITCH_STA_ZLIM 3.0f /* 积分项限幅 N*m */
#define PITCH_STA_OUT 4.0f  /* 输出限幅 N*m, 留余量给前馈 */

/* ---------------- 重力前馈 A*sin+B*cos+C ---------------- */
/* 系数未辨识, 默认全 0. 辨识后填 A/B/C */
#define PITCH_GC_A 0.0f
#define PITCH_GC_B 0.0f
#define PITCH_GC_C 3.0f
#define PITCH_GC_LIMIT 4.0f

/* ---------------- 重力补偿开关 ----------------
 * 0 = 不做重力前馈:            力矩 = tau_STA
 * 1 = 闭环 + 重力前馈(正常):    力矩 = tau_STA + tau_g
 * 2 = 只输出重力前馈:          位置/速度环完全旁路, 力矩 = tau_g(实际角度)
 *
 * ! 注意: 参考工程 master_board-Cboard 的编号与本工程相反(那边 0=只前馈、
 *   2=无前馈)。本文件以这里的注释为准。
 * ! 系数 A/B/C 未辨识时它们都是 0, 因此模式 0 和 1 现在行为相同,
 *   模式 2 等于输出零力矩(电机自由)。辨识完再切模式才有意义。 */
#define PITCH_GC_MODE_OFF 0
#define PITCH_GC_MODE_ON 1
#define PITCH_GC_MODE_ONLY 2

#define PITCH_GC_MODE PITCH_GC_MODE_ON

#if (PITCH_GC_MODE < PITCH_GC_MODE_OFF) || (PITCH_GC_MODE > PITCH_GC_MODE_ONLY)
#error "PITCH_GC_MODE 只能是 0(无前馈) / 1(闭环+前馈) / 2(只有前馈)"
#endif

static DMMotorInstance *pitch_motor;

static OnlineTraj pitch_traj; /* 平滑后的参考: 取 q / qd */
static PIDInstance pitch_angle_pid;

static float pitch_target;     /* 摇杆积分出的目标角, rad */
static float pitch_sta_z;      /* STA 积分项 */
static float pitch_torque_out; /* 本拍实际下发的力矩, 供数据记录读取 */
static uint8_t pitch_armed;    /* 0 = 需要从当前反馈角重新锚定 */
static uint16_t pitch_online_ticks; /* 连续在线拍数, 上电/恢复后的启动保护用 */

/* 上电/恢复后, 要求 daemon 连续在线这么多拍才开始使能。
 * DaemonRegister 开局会把 temp_count 设成 reload_count, 也就是"假在线"约 50ms;
 * 等够 300ms 就能确保中间收到过真实反馈, measure.angle 不是 memset 的 0。 */
#define PITCH_STARTUP_TICKS 60u /* 200Hz -> 300ms */
static uint32_t pitch_dwt_cnt; /* 本任务周期计时 */

/**
 * @brief 停机: 零力矩, 并清干净闭环状态, 下次使能从当前角重新起步
 */
static void PitchStop(void)
{
    DMMotorStop(pitch_motor);
    /* 必须把参考清零: 否则恢复瞬间若 DM 任务恰好抢在下一拍控制之前运行,
     * 会带着掉线前最后一次的 pid_ref 发出一帧旧力矩。 */
    DMMotorSetRef(pitch_motor, 0.0f);
    pitch_torque_out = 0.0f;

    pitch_armed = 0;
    pitch_sta_z = 0.0f;

    /* 位置环的积分/上次误差清掉, 避免恢复时带着旧值冲出去 */
    pitch_angle_pid.Iout = 0.0f;
    pitch_angle_pid.Output = 0.0f;
    pitch_angle_pid.Last_Output = 0.0f;
    pitch_angle_pid.Last_Err = 0.0f;
}

void PitchCtrlInit(void)
{
    Motor_Init_Config_s cfg = {
        .can_init_config = {
            .can_handle = PITCH_CAN,
            .tx_id = PITCH_TX_ID,
        },
        .controller_param_init_config = {
            .Kp = 0.0f, /* MIT 刚度 = 0, 纯力矩 */
            .Kd = 0.0f, /* MIT 阻尼 = 0 */
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = OPEN_LOOP,
            .close_loop_type = OPEN_LOOP,                 /* 两个环都不跑 -> DMMotorSetRef 即力矩 */
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, /* DM 模块不处理, 方向用 DIR_SIGN */
        },
        .motor_type = DM4310,
    };

    pitch_motor = DMMotorInit(&cfg);
    if (pitch_motor == NULL)
        LOGERROR("[pitch] DM4310 init failed, check DM_MOTOR_CNT / tx_id");
    /* ! 这里不要动 daemon->temp_count:
     *   DaemonRegister 让它开局就等于 reload_count(看起来在线), 这正是 DM 任务
     *   "发使能 -> if_cmd=1 -> 发 MIT 帧 -> 电机回反馈" 这条正常启动链的入口。
     *   之前强制置 0 会让 DMMotorTask 一直停在"只发使能命令"的分支, 若电机不回复
     *   使能帧, if_cmd 永远是 0, 电机就无法使能。
     *   上电时 measure.angle 还是 0 的问题, 改在 PitchCtrlTask 里用
     *   "连续在线足够久才使能"来规避。 */

    /* 位置 P 环: 只保留 P+I, 速度前馈由 OnlineTraj 的 qd 提供 */
    PID_Init_Config_s angle_cfg = {
        .Kp = PITCH_ANGLE_KP,
        .Ki = PITCH_ANGLE_KI,
        .Kd = 0.0f,
        .MaxOut = PITCH_ANGLE_MAX,
        .DeadBand = 0.00001f,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
        .IntegralLimit = PITCH_ANGLE_MAX,
    };
    PIDInit(&pitch_angle_pid, &angle_cfg);

    OnlineTrajInit(&pitch_traj, 0.0f,
                   PITCH_ONLINE_VMAX, PITCH_ONLINE_AMAX, PITCH_ONLINE_JMAX,
                   PITCH_ONLINE_KP, PITCH_ONLINE_KV);

    /* ! 这里不能写 pitch_motor->measure.angle:
     *   1) 此刻一帧反馈都还没到, 它是 memset 的 0, 读出来等于 0;
     *   2) pitch_motor 可能因注册失败为 NULL, 直接解引用会 HardFault。
     * 真正的锚定在 PitchCtrlTask 的 !pitch_armed 分支里做 —— 那时电机确实在反馈。 */
    pitch_target = 0.0f;
    pitch_sta_z = 0.0f;
    pitch_armed = 0;

    /* 给周期计时打一个起点: DWT_GetDeltaT 会把"上次时刻"更新成当前值,
     * 这里丢掉返回值, 只为让 PitchCtrlTask 第一拍算出的 dt 是一个正常周期,
     * 而不是开机以来的累计时间(pitch_dwt_cnt 静态初值为 0)。 */
    DWT_GetDeltaT(&pitch_dwt_cnt);
}

/**
 * @brief 重力前馈力矩 N*m
 * @note  模式 0(不做前馈)恒返回 0; 模式 1/2 返回 A*sin(theta)+B*cos(theta)+C
 */
static float PitchGravityFF(float angle)
{
#if (PITCH_GC_MODE == PITCH_GC_MODE_OFF)
    (void)angle;
    return 0.0f;
#else
    float ff = PITCH_GC_A * sinf(angle) + PITCH_GC_B * cosf(angle) + PITCH_GC_C;
    return float_constrain(ff, -PITCH_GC_LIMIT, PITCH_GC_LIMIT);
#endif
}

void PitchCtrlTask(const Shoot_Ctrl_Cmd_s *cmd)
{
    float dt = DWT_GetDeltaT(&pitch_dwt_cnt);

    /* 任务被阻塞过时, 防止一拍把目标/积分推过头(对应 C 板的 STA_DT_MAX) */
    if (dt > 0.01f)
        dt = 0.01f;

    if (pitch_motor == NULL || cmd == NULL)
        return;

    /* 遥控器离线: 零力矩, 不占着使能 */
    if (!cmd->pitch_enable)
    {
        PitchStop();
        return;
    }

    /* 电机掉线: 清掉连续在线计数, 停止 */
    if (!DaemonIsOnline(pitch_motor->daemon))
    {
        pitch_online_ticks = 0;
        PitchStop();
        return;
    }

    /* 启动保护: 连续在线够久才允许使能。
     * 开局 daemon 有约 50ms 的"假在线"(temp_count 初值 = reload_count),
     * 此时 measure.angle 还是 0; 等够 PITCH_STARTUP_TICKS(300ms) 就说明中间
     * 确实收到过真实反馈。这替代了之前"强制 temp_count=0"的做法 —— 那种做法会让
     * DMMotorTask 卡在"只发使能命令"的分支, 电机反而使能不上。 */
    if (pitch_online_ticks < PITCH_STARTUP_TICKS)
    {
        pitch_online_ticks++;
        PitchStop();
        return;
    }

    DMMotorEnable(pitch_motor);

#if (PITCH_GC_MODE == PITCH_GC_MODE_ONLY)
    /* 模式 2: 位置/速度环完全旁路, 只输出重力前馈(用实际角度)。
     * 目标不推进; pitch_armed 置 0 保证切回闭环时从当前角重新起步。 */
    pitch_armed = 0;
    pitch_torque_out = PitchGravityFF(pitch_motor->measure.angle);
    DMMotorSetRef(pitch_motor, pitch_torque_out);
    return;
#endif

    /* 首次/恢复: 目标锚定到当前实际角, 避免朝 0 位猛打 */
    if (!pitch_armed)
    {
        pitch_target = pitch_motor->measure.angle;
        OnlineTrajReset(&pitch_traj, pitch_target);
        pitch_armed = 1;
    }

    /* 摇杆增量积分. 回中(stick ~= 0)后目标保持不变.
     * 方向修正只加在这里, 闭环始终在编码器坐标系里(见 PITCH_DIR_SIGN 的注释) */
    pitch_target = PITCH_DIR_SIGN * (float)cmd->pitch_stick;
    pitch_target = float_constrain(pitch_target, PITCH_MIN_RAD, PITCH_MAX_RAD);

    /* 在线平滑: 每周期换目标, 输出 q/qd 连续 */
    OnlineTrajSetTarget(&pitch_traj, pitch_target);
    OnlineTrajUpdate(&pitch_traj, dt);

    {
        float angle = pitch_motor->measure.angle;
        float speed = pitch_motor->measure.speed;
        float speed_ref, err, s, torque, ff;

        /* 1) 位置 P: 速度参考 = 规划速度前馈 + Kp*(theta_ref - theta) */
        speed_ref = PIDCalculate(&pitch_angle_pid, angle, pitch_traj.q) + pitch_traj.qd;
        speed_ref = float_constrain(speed_ref, DM_V_MIN, DM_V_MAX);

        /* 2) STA: s 用边界层饱和, 积分项 z 限幅 */
        err = speed_ref - speed;
        s = float_constrain(err / PITCH_STA_PHI, -1.0f, 1.0f);

        if (PITCH_STA_K2 > 0.0f && dt > 0.0f)
        {
            pitch_sta_z += PITCH_STA_K2 * s * dt;
            pitch_sta_z = float_constrain(pitch_sta_z, -PITCH_STA_ZLIM, PITCH_STA_ZLIM);
        }

        torque = PITCH_STA_K1 * sqrtf(fabsf(err)) * s + pitch_sta_z;
        torque = float_constrain(torque, -PITCH_STA_OUT, PITCH_STA_OUT);

        /* 3) 重力前馈(模式 0 时恒为 0) */
        ff = PitchGravityFF(angle);
        torque += ff;

        /* 4) 最终限幅并下发(不乘方向: 力矩始终在编码器坐标系) */
        torque = float_constrain(torque, DM_T_MIN, DM_T_MAX);
        pitch_torque_out = torque;
        DMMotorSetRef(pitch_motor, torque);
    }
}

void PitchCtrlGetState(PitchCtrlState_s *out)
{
    if (out == NULL)
        return;

    if (pitch_motor == NULL)
    {
        memset(out, 0, sizeof(*out));
        return;
    }

    out->angle = pitch_motor->measure.angle;
    out->speed = pitch_motor->measure.speed;
    out->torque_fb = pitch_motor->measure.torque;
    out->torque_cmd = pitch_torque_out;
    out->temp_mos = pitch_motor->measure.temperature_MOS;
    out->temp_rotor = pitch_motor->measure.temperature_Rotor;
    out->enabled = (pitch_motor->stop_flag == MOTOR_ENALBED) ? 1u : 0u;
}
