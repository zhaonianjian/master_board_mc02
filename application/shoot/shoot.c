/**
 * @file shoot.c
 * @brief 发射机构应用: 3x M3508 摩擦轮 + DM4340 拨盘
 *
 * 架构:
 *   robot_cmd 每 5 ms 把天地飞 ET08A 的 SA/SB/SC 与左摇杆映射成 shoot_cmd
 *   消息; 本应用只做状态机、电机给定和反馈, 不直接读遥控器, 也不 include
 *   其它应用。ShootTask() 挂在 RobotTask() (200 Hz / 5 ms)。
 *
 * 单位:
 *   - 拨盘: 输出轴 rad / rad/s。DM4340 反馈本身就是输出轴, 不需要减速比。
 *   - 摩擦轮: DJI 模块的 deg/s (转子侧)。
 *
 * ! 拨盘的 measure.angle 只在 [-12.5, 12.5] rad 内有效, 回绕周期是 25 rad
 *   而不是 2*pi。所有多圈角度必须走 LoaderAngleUpdate() 展开, 不能直接对
 *   measure.angle 累加目标。
 *
 * 设计文档: docs/superpowers/specs/2026-11-25-shoot-control-design.md
 */

#include "shoot.h"
#include "robot_def.h"
#include "pitch_ctrl.h"
#include "pitch_log.h"

#include "dji_motor.h"
#include "dmmotor.h"
#include "message_center.h"
#include "daemon.h"
#include "general_def.h"
#include "user_lib.h"
#include "bsp_log.h"

/* ---------------- 时间 / 拨盘参数 ---------------- */
#define SHOOT_TASK_PERIOD_MS 5u
#define SHOOT_TICK_MS(ms) ((uint16_t)((ms) / SHOOT_TASK_PERIOD_MS))

/* 一发 60 度(输出轴), 由 robot_def.h 的 ONE_BULLET_DELTA_ANGLE 换算成 rad */
#define SHOOT_ONE_BULLET_RAD ((float)ONE_BULLET_DELTA_ANGLE * DEGREE_2_RAD)

/* 拨盘物理正方向(喂弹方向). 台架发现拨盘朝退弹方向转就把这里改成 -1.0f。
 * ! DMMotorTask 不处理 motor_settings.motor_reverse_flag, 方向只能在这里修。 */
#define SHOOT_LOADER_DIR_SIGN (+1.0f) // 如果台架上发现拨盘方向反了, 改成 -1

#define SHOOT_DEADZONE_RAD (2.0f * DEGREE_2_RAD)
#define SHOOT_DEADZONE_CONFIRM_TICKS 2u
#define SHOOT_TIMEOUT_TICKS SHOOT_TICK_MS(400u)
#define SHOOT_ANGLE_KP 20.0f                          /* 输出 rad -> 输出 rad/s */
#define SHOOT_DIAL_VMAX_RAD_S (720.0f * DEGREE_2_RAD) /* 720 deg/s */

/* 卡弹检测 / 反转脱困 */
#define SHOOT_JAM_SPEED_RAD_S (60.0f * DEGREE_2_RAD)
#define SHOOT_JAM_TIME_TICKS SHOOT_TICK_MS(150u)
#define SHOOT_JAM_REVERSE_TICKS SHOOT_TICK_MS(300u)
#define SHOOT_JAM_REVERSE_RAD_S (240.0f * DEGREE_2_RAD)
#define SHOOT_MAX_JAM_RETRY 2u

/* ---------------- 摩擦轮参数 ---------------- */
#define SHOOT_FRICTION_CNT 3u
#define SHOOT_FRICTION_SPEED_DPS 30000.0f  /* 待标定 */
#define SHOOT_FRICTION_ACCEL_DPS2 60000.0f /* 5 ms 走 300 deg/s, 0.5 s 到 30000 */
#define SHOOT_FRICTION_READY_RATIO 0.8f
#define SHOOT_REQUIRE_FRICTION_READY 1

/* 摩擦轮电流突变确认(沿用参考工程阈值, 装弹后重标) */
#define SHOOT_CONFIRM_CURRENT_DELTA 800.0f
#define SHOOT_CONFIRM_TICKS 2u
#define SHOOT_CONFIRM_WARMUP_TICKS 2u
#define SHOOT_CURRENT_BASE_ALPHA 0.05f

/* ---------------- 热量 ---------------- */
#define SHOOT_HEAT_MARGIN 30u
#define SHOOT_HEAT_HYST 20u

/* ---------------- CAN / ID ---------------- */
#define SHOOT_DJI_CAN (&hcan2)
#define SHOOT_DM_CAN (&hcan2)
/* ! 达妙上位机需把拨盘电机 CAN ID 设为 4, MasterID 设为 0x14 */
#define SHOOT_LOADER_DM_ID 5u

/* DM 位置反馈的回绕周期: 25.0 rad (不是 2*pi) */
#define DM_ANGLE_SPAN (DM_P_MAX - DM_P_MIN)

typedef enum
{
    SHOOT_STATE_STOP = 0,
    SHOOT_STATE_READY,
    SHOOT_STATE_SINGLE,
    SHOOT_STATE_REVERSE,
    SHOOT_STATE_FAULT,
} shoot_state_e;

static DJIMotorInstance *friction[SHOOT_FRICTION_CNT];
static DMMotorInstance *loader, *pitch;

static Publisher_t *shoot_pub;
static Subscriber_t *shoot_sub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv;
static Shoot_Upload_Data_s shoot_feedback_data;


/* 三个摩擦轮的安装方向: 台架确认后改 MOTOR_DIRECTION_* */
static const Motor_Reverse_Flag_e friction_dir[SHOOT_FRICTION_CNT] = {
    MOTOR_DIRECTION_NORMAL,
    MOTOR_DIRECTION_REVERSE,
    MOTOR_DIRECTION_NORMAL,
};

static shoot_state_e shoot_state;
static uint8_t friction_on;
static uint8_t friction_ready;
static uint8_t heat_ok;

static uint8_t single_busy;
static uint8_t ball_confirmed;
static uint8_t confirm_ticks;
static uint8_t confirm_armed;
static uint16_t single_fire_count;

static float friction_speed_set;
static float current_base;

/* 拨盘连续角 */
static float loader_angle_cont;
static float loader_angle_last;
static uint8_t loader_angle_inited;

/* 单发 / 三连发 / 连发 / 卡弹反转 */
static uint8_t pending_shots;
static uint8_t continuous;
static uint8_t jam_retry;
static uint8_t deadzone_ticks;
static uint8_t reversing;
static uint16_t single_ticks;
static uint16_t reverse_ticks;
static uint16_t jam_ticks;
static uint16_t shot_cooldown_ticks;
static float single_target;
static loader_mode_e load_mode_last;

static float AbsF(float v)
{
    return (v >= 0.0f) ? v : -v;
}

/**
 * @brief 把 DM 的有限角反馈展开成连续角
 * @note  DM 反馈在 ±12.5 rad 回绕, 跨过时必须按 25 rad 修正, 否则连续角
 *        会一次跳约 18.8 rad, 单发目标跟着跳。
 */
static void LoaderAngleUpdate(void)
{
    float angle, delta;

    if (loader == NULL)
        return;

    angle = loader->measure.angle;

    // 在第一次读取拨盘电机角度时，直接把这个角度当作连续角的起点，并跳过增量计算。
    if (!loader_angle_inited)
    {
        loader_angle_cont = angle;
        loader_angle_last = angle;
        loader_angle_inited = 1;
        return;
    }
    // loader_angle_inited这个标志位上电后只会初始化一次，如果运行中拨盘电机掉线、重新上线，或编码器重新归零，loader_angle_cont 不会重新同步。如果担心这种情况，可以在 ShootAllOnline() 检测到掉线时把 loader_angle_inited 清 0，下次上线再重新对齐。
    if (!DaemonIsOnline(loader->daemon))
    {
        loader_angle_inited = 0;
    }

    delta = angle - loader_angle_last;
    if (delta > 0.5f * DM_ANGLE_SPAN)
        delta -= DM_ANGLE_SPAN;
    else if (delta < -0.5f * DM_ANGLE_SPAN)
        delta += DM_ANGLE_SPAN;

    loader_angle_cont += delta;
    loader_angle_last = angle;
}

/**
 * @brief 三个摩擦轮 + 拨盘是否全部在线
 */
static uint8_t ShootAllOnline(void)
{
    uint8_t i;

    if (loader == NULL)
        return 0;

    for (i = 0; i < SHOOT_FRICTION_CNT; i++)
    {
        if (friction[i] == NULL || !DaemonIsOnline(friction[i]->daemon))
            return 0;
    }

    return DaemonIsOnline(loader->daemon) ? 1u : 0u;
}

/**
 * @brief 直接零电流停机(急停/掉线)
 */
static void ShootStopAll(void)
{
    uint8_t i;

    for (i = 0; i < SHOOT_FRICTION_CNT; i++)
    {
        if (friction[i] != NULL)
        {
            DJIMotorSetRef(friction[i], 0.0f);
            DJIMotorStop(friction[i]);
        }
    }

    if (loader != NULL)
    {
        DMMotorSetRef(loader, 0.0f);
        DMMotorStop(loader);
    }
}

/**
 * @brief 清执行状态. 电机停机时调用, 恢复后从"就地待命"开始
 */
static void ShootResetState(void)
{
    single_busy = 0;
    ball_confirmed = 0;
    confirm_ticks = 0;
    confirm_armed = 0;
    current_base = 0.0f;
    friction_speed_set = 0.0f;
    loader_angle_inited = 0;

    pending_shots = 0;
    continuous = 0;
    jam_retry = 0;
    deadzone_ticks = 0;
    reversing = 0;
    single_ticks = 0;
    reverse_ticks = 0;
    jam_ticks = 0;
    shot_cooldown_ticks = 0;
    single_target = 0.0f;
    load_mode_last = LOAD_STOP;
}

/**
 * @brief 摩擦轮电流突变确认: 打出一发时三轮回流会同时抬高 作用：用三个摩擦轮的电流判断"这一发真的打出去了"。
 * @note  基线始终跟踪; 只在单发执行期间把 ball_confirmed 置 1
 */
static void ShootUpdateFrictionCurrent(void)
{
    float current = 0.0f;
    uint8_t i;

    for (i = 0; i < SHOOT_FRICTION_CNT; i++)
    {
        if (friction[i] != NULL)
            current += AbsF((float)friction[i]->measure.real_current);
    }
    current /= (float)SHOOT_FRICTION_CNT; // current:三个摩擦轮 real_current 绝对值的平均

    current_base += (current - current_base) * SHOOT_CURRENT_BASE_ALPHA;

    /* 消隐: 电流先回到基线附近才允许下一次确认。
     * 否则连发/三连发时上一发残留的电流尖峰会在新一发只转了十几度时
     * 又被当成"打出一发", 位置没到、弹也没出去。 */
    if (current <= current_base + SHOOT_CONFIRM_CURRENT_DELTA)
        confirm_armed = 1; // “武装” :“解除保险、准备就绪、可以触发了”。
                           // confirm_armed = 0 → 未武装：现在就算电流超过阈值，也不算数（因为这是上一发的残留，或者刚从待命进入单发，还没看清环境）confirm_armed = 1 → 已武装：环境干净了，从现在起再出现电流尖峰，就是真的打出弹了

    // 连续 N 拍超过阈值 → 计一个数；否则清零
    if (current > current_base + SHOOT_CONFIRM_CURRENT_DELTA)
    {
        if (confirm_ticks < 255u) // 饱和保护, 防 uint8 溢出回 0
            confirm_ticks++;
    }
    else
    {
        confirm_ticks = 0;
    }
    // 三个条件同时成立 → 认定打出
    if (single_busy && confirm_armed && (confirm_ticks >= SHOOT_CONFIRM_TICKS))
        ball_confirmed = 1;
}

/**
 * @brief 热量限制. heat_valid == 0 时完全关闭(台架默认)
 */
static void ShootUpdateHeat(void)
{
    if (!shoot_cmd_recv.heat_valid)
    {
        heat_ok = 1;
        return;
    }

    if (heat_ok)
    {
        if (shoot_cmd_recv.rest_heat < SHOOT_HEAT_MARGIN) // < 30  → 停火
            heat_ok = 0;
    }
    else
    {
        if (shoot_cmd_recv.rest_heat >= SHOOT_HEAT_MARGIN + SHOOT_HEAT_HYST) // >= 50 → 恢复
            heat_ok = 1;
    }
}

/**
 * @brief 弹速枚举 -> 摩擦轮目标转速(deg/s, 转子侧)
 * @note  三档暂用同一初值, 台架按实测弹道分别填
 */
static float ShootFrictionTargetDps(void)
{
    switch (shoot_cmd_recv.bullet_speed)
    {
    case SMALL_AMU_15:
    case SMALL_AMU_18:
    case SMALL_AMU_30:
    case BIG_AMU_16:
    case BIG_AMU_10:
    default:
        return SHOOT_FRICTION_SPEED_DPS;
    }
}

/**
 * @brief 摩擦轮速度斜坡 + 就绪判断  摩擦轮的开环速度控制，本身不做位置/角度控制——发射是靠拨盘把弹推到高速旋转的摩擦轮之间挤出去，摩擦轮只要"稳定转够快"就行。
 */
static void ShootFrictionControl(void)
{
    float target = friction_on ? ShootFrictionTargetDps() : 0.0f; // 目前ShootFrictionTargetDps()返回同一个 SHOOT_FRICTION_SPEED_DPS = 30000 deg/s
    float step = SHOOT_FRICTION_ACCEL_DPS2 * ((float)SHOOT_TASK_PERIOD_MS / 1000.0f);
    float diff = target - friction_speed_set;
    uint8_t ready = 1;
    uint8_t i;

    if (diff > step)
        diff = step;
    else if (diff < -step)
        diff = -step;
    friction_speed_set += diff;

    for (i = 0; i < SHOOT_FRICTION_CNT; i++)
    {
        if (friction[i] != NULL)
            DJIMotorSetRef(friction[i], friction_speed_set);
    }

    if (friction_on && target > 0.0f)
    {
        for (i = 0; i < SHOOT_FRICTION_CNT; i++)
        {
            if (friction[i] == NULL ||
                AbsF(friction[i]->measure.speed_aps) < SHOOT_FRICTION_READY_RATIO * target) // 任何一个轮子没到 80%，整体就不就绪
                ready = 0;
        }
        friction_ready = ready;
    }
    else
    {
        friction_ready = 0;
    }
}

/**
 * @brief 连发节拍: 两发之间至少间隔 1000/shoot_rate ms
 */
static uint16_t ShootShotIntervalTicks(void)
{
    if (shoot_cmd_recv.shoot_rate <= 0.0f)
        return 0;

    return (uint16_t)(1000.0f / shoot_cmd_recv.shoot_rate / (float)SHOOT_TASK_PERIOD_MS);
}

/**
 * @brief 开始一发: 以当前连续角为基准重新锚定一格
 */
static void ShootStartSingle(void)
{
    single_target = loader_angle_cont + SHOOT_LOADER_DIR_SIGN * SHOOT_ONE_BULLET_RAD;
    single_busy = 1;
    shoot_state = SHOOT_STATE_SINGLE;
    single_ticks = 0;
    deadzone_ticks = 0;
    confirm_ticks = 0;
    confirm_armed = 0;
    jam_ticks = 0;
    jam_retry = 0;
    reversing = 0;
    reverse_ticks = 0;
    ball_confirmed = 0;
}

/**
 * @brief 结束一发: 目标回锚到当前角, 残差不留在系统里
 */
static void ShootFinishSingle(void)
{
    single_busy = 0;
    shoot_state = SHOOT_STATE_READY;
    single_target = loader_angle_cont;
    single_ticks = 0;
    deadzone_ticks = 0;
    jam_ticks = 0;
    reverse_ticks = 0;
    jam_retry = 0;
    reversing = 0;
    ball_confirmed = 0;
    shot_cooldown_ticks = ShootShotIntervalTicks();
}

/**
 * @brief 拨盘状态机: 手动反转 / 单发执行 / 请求与连发节拍
 *
 * 坐标约定: 误差和速度都先在"喂弹方向"算, speed_feed >= 0 表示喂弹;
 * 需要反转时取负。下发前统一乘一次 SHOOT_LOADER_DIR_SIGN。
 */
static void ShootControlCycle(void)
{
    float speed_feed = 0.0f;
    float err_feed;

    /* 手动反转优先级最高, 电平有效 */
    if (shoot_cmd_recv.load_mode == LOAD_REVERSE)
    {
        if (shoot_state != SHOOT_STATE_REVERSE)
        {
            single_busy = 0;
            pending_shots = 0;
            continuous = 0;
            jam_retry = 0;
            deadzone_ticks = 0;
            confirm_ticks = 0;
            shot_cooldown_ticks = 0;
            reversing = 0;
            shoot_state = SHOOT_STATE_REVERSE;
        }
        load_mode_last = shoot_cmd_recv.load_mode;
        DMMotorSetRef(loader, SHOOT_LOADER_DIR_SIGN * -SHOOT_JAM_REVERSE_RAD_S);
        return;
    }

    /* 松开反转: 重新锚定, 回待命 */
    if (shoot_state == SHOOT_STATE_REVERSE)
    {
        single_target = loader_angle_cont;
        shoot_state = SHOOT_STATE_READY;
    }

    if (shot_cooldown_ticks > 0)
        shot_cooldown_ticks--;

    if (single_busy)
    {
        single_ticks++;
        err_feed = SHOOT_LOADER_DIR_SIGN * (single_target - loader_angle_cont);

        if (reversing)
        {
            /* 反转脱困中 */
            speed_feed = -SHOOT_JAM_REVERSE_RAD_S;
            reverse_ticks++;

            if (reverse_ticks >= SHOOT_JAM_REVERSE_TICKS)
            {
                reversing = 0;
                reverse_ticks = 0;
                jam_ticks = 0;
                deadzone_ticks = 0;
                confirm_ticks = 0;
                ball_confirmed = 0;

                if (jam_retry < SHOOT_MAX_JAM_RETRY)
                {
                    jam_retry++;
                    single_target = loader_angle_cont + SHOOT_LOADER_DIR_SIGN * SHOOT_ONE_BULLET_RAD;
                    /* 反转已经耗掉 300 ms; 重新给这次尝试一个完整的超时窗口,
                     * 否则 single_ticks 早已超过 SHOOT_TIMEOUT_TICKS, 下一拍
                     * 就会把重试的那一发直接中止。 */
                    single_ticks = 0;
                }
                else
                {
                    ShootFinishSingle();
                }
            }
        }
        else
        {
            /* 目标限幅一格: 反转退回超过一格时防止补转多发 */
            if (err_feed > 1.5f * SHOOT_ONE_BULLET_RAD)
            {
                single_target = loader_angle_cont + SHOOT_LOADER_DIR_SIGN * SHOOT_ONE_BULLET_RAD;
                err_feed = SHOOT_LOADER_DIR_SIGN * (single_target - loader_angle_cont);
            }

            /* 角度 P -> 速度, 不允许负值(过冲只停不反转) */
            speed_feed = err_feed * SHOOT_ANGLE_KP;
            if (speed_feed < 0.0f)
                speed_feed = 0.0f;
            if (speed_feed > SHOOT_DIAL_VMAX_RAD_S) // 真正的速度上限
                speed_feed = SHOOT_DIAL_VMAX_RAD_S;

            if (AbsF(err_feed) <= SHOOT_DEADZONE_RAD)
            {
                if (deadzone_ticks < 255u)
                    deadzone_ticks++;
            }
            else
            {
                deadzone_ticks = 0;
            }

            if (ball_confirmed && single_ticks >= SHOOT_CONFIRM_WARMUP_TICKS)
            {
                /* 电流确认已经打出一发 */
                if (single_fire_count < 0xFFFFu)
                    single_fire_count++;
                ShootFinishSingle();
            }
            else if (deadzone_ticks >= SHOOT_DEADZONE_CONFIRM_TICKS)
            {
                ShootFinishSingle();
            }
            else if (single_ticks >= SHOOT_TIMEOUT_TICKS)
            {
                ShootFinishSingle();
            }
            else if (speed_feed > 0.0f && AbsF(loader->measure.speed) < SHOOT_JAM_SPEED_RAD_S)
            {
                jam_ticks++;
                if (jam_ticks >= SHOOT_JAM_TIME_TICKS)
                {
                    reversing = 1;
                    reverse_ticks = 0;
                    jam_ticks = 0;
                    /* 退弹时的电流尖峰不算"打出一发" */
                    ball_confirmed = 0;
                    confirm_ticks = 0;
                }
            }
            else
            {
                jam_ticks = 0;
            }
        }
    }
    else
    {
        /* 空闲: 处理新请求与连发节拍。LOAD_STOP 不打断正在执行的一发 */
        if (shoot_cmd_recv.load_mode == LOAD_BURSTFIRE)
        {
            continuous = 1;
        }
        else if (shoot_cmd_recv.load_mode == LOAD_STOP)
        {
            /* 只停连发, 不再接新请求; 已经受理的三连发要按发数走完,
             * 否则 LOAD_3_BULLET 如果是一拍脉冲(下一拍就回到 LOAD_STOP),
             * 剩下的两发会被丢掉。 */
            continuous = 0;
        }

        if (shoot_cmd_recv.load_mode == LOAD_1_BULLET && load_mode_last != LOAD_1_BULLET)
            pending_shots = 1;
        else if (shoot_cmd_recv.load_mode == LOAD_3_BULLET && load_mode_last != LOAD_3_BULLET)
            pending_shots = 3;

        if (heat_ok && (!SHOOT_REQUIRE_FRICTION_READY || friction_ready))
        {
            if (pending_shots > 0)
            {
                pending_shots--;
                ShootStartSingle();
            }
            else if (continuous && shot_cooldown_ticks == 0)
            {
                ShootStartSingle();
            }
        }
    }

    load_mode_last = shoot_cmd_recv.load_mode;

    /* 刚结束的一发不要残留速度 */
    if (!single_busy)
        speed_feed = 0.0f;

    if (loader != NULL)
        DMMotorSetRef(loader, SHOOT_LOADER_DIR_SIGN * speed_feed);
}

/**
 * @brief 反馈: 每周期只发一次
 */
static void ShootPublishFeedback(void)
{
    shoot_feedback_data.state = (uint8_t)shoot_state;
    shoot_feedback_data.busy = single_busy;
    shoot_feedback_data.pending_shots = pending_shots;
    shoot_feedback_data.jam_retry = jam_retry;
    shoot_feedback_data.heat_blocked = (uint8_t)(heat_ok ? 0 : 1);
    shoot_feedback_data.friction_ready = friction_ready;
    shoot_feedback_data.single_fire_count = single_fire_count;
    shoot_feedback_data.loader_speed_rad_s = (loader != NULL) ? loader->measure.speed : 0.0f;
    shoot_feedback_data.loader_angle_rad = loader_angle_cont;

    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}

void ShootInit(void)
{
    uint8_t i;

    /* 摩擦轮: can2, ID 1/2/3, 速度环直接输出电流 */
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = SHOOT_DJI_CAN,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 0.5f,
                .Ki = 0.02f,
                .Kd = 0.0f,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 5000.0f,
                .MaxOut = 16000.0f,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M3508,
    };

    for (i = 0; i < SHOOT_FRICTION_CNT; i++)
    {
        friction_config.can_init_config.tx_id = i + 1;
        friction_config.controller_setting_init_config.motor_reverse_flag = friction_dir[i];
        friction[i] = DJIMotorInit(&friction_config);
    }

    /* 拨盘: DM4340, can2, ID 5。速度环的 PID 输出直接作为 MIT 帧的力矩(N*m),
     * MaxOut 不要超过 DM_T_MAX(18)。
     *
     * ! 达妙的速度反馈是 12 位量化的、且这里没有做任何滤波(对比 DJI 有
     *   SPEED_SMOOTH_COEF)。Kp 过大时, 零速附近的量化抖动会被放大成力矩纹波,
     *   表现为电机原地持续抖动。速度环 Kp 由 2.0 降到 1.0 验证该假设。 */
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = SHOOT_DM_CAN,
            .tx_id = SHOOT_LOADER_DM_ID,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 0.3f, /* 原值 2.0。输出在 ±MaxOut 间饱和振荡(继电器极限环),
                             * 降一半(2.0->1.0)无效, 需降一个数量级才退出饱和区  原因：|Err| > MaxOut / Kp 被削成 MaxOut */
                .Ki = 0.2f,
                .Kd = 0.0f,
                .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_Derivative_On_Measurement,
                .IntegralLimit = 5.0f,
                .MaxOut = 8.0f,
                .DeadBand = 0.1f,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, /* DM 模块不处理, 方向用 DIR_SIGN */
        },
        .motor_type = DM4340,
    };
    loader = DMMotorInit(&loader_config);
    if (loader == NULL)
        LOGERROR("[shoot] DM4340 loader init failed, check DM_MOTOR_CNT / tx_id");

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));

    /* 收不到命令时的安全默认值: 全部停机 */
    shoot_cmd_recv.shoot_mode = SHOOT_OFF;
    shoot_cmd_recv.load_mode = LOAD_STOP;
    shoot_cmd_recv.lid_mode = LID_CLOSE;
    shoot_cmd_recv.friction_mode = FRICTION_OFF;
    shoot_cmd_recv.bullet_speed = SMALL_AMU_15;
    shoot_cmd_recv.rest_heat = 0;
    shoot_cmd_recv.heat_valid = 0;
    shoot_cmd_recv.shoot_rate = 0.0f;

    shoot_state = SHOOT_STATE_STOP;
    friction_on = 0;
    friction_ready = 0;
    heat_ok = 1;
    single_fire_count = 0;
    loader_angle_cont = 0.0f;
    loader_angle_last = 0.0f;
    ShootResetState();

    PitchCtrlInit();
}

/**
 * @brief 发射任务, 在 RobotTask 中以 200Hz(5ms) 运行
 */
void ShootTask(void)
{
    uint8_t i;

    /* 收不到新消息时保留上一条命令(SubGetMessage 返回 0) */
    (void)SubGetMessage(shoot_sub, &shoot_cmd_recv);

    /* Pitch 轴独立于发射系统健康状态: 放在 ShootAllOnline 检查之前,
     * 这样摩擦轮没插/掉线时 Pitch 仍然可以单独调试 */
    PitchCtrlTask(&shoot_cmd_recv);

    /* 数据记录(100Hz, 内部二分频). 同样放在发射健康检查之前,
     * 这样发射系统掉线时仍能记录 Pitch 数据 */
    PitchLogTask();

    /* 掉线: 全部零电流, 状态回 FAULT, 恢复后自动回 READY */
    if (0) //! ShootAllOnline())
    {
        ShootStopAll();
        ShootResetState();
        shoot_state = SHOOT_STATE_FAULT;
        ShootPublishFeedback();
        return;
    }

    /* 急停: 由 robot_cmd 下发 SHOOT_OFF */
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        ShootStopAll();
        ShootResetState();
        shoot_state = SHOOT_STATE_STOP;
        ShootPublishFeedback();
        return;
    }

    for (i = 0; i < SHOOT_FRICTION_CNT; i++)
    {
        if (friction[i] != NULL)
            DJIMotorEnable(friction[i]);
    }
    DMMotorEnable(loader);

    if (shoot_state == SHOOT_STATE_STOP || shoot_state == SHOOT_STATE_FAULT)
        shoot_state = SHOOT_STATE_READY;

    LoaderAngleUpdate();
    ShootUpdateFrictionCurrent();
    ShootUpdateHeat();

    friction_on = (shoot_cmd_recv.friction_mode == FRICTION_ON) ? 1u : 0u;
    ShootFrictionControl();

    ShootControlCycle();

    ShootPublishFeedback();
}
