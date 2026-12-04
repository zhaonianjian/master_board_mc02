# Pitch 轴控制移植 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在 `application/shoot/` 下新增一个自包含模块，实现 C 板 Pitch 控制链（摇杆积分 → 在线平滑 → 位置 P → STA → 重力前馈 → 力矩），并提供**一个函数**供 `ShootTask()` 每 5 ms 调用。

**Architecture:** 不修改共享的 DM 驱动。把 DM4310 配置成 `OPEN_LOOP`，此时 `DMMotorTask()` 不跑任何环，`DMMotorSetRef()` 写入的值原样作为 MIT 帧的力矩字段——等于白拿一个"力矩直通"通道。所有闭环都在新模块里自己算。

**Tech Stack:** STM32H723 + FreeRTOS，纯 C；复用现有 `trajectory_online.c`（OnlineTraj）、`controller.c`（PIDInstance）、`dmmotor.c`（CAN/MIT 帧）。

**Spec:** `docs/superpowers/specs/2026-11-27-pitch-control-port-design.md`

## Global Constraints

- 控制频率固定 **200 Hz（5 ms）**，由 `ShootTask()` 保证。
- `DM_MOTOR_CNT` 必须 **7 → 8**，否则第 8 个电机 `DMMotorInit()` 返回 `NULL`。
- Pitch 电机：**DM4310**、**hcan2**、`tx_id = 6`、方向宏 `PITCH_DIR_SIGN = +1.0f`（先按 +1，台架反了改 -1）。
- **不得修改** `modules/motor/DMmotor/dmmotor.c`。
- 力矩链路：`DMMotorSetRef()` → `motor_controller.pid_ref` → `DMMotorTask()` 的 `DMMotorSetTorque(motor, pid_ref)`。
- 所有新增代码放 `application/shoot/`；注释用中文，风格与 `shoot.c` 一致。
- 工作区已有大量未提交改动（`git status` 可见）：**只 `git add` 本计划列出的文件**，不要 `git add -A`。
- 若在 `master` 上提交，先建分支（`git checkout -b feat/pitch-ctrl`）。

## Review Focus

1. **摇杆回中后目标角继续漂移** —— 积分必须乘 `dt`；遥控器离线分支必须把 `pitch_stick` 清零。
2. **上电第一拍目标=0** —— 电机使能瞬间朝零位猛打。必须先锚定当前反馈角再闭环。
3. **掉线恢复后带着旧积分/旧目标猛冲** —— 停机分支必须复位 STA 的 `z`、位置环 `Iout`、以及 `pitch_armed`。
4. **力矩符号反了** —— `PITCH_DIR_SIGN` 与 MIT 力矩方向不符时电机会朝反方向跑。
5. **`DM_MOTOR_CNT` 没改** —— 电机注册失败只打一行 LOGERROR，`pitch_motor == NULL` 后整个模块静默空转。

---

### Task 1: 注册 Pitch 电机并接入构建

**Files:**
- Modify: `modules/motor/DMmotor/dmmotor.h:12`
- Create: `application/shoot/pitch_ctrl.h`
- Create: `application/shoot/pitch_ctrl.c`
- Modify: `Makefile:154`
- Modify: `application/shoot/shoot.c:615-708`（`ShootInit`）与 `application/shoot/shoot.c:713-721`（`ShootTask`）

**Interfaces:**
- Produces:
  - `void PitchCtrlInit(void);` —— 在 `ShootInit()` 末尾调用一次
  - `void PitchCtrlTask(const Shoot_Ctrl_Cmd_s *cmd);` —— 在 `ShootTask()` 每周期调用

- [ ] **Step 1: 改 `DM_MOTOR_CNT`**

`modules/motor/DMmotor/dmmotor.h:12`：

```c
#define DM_MOTOR_CNT 8
```

同时把上一行注释里的数量描述从"7"改成"8"（云台 6 + 拨盘 1 + Pitch 1）。

- [ ] **Step 2: 创建 `application/shoot/pitch_ctrl.h`**

```c
#ifndef PITCH_CTRL_H
#define PITCH_CTRL_H

#include "robot_def.h"

void PitchCtrlInit(void);
void PitchCtrlTask(const Shoot_Ctrl_Cmd_s *cmd);

#endif /* PITCH_CTRL_H */
```

- [ ] **Step 3: 创建 `application/shoot/pitch_ctrl.c`（骨架：只是安全停机）**

包含：配置宏、`pitch_motor` 静态指针、`PitchCtrlInit()` 注册电机、`PitchCtrlTask()` 只做空转/停机。

```c
#include "pitch_ctrl.h"

#include "dmmotor.h"
#include "daemon.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "user_lib.h"

#include <math.h>

/* ---------------- 电机 ---------------- */
#define PITCH_CAN        (&hcan2)
#define PITCH_TX_ID      6u
#define PITCH_DIR_SIGN   (+1.0f)   /* 台架发现方向反了改成 -1.0f */

/* 机械行程 rad(电机原始坐标系). 先放开到 DM 全量程, 确定实际行程后必须收窄 */
#define PITCH_MIN_RAD    (-12.5f)
#define PITCH_MAX_RAD    (12.5f)

static DMMotorInstance *pitch_motor;

void PitchCtrlInit(void)
{
    Motor_Init_Config_s cfg = {
        .can_init_config = {
            .can_handle = PITCH_CAN,
            .tx_id = PITCH_TX_ID,
        },
        .controller_param_init_config = {
            .Kp = 0.0f,   /* MIT 刚度 = 0, 纯力矩 */
            .Kd = 0.0f,   /* MIT 阻尼 = 0 */
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = OPEN_LOOP,
            .close_loop_type = OPEN_LOOP,   /* 两个环都不跑 → DMMotorSetRef 即力矩 */
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, /* DM 模块不处理, 方向用 DIR_SIGN */
        },
        .motor_type = DM4310,
    };

    pitch_motor = DMMotorInit(&cfg);
    if (pitch_motor == NULL)
        LOGERROR("[pitch] DM4310 init failed, check DM_MOTOR_CNT / tx_id");
}

void PitchCtrlTask(const Shoot_Ctrl_Cmd_s *cmd)
{
    if (pitch_motor == NULL)
        return;

    /* pitch_enable == 0(遥控器离线) 或电机掉线: 零力矩, 不要占着使能 */
    if (!cmd->pitch_enable || !DaemonIsOnline(pitch_motor->daemon))
    {
        DMMotorStop(pitch_motor);
        return;
    }

    DMMotorEnable(pitch_motor);
    /* 本任务阶段还不下发力矩, 力矩保持 0 */
    DMMotorSetRef(pitch_motor, 0.0f);
}
```

> 注意：`hcan2` 由 `bsp_can.h` 定义为 `hfdcan2`；`user_lib.h` 提供 `float_constrain`。

- [ ] **Step 4: Makefile 加入源文件**

`Makefile:154` 之后（`application/shoot/shoot.c \` 的下一行）插入：

```make
application/shoot/pitch_ctrl.c \
```

- [ ] **Step 5: 在 `ShootInit()` 末尾调用初始化**

`application/shoot/shoot.c`，`ShootResetState();`（当前第 707 行）之后加一行：

```c
    PitchCtrlInit();
```

并在文件顶部 include 区加 `#include "pitch_ctrl.h"`（与其它 `application/...` 的 include 放一起）。

- [ ] **Step 6: 在 `ShootTask()` 里调用控制函数**

`application/shoot/shoot.c`，`SubGetMessage`（当前第 718 行）之后、`if (!ShootAllOnline())`（当前第 721 行）**之前**插入：

```c
    /* Pitch 轴独立于发射系统健康状态: 放在 ShootAllOnline 检查之前,
     * 这样摩擦轮没插/掉线时 Pitch 仍然可以单独调试 */
    PitchCtrlTask(&shoot_cmd_recv);
```

- [ ] **Step 7: 构建**

命令行：`make -j8`
（本机命令行工具链可能不可用，改用 IDE 构建）

预期：**无 error、无新增 warning**。若出现 `undefined reference to PitchCtrl...`，检查 Makefile 是否漏加源文件。

- [ ] **Step 8: 台架确认电机已注册**

上电，用调试器看：

```
pitch_motor                 != NULL
DaemonIsOnline(pitch_motor->daemon) == 1
pitch_motor->motor_ctrl_type == DM_CTRL_TYPE_PosVel(0)
pitch_motor->stop_flag       == MOTOR_ENALBED(1)
```

预期：电机使能且**不转动**（力矩为 0）。
若 `pitch_motor == NULL`，先看 LOGERROR 是否提示 `DM_MOTOR_CNT`。

- [ ] **Step 9: Commit**

```bash
git add modules/motor/DMmotor/dmmotor.h application/shoot/pitch_ctrl.h application/shoot/pitch_ctrl.c application/shoot/shoot.c Makefile
git commit -m "feat(shoot): register pitch DM4310 and wire an empty control hook into ShootTask"
```

---

### Task 2: 命令通路（遥控器右竖直 → shoot_cmd）

**Files:**
- Modify: `application/robot_def.h:196-206`
- Modify: `application/cmd/robot_cmd.c:190-205`（初始化默认值）、`:518-528`（离线分支）、`:584-589`（在线分支末尾）

**Interfaces:**
- Consumes: 无
- Produces: `Shoot_Ctrl_Cmd_s` 新增两个字段：
  - `int16_t pitch_stick;` —— 右摇杆竖直原始值，约 ±660，已减偏置
  - `uint8_t pitch_enable;` —— 1 = 遥控器在线，允许 Pitch 控制

- [ ] **Step 1: 扩结构体**

`application/robot_def.h`，`Shoot_Ctrl_Cmd_s` 内、`float shoot_rate;` 之后加：

```c
    int16_t pitch_stick;  // 右摇杆竖直原始值(约 ±660), 由 robot_cmd 填
    uint8_t pitch_enable; // 1 = 遥控器在线, 允许 pitch 控制
```

- [ ] **Step 2: 初始化默认值**

`application/cmd/robot_cmd.c`，`RobotCMDInit()` 里 `shoot_cmd_send.shoot_rate = 0.0f;` 附近（约 204 行）加：

```c
    shoot_cmd_send.pitch_stick = 0;
    shoot_cmd_send.pitch_enable = 0;
```

- [ ] **Step 3: 离线分支清零**

`ShootCmdSet()` 的离线早退分支（`robot_cmd.c:522-528`）里，`return;` 之前加：

```c
        shoot_cmd_send.pitch_stick = 0;   /* 必须清零, 否则目标角会一直漂 */
        shoot_cmd_send.pitch_enable = 0;
```

- [ ] **Step 4: 在线分支填入摇杆**

`ShootCmdSet()` 末尾（`shoot_cmd_send.shoot_rate = SHOOT_BURST_RATE;` 之后）加：

```c
    shoot_cmd_send.pitch_stick = rc_data[TEMP].rc.rocker_r1; /* 右竖直 */
    shoot_cmd_send.pitch_enable = 1;
```

- [ ] **Step 5: 构建**

`make -j8` 或 IDE 构建。预期：无 error。

- [ ] **Step 6: 调试器确认**

调试器看 `shoot_cmd_recv.pitch_stick` 和 `pitch_enable`：

- 遥控器开、右摇杆上下推：`pitch_stick` 在 **约 -660 ~ +660** 变化，`pitch_enable == 1`
- 关掉遥控器电源：`pitch_enable == 0`，`pitch_stick == 0`

- [ ] **Step 7: Commit**

```bash
git add application/robot_def.h application/cmd/robot_cmd.c
git commit -m "feat(cmd): add pitch stick and enable fields to shoot command"
```

---

### Task 3: 目标角生成与参考平滑

**Files:**
- Modify: `application/shoot/pitch_ctrl.c`

**Interfaces:**
- Consumes: `Shoot_Ctrl_Cmd_s.pitch_stick` / `pitch_enable`（Task 2）
- Produces（模块内部状态，Task 4 使用）：
  - `static float pitch_target;` —— 摇杆积分出来的目标角 rad
  - `static OnlineTraj pitch_traj;` —— 平滑后的参考，取 `pitch_traj.q` / `pitch_traj.qd`

- [ ] **Step 1: 加参数宏**

在 `pitch_ctrl.c` 的宏区加：

```c
/* ---------------- 摇杆 -> 目标角 ---------------- */
/* 满杆(660)对应 1.32 rad/s: 0.002 rad/s 每 LSB, 与 C 板 0.00001rad/5ms 等价 */
#define PITCH_STICK_RAD_S_PER_LSB  0.002f

/* ---------------- 在线参考平滑 ---------------- */
#define PITCH_ONLINE_VMAX     8.0f    /* rad/s */
#define PITCH_ONLINE_AMAX     30.0f   /* rad/s^2 */
#define PITCH_ONLINE_JMAX     800.0f  /* rad/s^3 */
#define PITCH_ONLINE_KP       20.0f   /* 1/s */
#define PITCH_ONLINE_KV       40.0f   /* 1/s */
```

- [ ] **Step 2: 加状态与初始化**

在 `static DMMotorInstance *pitch_motor;` 下方加：

```c
static OnlineTraj pitch_traj;
static float pitch_target;      /* 摇杆积分出的目标角, rad */
static uint8_t pitch_armed;     /* 0 = 需要从当前反馈角重新锚定 */
static uint32_t pitch_dwt_cnt;  /* 本任务周期计时 */
```

`PitchCtrlInit()` 末尾加：

```c
    OnlineTrajInit(&pitch_traj, 0.0f,
                   PITCH_ONLINE_VMAX, PITCH_ONLINE_AMAX, PITCH_ONLINE_JMAX,
                   PITCH_ONLINE_KP, PITCH_ONLINE_KV);
    pitch_armed = 0;
    DWT_GetDeltaT(&pitch_dwt_cnt);   /* 清一次, 否则第一拍 dt 是开机以来的累计时间 */
```

顶部 include 加 `#include "trajectory_online.h"`。

- [ ] **Step 3: 在 `PitchCtrlTask()` 里实现目标与平滑**

把 Task 1 的 `PitchCtrlTask()` 改成（控制律留到 Task 4）：

```c
void PitchCtrlTask(const Shoot_Ctrl_Cmd_s *cmd)
{
    float dt = DWT_GetDeltaT(&pitch_dwt_cnt);

    if (pitch_motor == NULL)
        return;

    if (!cmd->pitch_enable || !DaemonIsOnline(pitch_motor->daemon))
    {
        DMMotorStop(pitch_motor);
        pitch_armed = 0;      /* 下次恢复时从当前角重新起步 */
        return;
    }

    DMMotorEnable(pitch_motor);

    /* 首次/恢复: 目标锚定到当前实际角, 避免朝 0 位猛打 */
    if (!pitch_armed)
    {
        pitch_target = pitch_motor->measure.angle;
        OnlineTrajReset(&pitch_traj, pitch_target);
        pitch_armed = 1;
    }

    /* 摇杆增量积分. 回中(stick≈0)后目标保持不变 */
    pitch_target += (float)cmd->pitch_stick * PITCH_STICK_RAD_S_PER_LSB * dt;
    pitch_target = float_constrain(pitch_target, PITCH_MIN_RAD, PITCH_MAX_RAD);

    /* 在线平滑: 每周期换目标, 输出 q/qd 连续 */
    OnlineTrajSetTarget(&pitch_traj, pitch_target);
    OnlineTrajUpdate(&pitch_traj, dt);

    /* Task 4 在这里接控制律 */
    DMMotorSetRef(pitch_motor, 0.0f);
}
```

- [ ] **Step 4: 修 Task 1 里"只停机"分支的重复**

确认 `PitchCtrlTask()` 只有一份定义（替换掉 Task 1 的版本），避免重复定义。

- [ ] **Step 5: 构建**

预期：无 error。

- [ ] **Step 6: 调试器确认**

推右摇杆向上/向下，观察：

```
pitch_target      随摇杆单调增减，满杆约 1.32 rad/s
pitch_traj.q      平滑跟随 pitch_target（滞后）
pitch_traj.qd     有界，不超过 8.0 rad/s
松杆后            pitch_target 停在原地不再变化
```

推动方向应与 `rocker_r1` 的正负一致（向上推时是否为正，取决于遥控器；记录结果供 Task 4 判断方向）。

- [ ] **Step 7: Commit**

```bash
git add application/shoot/pitch_ctrl.c
git commit -m "feat(pitch): integrate stick into a clamped target and smooth it with OnlineTraj"
```

---

### Task 4: 位置 P 环 + STA 速度内环 + 重力前馈

**Files:**
- Modify: `application/shoot/pitch_ctrl.c`

**Interfaces:**
- Consumes: `pitch_traj.q` / `pitch_traj.qd`、`pitch_motor->measure.angle` / `.speed`
- Produces: `DMMotorSetRef(pitch_motor, PITCH_DIR_SIGN * torque)` —— 力矩 N·m

- [ ] **Step 1: 加控制参数宏**

```c
/* ---------------- 位置 P 环 (输入 rad, 输出 rad/s) ---------------- */
#define PITCH_ANGLE_KP      20.0f
#define PITCH_ANGLE_KI      0.5f
#define PITCH_ANGLE_MAX     8.0f    /* 速度参考限幅 rad/s */

/* ---------------- STA 超螺旋速度内环 ---------------- */
/* ! C 板内环跑 1kHz, 本工程 200Hz, k1 先取 C 板的 30%, k2 先关 */
#define PITCH_STA_K1        0.3f
#define PITCH_STA_K2        0.0f
#define PITCH_STA_PHI       0.1f    /* 边界层 rad/s */
#define PITCH_STA_ZLIM      3.0f    /* 积分项限幅 N*m */
#define PITCH_STA_OUT       5.0f    /* 输出限幅 N*m, 留余量给前馈 */

/* ---------------- 重力前馈 A*sin+B*cos+C ---------------- */
/* 未辨识, 默认全 0(关闭). 辨识后填 A/B/C */
#define PITCH_GC_A          0.0f
#define PITCH_GC_B          0.0f
#define PITCH_GC_C          0.0f
#define PITCH_GC_LIMIT      3.0f
```

- [ ] **Step 2: 加状态与位置环初始化**

状态：

```c
static PIDInstance pitch_angle_pid;
static float pitch_sta_z;   /* STA 积分项 */
```

`PitchCtrlInit()` 里加：

```c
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
    pitch_sta_z = 0.0f;
```

顶部 include 加 `#include "controller.h"`。

- [ ] **Step 3: 停机分支复位控制器**

`pitch_enable == 0` / 掉线分支里，`pitch_armed = 0;` 之前加：

```c
        pitch_sta_z = 0.0f;
        pitch_angle_pid.Iout = 0.0f;
        pitch_angle_pid.Last_Err = 0.0f;
        pitch_angle_pid.Output = 0.0f;
```

- [ ] **Step 4: 实现控制律**

把 `PitchCtrlTask()` 末尾的 `DMMotorSetRef(pitch_motor, 0.0f);` 替换为：

```c
    {
        float angle = pitch_motor->measure.angle;
        float speed = pitch_motor->measure.speed;
        float speed_ref, err, s, torque, ff;

        /* 1) 位置 P: 速度参考 = 规划速度前馈 + Kp*(θr - θ) */
        speed_ref = PIDCalculate(&pitch_angle_pid, angle, pitch_traj.q) + pitch_traj.qd;
        speed_ref = float_constrain(speed_ref, DM_V_MIN, DM_V_MAX);

        /* 2) STA: s 用边界层饱和, 积分项 z 限幅 */
        err = speed_ref - speed;
        s = float_constrain(err / PITCH_STA_PHI, -1.0f, 1.0f);
        pitch_sta_z += PITCH_STA_K2 * s * dt;
        pitch_sta_z = float_constrain(pitch_sta_z, -PITCH_STA_ZLIM, PITCH_STA_ZLIM);
        torque = PITCH_STA_K1 * sqrtf(fabsf(err)) * s + pitch_sta_z;
        torque = float_constrain(torque, -PITCH_STA_OUT, PITCH_STA_OUT);

        /* 3) 重力前馈(默认 0) */
        ff = PITCH_GC_A * sinf(angle) + PITCH_GC_B * cosf(angle) + PITCH_GC_C;
        ff = float_constrain(ff, -PITCH_GC_LIMIT, PITCH_GC_LIMIT);
        torque += ff;

        /* 4) 最终限幅并下发 */
        torque = float_constrain(torque, DM_T_MIN, DM_T_MAX);
        DMMotorSetRef(pitch_motor, PITCH_DIR_SIGN * torque);
    }
```

- [ ] **Step 5: 构建**

预期：无 error、无 warning（特别注意 `sqrtf`/`sinf`/`fabsf` 需要 `#include <math.h>`，已在 Task 1 引入）。

- [ ] **Step 6: 台架验证**

1. **上电第一拍不动**：使能后 `pitch_target == measure.angle`，电机不运动
2. **点动**：推右摇杆，电机跟随；松杆后停住
3. **方向**：推杆方向与电机运动方向一致；反了就把 `PITCH_DIR_SIGN` 改成 `-1.0f`
4. **低速不抖**：`k2 = 0` 时确认无高频抖动；有抖先加大 `PITCH_STA_PHI`
5. **限位**：打到 `PITCH_MIN_RAD/MAX_RAD` 时停住

- [ ] **Step 7: 记录首次整定结果**

把实际有效的 `PITCH_STA_K1` / `PHI` / `DIR_SIGN` 写回宏默认值，并在 `shoot.md` 或本计划旁记录。

- [ ] **Step 8: Commit**

```bash
git add application/shoot/pitch_ctrl.c
git commit -m "feat(pitch): add position P loop, super-twisting speed loop and gravity feedforward"
```

---

### Task 5: 掉线/恢复行为与联调确认

**Files:**
- Modify: `application/shoot/pitch_ctrl.c`（仅在 Task 4 的行为不满足时）
- Modify: `application/shoot/shoot.md`（补充 Pitch 段落，可选）

**Interfaces:**
- Consumes: Task 1-4 的全部
- Produces: 无新接口，只验证行为

- [ ] **Step 1: 拔 CAN 线测试**

保持遥控器在线，运动过程中拔掉 hcan2 上 Pitch 电机的线。

预期：
- `DaemonIsOnline(pitch_motor->daemon)` 约 50 ms 后变 0
- 电机力矩归零（自由状态）
- 恢复插线后：`pitch_armed` 重新从当前角起步，**不出现猛打**

- [ ] **Step 2: 关遥控器测试**

关闭遥控器电源。

预期：
- `pitch_enable == 0`，`pitch_stick == 0`
- 电机停机
- 重新开遥控器后目标从当前角重新锚定

- [ ] **Step 3: 与发射系统解耦测试**

把摩擦轮 CAN 拔掉（让 `ShootAllOnline()` 返回 0）。

预期：`ShootTask()` 走 FAULT 分支 return，但 **Pitch 控制仍然正常**（因为调用点在 `ShootAllOnline()` 之前）。若 Pitch 也不动，检查调用点位置。

- [ ] **Step 4: 总线负载复核**

用 CAN 分析仪或调试器观察 hcan2：确认没有大量错误帧、`lost_cnt` 不持续增长。若负载问题明显，把 Pitch 挪到 hcan3（软件已就绪）。

- [ ] **Step 5: Commit（如有改动）**

```bash
git add application/shoot/pitch_ctrl.c application/shoot/shoot.md
git commit -m "fix(pitch): harden stop/resume behaviour after daemon or remote loss"
```

---

## Self-Review

- **Spec coverage**：注册(hcan2/tx6/DM4310) → Task 1；命令字段 → Task 2；OnlineTraj 替代 S 曲线 → Task 3；位置 P + STA + 前馈 → Task 4；安全(掉线/失能/限位/放回 ShootAllOnline 之前) → Task 1/3/4/5；CM_MOTOR_CNT、Makefile → Task 1。
- **类型一致性**：`PitchCtrlTask(const Shoot_Ctrl_Cmd_s *)` 在 Task 1 定义、Task 3/4 内逐步扩展，签名不变；`pitch_target`/`pitch_traj`/`pitch_armed`/`pitch_sta_z`/`pitch_angle_pid` 名字前后一致。
- **Review Focus 对应**：漂移→Task 2 Step 3 + Task 3 Step 3；上电猛打→Task 3 Step 3 + Task 4 Step 6；掉线猛冲→Task 3 Step 3 + Task 4 Step 3 + Task 5 Step 1；符号→Task 4 Step 6.3；宏未改→Task 1 Step 8。
- **比例**：计划约为规格的 2 倍，主要篇幅是配置值和算法，没有逐行复述代码。
