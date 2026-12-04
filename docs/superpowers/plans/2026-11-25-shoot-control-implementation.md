# 发射机构控制实现计划（DM4340 拨盘 + 3×M3508 摩擦轮）

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在 `basic_framework_mc02_shoot_new` 中落地可用发射控制：`robot_cmd` 把天地飞 ET08A 映射成 `shoot_cmd`，`shoot.c` 用 DM4340 速度环 + 应用层角度环执行单发/连发/反转/卡弹恢复，3×M3508 摩擦轮走速度环。

**Architecture:** 输入与执行分离。`robot_cmd.c` 每 5 ms 读遥控器、产出 `Shoot_Ctrl_Cmd_s` 并通过消息中心发布；`shoot.c` 只做状态机、电机给定与反馈，不 include 其他应用；`robot.c` 负责调用 `ShootInit()/ShootTask()`。

**Tech Stack:** STM32H723VGTx / FreeRTOS / 本工程 `modules/motor`（DJImotor、DMMotor）、`modules/message_center`、`modules/remote`。

**Spec:** `docs/superpowers/specs/2026-11-25-shoot-control-design.md`

## Global Constraints

- 构建命令（Git Bash）：`PATH="/d/msys2/ucrt64/bin:$PATH" make -j16`。ucrt64 必须排在 PATH 最前，否则 cc1 以 127 静默退出；判定标准是 `echo $?` 为 0。
- 应用之间不互相 include，不跨应用引用全局变量；`shoot.c` 只能依赖 `modules/`。
- `RobotTask()` 周期 5 ms；`ShootTask()` 每周期最多发布一次 `shoot_feed`。
- 单位：拨盘一律用**输出轴 rad / rad/s**（DM4340 反馈即输出轴）；摩擦轮用 DJI 模块的 **deg/s**（转子侧）。
- 拨盘反馈的 `measure.angle` 在 ±12.5 rad 回绕（周期 25 rad），所有多圈角度必须走连续角展开，禁止直接对 `measure.angle` 做目标累加。
- `heat_valid == 0` 时不限制热量（本次台架默认）。
- 新参数全部写成宏并标注"待标定"；不要动 `REDUCTION_RATIO_LOADER` 的数值（DM4340 不使用它）。
- 用户未要求 git 提交，本计划**不包含 commit 步骤**；如需每任务提交请先告知。

## Review Focus

- **DM 角度跨 ±12.5 rad 回绕**：连续角连续、单发目标不跳变。
- **连发中途松开关**：当前一发走完，不再推进下一发。
- **卡弹反转后重新锚定**：反转结束只补一格，不能多喂一发。
- **电机掉线再恢复**：输出 0、清 busy，恢复后回 READY，不残留旧目标。
- **摩擦轮未就绪 / 三轮回流确认**：拒绝新请求而不是卡死或误判。
- **hcan2 上 4 个电机的 ID / 负载**：M3508 ID 1/2/3 与 DM4340 ID 4 不冲突。

---

### Task 1: 公共协议与 DM 电机数量

**Files:**
- Modify: `application/robot_def.h:36-39`（发射参数宏）
- Modify: `application/robot_def.h:196-205`（`Shoot_Ctrl_Cmd_s`）
- Modify: `application/robot_def.h:232-236`（`Shoot_Upload_Data_s`）
- Modify: `modules/motor/DMmotor/dmmotor.h:11`（`DM_MOTOR_CNT`）

**Interfaces:**
- Produces: `Shoot_Ctrl_Cmd_s.heat_valid`；`Shoot_Upload_Data_s` 的
  `state/busy/pending_shots/jam_retry/heat_blocked/friction_ready/single_fire_count/loader_speed_rad_s/loader_angle_rad`；
  `DM_MOTOR_CNT == 7`。Task 2、Task 4 依赖这些名字。

- [ ] **Step 1: 修改发射参数宏**

`ONE_BULLET_DELTA_ANGLE` 由 36 改为 **60**（输出轴角度，一发 60°），`NUM_PER_CIRCLE` 由 10 改为 **6**；`REDUCTION_RATIO_LOADER` 数值保留 49，注释改为"仅 DJI 拨盘使用，DM4340 为输出轴直驱，不使用本宏"。

- [ ] **Step 2: 扩展 `Shoot_Ctrl_Cmd_s`**

在 `uint8_t rest_heat;` 之后加 `uint8_t heat_valid; /* 1 = rest_heat 有效；0 = 关闭热量限制 */`。

- [ ] **Step 3: 填充 `Shoot_Upload_Data_s`**

```c
typedef struct
{
    uint8_t state;            /* 0 stop / 1 ready / 2 single / 3 reverse / 4 fault */
    uint8_t busy;             /* 正在执行一发 */
    uint8_t pending_shots;    /* 三连发剩余发数 */
    uint8_t jam_retry;        /* 本发卡弹重试次数 */
    uint8_t heat_blocked;     /* 1 = 热量不足, 拒绝新请求 */
    uint8_t friction_ready;   /* 1 = 三个摩擦轮都到速 */
    uint16_t single_fire_count; /* 电流确认的累计出弹数(Task 2 递增) */
    float loader_speed_rad_s; /* 拨盘输出轴角速度 */
    float loader_angle_rad;   /* 展开后的拨盘连续角 */
} Shoot_Upload_Data_s;
```

- [ ] **Step 4: `DM_MOTOR_CNT` 6 → 7**

云台已注册 6 个 DM（3×DM4340 + DM4310×2 + DM3507），拨盘再加 1 个，否则 `DMMotorInit()` 返回 NULL。

- [ ] **Step 5: 构建验证**

Run: `PATH="/d/msys2/ucrt64/bin:$PATH" make -j16; echo "make=$?"`
Expected: `make=0`，无 error。

---

### Task 2: 重写 `shoot.c` 的电机层、角度展开与安全底座

**Files:**
- Modify: `application/shoot/shoot.c`（整文件重写；`shoot.h` 不变）
- Test: 构建 + 静态检查（见 Step 6）

**Interfaces:**
- Consumes: Task 1 的结构体与宏；`dji_motor.h`、`dmmotor.h`、`daemon.h`、`message_center.h`、`general_def.h`、`user_lib.h`。
- Produces（文件内 static，Task 3 直接使用）：`shoot_state`、`loader_angle_cont`、`friction_speed_set`、`friction_on`、`friction_ready`、`heat_ok`、`LoaderAngleUpdate()`、`ShootAllOnline()`、`ShootStopAll()`、`ShootResetState()`、`ShootUpdateFrictionCurrent()`、`ShootUpdateHeat()`、`ShootFrictionControl()`、`ShootPublishFeedback()`。

- [ ] **Step 1: 写文件头与参数宏**

保留文件头注释；`#include "shoot.h"`、`"robot_def.h"`、`"dji_motor.h"`、`"dmmotor.h"`、`"message_center.h"`、`"daemon.h"`、`"general_def.h"`、`"user_lib.h"`、`"bsp_log.h"`。

宏（值全部照抄）：

```c
#define SHOOT_TASK_PERIOD_MS 5u
#define SHOOT_TICK_MS(ms) ((uint16_t)((ms) / SHOOT_TASK_PERIOD_MS))

#define SHOOT_ONE_BULLET_RAD ((float)ONE_BULLET_DELTA_ANGLE * DEGREE_2_RAD) /* 60 deg */
#define SHOOT_LOADER_DIR_SIGN (+1.0f)  /* 拨盘物理正方向, 台架若反转改 -1 */

#define SHOOT_DEADZONE_RAD (2.0f * DEGREE_2_RAD)
#define SHOOT_DEADZONE_CONFIRM_TICKS 2u
#define SHOOT_TIMEOUT_TICKS SHOOT_TICK_MS(400u)
#define SHOOT_ANGLE_KP 60.0f
#define SHOOT_DIAL_VMAX_RAD_S (720.0f * DEGREE_2_RAD)

#define SHOOT_JAM_SPEED_RAD_S (60.0f * DEGREE_2_RAD)
#define SHOOT_JAM_TIME_TICKS SHOOT_TICK_MS(150u)
#define SHOOT_JAM_REVERSE_TICKS SHOOT_TICK_MS(300u)
#define SHOOT_JAM_REVERSE_RAD_S (240.0f * DEGREE_2_RAD)
#define SHOOT_MAX_JAM_RETRY 2u

#define SHOOT_FRICTION_CNT 3u
#define SHOOT_FRICTION_SPEED_DPS 30000.0f
#define SHOOT_FRICTION_ACCEL_DPS2 60000.0f
#define SHOOT_FRICTION_READY_RATIO 0.8f
#define SHOOT_REQUIRE_FRICTION_READY 1

#define SHOOT_CONFIRM_CURRENT_DELTA 800.0f
#define SHOOT_CONFIRM_TICKS 2u
#define SHOOT_CONFIRM_WARMUP_TICKS 2u
#define SHOOT_CURRENT_BASE_ALPHA 0.05f

#define SHOOT_HEAT_MARGIN 30u
#define SHOOT_HEAT_HYST 20u

#define SHOOT_DJI_CAN (&hcan2)
#define SHOOT_DM_CAN  (&hcan2)
#define SHOOT_LOADER_DM_ID 4u /* ! 达妙上位机需设 CAN ID=4, MasterID=0x14 */
```

- [ ] **Step 2: 实例、状态与常量数组**

```c
static DJIMotorInstance *friction[SHOOT_FRICTION_CNT];
static DMMotorInstance *loader;

static Publisher_t *shoot_pub;
static Subscriber_t *shoot_sub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv;
static Shoot_Upload_Data_s shoot_feedback_data;

typedef enum
{
    SHOOT_STATE_STOP = 0,
    SHOOT_STATE_READY,
    SHOOT_STATE_SINGLE,
    SHOOT_STATE_REVERSE,
    SHOOT_STATE_FAULT,
} shoot_state_e;

static shoot_state_e shoot_state;
static uint8_t friction_on, friction_ready, heat_ok;
static uint8_t single_busy, reversing, ball_confirmed;
static uint8_t pending_shots, continuous, jam_retry;
static uint8_t deadzone_ticks, confirm_ticks;
static uint16_t single_ticks, reverse_ticks, jam_ticks, shot_cooldown_ticks;
static uint16_t single_fire_count;
static float single_target, friction_speed_set, current_base;
static float loader_angle_cont, loader_angle_last;
static uint8_t loader_angle_inited;
static loader_mode_e load_mode_last;

/* 摩擦轮安装方向: 1/2/3 号; 台架确认后改 MOTOR_DIRECTION_* */
static const Motor_Reverse_Flag_e friction_dir[SHOOT_FRICTION_CNT] = {
    MOTOR_DIRECTION_NORMAL,
    MOTOR_DIRECTION_REVERSE,
    MOTOR_DIRECTION_NORMAL,
};
```

- [ ] **Step 3: 写 `ShootInit()`**

- 3 个 M3508：`SHOOT_DJI_CAN`，`tx_id = i + 1`，`motor_type = M3508`，`close_loop_type = SPEED_LOOP`、`outer_loop_type = SPEED_LOOP`，速度 PID `Kp=0.5f, Ki=0.02f, Kd=0`、`Improve = PID_Integral_Limit`、`IntegralLimit=5000`、`MaxOut=16000`；每个轮用 `friction_dir[i]` 设置 `motor_reverse_flag`。
- 拨盘：`SHOOT_DM_CAN`、`tx_id = SHOOT_LOADER_DM_ID`、`motor_type = DM4340`、`outer_loop_type = SPEED_LOOP`、`close_loop_type = SPEED_LOOP`、`motor_reverse_flag = MOTOR_DIRECTION_NORMAL`；速度 PID `Kp=2.0f, Ki=0.2f, Kd=0`、`Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_Derivative_On_Measurement`、`IntegralLimit=5.0f`、`MaxOut=8.0f`、`DeadBand=0.001f`。`loader == NULL` 时 `LOGERROR`。
- 消息：`shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));`、`shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));`
- 默认命令：`shoot_mode = SHOOT_OFF`、`load_mode = LOAD_STOP`、`friction_mode = FRICTION_OFF`、`bullet_speed = SMALL_AMU_15`、`heat_valid = 0`、`shoot_rate = 0`。
- 调 `ShootResetState()`，`shoot_state = SHOOT_STATE_STOP`。

- [ ] **Step 4: 写基础函数**

```c
static float AbsF(float v);                 /* v >= 0 ? v : -v, 避免用 controller.h 的整数 abs */
static void LoaderAngleUpdate(void);        /* 用 DM_ANGLE_SPAN=(DM_P_MAX-DM_P_MIN)=25rad 展开 */
static uint8_t ShootAllOnline(void);        /* 3 个摩擦轮 daemon + loader daemon 全部在线 */
static void ShootStopAll(void);             /* 参考值 0 + DJIMotorStop/DMMotorStop 全部 */
static void ShootResetState(void);          /* 清 busy/pending/continuous/卡弹/确认/连续角初始化标志 */
static void ShootUpdateFrictionCurrent(void);/* 三轮回流平均 -> 基线 + 确认脉冲 ball_confirmed */
static void ShootUpdateHeat(void);          /* heat_valid 时按 MARGIN/HYST 更新 heat_ok */
static float ShootFrictionTargetDps(void);  /* bullet_speed -> 30000 deg/s (三档暂同值) */
static void ShootFrictionControl(void);     /* 目标 0 或 30000, 每周期 ±ACCEL*0.005 斜坡 */
static void ShootPublishFeedback(void);     /* state/busy/pending/jam_retry/heat/friction_ready/... */
```

关键实现点：
- `LoaderAngleUpdate()` 首次把 `loader_angle_cont = loader_angle_last = measure.angle`；之后 `delta = angle - loader_angle_last`，`|delta| > 12.5` 时 ±25 修正，再累加。
- `ShootUpdateFrictionCurrent()`：`I = (Σ|real_current|)/3`；`current_base += (I - current_base) * 0.05`；`I > current_base + 800` 连续 2 拍 → `ball_confirmed = 1`；每拍结束时由调用方把 `ball_confirmed` 用掉后清零。
- `ShootFrictionControl()`：斜坡 step = `60000.0f * 0.005f`；`friction_on` 时目标 `ShootFrictionTargetDps()`，否则 0；对 3 轮写同一 `friction_speed_set`。`friction_ready = friction_on && 每轮 |speed_aps| >= 0.8 * target`。

- [ ] **Step 5: 先写一个只做安全的 `ShootTask()` 骨架**

每周期顺序：`(void)SubGetMessage(shoot_sub, &shoot_cmd_recv);` → 若 `!ShootAllOnline()` 或 `shoot_mode == SHOOT_OFF`，`ShootStopAll(); ShootResetState(); state = FAULT/STOP; ShootPublishFeedback(); return;` → 否则使能 3 个 DJI 与 `DMMotorEnable(loader)`，`LoaderAngleUpdate(); ShootUpdateFrictionCurrent(); ShootUpdateHeat(); ShootFrictionControl();` → `ShootPublishFeedback();`。此时 Task 3 再插入拨盘状态机。

- [ ] **Step 6: 构建与静态检查**

Run: `PATH="/d/msys2/ucrt64/bin:$PATH" make -j16; echo "make=$?"`
Expected: `make=0`。

Run: `grep -n "ONE_BULLET_DELTA_ANGLE" application/shoot/shoot.c`
Expected: 只出现在 `SHOOT_ONE_BULLET_RAD` 的换算里，没有直接加到电机给定上的用法。

---

### Task 3: `shoot.c` 单发 / 连发 / 卡弹 / 反转状态机

**Files:**
- Modify: `application/shoot/shoot.c`（在 Task 2 的 `ShootTask()` 中接入）
- Test: 构建 + 静态检查

**Interfaces:**
- Consumes: Task 2 的全部 static 状态与函数。
- Produces: `ShootStartSingle()`、`ShootFinishSingle()`、`ShootControlCycle()`；`shoot_state` 取值与 `Shoot_Upload_Data_s.state` 对齐。

- [ ] **Step 1: 写 `ShootStartSingle()` / `ShootFinishSingle()`**

> 坐标约定：`loader_angle_cont` 是电机反馈方向的连续角；`SHOOT_LOADER_DIR_SIGN` 表示"喂弹方向"在该坐标下的符号。所有误差与速度都先在**喂弹方向坐标**里算（`err_feed = DIR_SIGN * (target - angle)`，`speed_feed >= 0`），最后再乘一次 `DIR_SIGN` 下发，避免 DIR_SIGN = -1 时目标角方向和速度方向打架。

```c
static void ShootStartSingle(void)
{
    single_target = loader_angle_cont + SHOOT_LOADER_DIR_SIGN * SHOOT_ONE_BULLET_RAD;
    single_busy = 1;
    shoot_state = SHOOT_STATE_SINGLE;
    single_ticks = 0;
    deadzone_ticks = 0;
    confirm_ticks = 0;
    jam_ticks = 0;
    jam_retry = 0;
    reversing = 0;
    reverse_ticks = 0;
    ball_confirmed = 0;
}
```

`ShootFinishSingle()`：`single_busy = 0; shoot_state = SHOOT_STATE_READY; single_target = loader_angle_cont;` 清 `deadzone_ticks/single_ticks/jam_ticks/reverse_ticks/jam_retry/reversing/ball_confirmed`，并按 `shoot_cmd_recv.shoot_rate` 设 `shot_cooldown_ticks = (uint16_t)(1000.0f / rate / 5.0f)`（rate ≤ 0 时为 0）。

- [ ] **Step 2: 写单发执行（`ShootControlCycle()` 内）**

先算 `loader_ref_out`（输出轴 rad/s，正值 = 喂弹方向）：

1. `err_feed = SHOOT_LOADER_DIR_SIGN * (single_target - loader_angle_cont);`
2. 限幅一格：`err_feed > 1.5f * SHOOT_ONE_BULLET_RAD` 时 `single_target = loader_angle_cont + SHOOT_LOADER_DIR_SIGN * SHOOT_ONE_BULLET_RAD;` 并重算 `err_feed`（反转后退回超过一格时，防止补转多发）。
3. 反转中：`speed_feed = -SHOOT_JAM_REVERSE_RAD_S`，`reverse_ticks++`；到达 `SHOOT_JAM_REVERSE_TICKS` 后 `jam_retry++`：超过 `SHOOT_MAX_JAM_RETRY` → `ShootFinishSingle()`，否则 `single_target = loader_angle_cont + SHOOT_LOADER_DIR_SIGN * SHOOT_ONE_BULLET_RAD; reversing = 0;`。
4. 非反转：`speed_feed = clamp(err_feed * 60.0f, 0, SHOOT_DIAL_VMAX_RAD_S)`（**不允许负值**）。
5. 到位：`|err_feed| <= 2°` 连续 2 拍 → `ShootFinishSingle()`。
6. 确认：`ball_confirmed && single_ticks >= SHOOT_CONFIRM_WARMUP_TICKS` → `ShootFinishSingle()`。
7. 超时：`single_ticks >= SHOOT_TIMEOUT_TICKS` 且不在反转 → `ShootFinishSingle()`。
8. 卡弹：非反转、`speed_feed > 0`、`|loader->measure.speed| < 60°/s` 连续 `SHOOT_JAM_TIME_TICKS` → `reversing = 1; reverse_ticks = 0;`；速度恢复则 `jam_ticks = 0`。

- [ ] **Step 3: 写请求处理与连发节拍**

在 `!single_busy && shoot_state != REVERSE/FAULT` 时：

- 每拍递减 `shot_cooldown_ticks`（>0 时）。
- `LOAD_1_BULLET` 上升沿 → `pending_shots = 1;`
- `LOAD_3_BULLET` 上升沿 → `pending_shots = 3;`
- `LOAD_BURSTFIRE` 电平 → `continuous = 1;`
- `LOAD_STOP` → `continuous = 0; pending_shots = 0;`（**不打断正在执行的一发**）
- 启动条件：`heat_ok` 且（`SHOOT_REQUIRE_FRICTION_READY == 0` 或 `friction_ready`）；有 `pending_shots` 时立即启动并自减；否则 `continuous && shot_cooldown_ticks == 0` 时启动。
- 用 `load_mode_last` 保存上一拍模式做上升沿。

- [ ] **Step 4: 手动反转**

`LOAD_REVERSE` 为电平：
- 进入：若不在 REVERSE，清单发/连发/卡弹计数，`shoot_state = SHOOT_STATE_REVERSE`。
- 反转中：`speed_feed = -SHOOT_JAM_REVERSE_RAD_S`（喂弹方向坐标的负值），摩擦轮仍按 `friction_on`。
- 退出沿：`single_target = loader_angle_cont; shoot_state = SHOOT_STATE_READY;`

优先级：手动反转 > 单发/连发。

- [ ] **Step 5: 下发与收尾**

- 每周期先令 `speed_feed = 0`，由上面的分支写入；最后 `DMMotorSetRef(loader, SHOOT_LOADER_DIR_SIGN * speed_feed);`（每周期都写，含 0）
- 若 `ball_confirmed` 且在 SINGLE/BURST，`single_fire_count++`；随后清 `ball_confirmed`。
- `ShootFrictionControl()`、`ShootPublishFeedback()` 每周期各一次。

- [ ] **Step 6: 构建与静态检查**

Run: `PATH="/d/msys2/ucrt64/bin:$PATH" make -j16; echo "make=$?"`
Expected: `make=0`。

Run: `grep -n "DMMotorSetRef\|DJIMotorSetRef" application/shoot/shoot.c`
Expected: `DMMotorSetRef` 只有一处（拨盘）、`DJIMotorSetRef` 只在摩擦轮循环里。

---

### Task 4: `robot.c` 接线

**Files:**
- Modify: `application/robot.c:32-35`、`application/robot.c:49-52`

**Interfaces:**
- Consumes: `shoot.h` 的 `ShootInit()/ShootTask()`。

- [ ] **Step 1: 初始化顺序**

在 `GimbalInit();` 之后加 `ShootInit();`（DM 电机注册顺序无关，但保持在 gimbal 之后）。

- [ ] **Step 2: 任务顺序**

在 `GimbalTask();` 之后加 `ShootTask();`，保证同一 5 ms 周期内先 `RobotCMDTask()` 发布 `shoot_cmd`、再 `ShootTask()` 消费。

- [ ] **Step 3: 构建验证**

Run: `PATH="/d/msys2/ucrt64/bin:$PATH" make -j16; echo "make=$?"`
Expected: `make=0`。

---

### Task 5: `robot_cmd.c` 天地飞映射与消息发布

**Files:**
- Modify: `application/cmd/robot_cmd.c:51-54`（取消注释并补默认值）
- Modify: `application/cmd/robot_cmd.c:178-221`（`RobotCMDInit` 注册）
- Modify: `application/cmd/robot_cmd.c` 新增 `ShootCmdSet()` 与常量
- Modify: `application/cmd/robot_cmd.c:726-732`（`RobotCMDTask` 末尾调用与发布）

**Interfaces:**
- Consumes: `robot_def.h` 的 `Shoot_Ctrl_Cmd_s` / `Shoot_Upload_Data_s`；`remote_control.h` 的 `rc_data[TEMP].rc.switch_SA/SB/SC`、`rocker_l1`、`RemoteControlIsOnline()`。
- Produces: 每 5 ms 一条 `shoot_cmd`；同时订阅 `shoot_feed`。

- [ ] **Step 1: 常量与静态变量**

```c
#define SHOOT_BURST_RATE 6.0f          /* 发/秒, 待标定 */
#define SHOOT_SINGLE_STICK_TRIGGER 600
#define SHOOT_SINGLE_STICK_RELEASE 300
#define SHOOT_SINGLE_DEBOUNCE_TICKS 2  /* 10 ms */

static uint8_t shoot_sb_mid_cnt;
static uint8_t shoot_stick_armed;
```

- [ ] **Step 2: `ShootCmdSet()` 映射**

- `rc_data == NULL` 或 `!RemoteControlIsOnline()` → `shoot_cmd_send.shoot_mode = SHOOT_OFF`，其余保持安全值后返回。
- `shoot_mode = (robot_state == ROBOT_READY) ? SHOOT_ON : SHOOT_OFF;`（含急停联动；INIT 阶段也不使能）。
- 摩擦轮：SA 上 → `FRICTION_ON`；SA 下 → `FRICTION_OFF`；SA 中 → 保持上一次。
- SB 中档连续 `SHOOT_SINGLE_DEBOUNCE_TICKS` 拍才算中档；SC 下档 → `LOAD_REVERSE`（最高优先级，且把摇杆回中后才重新待命）。
- SB 上档 → `LOAD_BURSTFIRE`。
- SB 中档且 `rocker_l1 > 600` 且已待命 → 本拍发 `LOAD_1_BULLET`，然后解除待命；`rocker_l1 < 300` 才重新待命。
- 其余（SB 下档/未触发）→ `LOAD_STOP`。
- `rest_heat = 0; heat_valid = 0; shoot_rate = SHOOT_BURST_RATE; bullet_speed = SMALL_AMU_15; lid_mode = LID_CLOSE;`

- [ ] **Step 3: 注册与默认值**

`RobotCMDInit()` 中：`shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));`、`shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));`，并对 `shoot_cmd_send` 先填一份 `SHOOT_OFF + LOAD_STOP + FRICTION_OFF` 的安全默认值。

- [ ] **Step 4: 任务内调用与发布**

`RobotCMDTask()` 中，在 `EmergencyHandler();` **之后**调用 `ShootCmdSet();`（保证用到本拍最终的 `robot_state`），末尾 `SubGetMessage(shoot_feed_sub, &shoot_fetch_data);` 与 `PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);`。

- [ ] **Step 5: 构建验证**

Run: `PATH="/d/msys2/ucrt64/bin:$PATH" make -j16; echo "make=$?"`
Expected: `make=0`（`shoot_fetch_data` 已通过 `SubGetMessage` 使用，不产生未使用告警）。

---

### Task 6: 文档更新、全量构建与台架验收

**Files:**
- Modify: `application/shoot/shoot.md`
- Modify: `docs/superpowers/specs/2026-11-25-shoot-control-design.md`（第 1.3/3.1/7/10 节改为"已确认"）
- Modify: `docs/superpowers/plans/2026-11-25-shoot-control-implementation.md`（勾选进度）

- [ ] **Step 1: 更新 `shoot.md`**

写清：3×M3508（can2 ID 1/2/3）+ DM4340（can2 ID 4，MasterID 0x14）；遥控映射；单发 60°；连续角展开；热量 `heat_valid=0` 关闭；台架标定项（摩擦轮目标/方向、DM 速度 PID、电流确认阈值、连发频率）。

- [ ] **Step 2: 更新设计文档**

- §1.3/§3.1：拨盘改为 DM4340，单位为输出轴 rad，无减速比，方向用应用层符号，位置量程 ±12.5 rad。
- §7：删除/标注与 DJI 拨盘相关的 49:1、转子 deg 参数；保留输出轴角度与速度参数。
- §10：把 6 个待确认问题替换为已确认答案（DM4340 / 60° / 3 摩擦轮 / 一起改 robot_cmd / heat_valid=0 / 应用层角度 P）。

- [ ] **Step 3: 全量构建**

Run: `PATH="/d/msys2/ucrt64/bin:$PATH" make -j16; echo "make=$?"`
Expected: `make=0`。

- [ ] **Step 4: 台架清单（不装弹）**

- 上电后拨盘不转；SA 上拨后三个摩擦轮按斜坡升速。
- SB 中档推左摇杆一次 → 拨盘只转 60°；连续推 100 次，角度误差不累积。
- 人为挡住拨盘 → 150 ms 内反转 300 ms，之后重新锚定；连续挡 3 次中止本发。
- SC 下档按住 → 拨盘持续反转；松开回到 READY。
- SB 上档 → 按 6 发/s 连发；中途拨到 SB 下档，当前发走完后停止。
- 拔掉拨盘 CAN → 输出 0 且 state=FAULT；插回后自动回 READY。
- 从板/急停触发 → `robot_state == ROBOT_STOP` 时 shoot 收到 `SHOOT_OFF`。
- 不装弹时单发只靠角度到位结束，`single_fire_count` 不应因摩擦轮电流噪声增长。
- 4 个电机同时工作，观察 3 个摩擦轮与拨盘的 daemon 均不掉线（hcan2 负载/ID 无冲突）。
