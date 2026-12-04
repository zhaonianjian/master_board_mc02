# 双板主从机械臂力反馈 —— 设计文档（(b) + L1）

日期：2026-10-26
状态：已实施（2026-10-26），两块板均编译通过
适用工程：

- 从板（本仓库，STM32H723）：`d:/spr/DM_MC02_code/basic_framework_mc02/basic_framework_mc02(在双臂协同基础上加力反馈)/basic_framework_mc02(在base基础上加双臂协同)`
- 主板（STM32F407）：`D:/spr/CustomController_2027/CustomController_2027/CustomController(加力反馈)`

> 本文只描述方案与改动点。写这份文档时没有修改任何代码。

---

## 0. 实施状态（2026-10-26）

本文描述的改动已落到两个工程，两边 `make` 均通过。落地时沿用了工作区里已有的字段名，避免再改协议：

| 位置 | 最终字段 | 状态 |
|---|---|---|
| 从板 `Gimbal_Upload_Data_s` | `feedback_arm_torque[7]`（原始实测力矩） | 已有，代码名已对齐 |
| 从板 `Gimbal_Upload_Data_s` | `feedback_arm_speed[7]`、`gravity_ff_active` | 本次新增 |
| 从板 / 主板 `Slave_Upload_Data_s` | `feedback_gimbal_torque[7]`（J2/J3 残差） | 已有，代码名已对齐 |
| 从板 / 主板 `Slave_Upload_Data_s` | `feedback_torque_valid` | 本次新增（79 字节，两边一致） |
| 主板 `Gimbal_Ctrl_Cmd_s` | `arm_fb_torque[7]` | 已有 |
| 主板 `ForceFeedbackSet()` + gimbal 叠加 | — | 已有，本次接入有效位与正确数据源 |

落地前工作区里的三处字段名不一致（`feedback_arm_torque_meas`、`slave_send_data.feedback_arm_torque`、`slave_fetch_data.feedback_arm_torque`），导致两边都编译不过；现已统一为表中的名字。

---

## 1. 背景与目标

这套系统是双板主从遥操作：

- **主板**是示教侧（主臂）：J2 = 达妙 DM4310，J3 = 灵足 RS04，当前跑 `ARM_MODE_GRAVITY_ONLY`（Ks=Ki=0，只留重力前馈，可手拖）。
- **从板**是跟随侧（从臂）：J2/J3 = 达妙 DM4340，跑 `ARM_MODE_GRAVITY_SMC`（SMC 位置环 + 重力前馈）。

SB 下档时，主板把自己的实测关节角发给从板，从板跟随；操作者只能“看”从臂，感觉不到从臂的负载和碰撞。本设计要给主板加**力反馈**：操作者拖动主臂时，能从手上感受到从臂受到的外部负载。

**目标**

1. 从板在本地估计 J2/J3 的外部负载力矩，只把结果通过现有 CAN 链路回传。
2. 主板把回传力矩滤波、限幅、限速后叠加到主臂 SMC 的前馈上。
3. 不动从板现有 SMC / 重力补偿的整定值；不动主臂的 `GRAVITY_ONLY` 模式。
4. 任何通信或使能异常时，力反馈在 ~150 ms 内回零。
5. 带总开关：`FB_ENABLE=0` 回到原行为。

**非目标**

- 不做完整的动力学/动量观测器（没有连杆惯性张量）。
- 不做任务空间力反馈（不把关节力矩经雅可比转成末端力）。
- 不做从臂柔顺/导纳控制（从臂仍然跟随主臂位置）。
- 不新增力/力矩传感器。
- 不改主臂/从臂的机械零位和电机 ID。

**失败判据（anti-goals）**

- 主臂感受到“两份重力”（原始力矩没减重力，或 `arm_gc_scale` 没还原）。
- 手一松主臂自己跑/自激振荡（符号错或增益过大）。
- 从板 STOP / 重力前馈关闭时主臂仍有反馈力。
- 两块板固件版本不一致却继续运行（CAN 长度校验会失败，但必须明确要求同时烧录）。

---

## 2. 系统现状（与本设计相关的事实）

| 事实 | 位置 |
|---|---|
| 主板 cmd 200 Hz，`RobotCMDTask` 里按 SB 三档切换 | 主板 `application/cmd/robot_cmd.c` |
| 主板 SB 下档：`memcpy(&master_cmd_data.target_gimbal_angle[1], &gimbal_fetch_data, 2*sizeof(float))` | 同上 |
| 主臂反馈角：`feedback_arm_angle[0] = RS04`，`[1] = DM4310` | 主板 `application/gimbal/gimbal.c` |
| 主板 gimbal 的 ff 由 `GravityCompCalculate()` 算，再写 `DMMotorSMCSetFeedforward` / `RSMotorSMCSetFeedforward` | 主板 `application/gimbal/gimbal.c` |
| 从板 cmd 200 Hz，SB 下档用 `OnlineTraj` 跟随 `target_gimbal_angle[1..2]` | 从板 `application/cmd/robot_cmd.c` |
| 从板 J2 = `DM4340_1`（index 1），J3 = `DM4340_2`（index 2） | 从板 `application/gimbal/gimbal.c` |
| 从板重力模型在 cmd 侧算，`arm_q_sign` 和 `arm_gc_scale` 在 `robot_cmd.c` | 从板 `application/cmd/robot_cmd.c` |
| 从板 `arm_gc_scale = {1.0, 0.85, 0.75, 1.0, 1.0, 1.0}`，J2/J3 只补 85%/75% | 同上 |
| 从板重力模型输出 `tau[i] = arm_q_sign[i] * arm_gc_scale[i] * tau_raw[i]` | 从板 `modules/algorithm/grav_comp.c` |
| 从板 `arm_link_params` 只有 `m` / `rc`，`I_xx…I_zz` 全 0 | 从板 `application/cmd/robot_cmd.c` |
| 从板电机 `measure` 有 `angle` / `speed` / `torque` | 从板 `modules/motor/DMmotor/dmmotor.h` |
| CANComm 单实例最大 96 字节，按 8 字节分包；接收端用 `recv_data_len` 校验 | 从板 `modules/can_comm/can_comm.c` |
| 当前 `Slave_Upload_Data_s` = 78 字节（含 `feedback_gimbal_torque[7]`） | 两边 `application/robot_def.h` |

关节映射（由现有角度通路确定）：

| 主板 | 从板 |
|---|---|
| `feedback_arm_angle[0]` = RS04 | `target_gimbal_angle[1]` = J2（`master_target_sign[1] = -1`） |
| `feedback_arm_angle[1]` = DM4310 | `target_gimbal_angle[2]` = J3（`master_target_sign[2] = +1`） |

> 风险：主板 SB 下档的 `memcpy` 依赖 `Gimbal_Upload_Data_s` 的第一个成员是 `feedback_arm_angle[8]`。本设计不改这个顺序；但后续如果有人往结构体前面插字段，这个 memcpy 会静默拷错。建议顺手改成显式赋值（不属本设计的必须项）。

---

## 3. 方案总览

```
        主板 CustomController (F407)                 从板 本工程 (H723)
   ┌────────────────────────────────┐        ┌────────────────────────────────┐
   │ 主臂: RS04 + DM4310            │        │ 从臂: DM4340 ×2 (J2/J3)        │
   │ GRAVITY_ONLY: Ks=Ki=0          │        │ GRAVITY_SMC: SMC + 重力前馈    │
   │                                │        │                                │
   │  target_gimbal_angle[1..2] ────┼──CAN──▶│ OnlineTraj 跟随                │
   │                                │        │                                │
   │  arm_fb_torque[0..1]     ◀─────┼──CAN───│ feedback_gimbal_torque[0..1]   │
   │  (cmd 算, gimbal 叠加)         │        │ = τ_meas − tau − f(q̇)         │
   └────────────────────────────────┘        └────────────────────────────────┘
```

数据流（SB 下档）：

1. 主板把主臂实测角经 CAN 发给从板（现有链路，不改）。
2. 从板 cmd 用从臂实测角算重力模型 `tau[]`。
3. 从板 gimbal 把 `measure.angle` / `speed` / `torque` 放进内部反馈消息。
4. 从板 cmd 计算 `r = τ_meas − g_raw − f(q̇)`，把 J2/J3 两路放进 `Slave_Upload_Data_s`。
5. 主板 cmd 收到后做死区、低通、符号、限幅、限速，写入 `Gimbal_Ctrl_Cmd_s.arm_fb_torque[]`。
6. 主板 gimbal 把 `arm_fb_torque[]` 加到 `GravityCompCalculate()` 的输出上，总限幅后写入两路 SMC 前馈。

---

## 4. 关键设计决定

### 4.1 为什么回传“残差”而不是原始 `measure.torque`

从臂电机静态时本来就在扛自己手臂的重力。原样回传会把从臂的重力也加到主臂上，操作者会感觉“两份重力”。必须在从板把重力减掉，只回传外部负载对应的那一部分。

### 4.2 为什么直接减 `tau`，而不是 `tau / arm_gc_scale`

`arm_gc_scale`（J2=0.85、J3=0.75）的来历已确认：**模型算出的重力矩偏大，用它把前馈压到实测值**。也就是说 `tau[i]` 本身就是“预期该扛的重力矩”，不是“只补了一部分、剩下的靠积分顶”。

所以残差直接减前馈值：

```
g_raw[i] = tau[i]
```

如果反过来除以 `arm_gc_scale`，等于减一个偏大的模型，静置时每个姿态都会留下 15%/25% 的假负载——正是 anti-goal 里的“两份重力 / 手一松自己跑”。

`tau[]` 由 `GravityCompCalculate()` 输出，已含 `arm_q_sign` 和 `arm_gc_scale`，所以 cmd 里直接减。

### 4.3 为什么是 L1 准静态观测器，而不是动量观测器

L2 需要 `M(q)`、`C(q,q̇)`，进而需要连杆惯性张量。当前 `arm_link_params` 的 `I_xx…I_zz` 全为 0，且 `robotics_wrapper` 只暴露了 `rne()`，没有质量矩阵接口。零惯性张量会让 `M(q)` 算错；用 6 次 `rne` 拼 `M(q)` 在 200 Hz 下开销也不划算。

慢速遥操作下惯性项本就小，主要干扰是重力与摩擦。因此 v1 用：

```
r_i = τ_meas,i − g_raw,i − f_i(q̇)
```

这是 (b) 架构下的“准静态观测器”。等以后有 CAD 惯量或确实需要快速碰撞/惯性反馈时，再升级 L2；届时只替换从板的估计函数，不改协议与主板。

### 4.4 为什么在主板上叠加到 SMC 前馈，而不新开力矩模式

主臂当前是 `ARM_MODE_GRAVITY_ONLY`：Ks=Ki=0，SMC 的输出只有 `ff_torque`。把力反馈加到 `ff_torque` 上，等价于“直接给关节一个力矩”，不需要新电机模式、不需要改 SMC 结构，也最容易回退（`FB_ENABLE=0` 就恢复原样）。

> 前提：力反馈阶段主臂必须保持 `GRAVITY_ONLY`。切回 `GRAVITY_SMC` 时位置环会同时出力，力反馈会变成“和位置环打架”。

### 4.5 符号约定

从板 `master_target_sign[1] = -1`、`[2] = +1`，即 `q_slave = s · q_master + c`。由虚功 `τ_master · δq_master = τ_slave · δq_slave` 得 `τ_master = s · τ_slave`。

定义残差 `r = τ_meas − g_raw − f`，且 `r = −τ_ext`（`τ_ext` 是环境施加给从臂的力矩）。操作者应感受到 `τ_ext`，所以：

```
τ_fb,master = −s · K · r
```

- 索引 0（RS04 ↔ 从板 J2，s = −1）：`fb_sign[0] = +1`
- 索引 1（DM4310 ↔ 从板 J3，s = +1）：`fb_sign[1] = -1`

这是理论初值。实际电机安装方向、`measure.torque` 符号可能再引入一次翻转，必须按 §8 的台架步骤逐关节标定。**方向错时只翻对应一项，不要同时翻两个。**

---

## 5. 详细设计

### 5.1 从板估计器（L1）

输入：

- `q`：`gimbal_fetch_data.feedback_arm_angle[1..2]`（已用于重力模型）
- `q̇`：新增 `gimbal_fetch_data.feedback_arm_speed[1..2]`（电机原始坐标系，不要再乘 `arm_q_sign`）
- `τ_meas`：`gimbal_fetch_data.feedback_arm_torque[1..2]`（原始实测力矩，已存在）
- `g_raw`：`tau[1..2]`（前馈里的重力矩，已含 `arm_q_sign` 与 `arm_gc_scale`）

摩擦模型：

```
f(q̇) = FC · sat(q̇ / VE) + B · q̇
```

- `FC = 0.20 N·m`（初值，待辨识）
- `B = 0.05 N·m·s/rad`（初值，待辨识）
- `VE = 0.02 rad/s`（过零线性区）
- `sat(x)` 限幅到 `[-1, 1]`

残差：

```
r[0] = τ_meas[1] − g_raw[1] − f(q̇[1])     // 从板 J2
r[1] = τ_meas[2] − g_raw[2] − f(q̇[2])     // 从板 J3
```

有效性：

```
feedback_torque_valid = (gc != NULL) && gimbal_fetch_data.gravity_ff_active
```

`gravity_ff_active` 由从板 gimbal 设置：

- `ARM_MODE_SMC_ONLY`：0（前馈被强制关闭，减重力没有意义）
- `ARM_MODE_GRAVITY_SMC` / `ARM_MODE_GRAVITY_ONLY`：`gimbal_mode == GIMBAL_MODE_ENABLE` 时为 1

### 5.2 字段与协议

**从板内部消息** `Gimbal_Upload_Data_s`（不走 CAN）：

```c
typedef struct
{
    attitude_t gimbal_imu_data;
    float feedback_arm_angle[7];
    float feedback_arm_torque[7];   /* 已有: 原始实测力矩, N*m */
    float feedback_arm_speed[7];    /* 新增: 原始实测速度, rad/s */
    bool gravity_ff_active;         /* 新增: 1 = 重力前馈正在生效 */
    bool gimbal_motor_init_finish;
    bool gimbal_state;
} Gimbal_Upload_Data_s;
```

**板间 CAN** `Slave_Upload_Data_s`（两边必须逐字段一致）：

```c
typedef struct
{
    float feedback_gimbal_angle[7];
    float feedback_chassis_angle[5];
    float feedback_gimbal_torque[7];   /* 已有: [0] = 从板 J2 残差, [1] = 从板 J3 残差 */
    uint8_t feedback_torque_valid;     /* 新增: 1 = 上面两路残差有效 */
    uint8_t event;
    bool gimbal_motor_init_finish;
} Slave_Upload_Data_s;
```

结构从 78 字节变为 **79 字节**，仍小于 `CAN_COMM_MAX_BUFFSIZE=96`；发送侧仍分 10 个 CAN 帧。主板与从板必须**同时重新烧录**。

> 为什么不把有效位塞进 `event`：`event` 是按位事件，语义会被后来的读者误解；多一个字节的代价可以忽略。
>
> 为什么沿用 `feedback_gimbal_torque[7]` 而不是缩成 `[2]`：字段已经存在于两边，缩长度会同时改协议和两边的 `sizeof`，收益为零。只填 `[0]`、`[1]`，其余保持 0。

### 5.3 主板力反馈控制器

主板 `ForceFeedbackSet()` 已存在，只需两处修正 + 一处使能判断：

1. 数据源改 `slave_fetch_data.feedback_gimbal_torque[i]`（原写的是 `feedback_arm_torque`）。
2. 在使能条件里加 `slave_fetch_data.feedback_torque_valid`。
3. 其余滤波/死区/符号/限幅/斜坡逻辑保持现有实现。

现有逻辑（保持不变）：

1. 死区：`|r| ≤ FB_DEADBAND` 时输出 0；否则减去死区。
2. 一阶低通：`fb_lpf += FB_LPF_ALPHA · (r − fb_lpf)`。
3. 符号/比例：`target = FB_SIGN[i] · FB_GAIN · fb_lpf`。
4. 单关节限幅：`|target| ≤ FB_LIMIT`。
5. 斜坡：`fb_out = slew(fb_out, target, FB_SLEW · FB_DT)`。
6. 写入 `gimbal_cmd_send.arm_fb_torque[0]`（RS04）和 `[1]`（DM4310）。

使能条件：

```c
switch_is_down(rc_data[TEMP].rc.switch_SB) &&
CANCommIsOnline(cmd_can_comm) &&
(slave_packet_age < FB_LINK_TIMEOUT) &&
slave_fetch_data.feedback_torque_valid &&
robot_state == ROBOT_READY
```

任一条件不满足：目标力矩 0，按 `FB_SLEW` 斜坡退回；若 `robot_state != ROBOT_READY`（电机已停），直接清零 `fb_out`，避免重新使能时跳变。

> 为什么还要 `slave_packet_age`：`CANCommIsOnline()` 走的是 daemon，离线判定是 50 个 100 Hz tick（约 500 ms），对握在手里的力反馈太慢。`slave_packet_age` 是主板 cmd 自己的 200 Hz 计数：只要 `cmd_can_comm->update_flag` 为 1 就清零，连续 12 拍（60 ms）没有新包就撤力。这样链路断开到开始撤力是 60 ms，再加最多 75 ms 斜坡。

### 5.4 主板叠加

主板 gimbal 已实现，保持不变：

```
tau2 = tau2_grav + arm_fb_torque[1]     // DM4310
tau3 = tau3_grav + arm_fb_torque[0]     // RS04
tau2 = clamp(tau2, ±FB_FF_LIMIT_J2)
tau3 = clamp(tau3, ±FB_FF_LIMIT_J3)
```

然后写入 `DMMotorSMCSetFeedforward()` / `RSMotorSMCSetFeedforward()`。cmd 已经做过滤波、死区、单关节限幅和斜坡，gimbal 只负责相加和总限幅。

---

## 6. 改动清单（相对当前工作区，不是相对 HEAD）

### 6.1 从板

| 文件 | 改动 |
|---|---|
| `application/robot_def.h` | `Gimbal_Upload_Data_s` 加 `feedback_arm_speed[7]`、`gravity_ff_active`；`Slave_Upload_Data_s` 加 `feedback_torque_valid` |
| `application/gimbal/gimbal.c` | 把 `feedback_arm_torque_meas` 改名为 `feedback_arm_torque`；填 `feedback_arm_speed[]`；设置 `gravity_ff_active` |
| `application/cmd/robot_cmd.c` | 把 `slave_send_data.feedback_arm_torque` 改名为 `feedback_gimbal_torque`；加速度低通与 `ArmFrictionModel()`；填 `feedback_torque_valid` |

关键片段：

```c
/* gimbal.c, 在填充 feedback_arm_torque 的同一段里 */
gimbal_feedback_data.feedback_arm_speed[i] = motor->measure.speed;

#if ARM_CTRL_MODE == ARM_MODE_SMC_ONLY
gimbal_feedback_data.gravity_ff_active = 0;
#else
gimbal_feedback_data.gravity_ff_active =
    (gimbal_cmd_recv.gimbal_mode == GIMBAL_MODE_ENABLE) ? 1 : 0;
#endif
```

```c
/* robot_cmd.c, 文件上方 */
static float ArmFrictionModel(float qd)
{
    const float FC = 0.20f;
    const float B  = 0.05f;
    const float VE = 0.02f;

    float s = qd / VE;
    if (s > 1.0f)  s = 1.0f;
    if (s < -1.0f) s = -1.0f;
    return FC * s + B * qd;
}
```

```c
/* robot_cmd.c, 替换现在的 755-766 那段 */
{
    static float vf1, vf2;
    float v1 = gimbal_fetch_data.feedback_arm_speed[1];
    float v2 = gimbal_fetch_data.feedback_arm_speed[2];
    vf1 += 0.3f * (v1 - vf1);   /* 约 12Hz 低通 */
    vf2 += 0.3f * (v2 - vf2);

    float raw1 = tau[1];
    float raw2 = tau[2];

    slave_send_data.feedback_gimbal_torque[0] =
        gimbal_fetch_data.feedback_arm_torque[1] - raw1 - ArmFrictionModel(vf1);
    slave_send_data.feedback_gimbal_torque[1] =
        gimbal_fetch_data.feedback_arm_torque[2] - raw2 - ArmFrictionModel(vf2);

    slave_send_data.feedback_torque_valid =
        (uint8_t)((gc != NULL) && gimbal_fetch_data.gravity_ff_active);
}
```

### 6.2 主板

| 文件 | 改动 |
|---|---|
| `application/robot_def.h` | `Slave_Upload_Data_s` 加 `feedback_torque_valid`（与从板一致） |
| `application/cmd/robot_cmd.c` | `ForceFeedbackSet()` 数据源改名；使能条件加 `feedback_torque_valid` |

```c
/* robot_cmd.c:159 */
float r = slave_fetch_data.feedback_gimbal_torque[i];

/* robot_cmd.c:1014 */
ForceFeedbackSet((uint8_t)(switch_is_down(rc_data[TEMP].rc.switch_SB) &&
                           CANCommIsOnline(cmd_can_comm) &&
                           slave_fetch_data.feedback_torque_valid &&
                           (robot_state == ROBOT_READY)));
```

主板 gimbal 的叠加与限幅已经写好，不动。

---

## 7. 参数与安全

| 参数 | 调试初值 | 稳定后 | 说明 |
|---|---|---|---|
| `FB_ENABLE` | 1 | 1 | 总开关，置 0 回到原行为 |
| `FB_GAIN` | 0.10 | 0.30 | 反馈比例 |
| `FB_DEADBAND` | 0.50 N·m | 0.35 N·m | 盖住摩擦/模型残差 |
| `FB_LIMIT` | 0.50 N·m | 1.50 N·m | 单关节反馈上限 |
| `FB_LPF_ALPHA` | 0.20 | 0.20 | 200 Hz 下约 7 Hz |
| `FB_SLEW` | 20 N·m/s | 20 N·m/s | 1.5→0 约 75 ms |
| `FB_FF_LIMIT_J2` | 4.0 N·m | 4.0 N·m | DM4310（torque_limit=6.0） |
| `FB_FF_LIMIT_J3` | 5.5 N·m | 5.5 N·m | RS04（torque_limit=8.0） |
| `FC` | 0.20 N·m | 待辨识 | 库仑摩擦 |
| `B` | 0.05 N·m·s/rad | 待辨识 | 粘滞摩擦 |
| `VE` | 0.10 rad/s | 0.10 | 约为 DM 速度反馈 1 LSB（0.022 rad/s）的 4~5 倍 |
| `FB_LINK_TIMEOUT` | 12 拍 | 12 拍 | 200 Hz 下 60 ms 收不到新包就撤力 |

安全逻辑：

- SB 不在下档 / CAN 掉线 / `feedback_torque_valid=0` / 非 READY → 目标 0，斜坡退出。
- 从板 `GIMBAL_MODE_STOP` 或 `ARM_MODE_SMC_ONLY` → `gravity_ff_active=0`，主板自动禁用。
- 单关节限幅 + 主板总前馈限幅，保证不超过电机 `torque_limit`。
- 进入 STOP 时 `fb_out` 直接清零；重新使能不会带旧力矩。

---

## 8. 联调与验证计划

### 阶段 0：先让两边编译通过（已完成）

- 三处字段名已统一，两边 `make` 通过。
- 力反馈是否施加由 `feedback_torque_valid` 决定，台架上先按阶段 1 验证信号。

### 阶段 1：从板单独验证估计器（不改主板行为）

- 从臂静止，调试器看 `feedback_arm_torque[1..2]`、`g_raw[1..2]`、`feedback_arm_speed[1..2]`。
- 静止时 `τ_meas` 与 `g_raw` 应接近；手推从臂，残差应明显变化且方向可重复。
- 若静置残差很大，先停下，检查 `measure.torque` 符号或重力模型，不要进入下一阶段。

### 阶段 2：协议与回传（主板先不施加）

- 两边 `feedback_torque_valid` 加好、同时重烧。
- 主板调试器看 `slave_fetch_data.feedback_gimbal_torque[]`，应与从板算出的残差一致；SB 下档时 `valid=1`。
- 检查两边 `sizeof(Slave_Upload_Data_s)` 相同（79 字节）。

### 阶段 3：单关节、低增益、标定符号

- `FB_GAIN=0.10`、`FB_LIMIT=0.50`、`FB_DEADBAND=0.50`。
- 先把 `fb_sign[1]` 那一路置 0，只测 RS04 ↔ 从板 J2。
- 让人扶住主臂，另一个人推从板 J2：主臂应朝“抵抗推动”的方向出力。方向反了就把 `fb_sign[0]` 取反。
- J2 确认后再开 J3，用同样方法确认 `fb_sign[1]`。

### 阶段 4：双手、增益爬升、负载与阻塞

- 自由拖动主臂，从臂跟随；主臂应略有“从臂惯性/摩擦”的感觉，不能抖、不能自激。
- 从臂末端挂小负载：主臂应感觉变重。
- 挡住从臂：主臂应明显顶住。
- 正常后逐步把 `FB_GAIN` 加到 0.30、`FB_DEADBAND` 降到 0.35、`FB_LIMIT` 到 1.50。

### 阶段 5：失效测试

- SB 下档时拔 CAN / 关从板电源：主臂反馈应在 ~150 ms 内回 0（60 ms 判失效 + 斜坡）。
- 按 SA 急停：两边停；重新使能时不能有跳变。
- 从板切 `GIMBAL_MODE_STOP`：主臂反馈立即失效。
- 把从板临时改成 `ARM_MODE_SMC_ONLY`：`valid=0`，主臂无反馈。

---

## 9. 风险与开放项

| 项 | 说明 | 处理 |
|---|---|---|
| 当前半成品编译不过 | 三处字段名不一致 | §0，先修名字再继续 |
| 摩擦参数未辨识 | `FC/B` 只是初值 | 用慢速匀速数据拟合；不影响阻塞/负载主功能 |
| 无惯性张量 | 不能做 L2 | v1 用 L1；后续有 CAD 惯量再升级 |
| 主臂/从臂连杆差异 | 关节力矩 1:1 反射不是严格等力 | 先按同一机构处理；差异大时按关节增益补偿，或以后做雅可比转置 |
| CAN 延迟 | 单程约 5–10 ms | 低增益 + 低通 + 斜坡；速度项加低通 |
| 协议不一致 | 两边 `sizeof` 不同会掉线 | 明确要求同时烧录；阶段 2 检查 sizeof |
| `measure.speed` 噪声 | 低速时摩擦项可能抖 | `vf` 一阶低通 + 主板死区 |
| 主臂 `GRAVITY_ONLY` | 无位置环，反馈方向错会跑 | 低增益起步、逐关节标定、手不离急停 |

---

## 10. 需要确认的事项

1. 主板 SB 下档的关节映射：从板 J2 ↔ 主板 RS04（`feedback_arm_angle[0]`）、从板 J3 ↔ 主板 DM4310（`[1]`）—— 是否确认？
2. 摩擦初值 `FC=0.20`、`B=0.05` 是否可以先用，还是先采一组慢速匀速数据再定？
3. 阶段 3 是否按“先 J2、再 J3”的顺序做？
