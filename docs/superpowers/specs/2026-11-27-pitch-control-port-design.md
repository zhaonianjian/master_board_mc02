# Pitch 轴控制移植设计（方案 B）

- 日期：2026-11-27
- 状态：待评审
- 来源：`D:\spr\master_board\master_board-Cboard/application/gimbal/gimbal.c` 的 pitch 控制链
- 目标工程：`basic_framework_mc02_shoot_new`

---

## 1. 意图

把 C 板 Pitch 轴的整套控制算法搬到本工程，封装成**一个控制函数**，在 `ShootTask()`
（200 Hz / 5 ms）里每周期调用一次，驱动挂在 **hcan2** 上的达妙电机。

目标角由**遥控器右摇杆**增量给定。

## 2. 目标 / 非目标

### 目标
- 一个函数 `PitchCtrlTask()`，在 `ShootTask()` 中调用
- 复刻 C 板的控制链：在线平滑参考 → 位置 P 环 → STA 超螺旋速度内环 → 重力前馈 → 力矩
- 不改动云台（6 个 DM 电机）和发射拨盘的现有逻辑

### 非目标（本次不做）
- 不修改共享的 `modules/motor/DMmotor/dmmotor.c`
- 不做重力矩系数辨识（前馈默认关闭）
- 不做多轴同步 / 自动动作
- 不做 Yaw 轴
- 不改 `gimbal_cmd` 的消息结构

## 3. 约束

| 约束 | 内容 |
|---|---|
| 总线 | hcan2，加一个 DM 后估算负载 ≈ 71%（3×M3508 反馈 3kHz + 控制 1kHz + 拨盘 + 板间通信 + 新电机） |
| 电机数量 | `DM_MOTOR_CNT = 7` 已占满，必须改 8 |
| 控制频率 | 本工程 200 Hz，C 板内环 1 kHz → **STA / 位置环参数不能沿用 C 板初值** |
| 随机误差源 | 达妙速度反馈 12 位量化（1 LSB = 0.022 rad/s），且本工程未滤波 |
| 运行独立性 | `ShootTask()` 在发射系统掉线时提前 return，Pitch 控制**不能**被这个分支挡掉 |

## 4. 方案对比

### A. 原样照搬（改共享 DM 驱动）
在 `dmmotor.c` 补 STA / speed_ff / torque_ff / torque_direct / angle_limit / torque_rate。
- 优点：与 C 板逐行一致
- 缺点：碰云台和拨盘共用的驱动，风险外溢；工作量大
- **否决**：为一个轴的调试改动 7 个电机共用的驱动，代价不成比例

### B. 自带闭环（本方案）
新模块自己跑完整条链，最后通过 `DMMotorSetRef()` 下发力矩。
关键依据：把电机配置为 `close_loop_type = OPEN_LOOP`、`outer_loop_type = OPEN_LOOP` 后，
`DMMotorTask()` 的两个环都不执行，`DMMotorSetRef()` 写入的值**原样作为力矩**进入 MIT 帧
（`modules/motor/DMmotor/dmmotor.c` 的 PID 分支末端 `DMMotorSetTorque(motor, pid_ref)`）。
- 优点：完全隔离；只改 1 个宏 + 1 条 Makefile
- 缺点：控制周期 5 ms，参数需重标

### C. 用现有 SMC 代替 STA
最省事，但本工程的 `smc.c` 是一阶滑模，**不是** C 板的超螺旋，算法不一致。
**否决**：用户明确要求搬原算法。

## 5. 设计

### 5.1 新增文件

```
application/shoot/pitch_ctrl.c
application/shoot/pitch_ctrl.h
```

### 5.2 对外接口（只有两个）

```c
void PitchCtrlInit(void);                           /* 由 ShootInit() 调用一次 */
void PitchCtrlTask(const Shoot_Ctrl_Cmd_s *cmd);    /* 由 ShootTask() 每 5ms 调用 */
```

### 5.3 控制链（每 5 ms）

```
摇杆 → 目标角积分(限幅) → OnlineTraj → q(θr), qd(ωr)
                                  ↓
            位置 P 环:  ω_ref = qd + Kp_angle · (q − angle)
                                  ↓
            STA 速度内环: τ = k1·√|s|·sat(s/φ) + z,  s = ω_ref − ω
                                  ↓
            重力前馈: τ_ff = A·sin(angle) + B·cos(angle) + C   (默认 A=B=C=0)
                                  ↓
            力矩 = clamp(τ + τ_ff) → DMMotorSetRef()
```

- **参考平滑**：用本工程已有的 `OnlineTraj`（`modules/algorithm/trajectory_online.h`）。
  它支持每周期更换目标、限速/限加速度、q/qd 连续，正好对应 C 板 S 曲线的
  θr/ωr 两个输出。**不用** `SCurveTrajectory`——那是点到点预规划，不适合每周期改目标。
- **位置 P 环**：用本工程的 `PIDInstance` + `PIDCalculate()`，与 C 板同构。
- **STA**：在 `pitch_ctrl.c` 内以 static 实现（约 30 行），
  `u = k1·√|err|·sat(err/φ) + z`，`ż = k2·sat(err/φ)`，带 z 限幅与输出限幅。
- **重力前馈**：`A·sinθ + B·cosθ + C`，系数为编译期常量，默认 0（关闭）。
- **电机**：`DM4310`、hcan2、tx_id 待定（建议 6，避开 DJI 的 1/2/3 和拨盘的 5）。

### 5.4 需要修改的现有文件

| 文件 | 改动 |
|---|---|
| `modules/motor/DMmotor/dmmotor.h` | `DM_MOTOR_CNT` 7 → 8 |
| `application/robot_def.h` | `Shoot_Ctrl_Cmd_s` 增加 `int16_t pitch_stick; uint8_t pitch_enable;` |
| `application/cmd/robot_cmd.c` | `RemoteControlSet()` 填 `pitch_stick = rc_data[TEMP].rc.rocker_r1`；离线分支里置 0、`pitch_enable = 0` |
| `application/shoot/shoot.c` | `ShootInit()` 末尾调 `PitchCtrlInit()`；`ShootTask()` 里 `SubGetMessage` 之后、`ShootAllOnline()` **之前**调 `PitchCtrlTask(&shoot_cmd_recv)` |
| `Makefile` | `C_SOURCES` 增加 `application/shoot/pitch_ctrl.c` |

> Pitch 控制放在 `ShootAllOnline()` 之前，保证发射系统掉线（比如摩擦轮没插）时
> Pitch 轴仍然能单独调试。

### 5.5 默认参数（全部是我给的初值，需台架重标）

| 参数 | 默认 | 说明 |
|---|---|---|
| `PITCH_TX_ID` | 6 | hcan2 上与 DJI(1/2/3)、拨盘(5) 不冲突 |
| `PITCH_MOTOR_TYPE` | `DM4310` | 若实际不是则改 |
| `PITCH_DIR_SIGN` | +1.0 | 方向反了改 -1 |
| 摇杆→目标角速率 | 1.32 rad/s @ 满杆 | 复用 C 板 0.00001/5ms 的系数 |
| 目标限位 | ±12.5 rad | DM 全量程，仅作软件保护；确定行程后改 |
| `PITCH_ONLINE_VMAX` | 8.0 rad/s | OnlineTraj 限速 |
| `PITCH_ONLINE_AMAX` | 30.0 rad/s² | |
| 位置环 `Kp` | 20.0 | C 板值，5ms 下可能偏大 |
| STA `k1` | 0.3 | **比 C 板 1.0 小**，200 Hz 起步用 |
| STA `k2` | 0.0 | 先关积分，确认不抖再加 |
| STA `φ` | 0.1 rad/s | 边界层 |
| STA 输出限幅 | 5.0 N·m | 留余量给前馈，不超电机峰值 |
| 重力 `A/B/C` | 0 / 0 / 0 | 未辨识，关闭 |
| `PITCH_GC_MODE` | **1** | 0 = 无前馈 / 1 = 闭环+前馈 / 2 = 只前馈。**注意编号与 C 板相反**（C 板 0=只前馈、2=无前馈），本工程以 `pitch_ctrl.c` 注释为准 |

### 5.6 安全

- 电机 daemon 掉线 → `DMMotorStop()` + 复位 OnlineTraj/STA，恢复后从当前角重新起步
- `pitch_enable == 0`（遥控器离线）→ 停止
- 目标角每周期夹在机械限位内
- 力矩最后再夹一次 `±DM_T_MAX`
- 电机初始化失败（返回 NULL）→ 整个函数空转

## 6. 验证方案

1. **静态**：编译通过，无警告
2. **上电不转**：目标初始化为当前角，使能后不应有运动
3. **点动**：推右摇杆，方向、速度符合预期；回中后停住
4. **限位**：打到软件限位能停住
5. **掉线**：拔 CAN 线，电机力矩归零；插回后从当前角继续，不猛打
6. **抖动检查**：先只开 k1，确认不抖再加 k2

## 7. 已确认（2026-11-27）

1. 右摇杆取 **`rocker_r1`（右竖直）**。
2. Pitch 电机型号为 **DM4310**。
3. 机械行程**先放开到 ±12.5 rad**，仅作软件保护；确定实际行程后改。

> 状态：设计已确认，进入实现计划阶段。

## 8. 追加：数据记录与重力辨识（2026-11-27 追加）

原设计把数据记录列为非目标，导致无法辨识 `A/B/C`。现追加一条最小数据通道：

- **新增** `application/shoot/pitch_log.c/.h`：由 `ShootTask()` 调用，内部 2 分频，
  100 Hz 通过 **USB CDC** 输出 ASCII CSV：
  `t_ms, angle_mrad, speed_mrad_s, torque_fb_mNm, torque_cmd_mNm, temp_mos, temp_rotor, enabled`
- USB 未枚举 / 上一帧未发完时**直接丢帧**，绝不阻塞控制；
  调 `CDC_Transmit_HS()` 前必须判 `dev_state` 与 `pClassData`（该函数不判空，会 HardFault）。
- `pitch_ctrl.c` 增加 `PitchCtrlGetState()` 供记录模块取快照。
- **新增** `tools/pitch_gravity.py`：`record` 采集、`fit` 最小二乘拟合 `A/B/C`。

采集前需：`PITCH_GC_MODE = 1`、`A=B=C=0`、**建议先打开 `PITCH_STA_K2`**（否则静止保持力矩
只能靠位置环积分经 sqrt 项放大，可能顶不住重力）。
