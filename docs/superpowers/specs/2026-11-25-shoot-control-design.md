# 发射机构控制逻辑 —— 落地设计（mc02_shoot_new）

日期：2026-11-25
状态：**已确认并实现**（实现记录见 `docs/superpowers/plans/2026-11-25-shoot-control-implementation.md`）
目标工程：`D:\spr\master_board\basic_framework_mc02_shoot\basic_framework_mc02_shoot_new`

> 本文只写"怎么落地"。硬件与输入方式已在第 10 节确认：拨盘为 **DM4340**、
> 一发 **60°**、摩擦轮 **3 个 M3508**、遥控器 **天地飞 ET08A**、`robot_cmd`
> 一起接入、热量先关闭。下面与 DJI 拨盘相关的单位描述仅保留作历史说明。

---

## 0. 来源工程

| 角色 | 工程根目录 | 提供什么 |
|---|---|---|
| **落地目标** | `D:\spr\master_board\basic_framework_mc02_shoot\basic_framework_mc02_shoot_new` | MC02 主控板框架（STM32H723）、电机模块、消息中心、现有 shoot 模板 |
| **参考 A** | `D:\spr\bu_bing\Old_luntui_2` | 单发状态机、目标角重锚定、限幅、电流确认、堵转反转、掉线保护 |
| **参考 B** | `D:\spr\leg_hero_gimbal` | 串级 PID 结构、5 ms 任务、热量保护、摩擦轮加速限流概念 |
| **上一版设计文档** | `D:\spr\leg_hero_gimbal\新发射机构控制逻辑设计.md` | 控制逻辑本身的完整说明，本文只做"到目标框架的映射" |

---

## 1. 目标工程现状（落地前必须知道的约束）

### 1.1 框架与构建

| 项目 | 事实 | 位置 |
|---|---|---|
| MCU | STM32H723VGTx | `STM32H723VGTx_FLASH.ld` |
| 构建 | Makefile + `arm-none-eabi-gcc`，**启用 `-Werror`** | `Makefile`；`.Doc/必须做&禁止做.md` |
| 应用层 | 每个应用一对 `.c/.h`，通过消息中心 pub/sub 通信 | `application/APP层应用编写指引.md` |
| 主任务频率 | `RobotTask()` 200 Hz，`osDelay(5)` | `application/robot_task.h`（`StartROBOTTASK`） |
| 电机任务频率 | `MotorControlTask()` 1 kHz，`osDelay(1)` | `application/robot_task.h`（`StartMOTORTASK`） |
| 禁止 | 应用之间互相 include、跨应用全局变量、临界区延时 | `application/APP层应用编写指引.md`、`.Doc/必须做&禁止做.md` |

### 1.2 发射应用现状

| 事实 | 位置 |
|---|---|
| `ShootInit()` 没有被 `RobotInit()` 调用 | `application/robot.c` |
| `ShootTask()` 没有被 `RobotTask()` 调用 | `application/robot.c` |
| `robot_cmd.c` 里 shoot 的发布者/订阅者/控制结构体全部被注释 | `application/cmd/robot_cmd.c:51-54`、`345-384` |
| 现有 `shoot.c` 的所有 PID 增益为 0（电机不会动） | `application/shoot/shoot.c:29-91` |
| 现有拨盘单发直接 `total_angle + ONE_BULLET_DELTA_ANGLE`，**没有乘减速比** | `application/shoot/shoot.c:143` |
| 现有连发按 `shoot_rate * 360 * REDUCTION_RATIO_LOADER / 8` 计算，说明作者认为速度反馈是**转子侧** | `application/shoot/shoot.c:157` |
| 现有摩擦轮配置：2 × M3508，CAN2，tx_id 1/2，右轮反向 | `application/shoot/shoot.c:24-60` |
| 现有拨盘配置：默认 M2006，CAN2，tx_id 3，注释"英雄使用 m3508" | `application/shoot/shoot.c:63-100` |
| 单发/三发/连发枚举已存在 | `application/robot_def.h:131-138` |
| `Shoot_Ctrl_Cmd_s` 已有 `rest_heat`、`shoot_rate`、`bullet_speed` 等字段 | `application/robot_def.h:196-205` |
| `Shoot_Upload_Data_s` 目前为空结构体 | `application/robot_def.h:232-236` |

结论：**当前的 shoot 应用是"编译得进去、但没有接线、PID 全 0"的模板**，不是可用状态。

### 1.3 电机模块的单位与接口（决定控制律怎么写）

目标工程使用 `modules/motor/DJImotor`：

| 量 | 单位 | 说明 |
|---|---|---|
| `measure.total_angle` | **转子侧多圈角度（deg）** | `total_round * 360 + angle_single_round`，未除减速比 |
| `measure.speed_aps` | **转子侧角速度（deg/s）** | `RPM_2_ANGLE_PER_SEC * rpm`，未除减速比 |
| `measure.real_current` | 滤波后的原始电流值 | 用于电流突变确认 |
| `DJIMotorSetRef()` | 设定参考值，单位取决于当前外环 | 角度环=转子 deg，速度环=转子 deg/s |
| `DJIMotorOuterLoop()` | 切换 `ANGLE_LOOP / SPEED_LOOP` 等 | |
| `DJIMotorStop/Enable()` | 直接零电流 / 恢复响应 | |
| `motor_reverse_flag` | 只对**给定值**取反，不对反馈取反 | 角度环应用要注意方向 |
| `daemon` | 每个电机注册了守护实例 | `DaemonIsOnline()` 可判断掉线 |

相关文件：

- `D:\spr\master_board\basic_framework_mc02_shoot\basic_framework_mc02_shoot_new\modules\motor\DJImotor\dji_motor.h`
- `D:\spr\master_board\basic_framework_mc02_shoot\basic_framework_mc02_shoot_new\modules\motor\DJImotor\dji_motor.c`
- `D:\spr\master_board\basic_framework_mc02_shoot\basic_framework_mc02_shoot_new\modules\motor\motor_def.h`

### 1.4 CAN 资源

| 事实 | 位置 |
|---|---|
| `hcan1` / `hcan2` 是 `hfdcan1` / `hfdcan2` 的别名 | `bsp/can/bsp_can.h:19-20` |
| 单板模式下 `hcan2` 留给 shoot | `application/robot_def.h:65` 注释 |
| 现有 shoot 三个电机全部挂在 `hcan2` | `application/shoot/shoot.c` |

### 1.5 参数现状

`application/robot_def.h`：

```c
#define ONE_BULLET_DELTA_ANGLE 36    // 输出轴角度（360 / NUM_PER_CIRCLE）
#define REDUCTION_RATIO_LOADER 49.0f // 当前按 M2006 写；英雄 3508 应改 19.0f
#define NUM_PER_CIRCLE 10            // 拨盘一圈载弹量；英雄 6 发则改为 6
```

> 当前 `36° × 10 发 = 360°`，三者是自洽的；但现有 `shoot.c:143` 把 36° 直接加到了转子角度上，等于只转了 36/49 圈输出轴，单发逻辑不成立。

### 1.6 热量数据现状

- `Shoot_Ctrl_Cmd_s` 有 `uint8_t rest_heat;`，但 `robot_cmd.c` 从未填写（整段 shoot 代码被注释）。
- 裁判系统数据在 `modules/referee/rm_referee.c` 内部 `static referee_info_t referee_info;`，只能通过 `RefereeInit()` 返回的指针拿到。
- 因此落地时必须二选一：
  1. 给 `Shoot_Ctrl_Cmd_s` 增加 `heat_valid`，由 `robot_cmd` 填 `rest_heat`；
  2. 或在 `shoot.c` 里直接读裁判系统模块（模块级依赖，不违反"应用之间不互相 include"）。
- **推荐方案 1**，因为能保持应用中立的通信方式；`heat_valid == 0` 时关闭热量限制（便于台架调试）。

---

## 2. 设计点来源映射

| 设计点 | 来源工程 | 具体位置 | 在目标工程怎么落地 |
|---|---|---|---|
| 单发状态机 STOP/READY/SINGLE | Old_luntui_2 | `D:\spr\bu_bing\Old_luntui_2\Task\shoot_task.c:125-230`；`.h:29-36` | 在 `application/shoot/shoot.c` 内实现，枚举可放 `shoot.c` 私有 |
| 单发目标角重锚定 | Old_luntui_2 | `shoot_task.c:283` | `target_out = current_out + ONE_BULLET_DELTA_ANGLE` |
| 目标角限幅一格 | Old_luntui_2 | `shoot_task.c:287-290` | 同样在输出轴角度上做 |
| `single_fire_busy` | Old_luntui_2 | `shoot_task.c:277-284, 302` | 扩展为 `busy + timer + jam_retry` |
| 角度死区到位 | Old_luntui_2 | `shoot_task.c:293-303` | 死区按输出轴 deg 定义，连续 2 周期确认 |
| 摩擦轮电流突变确认 | Old_luntui_2 | `shoot_task.c:425-460` | 用 `friction_l/r->measure.real_current`，时间常数按 5 ms 重算 |
| 堵转检测 → 反转 | Old_luntui_2 | `shoot_task.c:373-410` | 用 `loader->measure.speed_aps` 判定，反转时切 `SPEED_LOOP` 给负给定 |
| 反转后重新锚定 | Old_luntui_2 | `shoot_task.c:287-290` | 同样 |
| 电机掉线保护 | Old_luntui_2 | `shoot_task.c:38-42, 58-69` | 用 `DaemonIsOnline(loader->daemon)` 等，非阻塞 |
| 串级角度 → 速度结构 | leg_hero_gimbal | `D:\spr\leg_hero_gimbal\Task\shoot_task.c:239-241, 563-564` | **只借用思想**；在目标工程里由应用层算"角度误差 → 速度给定"，电机模块内部负责速度环 |
| 5 ms 控制周期 | leg_hero_gimbal | `shoot_task.c:211` | 目标工程 `RobotTask` 正好 5 ms，`ShootTask` 挂在这里 |
| 热量限制 | leg_hero_gimbal | `shoot_task.c:574-585` | 用 `rest_heat` + `heat_valid`，拒绝新请求而不是拉回目标角 |
| 摩擦轮加速限流 | leg_hero_gimbal | `shoot_task.c:499-504` | 应用层做速度斜坡 |
| 连发按"确认一发再推进一格" | 综合 Old 的确认 + 新的 CONTINUE | — | **新设计**，见 4.3 |
| 电机模块 / 消息中心 / 守护任务 | 目标工程 | `modules/motor`、`modules/message_center`、`modules/daemon` | 直接复用，不自己写 CAN 和 PID |

### 明确不采用

| 不采用 | 位置 | 原因 |
|---|---|---|
| `total_angle + 36` 不乘减速比 | `application/shoot/shoot.c:143` | 单位错误，单发转不到一格 |
| 所有 PID 增益为 0 | `application/shoot/shoot.c:29-91` | 电机不会动，只适合作为配置模板 |
| `case LOAD_REVERSE` 空实现 | `application/shoot/shoot.c:162-165` | 需要真正的反转脱困 |
| 现有单发/三发依赖 `hibernate_time` 死等 | `application/shoot/shoot.c:129-153` | 改成"到位/确认/超时"三选一 |
| `leg_hero_gimbal` 的多轮/瞄准镜/推杆/激光 | `D:\spr\leg_hero_gimbal\Task\shoot_task.c` | 目标工程没有这些硬件 |

---

## 3. 与目标框架的适配约定

### 3.1 单位（DM4340）

拨盘全部使用**输出轴 rad / rad/s**。DM4340 的 `measure.angle` / `measure.speed`
就是输出轴量，**不需要减速比**（`REDUCTION_RATIO_LOADER` 只对 DJI 拨盘有意义）：

```c
#define LOADER_ANGLE_OUT_RAD()  (loader->measure.angle)   /* 有限角, ±12.5 rad */
#define LOADER_SPEED_OUT_RPS()  (loader->measure.speed)   /* rad/s */
```

多圈角度必须由应用层展开：反馈在 `±12.5 rad` 回绕，周期是 **25 rad**（不是 2π）。

> 注意：`DMMotorTask` 不处理 `motor_settings.motor_reverse_flag`，拨盘方向
> 由 `SHOOT_LOADER_DIR_SIGN` 在应用层处理；电机配置保持 `MOTOR_DIRECTION_NORMAL`。

### 3.2 拨盘用应用层角度环，不用模块自带 ANGLE_LOOP

原因：

1. 需要在应用层实现"**不允许负速度**"（过冲只停、不反转）；
2. 需要在应用层实现死区、超时、卡弹反转接管；
3. 需要在应用层把电流确认与单发结束绑定。

所以拨盘电机配置为：

- `close_loop_type = SPEED_LOOP | CURRENT_LOOP`
- `outer_loop_type = SPEED_LOOP`
- 应用层每 5 ms 计算 `speed_feed = Kp * err`（喂弹方向坐标），限幅后乘 `SHOOT_LOADER_DIR_SIGN` 写入 `DMMotorSetRef(loader, ...)`。

### 3.3 任务

- `ShootTask()` 挂在 `RobotTask()`（5 ms）。
- 电机速度环、电流环仍由 `MotorControlTask()`（1 ms）执行，应用层不碰底层 PID。
- 所有时间参数按 **ms** 定义，任务内按 5 ms 计周期。

### 3.4 消息

- 保持现有话题名 `"shoot_cmd"` / `"shoot_feed"`。
- `SubGetMessage()` 返回 0 时**保留上一条命令**，不要用全 0 覆盖；初始化时手工填一份安全默认值（`SHOOT_OFF + LOAD_STOP + FRICTION_OFF`）。
- `ShootTask()` 每周期只发布一次反馈。

### 3.5 故障

- 电机掉线：用 `DaemonIsOnline()`，掉线时输出 0、清 busy，恢复在线后自动回 READY（不锁死）。
- `shoot_mode == SHOOT_OFF`：`DJIMotorStop()` 三个电机，状态回 STOP。
- 应用层不做遥控器掉线判断，交给 `robot_cmd` 的 `EmergencyHandler()`。

---

## 4. 新控制逻辑设计

### 4.1 状态机

建议在 `shoot.c` 私有定义（不放进 `robot_def.h`，避免污染公共协议）：

```c
typedef enum
{
    SHOOT_STATE_STOP = 0,   // 电机停 / 等待使能
    SHOOT_STATE_READY,      // 摩擦轮升速，拨盘保持，接受请求
    SHOOT_STATE_SINGLE,     // 正在执行一发
    SHOOT_STATE_REVERSE,    // 卡弹反转 / 手动反转
    SHOOT_STATE_FAULT,      // 电机掉线等，输出 0
} shoot_state_e;
```

| 当前 | 条件 | 下一状态 | 动作 |
|---|---|---|---|
| STOP | `shoot_mode == SHOOT_ON` 且电机在线 | READY | 摩擦轮开始升速 |
| READY | `LOAD_1_BULLET` 上升沿 | SINGLE | 锚定目标角 |
| READY | `LOAD_3_BULLET` 上升沿 | SINGLE | `pending_shots = 3` |
| READY | `LOAD_BURSTFIRE` 电平 | SINGLE | `continuous = 1` |
| READY / SINGLE | `LOAD_REVERSE` 电平 | REVERSE | 手动反转 |
| SINGLE | 到位 / 电流确认 / 超时 | READY | 清 busy；连发则下一发 |
| SINGLE | 连续卡弹超过重试上限 | READY / FAULT | 中止 |
| 任意 | 电机守护掉线 | FAULT | 输出 0 |
| 任意 | `shoot_mode == SHOOT_OFF` | STOP | `DJIMotorStop` 全部 |

### 4.2 单发时序

```
请求边沿 (LOAD_1_BULLET)
  │ 条件：state==READY、!busy、heat_ok、friction_ready、loader 在线
  ▼
target_out = angle_out + ONE_BULLET_DELTA_ANGLE
target_out = min(target_out, angle_out + ONE_BULLET_DELTA_ANGLE)
busy = 1; timer = 0; confirm_cnt = 0; jam_retry = 0; deadzone_cnt = 0
  │
  ▼
每个 5 ms 周期：
  1. 掉线 / SHOOT_OFF 检查
  2. 卡弹检查（可能进入 REVERSE）
  3. err = target_out - angle_out
  4. |err| <= 死区，连续 2 周期 → 结束
  5. 电流确认打出一发 → 结束
  6. timer > 超时 → 中止
  7. speed_ref_out = clamp(Kp * err, 0, VMAX_OUT)
  8. DJIMotorSetRef(loader, speed_ref_out * RATIO)
  │
  ▼
结束：speed_ref_out = 0；target_out = angle_out；busy = 0
```

要点：

1. 每发重新锚定，**不使用 `target += pitch`**；
2. 限幅一格；
3. 角度环输出不允许负值，过冲只停不反转；
4. 结束条件三选一：死区、电流确认、超时；
5. 结束后 `target_out = angle_out`，残差不留在系统里。

### 4.3 连发与三连发

- **三连发**：`pending_shots = 3`。每完成一发重新锚定并继续，直到 `pending_shots == 0`。
- **连发**：`continuous = 1`。每完成一发：
  - 若 `shoot_cmd_recv.shoot_rate > 0`，下一发至少间隔 `1000 / shoot_rate` ms；
  - 否则立即下一发。
- 每一发都走完整的单发流程，因此天然继承电流确认、堵转保护和限幅。
- `LOAD_STOP` 只阻止新请求，**不打断正在执行的一发**；`SHOOT_OFF` 才立即停。

### 4.4 摩擦轮

```
target = bullet_speed 对应的目标转速（deg/s，转子侧）
speed_set += clamp(target - speed_set, ±ACCEL * 0.005)
for i in 0..2: DJIMotorSetRef(friction[i], speed_set)
```

- 三个轮各自的方向由 `friction_dir[]` 的 `motor_reverse_flag` 处理；应用层三轮给同一个正值。
- 升速阶段使用较大电流限幅，稳态使用较小值（利用电机模块的 `speed_PID.MaxOut` / `current_PID.MaxOut`，或分两套 PID 配置）。
- `friction_ready = 三轮的 |speed_aps| >= 0.8 * target`。
- 是否强制"摩擦轮就绪才允许发射"做成宏 `SHOOT_REQUIRE_FRICTION_READY`，默认 1。

### 4.5 卡弹检测与恢复

```
只在 speed_ref_out > 0 时判定
|speed_out| < JAM_SPEED_OUT 连续 JAM_TIME_MS → 进入 REVERSE

REVERSE:
  DJIMotorOuterLoop(loader, SPEED_LOOP)
  DJIMotorSetRef(loader, -JAM_REVERSE_OUT_DPS * RATIO)
  持续 JAM_REVERSE_MS
  结束后：
    jam_retry++
    if jam_retry <= MAX_JAM_RETRY:
        target_out = angle_out + PITCH; 回 SINGLE 继续
    else:
        中止这一发；target_out = angle_out; busy = 0
```

- 反转速度、时间、阈值全部按输出轴单位定义，再乘减速比。
- 反转只允许由卡弹状态机或 `LOAD_REVERSE` 触发，角度环本身永远不输出负速度。

### 4.6 电流突变确认

```
每周期：
  I = (|f0.real_current| + |f1.real_current| + |f2.real_current|) / 3
  base += ALPHA * (I - base)                  // 慢速基线，ALPHA 按 5ms/τ=100ms 取 0.05
  if state==SINGLE && I > base + DELTA:
      confirm_cnt++
  else:
      confirm_cnt = 0
  if confirm_cnt >= CONFIRM_CYCLES:
      ball_confirmed = 1
```

- 基线在摩擦轮开启时**始终跟踪**（不只在发射时）。
- 只在 SINGLE 状态使用确认结果。
- 老工程 1 ms 下 `α=0.01`、确认 7 ms；落到 5 ms 后按时间常数换算，不能直接抄数字。

### 4.7 热量

- `heat_valid == 0`：不限制（台架/未接裁判系统）。
- `heat_valid == 1`：`heat_ok = rest_heat >= SHOOT_HEAT_MARGIN`。
- 加回差：从"不足"恢复需要 `rest_heat >= SHOOT_HEAT_MARGIN + SHOOT_HEAT_HYST`。
- 不足时：
  - 拒绝新请求；
  - 正在执行的一发让它走完，**不把 target 拉回**；
  - 连发不再推进下一发。
- `rest_heat` 由 `robot_cmd` 从裁判系统计算：`cooling_limit - shooter_heat0`（17 mm 或 42 mm 按枪口选择）。

### 4.8 安全

| 场景 | 处理 |
|---|---|
| `SHOOT_OFF` | `DJIMotorStop` 三个电机，状态 STOP |
| 拨盘 / 摩擦轮守护掉线 | 输出 0，清 busy，进 FAULT；恢复后回 READY |
| 单发超时 | 中止，目标角回锚 |
| 连续卡弹 | 中止；连发状态回 READY |
| 摩擦轮未就绪 | 拒绝新请求（可配置） |
| `robot_cmd` 急停 | 由 `robot_cmd` 下发 `SHOOT_OFF`，shoot 只负责执行 |

### 4.9 手动反转

`LOAD_REVERSE` 为电平时：

- 切 `SPEED_LOOP`，给定 `-JAM_REVERSE_OUT_DPS * RATIO`；
- 退出时 `target_out = angle_out`，回 READY；
- 手动反转不参与卡弹重试计数。

---

## 5. 代码改动清单（待批准）

| 文件 | 改动 | 风险 |
|---|---|---|
| `D:\spr\master_board\basic_framework_mc02_shoot\basic_framework_mc02_shoot_new\application\shoot\shoot.c` | 按第 4 节重写；保留 `ShootInit/ShootTask` 接口 | 中，核心文件 |
| `...\application\shoot\shoot.h` | 接口保持不变；如需暴露状态可加 getter | 低 |
| `...\application\shoot\shoot.md` | 更新工作流程与参数说明 | 低 |
| `...\application\robot_def.h` | 增加 shoot 参数宏；`Shoot_Ctrl_Cmd_s` 加 `heat_valid`；`Shoot_Upload_Data_s` 加反馈字段 | 中，公共协议 |
| `...\application\robot.c` | `RobotInit()` 调 `ShootInit()`；`RobotTask()` 调 `ShootTask()` | 低 |
| `...\application\cmd\robot_cmd.c` | **可选**：注册 `shoot_cmd` 发布者、`shoot_feed` 订阅者，填 `rest_heat/heat_valid`，加输入映射 | 中，文件已有大量在改内容 |
| `...\docs\superpowers\specs\2026-11-25-shoot-control-design.md` | 本文 | — |

> `robot_cmd.c` 是否由本次一起改，需要确认（见第 10 节）。如果不改，`shoot.c` 仍可编译、可安全运行（收不到命令 = SHOOT_OFF），但无法实际发射。

---

## 6. 接口变更建议

### 6.1 `Shoot_Ctrl_Cmd_s`

```c
typedef struct
{
    shoot_mode_e shoot_mode;
    loader_mode_e load_mode;
    lid_mode_e lid_mode;
    friction_mode_e friction_mode;
    Bullet_Speed_e bullet_speed;
    uint8_t rest_heat;
    uint8_t heat_valid;   /* 新增：1 = rest_heat 有效；0 = 关闭热量限制 */
    float shoot_rate;     /* 发/秒 */
} Shoot_Ctrl_Cmd_s;
```

### 6.2 `Shoot_Upload_Data_s`

```c
typedef struct
{
    uint8_t state;            /* 0 stop / 1 ready / 2 single / 3 reverse / 4 fault */
    uint8_t busy;
    uint8_t pending_shots;
    uint8_t jam_retry;
    uint8_t heat_blocked;
    uint8_t friction_ready;
    int16_t loader_speed_out_dps;
    float   loader_angle_out_deg;
} Shoot_Upload_Data_s;
```

> 两个结构体都在 `#pragma pack(1)` 内，新增字段不会打乱已有字段的排布；但 `robot_cmd.c` 里的 `memset/逐字段赋值` 需要同步检查。

---

## 7. 参数表

> 标注"待标定"的值先按初值写进去，台架实测后再改。

| 参数 | 建议初值 | 说明 | 来源 |
|---|---|---|---|
| `SHOOT_TASK_PERIOD_MS` | 5 | 由 `RobotTask` 决定 | 目标工程 |
| `SHOOT_LOADER_RATIO` | 不使用 | DM4340 反馈即输出轴，`REDUCTION_RATIO_LOADER` 只对 DJI 拨盘有效 | `robot_def.h` |
| `ONE_BULLET_DELTA_ANGLE` | **60（已确认）** | **输出轴 deg**，`NUM_PER_CIRCLE = 6` | `robot_def.h` |
| `SHOOT_DEADZONE_OUT_DEG` | 2.0 | 到位死区 | 老工程 0.05 rad ≈ 2.86° |
| `SHOOT_DEADZONE_CONFIRM` | 2 周期（10 ms） | 连续确认 | 新设计 |
| `SHOOT_TIMEOUT_MS` | 400 | 单发超时 | 新设计 |
| `SHOOT_ANGLE_KP` | 60.0 | 输出 deg → 输出 deg/s（与 rad 下同值） | 老工程 `SINGLE_FIRE_SPEED_KP` |
| `SHOOT_DIAL_VMAX_OUT_DPS` | 720 | 输出轴最大速度 | 老工程 `TRIGGER_SPEED` 12.57 rad/s ≈ 720°/s |
| `SHOOT_JAM_SPEED_OUT_DPS` | 60 | 堵转阈值 | 老工程 1.0 rad/s ≈ 57°/s |
| `SHOOT_JAM_TIME_MS` | 150 | 堵转判定 | 老工程 |
| `SHOOT_JAM_REVERSE_MS` | 300 | 反转时间 | 老工程 450 ms，先取 300 |
| `SHOOT_JAM_REVERSE_OUT_DPS` | 240 | 反转速度 | 老工程 `-TRIGGER_SPEED/3` |
| `SHOOT_MAX_JAM_RETRY` | 2 | 最大重试 | 新设计 |
| `SHOOT_CONFIRM_CURRENT_DELTA` | 800（待标定） | 电流突变阈值 | 老工程 |
| `SHOOT_CONFIRM_CYCLES` | 2（10 ms） | 连续超阈值 | 老工程 7 ms 换算 |
| `SHOOT_CONFIRM_BASELINE_ALPHA` | 0.05 | 基线滤波（τ≈100 ms） | 老工程 1 ms 下 0.01 |
| `SHOOT_HEAT_MARGIN` | 30（17 mm）/ 100（42 mm） | 留热量 | 新设计 |
| `SHOOT_HEAT_HYST` | 20 | 恢复回差 | 新设计 |
| `SHOOT_REQUIRE_FRICTION_READY` | 1 | 摩擦轮就绪才允许发射 | 新设计 |
| `SHOOT_FRICTION_READY_RATIO` | 0.8 | 就绪比例 | 新设计 |
| `SHOOT_FRICTION_ACCEL_DPS2` | 待标定 | 摩擦轮加速度 | 新设计 |
| `SHOOT_FRICTION_TARGET_15/18/30` | 30000（待标定） | 转子 deg/s，5000 rpm 量级 | 现有 `shoot.c` 默认值 |
| 速度环 PID | Kp=10 / Ki=1 / Kd=0 | M2006/3508 起点 | 现有注释值 |
| 电流环 PID | Kp=0.7 / Ki=0.1 / Kd=0 | 起点 | 现有注释值 |

---

## 8. 落地顺序（批准后执行）

1. **改配置**：`robot_def.h` 增加宏、`Shoot_Ctrl_Cmd_s.heat_valid`、`Shoot_Upload_Data_s` 字段。
2. **重写 `shoot.c`**：状态机、单发、连发、摩擦轮、卡弹、确认、热量、安全。
3. **接线**：`robot.c` 增加 `ShootInit()` / `ShootTask()`。
4. **编译**：`make -j16`，`-Werror` 必须零警告。
5. **台架**：先不装弹，验证方向、死区、超时、反转。
6. **带弹**：验证一请求一发、电流确认、三连发、连发节拍。
7. **最后**：再接 `robot_cmd` 的输入与热量（如果确认由本次改）。

---

## 9. 验证计划

### 9.1 编译

```bash
# MSYS2 UCRT64 终端，PATH 中 ucrt64 在 usr 之前
make -j16
```

要求：0 error、0 warning（`-Werror`）。

### 9.2 台架（不装弹）

1. 上电后拨盘保持不动；`SHOOT_ON` 后摩擦轮按坡度升速。
2. 单发请求 100 次：每次只转一格，结束角与目标角误差不累积。
3. 人为挡住拨盘：150 ms 后反转，反转结束后重新锚定。
4. 连续挡 3 次：中止，不无限重试。
5. 拔掉拨盘 CAN：输出 0，状态 FAULT；插回后自动恢复。

### 9.3 带弹

1. 单发 30 次：一次请求只出一发。
2. 记录出弹瞬间的摩擦轮电流峰值，重新标定确认阈值。
3. 三连发：正好 3 发。
4. 连发：按 `shoot_rate` 稳定出弹，卡弹时能反转。

### 9.4 热量

1. 构造 `heat_valid=1, rest_heat < margin`：拒绝新请求，正在执行的一发正常走完。
2. 回差恢复。
3. `heat_valid=0`：不限制（台架模式）。

---

## 10. 已确认的落地决策（2026-11-25）

| 问题 | 结论 |
|---|---|
| 拨盘电机 | **DM4340**，`hcan2`，ID 4（MasterID 0x14） |
| 单发角度 | **60° 输出轴**，`NUM_PER_CIRCLE = 6` |
| 摩擦轮 | **3 × M3508**，`hcan2`，ID 1/2/3；方向台架确认 |
| `robot_cmd.c` | **一起改**：本板天地飞 ET08A 映射为 `shoot_cmd` |
| 热量来源 | 暂由 `robot_cmd` 填 `heat_valid = 0`（关闭限制），后续接裁判系统再打开 |
| 拨盘控制方式 | **应用层角度 P → 电机速度环**（`DMMotor` 速度 PID 输出作为力矩） |
| 急停联动 | **方案 A**：`robot_state != ROBOT_READY` 时下发 `SHOOT_OFF` |
| 遥控映射 | SA 摩擦轮开关 / SB 上连发·中单发(左摇杆触发)·下停 / SC 下反转 |

---

## 11. 验收标准

- [ ] `make -j16` 零警告通过。
- [ ] 单发 100 次，位置误差不累积。
- [ ] 一次请求只出一发；三连发正好 3 发。
- [ ] 堵转 150 ms 内反转，反转后不会多喂一发。
- [ ] 超热拒绝新请求，不打断当前发。
- [ ] 电机掉线输出 0，恢复后自动回到 READY。
- [ ] 未接 `shoot_cmd` 时保持 STOP，不误动作。

---

## 12. 一句话总结

**单发内核抄 `Old_luntui_2`，执行层和目标框架抄 `basic_framework_mc02_shoot_new` 自己的电机模块/消息中心；`leg_hero_gimbal` 只提供串级结构和热量保护的思路。**

落地时最关键的三件事：

1. 拨盘角度必须用**输出轴角度**，给电机前乘 `REDUCTION_RATIO_LOADER`；
2. 应用层自己算角度 P，电机模块只跑速度环/电流环；
3. 每次单发都重新锚定，并保留电流确认和堵转反转。
