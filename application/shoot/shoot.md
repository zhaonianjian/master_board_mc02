# shoot

发射机构应用：3 个 M3508 摩擦轮 + 1 个 DM4340 拨盘，输入来自 `robot_cmd`
发布的 `shoot_cmd`，每 5 ms 由 `RobotTask()` 调用一次。

## 硬件与总线

| 角色 | 型号 | 总线 | ID | 控制方式 |
|---|---|---|---|---|
| 摩擦轮 ×3 | M3508 | `hcan2` | 1 / 2 / 3 | 速度环，PID 输出直接作为电流 |
| 拨盘 | DM4340 | `hcan2` | 4 | 速度环，PID 输出作为 MIT 帧力矩 |

> DM4340 需要在达妙上位机里把电机 CAN ID 设为 4、MasterID 设为 `0x14`
> （反馈帧仲裁 ID = `0x10 + ID`）。改 ID 时同步改 `shoot.c` 的
> `SHOOT_LOADER_DM_ID`。

## 遥控器映射（天地飞 ET08A）

`robot_cmd.c` 的 `ShootCmdSet()` 负责映射：

| 输入 | 作用 |
|---|---|
| SA 上 / 下 / 中 | 摩擦轮开 / 关 / 保持 |
| SB 上 | 连发（默认 6 发/s，`SHOOT_BURST_RATE` 待标定） |
| SB 中 + 左摇杆竖直推过 600 | 单发一发；回落到 300 以下才重新待命 |
| SB 下 | 拨盘停（摩擦轮仍按 SA） |
| SC 下 | 拨盘反转（按住），用于清卡弹 |
| SD | 预留 |

急停联动：`robot_state != ROBOT_READY` 或遥控器离线时下发 `SHOOT_OFF`，
shoot 立即零电流停机。

## 工作流程

1. `SubGetMessage()` 取 `shoot_cmd`；取不到时保留上一条命令。
2. 掉线（3 个摩擦轮或拨盘的 daemon 不在线）或 `SHOOT_OFF`：全部零电流，
   状态回 `FAULT` / `STOP`，恢复后自动回 `READY`。
3. 在线且 `SHOOT_ON`：使能电机，更新拨盘连续角、摩擦轮电流基线与热量状态。
4. 拨盘状态机：
   - 单发：目标 = 当前连续角 + 60°。误差乘 `SHOOT_ANGLE_KP` 得到速度给定，
     **不允许负速度**；到位（2° 连续 2 拍）/ 摩擦轮电流确认 / 超时 400 ms
     三者之一结束，结束后目标回锚到当前角。
   - 三连发：`pending_shots = 3`，每完成一发重新锚定继续。
   - 连发：每完成一发按 `1000 / shoot_rate` ms 的节拍推进；`LOAD_STOP`
     不打断正在执行的一发。
   - 卡弹：给定正转时 `|speed| < 60°/s` 持续 150 ms → 反转 240°/s 300 ms，
     然后重新锚一格；最多重试 2 次，超过则中止本发。
   - 手动反转：`LOAD_REVERSE` 电平有效，优先级最高；松开后重新锚定回 `READY`。
5. 摩擦轮：目标转速按斜坡升/降（`SHOOT_FRICTION_ACCEL_DPS2`）；
   三轮都达到 80% 目标才认为 `friction_ready`（可配置是否强制）。
6. 反馈：每周期发布一次 `shoot_feed`（状态、busy、剩余发数、卡弹次数、
   热量阻塞、摩擦轮到速、出弹计数、拨盘速度/连续角）。

## 单位与注意事项

- 拨盘全部使用**输出轴 rad / rad/s**；DM4340 反馈就是输出轴，不需要减速比。
- `measure.angle` 在 ±12.5 rad 回绕（周期 25 rad），多圈角度必须经
  `LoaderAngleUpdate()` 展开，不能直接累加。
- 拨盘物理正方向由 `SHOOT_LOADER_DIR_SIGN` 决定。DM 模块不处理
  `motor_reverse_flag`，方向只能在这里改。
- 摩擦轮沿用 DJI 模块的转子侧 `deg/s`；三个轮的方向在 `friction_dir[]` 里配。
- `heat_valid = 0` 时不做热量限制（当前台架默认）。

## 待台架标定

- `SHOOT_FRICTION_SPEED_DPS`（三档弹速暂用同一值）与 `friction_dir[]` 方向。
- 拨盘速度环 PID（`Kp=2.0 / Ki=0.2 / MaxOut=8 N*m` 为初值）。
- `SHOOT_ANGLE_KP`、`SHOOT_DIAL_VMAX_RAD_S`。
- 电流确认阈值 `SHOOT_CONFIRM_CURRENT_DELTA = 800`（装弹后测峰值重标）。
- 连发 `SHOOT_BURST_RATE`（受 DM4340 输出转速限制）。

## 台架检查单（不装弹）

1. 上电拨盘不转；SA 上拨后三个摩擦轮按斜坡升速。
2. SB 中档推杆一次：拨盘只转 60°；连推 100 次角度误差不累积。
3. 人为挡住拨盘：150 ms 内反转 300 ms，之后重新锚定；连续挡 3 次中止本发。
4. SC 下档按住持续反转，松开回 READY。
5. SB 上档按 6 发/s 连发；中途拨下 SB，当前发走完后停止。
6. 拔掉拨盘 CAN：输出 0、state=FAULT；插回后自动回 READY。
7. 不装弹时 `single_fire_count` 不应因电流噪声增长。
8. 4 个电机同时工作时 daemon 均不掉线（hcan2 负载/ID 无冲突）。
