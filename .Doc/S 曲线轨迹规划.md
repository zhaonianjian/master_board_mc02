这是一份根据您的内容整理而成的结构化 Markdown 文档。内容完整保留了您对六轴机械臂轨迹规划中从三次、五次插值到 S 曲线演进过程的剖析，并使用了 Markdown 的格式工具进行了排版优化。

  

# 六轴机械臂轨迹规划与达妙电机 MIT 模式控制：S 曲线轨迹规划原理详解

在六轴机械臂的控制中，我们不仅关注关节的位置，更需要关注速度、加速度以及加加速度（Jerk）。本文从机械臂的动力学需求出发，深入剖析为什么需要 S 曲线、传统多项式插值的局限性，以及 S 曲线的核心生成逻辑。

  

## 1. 运动学的基本物理量

假设机械臂关节从初始位置 $q_0 = 0^\circ$ 运动到目标位置 $q_f = 90^\circ$，我们需要关注以下四个核心物理量及其导数关系：

  

|**符号**|**物理含义**|**备注**|
|---|---|---|
|**$q(t)$**|位置 (Position)|关节转过的角度|
|**$\dot{q}(t)$**|速度 (Velocity)|位置对时间的导数|
|**$\ddot{q}(t)$**|加速度 (Acceleration)|速度对时间的导数|
|**$\dddot{q}(t)$**|加加速度 / Jerk|加速度对时间的导数|

> **Jerk 的定义**：
> 
>   
> 
> $$j(t) = \frac{d\ddot{q}}{dt}$$
> 
> 它代表了加速度的变化率，直接决定了机械臂运动的柔顺程度。
> 
>   

## 2. 三次插值的问题

经典的**三次多项式轨迹**公式为：

  

$$q(t) = a_0 + a_1 t + a_2 t^2 + a_3 t^3$$

它可以满足以下边界条件：

  

- 位置约束：$q(0) = q_0$，$q(T) = q_f$
    
      
    
- 速度约束：$\dot{q}(0) = 0$，$\dot{q}(T) = 0$
    
      
    

**优点**：能够做到“起点静止 $\rightarrow$ 中间运动 $\rightarrow$ 终点静止”。

**缺点**：

  

1. 其加速度 $\ddot{q}(t)$ 在起点和终点通常**不为 0**。
    
      
    
2. 其加加速度 $\dddot{q}(t)$ 是一个**常数**，系统会出现比较突然的加速度变化，引起机械冲击。
    
      
    

## 3. 五次多项式为什么比三次好？

**五次多项式**公式为：

  

$$q(t) = a_0 + a_1 t + a_2 t^2 + a_3 t^3 + a_4 t^4 + a_5 t^5$$

它可以同时约束起点和终点的**位置、速度、加速度**：

  

- $\dot{q}(0) = 0$, $\dot{q}(T) = 0$
    
      
    
- $\ddot{q}(0) = 0$, $\ddot{q}(T) = 0$
    
      
    

**优点**：相比三次插值，它平滑了许多，起止点的加速度均为 0。

**局限性**：五次多项式**并没有直接限制 Jerk**。如果机械臂比较重、减速器有间隙、关节刚性高，或者使用阻抗/滑模/MIT 力矩控制，五次轨迹仍然可能出现明显的柔性冲击。

  

## 4. S 曲线到底解决什么问题？

S 曲线的核心思想非常直观：**不要让加速度突然变化**。

  

它同时对三个关键运动学指标进行严格限制：

  

$$\boxed{ V_{\max}, \quad A_{\max}, \quad J_{\max} }$$

- **$\vert{}\dddot{q}\vert{} \le J_{\max}$** （限制最大加加速度）
    
      
    
- **$\vert{}\ddot{q}\vert{} \le A_{\max}$** （限制最大加速度）
    
      
    
- **$\vert{}\dot{q}\vert{} \le V_{\max}$** （限制最大速度）

整个过程分为7个阶段：
① 加加速度 +Jmax
② 加速度保持
③ 加加速度 -Jmax
④ 匀速
⑤ 加加速度 -Jmax
⑥ 减速度保持
⑦ 加加速度 +Jmax
    

## 5. 为什么叫“S 曲线”？

这是理解 S 曲线最形象的部分：

  

1. **加速度曲线**：不是突然从 0 跳到最大值，而是从 $0 \rightarrow A_{\max}$ 逐渐增加，再从 $A_{\max} \rightarrow 0$ 逐渐下降。因此加速度曲线呈梯形或圆滑过渡。
    
      
    
2. **速度曲线**：由于 $\dot{q}(t) = \int \ddot{q}(t)dt$，速度会平滑上升。其轮廓形似字母 **“S”**，因此被称为 **S-curve trajectory（S曲线轨迹）**。
    
      
    

Plaintext

```
速度
        ________
      /         \
    /             \
___/               \___
```

## 6. 最核心：S 曲线其实是从 Jerk 开始规划的

普通轨迹规划经常从位置 $q(t)$ 开始思考，而 **S 曲线更适合从 Jerk 开始反向推导**：

  

$$\boxed{ J \rightarrow A \rightarrow V \rightarrow q }$$

推导逻辑链：

  

1. 给定最大 Jerk：$J(t)$
    
      
    
2. 积分得到加速度：$A(t) = \int J(t)dt$
    
      
    
3. 积分得到速度：$V(t) = \int A(t)dt$
    
      
    
4. 积分得到位置：$q(t) = \int V(t)dt$
    
      
    

这是理解和编写 S 曲线算法的灵魂所在。

  

## 7. 一个完整的 S 曲线通常分 7 个阶段

> **提示**：这是后续编写底层 C/C++ 控制代码时最需要深刻理解的部分。S 曲线通过控制 Jerk 的正负切换，将整个加减速过程精细拆分为 7 个典型的运动学阶段。

  
  

---

# 第二部分：本工程的代码实现与调参

> **说明**：第一部分讲的是 S 曲线的通用理论。从这一节开始，内容对应本工程的实际代码：
>
> - 算法实现：`modules/algorithm/trajectory_scurve.c` / `trajectory_scurve.h`
> - 上层调用：`modules/fsm/auto_action.c`、`application/cmd/robot_cmd.c`
>
> 文中所有数值都是按公式推导的，**不是上板实测值**。上板时请以断点读出的实际值为准（方法见 11.4）。

## 8. 代码的三个层次

代码把事情拆成三层，各管一件事：

| 层 | 函数 | 什么时候算 | 算什么 |
|---|---|---|---|
| **规划** | `calculate_profile()` | 只在起一段时算一次 | 由位移 + 限幅**反解**出 7 段时间参数 `Tj / Ta / Tv`、峰值 `a_peak / v_peak`、总时长 `duration` |
| **同步** | `SCurveSyncGroup()` | 每段 `SCurveSetTarget()` 之后一次 | 各轴 `time_scale = T*/T_i`，把多轴拉到同一到达时刻 |
| **求值** | `calculate_state_raw()` | 每 5 ms 每轴一次 | 由当前 `time` 直接算出 `q / qd / qdd` |

规划是**一次性的逆问题**（给位移求时间），求值是**每周期正问题**（给时间求位置）。分开的好处：求值是闭式解、复杂度 O(1)、不依赖历史，所以能直接跳到任意时刻，也不会累积浮点误差。

### 8.1 核心结构体

每次起一段，规划结果都写进 `SCurveTrajectory`。调参时不需要改代码，直接读这几个字段就能知道发生了什么：

```c
typedef struct {
    float q, qd, qdd;         // 当前输出（下游从这里取位置和速度前馈）
    float q_start, target;    // 本段起点 / 终点
    float direction;          // 运动方向 ±1

    float vmax, amax, jmax;   // 限幅，由 SCurveInit() 设定
    float Tj, Ta, Tv;         // 7 段的三个时间参数 ← 见 10.2
    float v_peak, a_peak;     // 本段实际峰值速度 / 加速度
    float duration;           // 本段总时长

    float time;               // 已经走过的规划时间
    float time_scale;         // 多轴同步缩放系数 k
    SCurveState state;
} SCurveTrajectory;
```

---

## 9. 运行顺序

### 9.1 开机一次：`SCurveInit()`

每个关节一根独立的 S 曲线（`SCurveTrajectory traj[DOF]`，在 `robot_cmd.c` 里静态分配）。

`SCurveInit()` 只做三件事：**存限幅、清零状态、置 `state = SCURVE_IDLE`**。

> **注意**：`SCurveInit()` **不做任何规划**，第二参数 `q_init` 在本工程里传的是 `0.0f`，是个占位值，不是电机上电位置。真实起点在运行期由 `AutoActionHandler()` 每周期用实测角度覆盖 `traj[i].q`，起第一段时 `SCurveSetTarget()` 就是拿那个值当起点的。

### 9.2 事件那一拍：`reset_init()` / `grab_init()`

拨轮触发事件后，状态机先执行对应的 `*_init()`，里面调用 `TrajectorySequence_Init()`：拷贝路径点、清零进度、**重置 DWT 计时器**。

这一步**完全不碰轨迹**，轨迹还停在 IDLE。

### 9.3 首次进入 `*_run`：起第一段

`run_trajectory_sequence()` 首次被调用时：

```
dt = DWT_GetDeltaT()  →  夹到 TRAJ_DT_MAX
for i: SCurveUpdate(&traj[i], dt)     ← 全是 IDLE，内部直接 return，空转
if (current_segment == 0):
    start_segment(seq, traj, 0)
        for i: SCurveSetTarget(&traj[i], end->q[i])   ← 这里才真正规划
        SCurveSyncGroup(traj, DOF)
    current_segment++
```

**顺序上有一处容易看错**：`SCurveUpdate()` 排在 `start_segment()` **前面**。因为本拍 `state` 还是 IDLE/FINISHED，Update 是空转；起了新段后 `time = 0`，从下一拍才开始推进。所以触发那一拍下发的 `traj[i].q` 仍然是 `q_start`（即实测角），**不会跳变**。

`SCurveSetTarget()` 内部逻辑：

```
distance = |target - traj->q|      ← 用当前 q 当起点，不是用 q_init
if (distance < 1e-6) → state = FINISHED, return    ← 已在目标位就整段跳过
q_start   = traj->q
direction = sign(target - q_start)
qd = qdd = 0;  time = 0;  time_scale = 1
calculate_profile(traj)            ← 逆解出 Tj / Ta / Tv / duration
state = SCURVE_RUNNING
```

### 9.4 之后每 5 ms：稳定态循环

```
SCurveUpdate(&traj[i], dt)          ← 推进 + 求值
    time += dt
    if (time >= duration):  time = duration
                            q = target;  qd = qdd = 0;  state = FINISHED
    else:                   calculate_state(traj)
                                calculate_state_raw()   ← 分段求值
                                qd /= k;  qdd /= k*k    ← 补链式法则因子

segment_finished(traj)              ← 所有轴都 !RUNNING ？
    是 → start_segment(下一段)  或  seq.finished = 1
```

### 9.5 状态机的三种出口

| 出口 | 条件 | 效果 |
|---|---|---|
| 正常完成 | `seq.finished` | `event = MANUAL_EVENT_NONE`，回到手动 |
| 紧急停止 | `REFORMAT` 事件 | `FsmReset()`，强制回 `MANUAL_STATE` |
| 暂停保持 | **拨下 SB** | 整条链路不被调用，轨迹时间冻结（见 11.6） |

---

## 10. 规划原理（对照代码）

### 10.1 位移公式从哪来

由 7 段结构的对称性，**加速段（第 1~3 段）和减速段（第 5~7 段）位移相等**，各为 $D_a$。把常量加速度的几何积出来：

$$D_a = a_{peak} \cdot \left( T_j^2 + 1.5\,T_j T_a + 0.5\,T_a^2 \right)$$

总位移：

$$D = 2 D_a + v_{peak} \cdot T_v$$

代码里的 `distance_to_vmax` 就是这个式子在 $T_v = 0$ 时的取值（代入 $a_{peak} = A$）：

```c
distance_to_vmax = A * (Ta*Ta + 3.0f*Tj*Ta + 2.0f*Tj*Tj);
```

而求值代码里那个看起来莫名其妙的 `q3`，其实就是 $D_a$ 本身——**加速段恰好走完全程的一半**，这是对称轨迹的必然结果：

```c
q3 = traj->a_peak * (Tj*Tj + 1.5f*Tj*Ta + 0.5f*Ta*Ta);
```

### 10.2 `calculate_profile()` 的四个分支 = 谁先饱和

规划的本质是**由约束反解时间**。代码按"哪个限幅先饱和"依次排除：

| 情况 | 判据 | 物理含义 | 解 |
|---|---|---|---|
| **1** | $D \le 2 J T_{j,\max}^3$ | 连 $A_{\max}$ 都到不了，**纯 Jerk 限制** | $T_j = \left(\dfrac{D}{2J}\right)^{1/3}$，$T_a = T_v = 0$，$duration = 4T_j$ |
| **2** | $V/A \le T_{j,\max}$ | $V_{\max}$ 太矮，**到不了 $A_{\max}$** | $T_j = \sqrt{V/J}$，$T_a = 0$；再分有没有匀速段 |
| **3** | $D > distance\_to\_vmax$ | $A_{\max}$、$V_{\max}$ 都到，**有匀速段** | $T_v = \dfrac{D - distance\_to\_vmax}{V}$，$duration = 4T_j + 2T_a + T_v$ |
| **4** | 其余 | $A_{\max}$ 到得了，**到不了 $V_{\max}$** | 解二次方程 $D/A = T_a^2 + 3T_j T_a + 2T_j^2$ 求 $T_a$，$T_v = 0$ |

其中 $T_{j,\max} = A/J$，是"用最大 Jerk 把加速度从 0 拉到 $A_{\max}$ 所需的时间"。

**$T_a$ 和 $T_v$ 就是"如果不受限就插进来的常值段"**：

- $T_a = 0$ → 第 2、6 段消失（加速度不保持，直接冲上去又下来）
- $T_v = 0$ → 第 4 段消失（不匀速）
- 两者都为 0 → 退化成 4 段，这是位移很小时的形态

### 10.3 求值：分段积分，每段入口用闭式公式

每个常数 Jerk 段的积分就是 `integrate_jerk()`：

$$\ddot{q} = \ddot{q}_0 + j t, \qquad \dot{q} = \dot{q}_0 + \ddot{q}_0 t + \tfrac{1}{2} j t^2, \qquad q = q_0 + \dot{q}_0 t + \tfrac{1}{2}\ddot{q}_0 t^2 + \tfrac{1}{6} j t^3$$

常加速度段（第 2、4、6 段）就手写这三行。

> **关键设计**：每段的入口状态**不是从上一段累积来的**，而是直接用解析公式算出来的。例如第 2 段入口：
>
> ```c
> q0   = jmax * Tj * Tj * Tj / 6.0f;   // 第 1 段积分到 Tj 的位置
> qd0  = 0.5f * jmax * Tj * Tj;        // 第 1 段积分到 Tj 的速度
> qdd0 = traj->a_peak;                 // = J * Tj
> ```
>
> 好处有两个：**不累积浮点误差**；**求值和历史无关**——`calculate_state_raw()` 只看 `traj->time`，所以可以直接跳转到任意时刻。这也是它能做成每周期 O(1) 的原因。

**方向单独提出来**，只在最后乘一次：

```c
traj->q = traj->q_start + traj->direction * q;
```

所有局部推导都假设往正方向走，负方向时整体镜像。

### 10.4 多轴同步：时间伸缩 + 链式法则

这是整套代码里最漂亮的一步。

设缩放后的轨迹为 $q_{new}(t) = q_{orig}(t/k)$，由链式法则：

$$\dot{q}_{new}(t) = \frac{\dot{q}_{orig}(t/k)}{k}, \qquad \ddot{q}_{new}(t) = \frac{\ddot{q}_{orig}(t/k)}{k^2}, \qquad j_{new}(t) = \frac{j_{orig}(t/k)}{k^3}$$

而 $k = T^*/T_i \ge 1$（$T^*$ 取最慢轴），所以**三项全部变小**：

$$\downarrow \dot{q}, \quad \downarrow\downarrow \ddot{q}, \quad \downarrow\downarrow\downarrow j$$

**放慢永远不可能突破限幅**，这是同步策略安全性的来源。同时**几何路径不变**：每根轴在自己的关节空间里走同样的位置序列，只是慢放。最慢的那根轴拿到 $k = 1$，原样不动。

实现上是分开做的：

- `calculate_state_raw()` 只除时间：`t = traj->time / k`
- `calculate_state()` 补速度/加速度的因子：`qd /= k;  qdd /= k*k`

这样 `calculate_state_raw()` 内部所有中间公式都停留在"原始尺度"，不用到处带 $k$。

> **注意两点**：
>
> 1. "路径不变"指的是**关节空间**。末端轨迹是关节空间直线在笛卡尔空间下的像，一般是曲线。想让刀尖走笛卡尔直线，需要在上层做笛卡尔规划 + 逆解，规划器本身不用改。
> 2. `SCurveSyncGroup()` **只慢不快**。想让某个关节主导节奏，改的是**限幅**（让它成为或不成最慢轴），而不是改这个函数。

### 10.5 终点强制修正

`time >= duration` 时：

```c
traj->q   = traj->target;
traj->qd  = 0.0f;
traj->qdd = 0.0f;
traj->state = SCURVE_FINISHED;
```

两个目的：

1. 抹掉浮点累积误差（否则末态可能差 $10^{-4}$ 量级）；
2. 保证 `qd` **恰好**是 0——下游滑模控制的参考速度必须是干净的零，否则滑模面 $s = (\dot{q}_{ref} - \dot{q}_{实测}) + \lambda e$ 会留有残值。

---

## 11. 调参指南

### 11.1 可改性分级

| 层 | 位置 | 改起来 | 风险 |
|---|---|---|---|
| ① **限幅** | `auto_action.c` 的 `ARM_SCURVE_*` | 改宏 | **低**，只改快慢/柔度，不改正确性 |
| ② **路径点** | `auto_action.c` 的 `way_point[]` | 改数组 | **低**，但注意下标契约（见 11.5） |
| ③ **规划公式** | `calculate_profile()` | 重写 | **高**，改错终点对不上 target |
| ④ **求值** | `calculate_state_raw()` | **别动** | **很高**，闭式解，动一处就破 |
| ⑤ **接口语义** | `SCurveSetTarget()` 的 `qd=qdd=0` | 换算法 | **高**，见 12.1 |

日常遇到的问题 90% 都在 ①。

### 11.2 三个旋钮各管什么

默认值：`VMAX = 2.0`、`AMAX = 6.0`、`JMAX = 20.0`。先算出两个门槛：

$$T_{j,\max} = \frac{A}{J} = 0.3\ \text{s}, \qquad D_{A_{\max}} = \frac{2A^3}{J^2} = 1.08\ \text{rad}$$

**$D_{A_{\max}}$ 是关键分界线**，它决定一个段由谁主导：

| 段的位移 $D$ | 落入情况 | 谁说了算 | `duration` 的标度 |
|---|---|---|---|
| $D < 1.08$ rad | 情况 1 | **JMAX** | $4\left(\dfrac{D}{2J}\right)^{1/3}$ |
| $D > 1.08$ rad | 情况 3 / 4 | **VMAX 或 AMAX** | $\approx D/V$ |

举例：位移 0.2 rad 的段，$T_j = 0.171$ s、$a_{peak} = 3.42 < A_{\max}$、$v_{peak} = 0.585 < V_{\max}$——**连 $A_{\max}$ 都没碰到**，完全是 JMAX 在管。

#### JMAX —— 短段的唯一有效旋钮

标度是 $J^{-1/3}$，**非常迟钝**：

| 想达到 | 要改多少 |
|---|---|
| 快 21% | $J \times 2$ |
| 快 50% | $J \times 8$ |
| 追平五次曲线 | $J \approx 51$ |

代价是起停更猛。调到 51 之后 $D_{A_{\max}}$ 降到 0.166 rad，小位移段会从情况 1 跳到情况 2/4，那时 AMAX 开始参与。

#### VMAX —— 长段的旋钮

$duration \approx D/V$，线性关系。但**只对 $D > 1.08$ rad 的段有效**，对小段完全无用。改了没反应时，先确认是不是调错了旋钮。

#### AMAX —— 力矩上限

峰值力矩 $\tau \propto \ddot{q}$，而 $\ddot{q}$ 的峰值就是 $a_{peak}$。情况 2/3/4 里 $a_{peak} = A$，所以 **AMAX 直接就是电机的加速度上限**。过流、抖、冲击大就压它。

小位移段里 $a_{peak} = J T_j < A$，此时压 AMAX **没用**。

### 11.3 症状 → 改哪里

| 现象 | 改哪 | 怎么改 |
|---|---|---|
| 整体太慢 | JMAX（小段）/ VMAX（大段） | 先按 11.2 的门槛分类，别拧错旋钮 |
| 起停"咯噔"、抖 | JMAX ↓ | 收益递减，做好"多花很多时间换一点点柔"的准备 |
| 电机过流 / 峰值力矩大 | AMAX ↓ | 只对 $a_{peak} = A$ 的段有效 |
| 两关节快慢不协调 | 见下 | `SyncGroup` 已保证同时到达，不协调通常是限幅共用一组导致的 |
| 拨回 SB 时手臂一窜 | `TRAJ_DT_MAX` | 已修，见 11.6 |
| 某个路径点被"跳过" | 不是 bug | `distance < 1e-6` 时整段 0 时间跳过 |
| 走到路径点会"一顿一顿" | 不是参数问题 | 见 12.1 |

#### 两关节"快慢不协调"

现在限幅是**全轴共用一组**（`AutoActionInit()` 里循环设同一组宏）。如果两个关节用的是不同型号电机，共用一组必然有一方被亏待。

改成每轴一组：

```c
/* auto_action.c —— 把三个宏换成每轴一张表 */
static const float arm_vmax[DOF] = {2.0f, 2.0f};
static const float arm_amax[DOF] = {6.0f, 6.0f};
static const float arm_jmax[DOF] = {20.0f, 30.0f};   // 让较慢的关节给大一点
```

改完之后 `calculate_profile()` 和 `SCurveSyncGroup()` **一行都不用动**，它们本来就是单轴接口。

### 11.4 调试手法：别猜，直接读结构体

`SCurveTrajectory` 里的 `Tj / Ta / Tv / duration / a_peak / v_peak` 全都是公开字段。

在 `start_segment()` 的 `SCurveSyncGroup()` **之后**打一个断点，直接读这几个值就能确定该拧哪个旋钮：

| 观察到 | 结论 |
|---|---|
| `Tj < A/J`（即 < 0.3） | 情况 1，**JMAX 主导**，拧 JMAX |
| `Ta > 0 && Tv > 0` | 情况 3，**VMAX 和 AMAX 都在起作用** |
| `Ta > 0 && Tv == 0` | 情况 4，**AMAX 主导** |
| `a_peak == amax` | 加速度吃满了，压 AMAX 有效 |

一次断点就能定位，比来回试参数快得多。

### 11.5 路径点的下标契约

`way_point[]` 是**无下标的初始化列表**，注掉一行后面的点会整体前移，而各动作读的区间是硬编码的：

| 动作 | 读的下标 |
|---|---|
| `reset_init()` | `[0]` |
| `grab_init()` | `[1]`（原设计是 `[3N]`，`N` 为抓取点编号） |

以后加点 / 换点，建议改成**指定初始化器**，注掉一行不会再连坐：

```c
static const WayPoint way_point[28] = {
    [0] = {{0.2f, -0.1f}},
    [1] = {{1.53f, -2.61f}},
};
```

### 11.6 SB 开关的暂停语义

SB 是"**自动动作 / 摇杆手动**"的切换开关：

- **拨上** → `AutoActionHandler()`：跑状态机，拨轮触发自动动作，下发规划出的位置和速度前馈
- **拨下** → `RemoteControlSet()`：摇杆增量驱动目标角，速度前馈清零

拨下期间 `run_trajectory_sequence()` 整个不被调用，DWT 计数器停住。拨回来时 `DWT_GetDeltaT()` 返回的是**整个暂停时长**，直接进 `SCurveUpdate()` 会让 `traj->time` 一次越过 `duration`，轨迹瞬间落到段末——下游收到一记纯位置阶跃且 `qd` 被清 0，现象是**手臂猛地一窜**。

`TRAJ_DT_MAX = 0.05f` 就是挡这个的：单周期步长超过 50 ms（标称周期的 10 倍）就说明"没在跑"，夹住。语义是"**暂停期间轨迹冻结，恢复时从冻结点接着走**"。

调小可以更严格，但**别小于控制周期（5 ms）的 10 倍**，否则正常的任务抖动和调度延迟也会被夹。

---

## 12. 已知边界与改造方向

### 12.1 段与段之间会停稳

`SCurveSetTarget()` 每段都强制 `qd = qdd = 0`，因为**严格 7 段剖面的全部公式都建立在"起点速度 = 0、起点加速度 = 0"上**——10.1 里的 $D_a$ 公式、10.2 里的 `distance_to_vmax`，全是静止起步推出的。

后果是：多点序列里每个路径点处速度归零，手臂会走成"一顿一顿"的。

> **不要试图只删掉那两行清零。** 那样不会从"停稳"变成"平滑过渡"，而是变成"**终点对不上 target**"——因为轨迹仍然按静止起步的公式算，但实际从非零速度接上去。

**正解**是换成**在线 OTG**：把上一段的末速度作为下一段的入口状态。但这需要重写 `calculate_profile()`：入口速度非零后，分支会多出"能不能在到达目标前把速度和加速度都收回来"，还可能出现过冲需要先减速。工作量是算法级的。

**便宜的替代方案**：中间路径点如果只是"路过"而不是"要停"，就不该放进 `way_point`。先做路径点抽稀。

### 12.2 想让末端走笛卡尔直线

规划器不用改，它只认关节角。要做的是**上层**：笛卡尔空间插值 + 逆解，把结果喂进 `way_point`。

### 12.3 想要梯形速度曲线

把 `JMAX` 调到很大即可。$J \to \infty$ 时 $T_j \to 0$、$D_{A_{\max}} \to 0$，情况 1 永远不触发，退化成方波加速度的梯形速度曲线。一个宏就能切换，代价是平滑度。

### 12.4 手动模式的速度前馈

手动模式**刻意不加速度前馈**（`RemoteControlSet()` 里 `memset` 清零）。

原因：这一路是唯一不写 `target_arm_speed` 的分支。如果是在自动动作跑到一半时拨下 SB，这个字段还挂着轨迹最后下发的 `qd`，之后滑模面会因为那个非零残值持续为正，摇杆不动手臂也会朝那个方向自己漂。

清零后手动模式就是纯位置调节。想让手动点动也带前馈，可以按摇杆量算：

$$\dot{q}_{ref} = \frac{0.00001 \times rocker}{dt}$$

200 Hz 下约 $0.002 \times rocker$，摇杆打满 ±660 时约 1.32 rad/s。但这需要先把控制周期传进来，而且会改变手动手感，**建议先实测当前版本**再决定要不要加。

### 12.5 `SCurveStop()` 不能单独用来"停止自动动作"

`SCurveStop()` 把状态置成 `SCURVE_IDLE`，并把 `target` 改写成当前位置，看起来就是"停下"。但在本工程的序列驱动里有一个反直觉后果：

`segment_finished()` 判断的是"**没有任何轴处于 `SCURVE_RUNNING`**"。`SCurveStop()` 之后所有轴都是 IDLE，这个条件立刻成立——于是 `run_trajectory_sequence()` 认为"这一段走完了"，**推进到下一段**。结果是**越停越往前走**。

所以如果以后要做"强制中止自动动作"（区别于 SB 的暂停保持），`SCurveStop()` 之外必须**同时终止整个序列**：

```c
for (i = 0; i < DOF; i++)
    SCurveStop(&traj[i]);

seq.finished = 1;                    // 或者让 FSM 直接回 MANUAL_STATE
auto_action.event = MANUAL_EVENT_NONE;
```

另外，`SCurveStop()` 是**参考值阶跃归零**，不是"S 曲线减速停止"：调用时机械臂若正在运动，下游 SMC 的 $\dot{e}$ 会有一个 $-v_{peak}$ 的阶跃。要平顺停车，应让轨迹自己走到 `target`，或交给 SMC 去刹。

---

## 附录：本部分涉及的文件

| 文件 | 内容 |
|---|---|
| `modules/algorithm/trajectory_scurve.h` | 接口、`SCurveTrajectory` / `SCurveState` 定义 |
| `modules/algorithm/trajectory_scurve.c` | 规划（`calculate_profile`）、求值（`calculate_state*`）、同步（`SCurveSyncGroup`） |
| `modules/fsm/auto_action.c` | 路径点表、状态机、序列驱动（`run_trajectory_sequence`）、限幅宏 |
| `application/cmd/robot_cmd.c` | `traj[DOF]` 实例、`AutoActionHandler()`、SB 切换 |
