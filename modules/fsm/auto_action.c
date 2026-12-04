/**
 * @file auto_action.c/h
 * @author lihao
 * @brief  自动动作,结合有限状态机和三次插值规划
 * @version 1.0
 * @date 2026-04-29
 *
 * @copyright Copyright (c) 2026 SPR
 *
 */
#include "fsm.h"
#include "auto_action.h"
#include <stddef.h>
/* 参考工程此处 #include "pump.h"(气泵模块),但本文件从未调用任何 pump_* 函数,
 * 属于无用包含;且本工程没有 pump 模块,故移植时删除。 */
#include <string.h>
#include "bsp_dwt.h"


void SoftReset(void)
{
	if(0)
	{
		// __set_FAULTMASK(1);
		// NVIC_SystemReset();
	}
}

/* 函数声明 */
static void FsmReset(void);
static void reset_init(void);
static void reset_run(void);
static void grab_init(void);
static void grab_run(void);
static void store_init(void);
static void store_run(void);
static void climb_init(void);
static void climb_run(void);

/* ---------------- S 曲线限幅 ----------------
 * 这三个是"规划上限", 不是电机的物理极限。单轴一段的 duration 完全由它们
 * 决定, 多轴再由 SCurveSyncGroup() 按最慢的那根对齐(所以改这里会同时改变
 * 所有段的快慢和两轴的相对节奏)。
 *
 *   VMAX 关节最大角速度   rad/s     越大越快, 到点了就匀速走
 *   AMAX 关节最大角加速度 rad/s^2   越大越快, 但起停更"猛"
 *   JMAX 关节最大加加速度 rad/s^3   越小越柔, 也越慢; 这是 S 曲线相对
 *                                   五次曲线唯一多出来的那个旋钮
 *
 * 以本工程实测的路径为例(最大位移 0.2 rad 那一段, 即点1->点2):
 *   JMAX=20 时该段约 0.684 s, 而五次曲线的 compute_segment_time 给 0.5 s,
 *   也就是默认比原来慢约 37%。想追上原来的速度可以把 JMAX 提到 50 左右
 *   (4*Tj=0.5s -> Tj=0.125 -> J=d/(2*Tj^3)≈51)。
 * 位移更大的段(如 0.3->1.68, 共 1.38 rad)会先把 VMAX 或 AMAX 吃到, 那时
 * JMAX 只影响起停的柔度, 不再主导整段用时。 */
#define ARM_SCURVE_VMAX 2.0f  //V
#define ARM_SCURVE_AMAX 6.0f  //A
#define ARM_SCURVE_JMAX 20.0f //J

/* 单周期步长上限, 单位 s。
 *
 * 要防的是"两次 run_trajectory_sequence() 之间隔了很久", 于是
 * DWT_GetDeltaT() 返回一大段时间。那个值进了 SCurveUpdate() 会让
 * traj->time += dt 一次越过 duration, 轨迹瞬间落到本段终点, 下游 SMC 收到
 * 一记纯位置阶跃(且 qd 被清 0) —— 现象是手臂猛地一窜。
 *
 * ! 原来这条路是"SB 拨下再拨上"(拨下期间整段不被调用)。现在 SB 拨下会走
 *   AutoActionAbort() 把序列作废, 恢复时不会再有陈旧 dt, 那条路已经堵上。
 *   保留这个夹取是当保险: 任何让两次调用隔了很久的原因都会给出同样形状的
 *   坏 dt, 而代价只是每周期一次比较。 */
#define TRAJ_DT_MAX 0.05f

/* 变量声明 */
static AutoActionInstance auto_action; 		// 自动动作实例
static FSM_t fsm;
static uint16_t time = 0;

static TrajectorySequence seq;
static SCurveTrajectory* traj;   // 指向 DOF 根单轴 S 曲线, 由 AutoActionInit() 传入

/* 轨迹推进用的 DWT 计数器。
 * 在 TrajectorySequence_Init() 里重置、在 run_trajectory_sequence() 里读,
 * 两处都在本文件内, 不依赖 AutoActionRun() 的调用顺序。 */
static uint32_t traj_dwt_cnt = 0;

static const WayPoint way_point[28] = {
		// 复位点
    // {{0.3f, -0.4f}},   		// 点0
    // {{0.3f, -0.3f}},  // 点1
    {{0.0f, 0.0f,0.0f,0.0f,0.0f}},   			// 点2

	//抓取点
	// {{1.68f, -0.06f}},   		// 点3
	// {{1.68f, -2.61f}},  // 点4   			
	{{0.348f, 0.826f, 0.429f, 0.623f, 0.875f}},
	{{0.685f, 2.079f, 0.929f, 0.706f, 0.885f}},
};

/*	能量单元编号
				1
		6				2
		5				3
				4
*/
FsmTable_t AutoActionTable[] = {
	{MANUAL_STATE, 			MANUAL_EVENT_NONE, 		MANUAL_STATE, 		NULL},

	{MANUAL_STATE, 			REPOSITION_EVENT, 		RESET_STATE, 			reset_init},
	{RESET_STATE, 			REPOSITION_EVENT, 		MANUAL_STATE, 		reset_run},

	{MANUAL_STATE, 			START_GRAB_1, 		GRAB_STATE, 		grab_init},
	{MANUAL_STATE, 			START_GRAB_2, 		GRAB_STATE, 		grab_init},
	{MANUAL_STATE, 			START_GRAB_3, 		GRAB_STATE, 		grab_init},
	{MANUAL_STATE, 			START_GRAB_4, 		GRAB_STATE, 		grab_init},
	{MANUAL_STATE, 			START_GRAB_5, 		GRAB_STATE, 		grab_init},
	{MANUAL_STATE, 			START_GRAB_6, 		GRAB_STATE, 		grab_init},

	{GRAB_STATE, 			START_GRAB_1, 		MANUAL_STATE, 		grab_run},
	{GRAB_STATE, 			START_GRAB_2, 		MANUAL_STATE, 		grab_run},
	{GRAB_STATE, 			START_GRAB_3, 		MANUAL_STATE, 		grab_run},
	{GRAB_STATE, 			START_GRAB_4, 		MANUAL_STATE, 		grab_run},
	{GRAB_STATE, 			START_GRAB_5, 		MANUAL_STATE, 		grab_run},
	{GRAB_STATE, 			START_GRAB_6, 		MANUAL_STATE, 		grab_run},

	{MANUAL_STATE, 			START_STORE_L, 		STORE_STATE, 		store_init},
	{MANUAL_STATE, 			START_STORE_R, 		STORE_STATE, 		store_init},

	{STORE_STATE, 			START_STORE_L, 		MANUAL_STATE, 		store_run},
	{STORE_STATE, 			START_STORE_R, 		MANUAL_STATE, 		store_run},

	{MANUAL_STATE, 			CLIMB_EVENT, 		CLIMB_STATE, 			climb_init},
	{CLIMB_STATE, 			CLIMB_EVENT, 		MANUAL_STATE, 		climb_run},

	{GRAB_STATE, 		REFORMAT, 		MANUAL_STATE, 			FsmReset},
	{STORE_STATE, 	REFORMAT, 		MANUAL_STATE, 			FsmReset},
	{RESET_STATE, 	REFORMAT, 		MANUAL_STATE, 			FsmReset},
};

/**
 * @brief 	自动动作初始化
 * @param	traj_	DOF 根单轴 S 曲线组成的数组, 由调用方静态分配
 * @retval	自动动作实例指针
 */
AutoActionInstance *AutoActionInit(SCurveTrajectory* traj_)
{
	uint8_t i;

	FsmRegist(&fsm, AutoActionTable);
	/* ! 参考工程此处硬编码 fsm.size = 47,但 AutoActionTable 实际只有 24 项。
	 *   FsmEventHandle 会按 size 遍历状态表,47 > 24 会越界读约 368 字节的相邻内存,
	 *   把垃圾数据当成状态表项参与匹配,可能触发错误的状态跳转。
	 *   这里改成按数组实际长度计算。 */
	fsm.size = sizeof(AutoActionTable) / sizeof(AutoActionTable[0]);
	FsmStateTransfer(&fsm, MANUAL_STATE);
	auto_action.event = MANUAL_EVENT_NONE;

	traj = traj_;

	/* 限幅只在这里设一次: SCurveSetTarget() 不碰 vmax/amax/jmax,
	 * 所以整条自动动作序列共用这一组参数, 不必每段重设。
	 *
	 * ! q_init 先填 0 —— 此刻还不知道机械臂在哪。真实起点由
	 *   AutoActionHandler() 在非规划期间每周期同步实测角度写进 traj[i].q,
	 *   起第一段时 SCurveSetTarget() 就是以那个值为起点的。 */
	for (i = 0; i < DOF; i++)
	{
		SCurveInit(&traj[i], 0.0f,
		           ARM_SCURVE_VMAX, ARM_SCURVE_AMAX, ARM_SCURVE_JMAX);
	}

	return &auto_action;
}

static void TrajectorySequence_Init(TrajectorySequence *seq,
                            const WayPoint *points,
                            uint8_t num)
{
  seq->total_points = num;
  seq->current_segment = 0;
  seq->finished = 0;

  for (uint8_t i = 0; i < num; i++)
  {
      seq->points[i] = points[i];
  }

  /* 每个 *_init() 都会走到这里, 也就是每条序列的起点, 从这里开始计时。
   * ! 不在这里重置的话: 在手动状态下调试几十秒再切进自动动作, DWT 计数器
   *   还停在切出去的那一刻, 第一次 run_trajectory_sequence() 会把这整段
   *   时间一次性加到轨迹时间上, 直接越过 duration 跳到终点。 */
  DWT_GetDeltaT(&traj_dwt_cnt);
}

/**
 * @brief 	起一段新轨迹: 两轴都以当前参考位置为起点指向 idx 号路径点,
 *        	再交给 SCurveSyncGroup() 把两轴拉到同一个到达时刻。
 */
static void start_segment(TrajectorySequence *seq,
                          SCurveTrajectory *traj,
                          uint8_t idx)
{
	const WayPoint *end = &seq->points[idx];
	uint8_t i;

	/* ! 这里不能调 SCurveInit(): 它会把 q 重置成传入的 q_init, 而 traj[i].q
	 *   此刻正是上一段的终点、也是这一段该用的起点, 重置等于把它抹掉。
	 *   SetTarget() 自己会用 traj[i].q 作起点, 限幅则沿用 Init 时设的那组。 */
	for (i = 0; i < DOF; i++)
	{
		SCurveSetTarget(&traj[i], end->q[i]);
	}

	/* 必须在所有 SetTarget() 之后: SyncGroup 读的是各轴刚算出来的 duration。
	 * 只有一根轴在动时它是空操作(k 恒为 1)。 */
	SCurveSyncGroup(traj, DOF);
}

/**
 * @brief 	本段是否走完: 所有轴都不再处于 RUNNING 即为走完。
 *
 * 用 SCurveIsActive() 而不是 SCurveIsFinished(): 某根轴本来就在目标位置时
 * SetTarget() 会直接把它置成 FINISHED, 而另一根还在跑, 这时整段并未结束。
 * 反过来, 若两轴都已在目标位置, 这里立刻返回 1, 该段被跳过 —— 和原来
 * 五次曲线那边 traj->t >= traj->T 在 T=0 时立即推进的行为一致。
 */
static uint8_t segment_finished(const SCurveTrajectory *traj)
{
	uint8_t i;

	for (i = 0; i < DOF; i++)
	{
		if (SCurveIsActive(&traj[i]))
			return 0;
	}

	return 1;
}

static void run_trajectory_sequence(TrajectorySequence *seq,
                             SCurveTrajectory *traj)
{
  float dt;
  uint8_t i;

  // 如果已经完成全部轨迹
  if (seq->finished)
      return;

  /* 本周期步长。计数器由 TrajectorySequence_Init() 在序列起点重置过,
   * 所以这里取到的就是"距上一周期"的时间, 不会把空闲期也算进来。
   * 上限的用途见 TRAJ_DT_MAX 的说明: 挡住"中途拨下 SB 再拨回来"那条路。 */
  dt = DWT_GetDeltaT(&traj_dwt_cnt);
  if (dt > TRAJ_DT_MAX)
      dt = TRAJ_DT_MAX;

  /* 先推进一个周期, 让 traj[i].q/qd 反映本周期位置。非 RUNNING 的轴
   * SCurveUpdate() 内部会直接返回, 所以冷启动时调它也是安全的。 */
  for (i = 0; i < DOF; i++)
  {
      SCurveUpdate(&traj[i], dt);
  }

	// 规划第一个点
	if (seq->current_segment == 0)
	{
		/* 起点就是 traj[i].q —— 非规划期间 AutoActionHandler() 一直把它
		 * 同步成机械臂实测角度, 所以这里取到的就是当前位置 */
		start_segment(seq, traj, 0);
		seq->current_segment++;
	}

  // 判断当前段是否完成
  if (segment_finished(traj))
  {
    // 判断是否结束
    if (seq->current_segment >= seq->total_points)
    {
      seq->finished = 1;
      return;
    }

    // 初始化规划下一段轨迹
    start_segment(seq, traj, seq->current_segment);
		seq->current_segment++;
  }
}


/**
 * @brief 	自动动作处理函数
 *
 */
void AutoActionRun(void)
{
	FsmEventHandle(&fsm, auto_action.event);

	SoftReset();
}

/**
 * @brief 	中止当前自动动作, 让系统干净地回到"手动 + 无事件"状态
 *
 * 语义是"放弃这条轨迹", 不是"暂停": 中止后不会从中断点接着走, 停在手动状态,
 * 拨轮可以重新触发任意事件。
 *
 * 调用时机由调用方决定(本工程是 SB 下降沿)。这里只负责把状态一次性理干净,
 * 不做去重 —— 重复调用是无害的空操作:
 *   SCurveStop 对 IDLE 的轴只会重写 target = q;
 *   FsmStateTransfer 到 MANUAL_STATE 是幂等的;
 *   event 已经是 NONE 时再赋 NONE 无副作用。
 */
void AutoActionAbort(void)
{
	uint8_t i;

	/* 1. 轨迹就地停住。
	 * SCurveStop() 把 state 置成 SCURVE_IDLE 并把 target 改写成当前 q,
	 * 于是调用方的"有没有轴在跑"判断立刻变 0, 下发会切回"跟实测角度"那条
	 * 分支(见 robot_cmd.c 的 AutoActionHandler)。SCurveTrajectory 的结构体
	 * 也一并自洽了, 不会留一个指向已放弃目标的 target。 */
	for (i = 0; i < DOF; i++)
	{
		SCurveStop(&traj[i]);
	}

	/* 2. 序列作废。
	 * ! 不能省。SCurveStop() 之后所有轴都是 IDLE, segment_finished() 会返回 1,
	 *   这条序列只要再被推进一次就会被判成"本段走完"而翻到下一段 ——
	 *   表现是"越停越往前走"。 */
	seq.finished = 1;

	/* 3. 状态机回手动。
	 * 直接 FsmStateTransfer, 而不是发一个 REFORMAT 事件让表去转:
	 * REFORMAT 在 AutoActionTable 里只覆盖 GRAB / STORE / RESET 三个状态,
	 * CLIMB_STATE 没有对应条目 —— 从那边发会匹配不上, FsmEventHandle 静默
	 * 什么都不做, 状态机就卡在 CLIMB_STATE 里出不来。
	 * FsmStateTransfer() 内部会把 transfer_flag 清零, 不留悬挂的转移标志。 */
	FsmStateTransfer(&fsm, MANUAL_STATE);

	/* 4. 子流程复位, 与 FsmReset() 保持一致。
	 * 下次再进 GRAB/STORE 时是从 Pre_* 开始, 而不是停在上次中断的那个子阶段。 */
	// auto_action.grab_flow = Pre_grab;
	// auto_action.store_flow = Pre_store;

	/* 5. 清事件。
	 * ! 这才是"能触发别的事件"的关键。AutoActionEventTransfer() 的第一道门
	 *   就是 if (event == MANUAL_EVENT_NONE), 不清的话新事件永远设不进来,
	 *   拨轮怎么打都不会有反应。 */
	auto_action.event = MANUAL_EVENT_NONE;
}


static void FsmReset(void)
{
	auto_action.grab_flow = Pre_grab;
	auto_action.store_flow = Pre_store;
	auto_action.event = MANUAL_EVENT_NONE;
	fsm.transfer_flag = 1;
}


/***********************************************************************************************************************
 * @brief 姿态复位
 **********************************************************************************************************************/
static void reset_init(void)
{
	TrajectorySequence_Init(&seq, &way_point[0], 1);
	fsm.transfer_flag = 1; // 初始化结束,状态转移
}

static void reset_run(void)
{
	run_trajectory_sequence(&seq, traj);

	if (seq.finished)
	{
		fsm.transfer_flag = 1;
		auto_action.event = MANUAL_EVENT_NONE;
	}
}

static void grab_init(void)
{
	// uint8_t idx = 3 * auto_action.event;
	TrajectorySequence_Init(&seq, &way_point[1], 2);
	fsm.transfer_flag = 1; // 初始化结束,状态转移
}

static void grab_run(void)
{// 状态机中的状态机 :)
	// switch (auto_action.grab_flow)
	// {
	// 	case Pre_grab:
	// 		run_trajectory_sequence(&seq, traj);
	// 		// memcpy(auto_action.target_angle, traj->pos, sizeof(traj->pos)); // 应该可以注释掉

	// 		if (seq.finished)
	// 		{
	// 			auto_action.grab_flow = Grabbing;
	// 		}
	// 		break;

	// 	case Grabbing:
	// 		uint8_t idx = 3 * auto_action.event + 2;
	// 		TrajectorySequence_Init(&seq, &way_point[idx], 1);
	// 		if (auto_action.IsGrabbing == 1) // 等待夹爪闭合
	// 			auto_action.grab_flow = Post_grab;
	// 		break;

	// 	case Post_grab:
	// 		run_trajectory_sequence(&seq, traj);

	// 		if (seq.finished)
	// 		{
	// 			auto_action.grab_flow = Pre_grab;
	// 			fsm.transfer_flag = 1;
	// 			auto_action.event = REPOSITION_EVENT; // 待修改为存放动作
	// 		}
	// 		break;

	// 	default:
	// 		break;
	// }
	run_trajectory_sequence(&seq, traj);

	if (seq.finished)
	{
		fsm.transfer_flag = 1;
		auto_action.event = MANUAL_EVENT_NONE;
	}
}

static void store_init(void)
{
	uint8_t idx = 3 * auto_action.event;
	TrajectorySequence_Init(&seq, &way_point[idx], 1);	// 2
	auto_action.IsGrabbing = 1;
	fsm.transfer_flag = 1; // 初始化结束,状态转移
}

static void store_run(void)
{// 状态机中的状态机 :)
	switch (auto_action.store_flow)
	{
		case Pre_store:
			run_trajectory_sequence(&seq, traj);

			if (seq.finished)
			{
				auto_action.store_flow = Releasing;
			}
			break;

		case Releasing:
			uint8_t idx = 3 * auto_action.event + 2;
			// TrajectorySequence_Init(&seq, &way_point[idx], 1);
			// if (auto_action.IsGrabbing == 0) // 等待夹爪松开
			// 	auto_action.grab_flow = Post_store;

			if (auto_action.IsGrabbing == 0) // 等待夹爪松开
			{
				auto_action.store_flow = Pre_store;
				fsm.transfer_flag = 1;
				auto_action.event = REPOSITION_EVENT;
			}
			break;

		case Post_store:
			// run_trajectory_sequence(&seq, traj);

			if (seq.finished)
			{
				auto_action.store_flow = Pre_store;
				fsm.transfer_flag = 1;
				auto_action.event = REPOSITION_EVENT;
			}
			break;

		default:
			break;
	}
}

// 爬台阶姿态
static void climb_init(void)
{
	TrajectorySequence_Init(&seq, &way_point[27], 1);
	fsm.transfer_flag = 1; // 初始化结束,状态转移
}

static void climb_run(void)
{
	run_trajectory_sequence(&seq, traj);

	if (seq.finished)
	{
		fsm.transfer_flag = 1;
		auto_action.event = MANUAL_EVENT_NONE;
	}
}
