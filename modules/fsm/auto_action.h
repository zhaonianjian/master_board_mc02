#ifndef __ENGINEER_HEHAVIOR_H__
#define __ENGINEER_HEHAVIOR_H__

#include "main.h"
#include "stdbool.h"
/* 轨迹算法用 S 曲线(限加加速度);
 * trajectory_planning.h 保留包含,因为它定义了本文件 WayPoint 用到的 DOF。
 * 五次曲线那套(QuinticTrajectory / compute_segment_time)仍然编在工程里,
 * 想换回去就在 auto_action.c 里改 run_trajectory_sequence 的调用。 */
#include "trajectory_planning.h"
#include "trajectory_scurve.h"

#define DEFALT_8010_DELTA_ANGLE		0.00632f
#define DEFALT_3508_DELTA_ANGLE		0.5f
#define DEFALT_4310_DELTA_ANGLE		0.01264f
#define DEFALT_2006_DELTA_ANGLE		0.13f
#define AUTO_increment 				0.00632f  //660/10*0.0002


//4310
#define COMBOS_4310_OFFSET_ANGLE	-0.94834805f

//
#define RATE_8010					6.33f
#define RATE_4310					1.0f

//
#define RISING_DELAY_TIME			1500

//
#define OPEN 						19999
#define CLOSE 						0

#define MAX_POINTS 50

typedef enum{
	/* 手动状态下自动动作启动事件 */
	MANUAL_EVENT_NONE = 0, // 不启动

	START_GRAB_1,
	START_GRAB_2,
	START_GRAB_3,
	START_GRAB_4,
	START_GRAB_5,
	START_GRAB_6,

	START_STORE_L,
	START_STORE_R,

	REPOSITION_EVENT,

	CLIMB_EVENT,

	REFORMAT,		// 重置状态机
}EVENT_ID;

typedef enum{
	/* 手动状态 */
	MANUAL_STATE = 0,
	/* 自动状态 */
	GRAB_STATE,
	STORE_STATE,
	RESET_STATE,
	CLIMB_STATE,
}STATE;

typedef enum
{
	Pre_grab = 0,
	Grabbing,
	Post_grab,
} GrabFlow;

typedef enum
{
	Pre_store = 0,
	Releasing,
	Post_store,
} StoreFlow;

typedef struct {
    float q[DOF];   // 关节角
} WayPoint;

typedef struct {
    WayPoint points[MAX_POINTS];
    uint8_t total_points;

    uint8_t current_segment;   // 当前执行到第几段（i -> i+1）
    uint8_t finished;          // 是否全部完成
} TrajectorySequence;


/**
 * @brief 机械臂自动动作状态机实例
 */
typedef struct
{
	int event;
	float target_angle[6]; // 目标角度
	uint8_t IsGrabbing;
	GrabFlow grab_flow;
	StoreFlow store_flow;
} AutoActionInstance;


// void TrajectorySequence_Init(TrajectorySequence *seq,
//                             const WayPoint *points,
//                             uint8_t num);

/* traj_ : DOF 根单轴 S 曲线组成的数组, 由调用方静态分配后传进来。
 * 规划期间 AutoActionRun() 每周期推进它, 位置/速度由调用方从
 * traj_[i].q / traj_[i].qd 取走。 */
extern AutoActionInstance *AutoActionInit(SCurveTrajectory* traj_);
extern void AutoActionRun(void);

/* 中止当前自动动作: 轨迹就地停住、序列作废、状态机回 MANUAL_STATE 并清事件。
 * 调用方在"自动动作被判出局"时调一次即可(本工程是 SB 拨下), 不要在自动动作
 * 正在跑的每个周期都调。中止之后就停在手动状态, 事件为 NONE,
 * AutoActionEventTransfer() 可以重新接收新事件。 */
extern void AutoActionAbort(void);

#endif
