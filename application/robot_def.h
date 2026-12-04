/**
 * @file robot_def.h
 * @author NeoZeng neozng1@hnu.edu.cn
 * @author Even
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
 */
#pragma once // 可以用#pragma once代替#ifndef ROBOT_DEF_H(header guard)
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "ins_task.h"
#include "master_process.h"
#include "stdint.h"
#include "stdbool.h" // 下面结构体里的 bool。C23 起 bool 是关键字,但 C17 及更早必须显式包含,
                     // 否则换回 C17 的编译器(如 GCC 13)会报 unknown type name 'bool'

/* 开发板类型定义,烧录时注意不要弄错对应功能;修改定义后需要重新编译,只能存在一个定义! */
#define ONE_BOARD // 单板控制整车
// #define CHASSIS_BOARD //底盘板
// #define GIMBAL_BOARD  //云台板

// #define VISION_USE_VCP  // 使用虚拟串口发送视觉数据
//#define VISION_USE_UART // 使用串口发送视觉数据

/* 机器人重要参数定义,注意根据不同机器人进行修改,浮点数需要以.0或f结尾,无符号以u结尾 */
// 云台参数
#define YAW_CHASSIS_ALIGN_ECD 2711  // 云台和底盘对齐指向相同方向时的电机编码器值,若对云台有机械改动需要修改
#define YAW_ECD_GREATER_THAN_4096 0 // ALIGN_ECD值是否大于4096,是为1,否为0;用于计算云台偏转角度
#define PITCH_HORIZON_ECD 3412      // 云台处于水平位置时编码器值,若对云台有机械改动需要修改
#define PITCH_MAX_ANGLE 0           // 云台竖直方向最大角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
#define PITCH_MIN_ANGLE 0           // 云台竖直方向最小角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
// 发射参数
#define ONE_BULLET_DELTA_ANGLE 60    // 发射一发弹丸拨盘转动的距离(输出轴角度,deg),由机械设计图纸给出
#define REDUCTION_RATIO_LOADER 49.0f // 仅 DJI 拨盘(M2006/M3508)使用; DM4340 为输出轴直驱,不使用本宏
#define NUM_PER_CIRCLE 6             // 拨盘一圈的装载量(360 / ONE_BULLET_DELTA_ANGLE)

// 机器人底盘修改的参数,单位为mm(毫米)
#define WHEEL_BASE 350              // 纵向轴距(前进后退方向)
#define TRACK_WIDTH 300             // 横向轮距(左右平移方向)
#define CENTER_GIMBAL_OFFSET_X 0    // 云台旋转中心距底盘几何中心的距离,前后方向,云台位于正中心时默认设为0
#define CENTER_GIMBAL_OFFSET_Y 0    // 云台旋转中心距底盘几何中心的距离,左右方向,云台位于正中心时默认设为0
#define RADIUS_WHEEL 60             // 轮子半径
#define REDUCTION_RATIO_WHEEL 19.0f // 电机减速比,因为编码器量测的是转子的速度而不是输出轴的速度故需进行转换

#define GYRO2GIMBAL_DIR_YAW 1   // 陀螺仪数据相较于云台的yaw的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_PITCH 1 // 陀螺仪数据相较于云台的pitch的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_ROLL 1  // 陀螺仪数据相较于云台的roll的方向,1为相同,-1为相反

// 检查是否出现主控板定义冲突,只允许一个开发板定义存在,否则编译会自动报错
// #if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || 
//     (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  
//     (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
// #error Conflict board definition! You can only define one board type.
// #endif

/* ---------------- 板间(双板)CAN通信配置 ---------------- */
#define BOARD_COMM_CAN2 (&hcan2)        // 板间通信的CAN外设
#define BOARD_COMM_MASTER_TX_TO_CHASSIS_ID 0x312u // 主控板发送 / 从板接收
#define BOARD_COMM_CHASSIS_SLAVE_TX_ID 0x311u  // 从板发送 / 主控板接收
#define BOARD_COMM_DAEMON_COUNT 50u    // 通信看门狗计数(单位:调用周期),连续这么多次收不到就判离线

#define BOARD_COMM_CAN1 (&hcan1)        // 板间通信的CAN外设
#define BOARD_COMM_MASTER_TX_TO_GIMBAL_ID 0x314u // 主控板发送 / 从板接收
#define BOARD_COMM_GIMBAL_SLAVE_TX_ID 0x313u  // 从板发送 / 主控板接收


#pragma pack(1) // 压缩结构体,取消字节对齐,下面的数据都可能被传输
/* -------------------------基本控制模式和数据类型定义-------------------------*/
/**
 * @brief 这些枚举类型和结构体会作为CMD控制数据和各应用的反馈数据的一部分
 *
 */
// 机器人状态
typedef enum
{
    ROBOT_INIT = 0, // 上电进入初始化状态
    ROBOT_DIE,      // 死亡状态
    ROBOT_READY,    // 就绪状态
    ROBOT_STOP,
} Robot_Status_e;

// 应用状态
typedef enum
{
    APP_OFFLINE = 0,
    APP_ONLINE,
    APP_ERROR,
} App_Status_e;

// 底盘模式设置
/**
 * @brief 后续考虑修改为云台跟随底盘,而不是让底盘去追云台,云台的惯量比底盘小.
 *
 */
typedef enum
{
    CHASSIS_ZERO_FORCE = 0,    // 电流零输入
    CHASSIS_ROTATE,            // 小陀螺模式
    CHASSIS_NO_FOLLOW,         // 不跟随，允许全向平移
    CHASSIS_FOLLOW_GIMBAL_YAW, // 跟随模式，底盘叠加角度环控制
} chassis_mode_e;

// 云台模式设置
typedef enum
{
    GIMBAL_MODE_STOP = 0, // 无力状态
    GIMBAL_MODE_ENABLE,   //
} gimbal_mode_e;

// 发射模式设置
typedef enum
{
    SHOOT_OFF = 0,
    SHOOT_ON,
} shoot_mode_e;
typedef enum
{
    FRICTION_OFF = 0, // 摩擦轮关闭
    FRICTION_ON,      // 摩擦轮开启
} friction_mode_e;

typedef enum
{
    LID_OPEN = 0, // 弹舱盖打开
    LID_CLOSE,    // 弹舱盖关闭
} lid_mode_e;

typedef enum
{
    LOAD_STOP = 0,  // 停止发射
    LOAD_REVERSE,   // 反转
    LOAD_1_BULLET,  // 单发
    LOAD_3_BULLET,  // 三发
    LOAD_BURSTFIRE, // 连发
} loader_mode_e;

// 功率限制,从裁判系统获取,是否有必要保留?
typedef struct
{ // 功率控制
    float chassis_power_mx;
} Chassis_Power_Data_s;

/* ----------------CMD应用发布的控制数据,应当由gimbal/chassis/shoot订阅---------------- */
/**
 * @brief 对于双板情况,遥控器和pc在云台,裁判系统在底盘
 *
 */
// cmd发布的底盘控制数据,由chassis订阅
typedef struct
{
    // 控制部分
    float vx;           // 前进方向速度
    float vy;           // 横移方向速度
    float wz;           // 旋转速度
    float offset_angle; // 底盘和归中位置的夹角
    chassis_mode_e chassis_mode;
    int chassis_speed_buff;
    // UI部分
    //  ...

} Chassis_Ctrl_Cmd_s;

// cmd发布的云台控制数据,由gimbal订阅
typedef struct
{ // 云台角度控制
    float target_arm_angle[7];

    /* 目标角速度,单位 rad/s,下标与 target_arm_angle 一一对应.
     *
     * 规划器给出(五次曲线填 traj.vel, S曲线填 traj[i].qd), gimbal 把它
     * 当作 SMC 的速度前馈 speed_ref 传给 DMMotorSMCSetRef/RSMotorSMCSetRef.
     *
     * 不使用本字段的调用方填 0 即可: 全 0 时 SMC 退化为纯位置调节,
     * 行为与加这个字段之前完全一致. */
    float target_arm_speed[7];

    /* 各关节的重力补偿力矩, 单位 N*m, 下标与 target_arm_angle 一一对应.
     *
     * 这一栏是 cmd 算、gimbal 用的: 重力矩只跟机构构型(角度)有关, 算法和
     * 连杆参数都在 cmd 侧的 grav_comp 模块里, 而电机在 gimbal 侧, 所以借这条
     * 已有的消息带过去, gimbal 收到后直接 DMMotorSMCSetFeedforward
     * 转发给对应电机. 不这么做就得把连杆参数和整个 robotics 库再塞进 gimbal。
     *
     * 不使用本字段的调用方全填 0 即可: 全 0 时 SMC 的前馈项为 0,
     * 行为与加这个字段之前完全一致。 */
    float arm_grav_torque[7];

    bool gimbal_motor_init_finish;
    gimbal_mode_e gimbal_mode;
} Gimbal_Ctrl_Cmd_s;

// cmd发布的发射控制数据,由shoot订阅
typedef struct
{
    shoot_mode_e shoot_mode;
    loader_mode_e load_mode;
    lid_mode_e lid_mode;
    friction_mode_e friction_mode;
    Bullet_Speed_e bullet_speed; // 弹速枚举
    uint8_t rest_heat;
    uint8_t heat_valid; // 1 = rest_heat 有效; 0 = 关闭热量限制(台架/未接裁判系统)
    float shoot_rate;   // 连续发射的射频,unit per s,发/秒

    /* Pitch 轴(独立于发射系统). 由 robot_cmd 从遥控器右竖直摇杆累加出目标角 */
    float pitch_stick;  // 累加出的目标角 rad(由摇杆增量驱动, 已在 robot_cmd 内夹到行程)
    uint8_t pitch_enable; // 1 = 遥控器在线, 允许 pitch 控制
} Shoot_Ctrl_Cmd_s;

/* Pitch 轴机械行程 rad(电机原始坐标系). robot_cmd 累加目标角和 pitch_ctrl 都会用它,
 * 必须两边一致; 确定实际行程后只改这里。 */
#define PITCH_MIN_RAD (-12.5f)
#define PITCH_MAX_RAD (12.5f)

/* ----------------gimbal/shoot/chassis发布的反馈数据----------------*/
/**
 * @brief 由cmd订阅,其他应用也可以根据需要获取.
 *
 */

typedef struct
{
    uint8_t rest_heat;           // 剩余枪口热量
    Bullet_Speed_e bullet_speed; // 弹速限制
    Enemy_Color_e enemy_color;   // 0 for blue, 1 for red

} Chassis_Upload_Data_s;

typedef struct
{
    attitude_t gimbal_imu_data;
    float feedback_arm_angle[7];
    float feedback_arm_torque[7];   /* 原始实测力矩, N*m, 供力反馈估计器减重力用 */
    float feedback_arm_speed[7];    /* 原始实测速度, rad/s, 供摩擦模型用 */
    bool gravity_ff_active;         /* 1 = 重力前馈正在生效, 力反馈才可减模型值 */
    bool gimbal_motor_init_finish;
    bool gimbal_state;
} Gimbal_Upload_Data_s;

typedef struct
{
    uint8_t state;              /* 0 stop / 1 ready / 2 single / 3 reverse / 4 fault */
    uint8_t busy;               /* 正在执行一发 */
    uint8_t pending_shots;      /* 三连发剩余发数 */
    uint8_t jam_retry;          /* 本发卡弹重试次数 */
    uint8_t heat_blocked;       /* 1 = 热量不足, 拒绝新请求 */
    uint8_t friction_ready;     /* 1 = 三个摩擦轮都到速 */
    uint16_t single_fire_count; /* 电流确认的累计出弹数 */
    float loader_speed_rad_s;   /* 拨盘输出轴角速度 */
    float loader_angle_rad;     /* 展开后的拨盘连续角 */
} Shoot_Upload_Data_s;


/* ----------------角度定点转换----------------*/
/* 1 LSB = 0.001 rad, int16 量程 ±32.767 rad, 分辨率约 0.057°, 对关节角足够
   注意不能直接用 Math_Constrain, 它是 void Math_Constrain(float*, min, max), 取指针不返值;
   而浮点数转 int16 超出范围是未定义行为, 必须自己限幅, 不能靠截断 */
#define ANGLE_FIXED_SCALE 1000.0f

static inline int16_t angle_to_fixed(float rad)
{
    float v = rad * ANGLE_FIXED_SCALE;
    if (v > 32767.0f)
        v = 32767.0f;
    if (v < -32768.0f)
        v = -32768.0f;
    return (int16_t)v;
}

static inline float angle_from_fixed(int16_t fix)
{
    return (float)fix / ANGLE_FIXED_SCALE;
}

// 主从板间通信：
typedef struct
{
    float vx;      // 前进方向速度
    float vy;      // 横移方向速度
    float theta_z; // 参考旋转角度
    float wz;      // 旋转速度
    float target_gimbal_angle[5];
    /* 以上可打包发送给从板 */

    uint8_t event; // 按位进行发送

} Master_Cmd_Data_To_Chassis_s;

typedef struct
{
    float feedback_gimbal_angle[7];
    float feedback_chassis_angle[5];
    float feedback_gimbal_torque[7]; /* [0] = 从板 J2 外部力矩残差, [1] = J3, N*m */
    uint8_t feedback_torque_valid;   /* 1 = 上面两路残差有效 */
    uint8_t event; // 按位进行发送
    bool gimbal_motor_init_finish;
} Chassis_Slave_Upload_Data_s;

typedef struct
{
    float target_gimbal_angle[5];
    /* 以上可打包发送给从板 */

    uint8_t event; // 按位进行发送

} Master_Cmd_Data_To_Gimbal_s;

typedef struct
{
    float feedback_gimbal_angle[7];
    float feedback_chassis_angle[5];
    float feedback_gimbal_torque[7]; /* [0] = 从板 J2 外部力矩残差, [1] = J3, N*m */
    uint8_t event; // 按位进行发送
    bool gimbal_motor_init_finish;
} Gimbal_Slave_Upload_Data_s;
#pragma pack() // 开启字节对齐,结束前面的#pragma pack(1)

#endif // !ROBOT_DEF_H