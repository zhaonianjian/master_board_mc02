/**
 * @file rsmotor.h
 * @brief 灵足(RS/RobStride)电机驱动,移植自 Engineer_arm 工程,适配本工程的FDCAN+H723
 *
 * 协议要点(29位扩展帧仲裁ID,位域 {id:8; data:16; mode:5; reserved:3}):
 *   主机 -> 电机:  id = 电机ID,  data = 主机ID,       mode = 通信类型
 *   电机 -> 主机:  id = 主机ID,  data = 电机ID|状态,  mode = 0x2
 * 即反馈帧的id/data和命令帧是互换的,解析时不要按命令帧的语义去读。
 */

#ifndef RSMOTOR_H
#define RSMOTOR_H
#include <stdint.h>
#include "bsp_can.h"
#include "controller.h"
#include "smc.h"
#include "motor_def.h"
#include "daemon.h"

/* 挂载的灵足电机数量,必须 >= 实际注册的数量,否则数组越界 */
#define RS_MOTOR_CNT 6

/* 量程,与电机参数表对应.换型号(RS02/RS04/RS06)时按手册改,量程错了力矩/角度全错 */
#define RS_P_MIN  (-12.57f)
#define RS_P_MAX  12.57f
#define RS_V_MIN  (-44.0f)
#define RS_V_MAX  44.0f
#define RS_KP_MIN 0.0f
#define RS_KP_MAX 500.0f
#define RS_KD_MIN 0.0f
#define RS_KD_MAX 5.0f
#define RS_T_MIN  (-17.0f)
#define RS_T_MAX  17.0f

/* 速度误差(微分通道)一阶低通的时间常数 RC=1/(2*pi*fc),单位s,置0=不滤波
 *
 * 达妙那边必须滤: 它的速度反馈是12位的(1LSB=0.022rad/s),1个LSB的抖动就会被
 * 边界层内的等效增益 Kd_eq=Ks/phi 放大成顶满整个切换增益的力矩.
 * 灵足的速度反馈是16位(±44rad/s,1LSB=0.00134rad/s),量化噪声比达妙小16倍;
 * 而且实机数据表明达妙那路40Hz低通在26Hz处已经带来约33°相位滞后、收益为负,
 * 所以这里默认关闭. 若实机上速度读数确实毛刺明显,再改成0.002~0.004 */
#define RS_SMC_DERIV_LPF_RC 0.0f

/**
 * @brief 控制方式. 默认0=PID串级,与实例被memset清零后的初值一致,
 *        所以老代码不设这个字段时行为不变
 */
typedef enum
{
    RS_CTRL_TYPE_PID = 0, // PID串级,按motor_settings里的闭环位走
    RS_CTRL_TYPE_SMC,     // 滑模控制,见RSMotorSMCInit
} RS_Motor_Ctrl_Type_e;

/* 主机ID基址:电机参数表里的"主机ID/上位机ID"必须配成 RS_MASTER_ID_BASE + 电机ID,
 * 反馈帧仲裁ID的低8位就是它,配错的现象是电机能转但读不到反馈(measure全0) */
#define RS_MASTER_ID_BASE 0x10

/* 通信类型,即29位仲裁ID的mode字段 */
#define RS_MODE_MIT         0x1
#define RS_MODE_FEEDBACK    0x2
#define RS_MODE_PARAM_WRITE 0x12

/* 反馈帧的完整29位仲裁ID = (mode<<24) | (电机自身ID<<8) | 主机ID
 * 用作rx_id,同时也是CANRegister里的重复注册判断依据 */
#define RS_FEEDBACK_CANID(motor_id)                             \
    (((uint32_t)RS_MODE_FEEDBACK << 24) |                       \
     (((uint32_t)(motor_id) & 0xFFu) << 8) |                    \
     (((uint32_t)RS_MASTER_ID_BASE + (uint32_t)(motor_id)) & 0xFFu))

/* 反馈帧接收掩码: 只比较mode和低8位的主机ID,忽略bit8~23的data字段.
 * ! data字段里装着电机自身ID和会变化的故障/状态位(使能后状态位会变成Run),
 *   所以过滤器绝不能对整帧ID做精确匹配: 那样只有"无故障且未使能"时能收到反馈,
 *   电机一使能反馈就消失,daemon随即判离线并把if_cmd清零,MIT帧停发,
 *   现象就是"能收到值却控制不了".参考工程用"掩码全放行+软件只比低8位"实现同一语义 */
#define RS_FEEDBACK_ID_MASK 0xFF0000FFu

/**
 * @brief 写入参数类型指引(参数表中的索引)
 */
typedef enum
{
    RS_RUN_MODE = 0x7005,
    RS_ANGLE_SET = 0x7016,
    RS_SPEED_LIMIT = 0x7017,
} RSMotor_ParamIndex_e;

/**
 * @brief  电机配置类型
 */
typedef enum
{
    RS_ENABLE = 0x3,
    RS_DISABLE = 0x4,
    RS_SET_ZERO_POSITION = 0x6,
    RS_SET_CANID = 0x7,
} RSMotor_ConfigType_e;

/**
 * @brief 29位扩展帧CANID的位域组成
 * @note  按ARM EABI小端位域布局:id=bit0~7, data=bit8~23, mode=bit24~28, reserved=bit29~31,
 *        与协议一致(不要改成大端,也不要依赖pack/别名转换,收发都走RSMotorPackExId/UnpackExId)
 */
typedef struct
{
    uint32_t id:8;          // 目标地址,电机ID (发送) / 主机ID (反馈)
    uint32_t data:16;       // 数据区
    uint32_t mode:5;        // 通信类型
    uint32_t reserved:3;    // 保留位
} RSMotor_ExCanIdInfo_t;

typedef struct
{
    uint16_t motor_ID:8;        // 电机自身ID,取自反馈帧data字段的低8位
    uint16_t undervoltage:1;
    uint16_t overcurrent:1;
    uint16_t overheat:1;
    uint16_t encoder_error:1;
    uint16_t overload:1;
    uint16_t no_calibrated:1;
    uint16_t motor_status:2;

    float last_angle;
    float angle;            // 角度，单位rad
    float total_angle;      // 总角度，单位rad
    float speed;            // 角速度，单位rad/s
    float torque;           // 力矩，单位Nm
    float temperature;      // 温度，摄氏度
    int16_t total_round;    // 记录电机转过的圈数,正转加1,反转减1,在计算总角度时使用
    RSMotor_ExCanIdInfo_t rxCanIdEx; // 最近一帧反馈解包出的仲裁ID
} RSMotor_Measure_s;

typedef struct
{
    float angle_des;
    float speed_des;
    float torque_des;
    float Kp;
    float Kd;
    RSMotor_ExCanIdInfo_t txCanIdEx;
} RSMotor_Send_s;

typedef struct
{
    Motor_Control_Setting_s motor_settings;     // 电机控制设置
    Motor_Controller_s motor_controller;        // 电机控制器
    Motor_Working_Type_e stop_flag;             // 电机使能标志
    RSMotor_Measure_s measure;
    RSMotor_Send_s send_mailbox;
    CANInstance *can_instace;                   // 电机CAN实例
    DaemonInstance* daemon;                     // 电机守护实例
    uint8_t master_id;                          // 主机ID = RS_MASTER_ID_BASE + 电机ID,填在发送帧的data字段
    uint8_t if_cmd;                             // 是否已完成"上线->延时->使能"的流程

    RS_Motor_Ctrl_Type_e motor_ctrl_type;       // 控制方式:PID串级/SMC
    SMCInstance smc;                            // 滑模控制器,仅SMC方式使用
} RSMotorInstance;

RSMotorInstance *RSMotorInit(Motor_Init_Config_s *config);
void RSMotorControl(void);
void RSMotorConfig(RSMotorInstance *motor, RSMotor_ConfigType_e _type, ...);
void RSMotorSetAngle(RSMotorInstance *motor, float _angle);
void RSMotorSetSpeed(RSMotorInstance *motor, float _speed);
void RSMotorSetTorque(RSMotorInstance *motor, float _torque);
void RSMotorSetCoefficient(RSMotorInstance *motor, float _Kp, float _Kd);
void RSMotorSetRef(RSMotorInstance *motor, float ref);
void RSMotorEnable(RSMotorInstance *motor);
void RSMotorStop(RSMotorInstance *motor);

/* 滑模控制. Init会把motor_ctrl_type置为RS_CTRL_TYPE_SMC,之后由RSMotorControl
 * 按控制方式分派,不要再手动调控制函数 */
void RSMotorSMCInit(RSMotorInstance *motor,
                    float lambda,
                    float Ks,
                    float phi,
                    float torque_limit);

/* 设置滑模控制目标(角度rad, 速度rad/s).
 * SMC方式必须用这个而不是RSMotorSetRef: 后者设的是motor_controller.pid_ref,
 * SMC分支根本不读这个值 */
void RSMotorSMCSetRef(RSMotorInstance *motor,
                      float angle_ref,
                      float speed_ref);

/* 设置积分项(消静差),Ki=0即关闭. i_limit是积分项限幅,建议取Ks量级 */
void RSMotorSMCSetIntegral(RSMotorInstance *motor,
                           float Ki,
                           float i_limit);

#endif // !RSMOTOR_H
