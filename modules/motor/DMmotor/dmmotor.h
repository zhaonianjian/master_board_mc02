#ifndef DMMOTOR_H
#define DMMOTOR_H
#include <stdint.h>
#include "bsp_can.h"
#include "controller.h"
#include "smc.h"
#include "motor_def.h"
#include "daemon.h"

/* 挂载的达妙电机数量,必须 >= 实际注册的数量,否则数组越界
 * 云台 6 个(3×DM4340 + DM4310×2 + DM3507) + 发射拨盘 DM4340 1 个
 * + Pitch 轴 DM4310 1 个 = 8 */
#define DM_MOTOR_CNT 8

/* 控制周期(ms),所有电机在一个任务里轮询,一轮发完再统一延时
 * 6电机/单条1Mbps总线: 6*2帧/周期, 3ms周期 -> 4000帧/s -> 约44%~48%总线负载
 * 不要低于3ms(500Hz时负载约67%~72%,已无重传余量) */
#define DM_CTRL_PERIOD_MS 3

#define DM_P_MIN (-12.5f)
#define DM_P_MAX 12.5f
#define DM_V_MIN (-45.0f)
#define DM_V_MAX 45.0f
#define DM_T_MIN (-18.0f)
#define DM_T_MAX 18.0f
#define DM_KP_MIN 0.0f
#define DM_KP_MAX 500.0f
#define DM_KD_MIN 0.0f
#define DM_KD_MAX 5.0f

/**
 * @brief 达妙电机错误枚举类型
 */
typedef enum
{
    DM_Motor_Error_NOERROR = 0,
    DM_Motor_Error_OVERVOLTAGE,
    DM_Motor_Error_UNDERVOLTAGE,
    DM_Motor_Error_OVERCURRENT,
    DM_Motor_Error_OVERTEMPERATURE_MOS,
    DM_Motor_Error_OVERTEMPERATURE_Rotor,
    DM_Motor_Error_NOCOMMUNICATION,
    DM_Motor_Error_OVERLOAD,
} DM_Motor_Errors_e;

typedef enum
{
    DM_CMD_MOTOR_MODE = 0xfc,    // 使能,会响应指令
    DM_CMD_RESET_MODE = 0xfd,    // 停止
    DM_CMD_ZERO_POSITION = 0xfe, // 将当前的位置设置为编码器零位(cmd本身保留,本工程未使用)
    DM_CMD_CLEAR_ERROR = 0xfb    // 清除电机过热错误
} DM_Motor_Mode_e;

typedef enum
{
    DM_CTRL_TYPE_PosVel = 0, // 速度位置控制
    DM_CTRL_TYPE_MIT,        // MIT控制(PID串级算力矩,填进MIT帧的力矩字段)
    DM_CTRL_TYPE_Pos,        // 位置控制
    DM_CTRL_TYPE_SMC,        // 滑模控制(见DMMotorSMCInit)
} DM_Motor_Ctrl_Type_e;

/* 速度误差(微分通道)一阶低通的时间常数 RC=1/(2*pi*fc),单位s
 * fc≈40Hz. 达妙的速度反馈是12位量化的,而边界层内的等效Kd=Ks/phi,
 * 1个LSB的速度抖动就会被放大成 Ks/phi*0.022 rad/s 的力矩(可能顶满整个切换增益),
 * 所以这一路必须滤波. 置0表示不滤波 */
#define DM_SMC_DERIV_LPF_RC 0.004f

/* SMC算法本体在 modules/algorithm/smc.c(smc.h),控制律与调参说明见该文件头部。
 * 这里只保留达妙侧的接线:把电机反馈/协议范围接进SMC实例。
 * 注意 motor->smc 的字段名与SMCInstance一致,调试器里原有的
 * arm_4310_test->smc.torque_out / ->smc.s 这些表达式不用改 */

/**
 * @brief 达妙电机经过处理数据，均为标准单位
 */
typedef struct
{
    uint8_t id;
    float last_angle;
    float angle;
    float speed;
    float torque;
    uint8_t temperature_MOS;
    uint8_t temperature_Rotor;
    DM_Motor_Errors_e error;
    int32_t total_round;
} DM_Motor_Measure_s;

typedef struct
{
    float angle_des;
    float speed_des;
    float torque_des;
    float Kp;
    float Kd;
} DM_Motor_Send_s;

typedef struct
{
    DM_Motor_Measure_s measure;             // 电机测量数据
    Motor_Control_Setting_s motor_settings; // 电机控制设置
    Motor_Controller_s motor_controller;    // 电机控制器
    Motor_Working_Type_e stop_flag;         // 电机停止标志
    CANInstance *motor_can_instace;         // 电机CAN实例
    DaemonInstance *daemon;                 // 电机守护实例
    DM_Motor_Send_s motor_send_mailbox;     // 电机发送数据
    DM_Motor_Ctrl_Type_e motor_ctrl_type;   // 电机控制类型
    uint8_t if_cmd;                         // 电机是否已使能
    uint32_t lost_cnt;

    SMCInstance smc;
} DMMotorInstance;

DMMotorInstance *DMMotorInit(Motor_Init_Config_s *config);
void DMMotorSetRef(DMMotorInstance *motor, float ref);
void DMMotorSetAngle(DMMotorInstance *motor, float _angle);
void DMMotorSetSpeed(DMMotorInstance *motor, float _speed);
void DMMotorSetTorque(DMMotorInstance *motor, float _torque);
void DMMotorSetCoefficient(DMMotorInstance *motor, float _kp, float _kd);
void DMMotorSetMode(DM_Motor_Mode_e mode, DMMotorInstance *motor);
void DMMotorSetCtrlType(DMMotorInstance *motor, DM_Motor_Ctrl_Type_e _type);
void DMMotorOuterLoop(DMMotorInstance *motor, Closeloop_Type_e closeloop_type);
void DMMotorEnable(DMMotorInstance *motor);
void DMMotorStop(DMMotorInstance *motor);
void DMMotorControlInit();

/* SMC控制. Init会把motor_ctrl_type置为DM_CTRL_TYPE_SMC,
 * 之后由DMMotorTask按DM_CTRL_TYPE_SMC分派,不要再手动调DMMotorSMCControl
 * (它是static的:只能由控制任务调用,否则mailbox会被覆盖/一周期发两帧) */
void DMMotorSMCInit(DMMotorInstance *motor,
                    float lambda,
                    float Ks,
                    float phi,
                    float torque_limit);

void DMMotorSMCSetRef(DMMotorInstance *motor,
                      float angle_ref,
                      float speed_ref);

/* 设置积分项(消静差),Ki=0即关闭. i_limit是积分项限幅,建议取Ks量级 */
void DMMotorSMCSetIntegral(DMMotorInstance *motor,
                           float Ki,
                           float i_limit);

/* 设置前馈力矩(机械臂重力补偿等),单位 N*m.
 * 每周期写一次: 它是"沿用上一次的值"的语义, 不写就一直用旧的.
 * 停止状态下DMMotorSMCControl会做SMCReset, 前馈自动清零, 不用手动清 */
void DMMotorSMCSetFeedforward(DMMotorInstance *motor,
                              float ff_torque);
#endif // !DMMOTOR_H
