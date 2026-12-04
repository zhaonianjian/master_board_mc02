// app
#include "robot_def.h"
#include "robot_cmd.h"
// module
#include "remote_control.h"
#include "rm_referee.h"
#include "referee_task.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "general_def.h"
#include "user_lib.h" // float_constrain
#include "dji_motor.h"
#include "bmi088.h"
#include "auto_action.h"
#include "grav_comp.h"
#include "trajectory_online.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"
// [诊断] 任务栈水位
#include "FreeRTOS.h"
#include "task.h"
#include "servo_motor.h"

#define CHASSIS_MODE_STOP 0
#define CHASSIS_MODE_ENABLE 1

/* cmd应用包含的模块实例指针和交互信息存储*/

#include "can_comm.h"
static CANCommInstance *cmd_can_comm_to_chassis;                // 主板<--->底盘通信:发底盘指令、收底盘状态
static Master_Cmd_Data_To_Chassis_s master_cmd_data_to_chassis; // 主板发给底盘板子的数据
static Chassis_Slave_Upload_Data_s chassis_slave_send_data;     // 底盘从板发给主板的数据

static CANCommInstance *cmd_can_comm_to_gimbal;               // 主板<--->云台通信:发云台指令、收云台状态
static Master_Cmd_Data_To_Gimbal_s master_cmd_data_to_gimbal; // 主板发给云台板子的数据
static Gimbal_Slave_Upload_Data_s gimbal_slave_send_data;     // 云台从板发给主板的数据

static Publisher_t *chassis_cmd_pub; // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub;
static Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 发送给底盘应用的信息,包括控制信息和UI绘制相关
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等

static RC_ctrl_t *rc_data; // 遥控器数据,初始化时返回
// static Vision_Recv_s *vision_recv_data; // 视觉接收数据指针,初始化时返回
// static Vision_Send_s vision_send_data;  // 视觉发送数据

/* 图传链路和裁判系统数据 */
static ImgTrans_info_t *img_data;          // 图传链路数据,包含键鼠数据和自定义控制器数据
static referee_info_t *referee_data;       // 用于获取裁判系统的数据
static Referee_Interactive_info_t ui_data; // UI数据，将底盘中的数据传入此结构体的对应变量中，UI会自动检测是否变化，对应显示UI

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息

static AutoActionInstance *auto_motion; // 自动动作实例

static Robot_Status_e robot_state; // 机器人整体工作状态

static ServoInstance *img_pitch; // 图传云台pitch轴舵机实例
static float angle;

void RobotCMDInit()
{
    rc_data = RemoteControlInit(&huart5); // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个
    // vision_recv_data = VisionInit(&huart9); // 视觉通信串口

    /* 图传链路键鼠(0xA9 0x53 帧). huart1 在本工程是 921600, 与参考工程一致;
     * 实际接线若不同, 改这里的句柄并在 CubeMX 里把波特率设成图传接收端的一致。 */
    img_data = ImgTransInit(&huart1);

    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));

    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));

    // auto_motion = AutoActionInit(traj); // 自动动作初始化

    // 双板:本板是主控板(GIMBAL_BOARD),底盘指令走CAN发给从板
    CANComm_Init_Config_s comm_conf_chassis = {
        .can_config = {
            .can_handle = BOARD_COMM_CAN2,
            .tx_id = BOARD_COMM_MASTER_TX_TO_CHASSIS_ID, // 主发从收:底盘控制指令
            .rx_id = BOARD_COMM_CHASSIS_SLAVE_TX_ID,     // 从发主收:底盘状态回传
        },
        .recv_data_len = sizeof(Chassis_Slave_Upload_Data_s),
        .send_data_len = sizeof(Master_Cmd_Data_To_Chassis_s),
        .daemon_count = BOARD_COMM_DAEMON_COUNT,
    };
    cmd_can_comm_to_chassis = CANCommInit(&comm_conf_chassis);

    // 双板:本板是主控板(GIMBAL_BOARD),底盘指令走CAN发给从板
    CANComm_Init_Config_s comm_conf_gimbal = {
        .can_config = {
            .can_handle = BOARD_COMM_CAN1,
            .tx_id = BOARD_COMM_MASTER_TX_TO_GIMBAL_ID, // 主发从收:底盘控制指令
            .rx_id = BOARD_COMM_GIMBAL_SLAVE_TX_ID,     // 从发主收:底盘状态回传
        },
        .recv_data_len = sizeof(Gimbal_Slave_Upload_Data_s),
        .send_data_len = sizeof(Master_Cmd_Data_To_Gimbal_s),
        .daemon_count = BOARD_COMM_DAEMON_COUNT,
    };
    cmd_can_comm_to_gimbal = CANCommInit(&comm_conf_gimbal);

    Servo_Init_Config_s img_pitch_init_config = {
        .pwm_init_config = {
            .htim = &htim2,
            .channel = TIM_CHANNEL_1,
            .period = 0.02f,
            .dutyratio = 0.075f,
        },
        .servo_type = PWM_Servo,
        .servo_id = 0,
    };
    img_pitch = ServoInit(&img_pitch_init_config);

    // robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入
}

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 *
 */
static void CalcOffsetAngle()
{
    // 别名angle提高可读性,不然太长了不好看,虽然基本不会动这个函数
    //     static float angle;
    //     angle = gimbal_fetch_data.yaw_motor_single_round_angle; // 从云台获取的当前yaw电机单圈角度
    // #if YAW_ECD_GREATER_THAN_4096                               // 如果大于180度
    //     if (angle > YAW_ALIGN_ANGLE && angle <= 180.0f + YAW_ALIGN_ANGLE)
    //         chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    //     else if (angle > 180.0f + YAW_ALIGN_ANGLE)
    //         chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE - 360.0f;
    //     else
    //         chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    // #else // 小于180度
    //     if (angle > YAW_ALIGN_ANGLE)
    //         chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    //     else if (angle <= YAW_ALIGN_ANGLE && angle >= YAW_ALIGN_ANGLE - 180.0f)
    //         chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    //     else
    //         chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE + 360.0f;
    // #endif
}

static void MotorAngleLimit()
{
    // 机械臂角度限幅,根据机械臂的实际工作空间和电机的安装位置设置合理的限幅值,避免出现无解或机械碰撞的情况
    //
    // ! 原来用的是 Math_Constrain(&x, min, max) —— 那是参考工程 Engineer_arm 的函数, 本工程
    //   没有实现它, 6 个调用里只要有一个是活代码, 链接就报 undefined reference。
    //   统一改用本工程自己的 float_constrain (user_lib.h:104, 在上面 include)。
    //
    // ! 必须能看见 user_lib.h 的声明。缺了它编译器按隐式声明处理: 实参 float 会提升成 double、
    //   返回值当成 int; 而 float_constrain 是收 float 返 float。在 -mfloat-abi=hard 下
    //   float 走 s0 / double 走 d0 / int 走 r0, 参数和返回值两头都对不上, 拿回来的是垃圾值 ——
    //   等于把关节角赋成一个随机数, 比不写限幅更危险。
    // 限位值统一放在文件上方的 arm_angle_min/max, 和 MasterTargetLimit() 共用
}
/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置
 *
 */
static void RemoteControlSet()
{
    // if (switch_is_up(rc_data[TEMP].rc.switch_SC))
    // {
    //     gimbal_cmd_send.target_arm_angle[0] += 0.00001f * (float)rc_data[TEMP].rc.rocker_r1; // 系数待测
    //     gimbal_cmd_send.target_arm_angle[1] += 0.00001f * (float)rc_data[TEMP].rc.rocker_r_;
    //     gimbal_cmd_send.target_arm_angle[2] += 0.00001f * (float)rc_data[TEMP].rc.rocker_l1;
    // }
    // else if (switch_is_mid(rc_data[TEMP].rc.switch_SC))
    // {
    //     gimbal_cmd_send.target_arm_angle[3] += 0.00001f * (float)rc_data[TEMP].rc.rocker_r1;
    //     gimbal_cmd_send.target_arm_angle[4] += 0.00001f * (float)rc_data[TEMP].rc.rocker_r_;
    //     gimbal_cmd_send.target_arm_angle[5] += 0.00001f * (float)rc_data[TEMP].rc.rocker_l1;
    // }
}

static void MotorCmdDataInit()
{
    uint8_t all_init = 0;
    if (!gimbal_cmd_send.gimbal_motor_init_finish)
    {
        for (int i = 0; i < 5; i++)
        {
            if (gimbal_fetch_data.feedback_arm_angle[i] != 0)
            {
                gimbal_cmd_send.target_arm_angle[i] = gimbal_fetch_data.feedback_arm_angle[i];
                all_init = all_init + 1;
            }
        }

        if (all_init == 5)
        {
            gimbal_cmd_send.gimbal_motor_init_finish = 1;
        }
        robot_state = ROBOT_INIT;
    }
    else if (robot_state != ROBOT_DIE)
    {
        robot_state = ROBOT_READY;
    }
}

/**
 * @brief 输入为键鼠时模式和控制量设置
 *
 */
static void MouseKeySet()
{

    if (img_data->KeyMouseData[TEMP][SINGLE].w == 1)
    {
        shoot_cmd_send.friction_mode = FRICTION_ON;
    }
}

/**
 * @brief  紧急停止,包括遥控器左上侧拨轮打满/重要模块离线/双板通信失效等
 *         停止的阈值'300'待修改成合适的值,或改为开关控制.
 *
 * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
 *
 */
static void EmergencyHandler()
{
    // if ((robot_state == ROBOT_STOP) || (robot_state == ROBOT_READY))
    // {
    //     if ((!RemoteControlIsOnline()) || switch_is_up(rc_data[TEMP].rc.switch_SA)) // 还需添加重要应用和模块离线的判断
    //     {
    //         robot_state = ROBOT_STOP;
    //         gimbal_cmd_send.gimbal_mode = GIMBAL_MODE_STOP;
    //         LOGERROR("[CMD] emergency stop!");
    //     }
    //     // 遥控器右侧开关为[上],恢复正常运行
    //     else
    //     {
    //         robot_state = ROBOT_READY;
    //         gimbal_cmd_send.gimbal_mode = GIMBAL_MODE_ENABLE;
    //         LOGINFO("[CMD] reinstate, robot ready");
    //     }
    //     if (gimbal_cmd_send.gimbal_mode == GIMBAL_MODE_STOP)
    //     {
    //         memcpy(gimbal_cmd_send.target_arm_angle, gimbal_fetch_data.feedback_arm_angle, sizeof(gimbal_cmd_send.target_arm_angle));

    //         /* 速度前馈也要一起清掉. 急停期间 gimbal 走 DMMotorStop/RSMotorStop
    //          * 不读这个值, 但解除急停后 gimbal_cmd_recv.target_arm_speed 会被
    //          * 送进 SMC 的 speed_ref —— 留着上次规划的残余速度, 一恢复供电
    //          * 机械臂就会按那个速度冲出去. 恢复时按"就地保持"处理才是对的. */
    //         memset(gimbal_cmd_send.target_arm_speed, 0, sizeof(gimbal_cmd_send.target_arm_speed));
    //     }
    //     else if ((robot_state == ROBOT_INIT) || (robot_state == ROBOT_DIE))
    //     {
    //         gimbal_cmd_send.gimbal_mode = GIMBAL_MODE_STOP;
    //     }
    // }
    // if ((robot_state == ROBOT_STOP) || (robot_state == ROBOT_READY))
    // {
    if (gimbal_fetch_data.gimbal_state == 0) // 还需添加重要应用和模块离线的判断
    {
        robot_state = ROBOT_STOP;
        gimbal_cmd_send.gimbal_mode = GIMBAL_MODE_STOP;
        LOGERROR("[CMD] emergency stop!");
    }
    // 遥控器右侧开关为[上],恢复正常运行
    else if (gimbal_fetch_data.gimbal_state == 1)
    {
        robot_state = ROBOT_READY;
        gimbal_cmd_send.gimbal_mode = GIMBAL_MODE_ENABLE;
        LOGINFO("[CMD] reinstate, robot ready");
    }
    if (gimbal_cmd_send.gimbal_mode == GIMBAL_MODE_STOP)
    {
        memcpy(gimbal_cmd_send.target_arm_angle, gimbal_fetch_data.feedback_arm_angle, sizeof(gimbal_cmd_send.target_arm_angle));

        /* 速度前馈也要一起清掉. 急停期间 gimbal 走 DMMotorStop/RSMotorStop
         * 不读这个值, 但解除急停后 gimbal_cmd_recv.target_arm_speed 会被
         * 送进 SMC 的 speed_ref —— 留着上次规划的残余速度, 一恢复供电
         * 机械臂就会按那个速度冲出去. 恢复时按"就地保持"处理才是对的. */
        memset(gimbal_cmd_send.target_arm_speed, 0, sizeof(gimbal_cmd_send.target_arm_speed));
    }
    else if ((robot_state == ROBOT_INIT) || (robot_state == ROBOT_DIE))
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_MODE_STOP;
    }
}

static void AutoActionEventTransfer()
{
    if (auto_motion->event == MANUAL_EVENT_NONE)
    {
    }
}

static void AutoActionHandler()
{
    AutoActionEventTransfer(); // 根据输入（遥控器）进行事件转换
    AutoActionRun();           // 运行自动动作状态机
}

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
void RobotCMDTask()
{

    // BMI088Acquire(bmi088_test,&bmi088_data) ;
    // 从其他应用（gimbal，chassis）获取回传数据
    SubGetMessage(chassis_feed_sub, &chassis_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);
    // SubGetMessage(shoot_feed_sub, &shoot_fetch_data);

    // CalcOffsetAngle();
    // MotorCmdDataInit();

    // 从主板接收数据
    if (CANCommIsOnline(cmd_can_comm_to_chassis)) // 判断主板是否在线
    {
        chassis_slave_send_data = *(Chassis_Slave_Upload_Data_s *)CANCommGet(cmd_can_comm_to_chassis); // 接收主板数据
    }

    if (CANCommIsOnline(cmd_can_comm_to_gimbal)) // 判断主板是否在线
    {
        gimbal_slave_send_data = *(Gimbal_Slave_Upload_Data_s *)CANCommGet(cmd_can_comm_to_gimbal); // 接收主板数据
    }

    // EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况

    // MotorAngleLimit(); // 机械臂角度限幅

    // 键鼠设置
    MouseKeySet();
    angle += 0.0005f * (float)rc_data[TEMP].rc.rocker_r1;
    if (angle < 0.0f)   angle = 0.0f;
    if (angle > 180.0f) angle = 180.0f;

    float duty = 0.025f + angle * (0.100f / 180.0f);  // 0.5ms ~ 2.5ms
    ServoSetAngle(img_pitch, duty);

    // 测试板间通信
    master_cmd_data_to_chassis.target_gimbal_angle[0] += 0.00001f * (float)rc_data[TEMP].rc.rocker_r1;
    master_cmd_data_to_gimbal.target_gimbal_angle[0] += 0.00001f * (float)rc_data[TEMP].rc.rocker_r_;
    // 推送消息,双板通信

    // 推送数据到（gimbal，chassis，shoot）应用
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
    // PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    //  发送数据给主板
    CANCommSend(cmd_can_comm_to_chassis, (uint8_t *)&master_cmd_data_to_chassis);
    CANCommSend(cmd_can_comm_to_gimbal, (uint8_t *)&master_cmd_data_to_gimbal);
}
