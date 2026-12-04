#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "dmmotor.h"
#include "rsmotor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"

// static attitude_t *gimba_IMU_data;     // 云台IMU数据
// static DMMotorInstance *arm_4310_test; // 测试用的电机实例,后续删除


static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息

static attitude_t *bmi088; // IMU: INS_Init() 返回的是姿态数据, 不是 BMI088 模块实例




void GimbalInit()
{
    bmi088 = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源

   
    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

static void GimbalAliveCheck()
{
    // static uint16_t delay_time = 0; // 延时计数，避免上电瞬间检测误判
    // if ((DaemonIsOnline(DM4340_0->daemon) == 0) ||
    //     (DaemonIsOnline(DM4340_1->daemon) == 0) ||
    //     (DaemonIsOnline(DM4340_2->daemon) == 0) ||
    //     (DaemonIsOnline(DM4310_3->daemon) == 0) ||
    //     (DaemonIsOnline(DM4310_4->daemon) == 0))
    // {
    //     gimbal_feedback_data.gimbal_state = 0;
    //     DMMotorStop(DM4340_0);
    //     DMMotorStop(DM4340_1);
    //     DMMotorStop(DM4340_2);
    //     DMMotorStop(DM4310_3);
    //     DMMotorStop(DM4310_4);
    // }
    // else if ((DaemonIsOnline(DM4340_0->daemon) == 1) &&
    //          (DaemonIsOnline(DM4340_1->daemon) == 1) &&
    //          (DaemonIsOnline(DM4340_2->daemon) == 1) &&
    //          (DaemonIsOnline(DM4310_3->daemon) == 1) &&
    //          (DaemonIsOnline(DM4310_4->daemon) == 1))
    // {
    //     if (delay_time < 300) // 上电后前200次检测不做处理
    //     {
    //         delay_time++;
    //         return;
    //     }
    //     delay_time = 0;
    //     gimbal_feedback_data.gimbal_state = 1;
    // }
}
/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    // 获取云台控制数据
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

    if (gimbal_cmd_recv.gimbal_motor_init_finish)
    {
        switch (gimbal_cmd_recv.gimbal_mode)
        {
        case GIMBAL_MODE_STOP: // 并不是将电机失能 而是将电机力矩设为0

            // DMMotorStop(DM3507_5);

            break;
        case GIMBAL_MODE_ENABLE:
            // ArmJointControl(DM3507_5,
            //                 gimbal_cmd_recv.target_arm_angle[5],
            //                 gimbal_cmd_recv.target_arm_speed[5],
            //                 gimbal_cmd_recv.arm_grav_torque[5]);

            break;
        default:
            break;
        }
    }

    GimbalAliveCheck(); // 机械臂电机检活

    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}