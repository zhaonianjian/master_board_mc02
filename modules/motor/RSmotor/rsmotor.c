#include "rsmotor.h"
#include "general_def.h"
#include "user_lib.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "cmsis_os.h"
#include "string.h"
#include "stdlib.h"
#include <stdarg.h>

static uint8_t idx;
static RSMotorInstance *rs_motor_instance[RS_MOTOR_CNT];
static uint16_t cmd_delay_time[RS_MOTOR_CNT] = {0}; // 电机上线后,延迟计时一段时间后再使能

/***********************************************************************************************************************
 * @brief 两个用于将uint值和float值进行映射的函数,在设定发送值和解析反馈值时使用
 **********************************************************************************************************************/
static uint16_t float_to_uint(float x, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    if (x > x_max)
        x = x_max;
    else if (x < x_min)
        x = x_min;
    return (uint16_t)((x - offset) * ((float)((1 << bits) - 1)) / span);
}
static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

/***********************************************************************************************************************
 * @brief 29位扩展帧仲裁ID的打包/解包
 * @note  直接用 *(uint32_t*)&结构体 做转换会踩严格别名和位域字节序的坑,这里显式按位拼装,
 *        与位域声明(小端:id为最低8位)以及RS协议一致
 **********************************************************************************************************************/
static uint32_t RSMotorPackExId(const RSMotor_ExCanIdInfo_t *ex)
{
    return ((uint32_t)(ex->id & 0xFFu)) |
           ((uint32_t)(ex->data & 0xFFFFu) << 8) |
           ((uint32_t)(ex->mode & 0x1Fu) << 24) |
           ((uint32_t)(ex->reserved & 0x7u) << 29);
}

static void RSMotorUnpackExId(const uint32_t raw, RSMotor_ExCanIdInfo_t *ex)
{
    ex->id = (uint32_t)(raw & 0xFFu);
    ex->data = (uint32_t)((raw >> 8) & 0xFFFFu);
    ex->mode = (uint32_t)((raw >> 24) & 0x1Fu);
    ex->reserved = (uint32_t)((raw >> 29) & 0x7u);
}

/***********************************************************************************************************************
 * @brief 把send_mailbox里拼好的仲裁ID写进本实例的发送配置
 **********************************************************************************************************************/
static void RSMotorSetTxCanId(RSMotorInstance *motor)
{
    motor->can_instace->txconf.Identifier = RSMotorPackExId(&motor->send_mailbox.txCanIdEx);
}

/***********************************************************************************************************************
 * @brief 写入单个参数(通信类型0x12)
 * @param index: 参数编号索引
 * @param ref: 参数值
 **********************************************************************************************************************/
static void RSMotorWriteParam(RSMotorInstance *motor, uint16_t index, float ref)
{
    motor->send_mailbox.txCanIdEx.mode = RS_MODE_PARAM_WRITE;
    motor->send_mailbox.txCanIdEx.data = motor->master_id;
    RSMotorSetTxCanId(motor);

    memset(motor->can_instace->tx_buff, 0, 8);
    memcpy(motor->can_instace->tx_buff, (uint8_t *)&index, 2);
    switch (index)
    {
    case RS_RUN_MODE:
        uint8_t val = (uint8_t)ref;
        memcpy(motor->can_instace->tx_buff + 4, (uint8_t *)&val, 1);
        break;
    default:
        memcpy(motor->can_instace->tx_buff + 4, (uint8_t *)&ref, 4);
        break;
    }
    CANTransmit(motor->can_instace, 1);
}

/***********************************************************************************************************************
 * @brief 运控模式电机控制,即MIT控制
 * @note  RS的MIT帧比较特殊: 力矩打包进29位仲裁ID的data字段,而位置/速度/Kp/Kd才在8字节数据区.
 *        不要"顺手改成达妙那样"把力矩也放进数据区.
 * @note  这里刻意没有参考工程里的 DWT_Delay(0.001f): 本函数由1kHz的MotorControlTask()调用,
 *        每台电机阻塞1ms会让N台电机耗时N ms,任务必然超时.一轮发完靠任务周期定步长即可
 *        (FDCAN有4个Tx FIFO槽,连续发不会丢).
 **********************************************************************************************************************/
static void RSMotorControlMIT(RSMotorInstance *motor)
{
    uint16_t pos_tmp, vel_tmp, Kp_tmp, Kd_tmp;

    LIMIT_MIN_MAX(motor->send_mailbox.angle_des, RS_P_MIN, RS_P_MAX);
    LIMIT_MIN_MAX(motor->send_mailbox.speed_des, RS_V_MIN, RS_V_MAX);
    LIMIT_MIN_MAX(motor->send_mailbox.torque_des, RS_T_MIN, RS_T_MAX);
    LIMIT_MIN_MAX(motor->send_mailbox.Kp, RS_KP_MIN, RS_KP_MAX);
    LIMIT_MIN_MAX(motor->send_mailbox.Kd, RS_KD_MIN, RS_KD_MAX);

    /* 力矩放在仲裁ID的data字段 */
    motor->send_mailbox.txCanIdEx.mode = RS_MODE_MIT;
    motor->send_mailbox.txCanIdEx.data = float_to_uint(motor->send_mailbox.torque_des, RS_T_MIN, RS_T_MAX, 16);
    RSMotorSetTxCanId(motor);

    /* 位置/速度/Kp/Kd放在数据区 */
    pos_tmp = float_to_uint(motor->send_mailbox.angle_des, RS_P_MIN, RS_P_MAX, 16);
    vel_tmp = float_to_uint(motor->send_mailbox.speed_des, RS_V_MIN, RS_V_MAX, 16);
    Kp_tmp = float_to_uint(motor->send_mailbox.Kp, RS_KP_MIN, RS_KP_MAX, 16);
    Kd_tmp = float_to_uint(motor->send_mailbox.Kd, RS_KD_MIN, RS_KD_MAX, 16);

    motor->can_instace->tx_buff[0] = (uint8_t)(pos_tmp >> 8);
    motor->can_instace->tx_buff[1] = (uint8_t)(pos_tmp);
    motor->can_instace->tx_buff[2] = (uint8_t)(vel_tmp >> 8);
    motor->can_instace->tx_buff[3] = (uint8_t)(vel_tmp);
    motor->can_instace->tx_buff[4] = (uint8_t)(Kp_tmp >> 8);
    motor->can_instace->tx_buff[5] = (uint8_t)(Kp_tmp);
    motor->can_instace->tx_buff[6] = (uint8_t)(Kd_tmp >> 8);
    motor->can_instace->tx_buff[7] = (uint8_t)(Kd_tmp);

    CANTransmit(motor->can_instace, 1);
}

/***********************************************************************************************************************
 * @brief 电机配置函数，包括：使能失能，设置零位，设置CANID
 * @note  仅用于特殊命令帧,调用不频繁,保留参考工程里300us的延时(等待电机处理上一条命令)
 **********************************************************************************************************************/
void RSMotorConfig(RSMotorInstance *motor, RSMotor_ConfigType_e _type, ...)
{
    motor->send_mailbox.txCanIdEx.mode = _type;
    motor->send_mailbox.txCanIdEx.data = motor->master_id;
    memset(motor->can_instace->tx_buff, 0, 8);

    switch (_type)
    {
    case RS_SET_ZERO_POSITION:
        motor->can_instace->tx_buff[0] = 1;
        break;
    case RS_SET_CANID:
        va_list args;
        va_start(args, _type);
        uint8_t new_id = (uint8_t)va_arg(args, int);
        motor->send_mailbox.txCanIdEx.data = (uint16_t)(motor->master_id | (new_id << 8));
        va_end(args);
        break;
    default:
        break;
    }

    RSMotorSetTxCanId(motor);
    CANTransmit(motor->can_instace, 1);
    DWT_Delay(0.0003f);
}

/***********************************************************************************************************************
 * @brief 接口函数,设置电机控制参数
 **********************************************************************************************************************/
void RSMotorSetAngle(RSMotorInstance *motor, float _angle)
{ // 角度
    motor->send_mailbox.angle_des = _angle;
}
void RSMotorSetSpeed(RSMotorInstance *motor, float _speed)
{ // 速度
    motor->send_mailbox.speed_des = _speed;
}
void RSMotorSetTorque(RSMotorInstance *motor, float _torque)
{ // 力矩
    motor->send_mailbox.torque_des = _torque;
}
void RSMotorSetCoefficient(RSMotorInstance *motor, float _Kp, float _Kd)
{ // 比例系数和微分系数(电机内部阻抗)
    motor->send_mailbox.Kp = _Kp;
    motor->send_mailbox.Kd = _Kd;
}
void RSMotorSetRef(RSMotorInstance *motor, float ref)
{ // 设置电机期望值
    motor->motor_controller.pid_ref = ref;
}
void RSMotorEnable(RSMotorInstance *motor)
{
    motor->stop_flag = MOTOR_ENALBED;
}
void RSMotorStop(RSMotorInstance *motor)
{
    motor->stop_flag = MOTOR_STOP;
}

/***********************************************************************************************************************
 * @brief 初始化滑模控制参数
 * @note  这里不去读motor->measure.angle当目标:初始化时一帧反馈都还没收到,读到的必然是0,
 *        会让电机一使能就朝编码器零位甩过去.目标角由RSMotorControl在停止状态下自动
 *        锁定为当前角度(即"就地保持"),需要动的时候再由应用层调RSMotorSMCSetRef.
 **********************************************************************************************************************/
void RSMotorSMCInit(RSMotorInstance *motor,
                    float lambda,
                    float Ks,
                    float phi,
                    float torque_limit)
{
    SMC_Init_Config_s config;

    if (motor == NULL)
        return;

    motor->motor_ctrl_type = RS_CTRL_TYPE_SMC;

    /* 力矩走MIT帧的16位字段,超过RS_T_MAX的值打包时会被夹住,这里先夹一次 */
    if (torque_limit > RS_T_MAX)
        torque_limit = RS_T_MAX;

    if (torque_limit < 0.0f)
        torque_limit = 0.0f;

    config.lambda = lambda;
    config.Ks = Ks;
    config.phi = phi;
    config.torque_limit = torque_limit;
    config.Ki = 0.0f; /* 积分默认关闭,要消静差再调SMCSetIntegral */
    config.i_limit = 0.0f;
    config.d_lpf_rc = RS_SMC_DERIV_LPF_RC;

    SMCInit(&motor->smc, &config);
}

/***********************************************************************************************************************
 * @brief 设置滑模控制目标
 * @param angle_ref 目标角度,单位rad
 * @param speed_ref 目标速度,单位rad/s
 **********************************************************************************************************************/
void RSMotorSMCSetRef(RSMotorInstance *motor,
                      float angle_ref,
                      float speed_ref)
{
    if (motor == NULL)
        return;

    /* 超出MIT帧编码范围的值在打包时会被截断,这里先夹住,免得调试时看不出问题 */
    LIMIT_MIN_MAX(angle_ref, RS_P_MIN, RS_P_MAX);
    LIMIT_MIN_MAX(speed_ref, RS_V_MIN, RS_V_MAX);

    SMCSetRef(&motor->smc, angle_ref, speed_ref);
}

/***********************************************************************************************************************
 * @brief 设置滑模控制的积分项
 * @param Ki 积分增益,置0即关闭积分(回到纯滑模)
 * @param i_limit 积分项限幅,建议取Ks量级(积分项单独不应该顶满切换增益)
 * @note  纯滑模的边界层内是PD,常值扰动(重力/摩擦)必然留下静差 G/Kp_eq,
 *        这一项就是为了消掉它
 **********************************************************************************************************************/
void RSMotorSMCSetIntegral(RSMotorInstance *motor,
                           float Ki,
                           float i_limit)
{
    if (motor == NULL)
        return;

    SMCSetIntegral(&motor->smc, Ki, i_limit);
}

/***********************************************************************************************************************
 * @brief 电机丢失回调函数
 **********************************************************************************************************************/
static void RSMotorLostCallback(void *motor_ptr)
{
    LOGWARNING("[RSMotor] motor lost");
}

/***********************************************************************************************************************
 * @brief 解析电机反馈数据
 * @note  反馈帧仲裁ID: id=主机ID, data=(状态<<8)|电机自身ID, mode=0x2
 **********************************************************************************************************************/
static void RSMotorDecode(CANInstance *motor_can)
{
    uint16_t tmp; // 用于暂存解析值,稍后转换成float数据,避免多次创建临时变量
    uint16_t status;
    uint8_t *rxbuff = motor_can->rx_buff;
    RSMotorInstance *motor = (RSMotorInstance *)motor_can->id;

    RSMotorUnpackExId(motor_can->rx_extid, &motor->measure.rxCanIdEx);

    /* 只认反馈帧,其他模式(如参数写入的回显)不喂狗也不更新数据 */
    if (motor->measure.rxCanIdEx.mode != RS_MODE_FEEDBACK)
        return;

    DaemonReload(motor->daemon); // 喂狗

    RSMotor_Measure_s *measure = &(motor->measure);

    /* 反馈帧data字段的低8位是电机自身ID,高8位是状态位.
     * 参考工程用 memcpy(measure, (uint8_t*)&rxCanIdEx + 1, 2) 直接按内存布局覆盖,
     * 这里改成显式位运算,效果等价但不依赖位域字节序 */
    status = (uint16_t)measure->rxCanIdEx.data;
    measure->motor_ID = (uint16_t)(status & 0x00FFu);
    measure->undervoltage = (uint16_t)((status >> 8) & 0x01u);
    measure->overcurrent = (uint16_t)((status >> 9) & 0x01u);
    measure->overheat = (uint16_t)((status >> 10) & 0x01u);
    measure->encoder_error = (uint16_t)((status >> 11) & 0x01u);
    measure->overload = (uint16_t)((status >> 12) & 0x01u);
    measure->no_calibrated = (uint16_t)((status >> 13) & 0x01u);
    measure->motor_status = (uint16_t)((status >> 14) & 0x03u);

    measure->last_angle = measure->angle;
    tmp = (uint16_t)((rxbuff[0] << 8) | rxbuff[1]);
    measure->angle = uint_to_float(tmp, RS_P_MIN, RS_P_MAX, 16);

    tmp = (uint16_t)((rxbuff[2] << 8) | rxbuff[3]);
    measure->speed = uint_to_float(tmp, RS_V_MIN, RS_V_MAX, 16);

    tmp = (uint16_t)((rxbuff[4] << 8) | rxbuff[5]);
    measure->torque = uint_to_float(tmp, RS_T_MIN, RS_T_MAX, 16);

    tmp = (uint16_t)((rxbuff[6] << 8) | rxbuff[7]);
    measure->temperature = (float)(tmp / 10.0f);

    /* 若电机参数表里zero_stat配为1(编码器范围(-pi, pi]),单圈角度就够用,无需total_angle;
     * 若没配,建议启用下面这段累加总角度并改用它做闭环 */
    // if (measure->angle - measure->last_angle > 3.1416f)
    //     measure->total_round--;
    // else if (measure->angle - measure->last_angle < -3.1416f)
    //     measure->total_round++;
    // measure->total_angle = measure->total_round * 6.2832f + measure->angle;
}

/***********************************************************************************************************************
 * @brief 电机初始化
 * @note  注意此处不发送任何使能/置零命令,电机保持失能状态;
 *        使能由RSMotorControl()在检测到CAN通信正常并延时后自动完成.
 **********************************************************************************************************************/
RSMotorInstance *RSMotorInit(Motor_Init_Config_s *config)
{
    if (idx >= RS_MOTOR_CNT) // 数组越界保护,电机数量超过RS_MOTOR_CNT时会走到这里
    {
        LOGERROR("[RSMotor] motor count exceed RS_MOTOR_CNT=%d", RS_MOTOR_CNT);
        return NULL;
    }

    RSMotorInstance *motor = (RSMotorInstance *)malloc(sizeof(RSMotorInstance)); // 实例是malloc在堆上分配的,返回的是指针
    memset(motor, 0, sizeof(RSMotorInstance));

    motor->motor_settings = config->controller_setting_init_config;
    PIDInit(&motor->motor_controller.current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&motor->motor_controller.speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&motor->motor_controller.angle_PID, &config->controller_param_init_config.angle_PID);
    motor->motor_controller.other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    motor->motor_controller.other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;
    motor->motor_controller.Kp = config->controller_param_init_config.Kp;
    motor->motor_controller.Kd = config->controller_param_init_config.Kd;

    /* RS电机一律使用扩展帧,这里强制覆盖:调用方漏写.IDE时会被bsp_can回落到标准帧,
     * 那样过滤器和发送帧类型全错,且现象只是"没反馈",很难查 */
    config->can_init_config.IDE = CAN_ID_EXT;
    config->can_init_config.can_module_callback = RSMotorDecode;
    config->can_init_config.id = motor;
    /* 完整29位反馈帧ID + 掩码,见RS_FEEDBACK_ID_MASK的注释 */
    config->can_init_config.rx_id = RS_FEEDBACK_CANID(config->can_init_config.tx_id);
    config->can_init_config.rx_mask = RS_FEEDBACK_ID_MASK;
    motor->master_id = (uint8_t)(RS_MASTER_ID_BASE + (config->can_init_config.tx_id & 0xFFu));
    motor->can_instace = CANRegister(&config->can_init_config);

    // 根据协议，扩展ID中不变的部分直接赋值(每帧只改mode和data)
    motor->send_mailbox.txCanIdEx.id = config->can_init_config.tx_id;
    motor->send_mailbox.txCanIdEx.reserved = 0;

    Daemon_Init_Config_s conf = {
        .callback = RSMotorLostCallback,
        .owner_id = motor,
        .reload_count = 30, // 100Hz喂狗,30即300ms无反馈判定离线
    };
    motor->daemon = DaemonRegister(&conf);

    rs_motor_instance[idx++] = motor;
    return motor;
}

/***********************************************************************************************************************
 * @brief 电机控制,轮询总线上所有灵足电机
 * @note  由1kHz的MotorControlTask()调用,一轮把所有电机发完.
 *        没注册电机时idx为0,循环空转直接返回.
 **********************************************************************************************************************/
void RSMotorControl(void)
{
    RSMotorInstance *motor;
    Motor_Control_Setting_s *motor_setting;
    Motor_Controller_s *motor_controller;
    RSMotor_Measure_s *measure;
    float pid_measure, pid_ref; // 电机PID测量值和设定值
    uint8_t i;

    for (i = 0; i < idx; ++i)
    {
        motor = rs_motor_instance[i];
        motor_setting = &motor->motor_settings;
        motor_controller = &motor->motor_controller;
        measure = &motor->measure;

        if (motor->motor_ctrl_type == RS_CTRL_TYPE_SMC)
        {
            /* 滑模控制:算出来的力矩直接当pid_ref,后面的打包发帧流程完全共用.
             * 停止状态不输出力矩,把目标锁在当前角度并清掉控制器内部状态,
             * 重新使能时就是"就地保持",不会朝编码器零位甩过去 */
            if (motor->stop_flag == MOTOR_STOP)
            {
                SMCReset(&motor->smc);
                SMCSetRef(&motor->smc, measure->angle, 0.0f);
                pid_ref = 0.0f;
            }
            else
            {
                pid_ref = SMCCalculate(&motor->smc, measure->angle, measure->speed);
            }
        }
        else
        {
            // 若使用的是total_angle, 则取消注释后半段内容
            pid_ref = motor_controller->pid_ref; // - measure->total_round * 6.2832f; // 保存设定值,防止motor_controller->pid_ref在计算过程中被修改

            if (motor_setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
                pid_ref *= -1; // 设置反转

            // pid_ref会顺次通过被启用的闭环充当数据的载体
            // 计算位置环,只有启用位置环且外层闭环为位置时会计算速度环输出
            if ((motor_setting->close_loop_type & ANGLE_LOOP) && motor_setting->outer_loop_type == ANGLE_LOOP)
            {
                if (motor_setting->angle_feedback_source == OTHER_FEED)
                    pid_measure = *motor_controller->other_angle_feedback_ptr;
                else
                    pid_measure = measure->angle; // MOTOR_FEED
                // 更新pid_ref进入下一个环
                pid_ref = PIDCalculate(&motor_controller->angle_PID, pid_measure, pid_ref);
            }

            // 计算速度环,(外层闭环为速度或位置)且(启用速度环)时会计算速度环
            if ((motor_setting->close_loop_type & SPEED_LOOP) && (motor_setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP)))
            {
                if (motor_setting->feedforward_flag & SPEED_FEEDFORWARD)
                    pid_ref += *motor_controller->speed_feedforward_ptr;

                if (motor_setting->speed_feedback_source == OTHER_FEED)
                    pid_measure = *motor_controller->other_speed_feedback_ptr;
                else // MOTOR_FEED
                    pid_measure = measure->speed;
                // 更新pid_ref进入下一个环
                pid_ref = PIDCalculate(&motor_controller->speed_PID, pid_measure, pid_ref);
            }
        }

        RSMotorSetTorque(motor, pid_ref); // 设置转矩
        /* MIT模式下Kp/Kd是电机内部阻抗,滑模只用纯力矩,所以置0 */
        if (motor->motor_ctrl_type == RS_CTRL_TYPE_SMC)
            RSMotorSetCoefficient(motor, 0.0f, 0.0f);
        else
            RSMotorSetCoefficient(motor, motor->motor_controller.Kp, motor->motor_controller.Kd); // 设置电机内部阻抗系数

        // STOP状态下，把力矩和系数清零
        if (motor->stop_flag == MOTOR_STOP)
        {
            RSMotorSetCoefficient(motor, 0, 0);
            RSMotorSetTorque(motor, 0);
            motor->motor_controller.angle_PID.Iout = 0; // STOP状态下，清除积分值
        }

        if (DaemonIsOnline(motor->daemon) == 0)
        {
            RSMotorWriteParam(motor, RS_RUN_MODE, 0); // 运控模式
            motor->if_cmd = 0;
            cmd_delay_time[i] = 0;
            continue;
        }
        else if (motor->if_cmd == 0) // 电机在线后,如果没有命令,需要延时发送使能命令
        {
            RSMotorWriteParam(motor, RS_RUN_MODE, 0); // 运控模式
            if (cmd_delay_time[i]++ > 500)
            {
                RSMotorConfig(motor, RS_ENABLE); // 使能电机
                motor->if_cmd = 1;               // 设置标志位,防止重复发送
            }
            continue;
        }

        if (motor->if_cmd)
            RSMotorControlMIT(motor);
    }
}
