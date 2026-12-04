#include "dmmotor.h"
#include "memory.h"
#include "general_def.h"
#include "user_lib.h"
#include "cmsis_os.h"
#include "string.h"
#include "stdlib.h"
#include "bsp_log.h"
#include "bsp_dwt.h"

/* ---------------------------------------------------------------------------------------
 * 两个和达妙协议相关的ID基址,与电机本身的配置强相关,换电机/换接线时先确认这里!
 *
 * DM_CMD_ID_BASE: 使能/失能/置零/清错这些"特殊命令帧"的仲裁ID基址.
 *   达妙标准协议: 命令帧仲裁ID = 电机自身CAN ID,所以基址为0.
 *   ! 参考工程(Engineer_arm)这里写的是 0x100,按标准协议是错误的(电机永远不会使能).
 *     若按0值使能不了,再改回 0x100 试.
 *
 * DM_FEEDBACK_ID_BASE: 反馈帧仲裁ID基址,必须和电机内部设置的MasterID一致.
 *   参考工程用 0x10,即电机MasterID需配成 0x10 + 电机ID.
 *   ! 配错的现象是: 电机能动,但读不到角度(measure全0),daemon超时报lost.
 * --------------------------------------------------------------------------------------- */
#define DM_CMD_ID_BASE      0x000
#define DM_FEEDBACK_ID_BASE 0x10

static uint8_t idx;
static DMMotorInstance *dm_motor_instance[DM_MOTOR_CNT];


/***********************************************************************************************************************
 * @brief 初始化滑模控制参数
 * @note  这里不再去读motor->measure.angle当目标:初始化时一帧反馈都还没收到,读到的必然是0,
 *        会让电机一使能就朝编码器零位甩过去.目标角由DMMotorSMCControl在停止状态下自动
 *        锁定为当前角度(即"就地保持"),需要动的时候再由应用层调DMMotorSMCSetRef.
 **********************************************************************************************************************/
void DMMotorSMCInit(DMMotorInstance *motor,
                    float lambda,
                    float Ks,
                    float phi,//φ
                    float torque_limit)
{
    SMC_Init_Config_s config;

    if (motor == NULL)
        return;

    motor->motor_ctrl_type = DM_CTRL_TYPE_SMC;

    /* 力矩走MIT帧的12位字段,超过DM_T_MAX的值打包时会被夹住,这里先夹一次 */
    if (torque_limit > DM_T_MAX)
        torque_limit = DM_T_MAX;

    if (torque_limit < 0.0f)
        torque_limit = 0.0f;

    config.lambda = lambda;
    config.Ks = Ks;
    config.phi = phi;
    config.torque_limit = torque_limit;
    config.Ki = 0.0f; /* 积分默认关闭,由DMMotorSMCSetIntegral打开 */
    config.i_limit = 0.0f;
    config.d_lpf_rc = DM_SMC_DERIV_LPF_RC;

    SMCInit(&motor->smc, &config);
}

/***********************************************************************************************************************
 * @brief 设置滑模控制的积分项
 * @param Ki 积分增益,置0即关闭积分(回到纯滑模)
 * @param i_limit 积分项限幅,建议取Ks量级(积分项单独不应该顶满切换增益)
 * @note  纯滑模的边界层内是PD,常值扰动(重力/摩擦)必然留下静差 G/Kp_eq,
 *        这一项就是为了消掉它. 在线改参数可以直接在调试器里改motor->smc的字段
 **********************************************************************************************************************/
void DMMotorSMCSetIntegral(DMMotorInstance *motor,
                           float Ki,
                           float i_limit)
{
    if (motor == NULL)
        return;

    SMCSetIntegral(&motor->smc, Ki, i_limit);
}

/***********************************************************************************************************************
 * @brief 设置前馈力矩(机械臂重力补偿等),单位N*m
 * @note  只写进SMC实例,加法和限幅都在SMCCalculate里做(见smc.c).
 *        这里不做DM_T_MAX夹取: 前馈是"加在滑模输出之外"的一项,
 *        总输出的上限由打包时的LIMIT_MIN_MAX(torque_des, DM_T_MIN, DM_T_MAX)兜底
 **********************************************************************************************************************/
void DMMotorSMCSetFeedforward(DMMotorInstance *motor,
                              float ff_torque)
{
    if (motor == NULL)
        return;

    SMCSetFeedforward(&motor->smc, ff_torque);
}

/***********************************************************************************************************************
 * @brief 设置滑模控制目标
 * @param angle_ref 目标角度，单位 rad
 * @param speed_ref 目标速度，单位 rad/s
 **********************************************************************************************************************/
void DMMotorSMCSetRef(DMMotorInstance *motor,
                      float angle_ref,
                      float speed_ref)
{
    if (motor == NULL)
        return;

    /* 超出MIT帧编码范围的值在打包时会被截断,这里先夹住,免得调试时看不出问题 */
    LIMIT_MIN_MAX(angle_ref, DM_P_MIN, DM_P_MAX);
    LIMIT_MIN_MAX(speed_ref, DM_V_MIN, DM_V_MAX);

    SMCSetRef(&motor->smc, angle_ref, speed_ref);
}

/***********************************************************************************************************************
 * @brief DM4310 位置滑模控制(接线层)
 *
 * 算法本体在 SMCCalculate(): e/edot -> 低通 -> s -> sat -> 条件积分 -> 限幅。
 * 这里只负责把电机反馈接进去、把结果填进MIT帧,以及停止状态的处理。
 *
 * 说明：
 * 1. 只用电机自身的力矩接口,不依赖电机内部MIT刚度阻尼(Kp=Kd=0)
 * 2. 停止状态下不控制:目标角锁定为当前角度并清掉积分,重新使能时是"就地保持"
 **********************************************************************************************************************/
static void DMMotorSMCControl(DMMotorInstance *motor)
{
    if (motor == NULL)
        return;

    /* 停止状态:不输出力矩,把目标锁在当前角度,并清掉控制器内部状态.
     * 注意初始化时一帧反馈都还没收到,只要应用层没使能过,就会停在这条分支上,
     * 所以不会出现"一使能就朝0位甩"的情况 */
    if (motor->stop_flag == MOTOR_STOP)
    {
        SMCReset(&motor->smc);
        SMCSetRef(&motor->smc, motor->measure.angle, 0.0f);

        DMMotorSetCoefficient(motor, 0.0f, 0.0f);
        DMMotorSetTorque(motor, 0.0f);
        return;
    }

    /* MIT模式：
     *
     * P  = 0
     * V  = 0
     * Kp = 0
     * Kd = 0
     * T  = 滑模控制器输出
     */

    DMMotorSetAngle(motor, 0.0f);
    DMMotorSetSpeed(motor, 0.0f);
    DMMotorSetCoefficient(motor, 0.0f, 0.0f);
    DMMotorSetTorque(motor, SMCCalculate(&motor->smc,
                                         motor->measure.angle,
                                         motor->measure.speed));
}
/***********************************************************************************************************************
 * @brief 两个用于将uint值和float值进行映射的函数,在设定发送值和解析反馈值时使用
 **********************************************************************************************************************/
static uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return (uint16_t)((x - offset) * ((float)((1 << bits) - 1)) / span);
}
static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

/***********************************************************************************************************************
 * @brief 解析电机反馈数据
 **********************************************************************************************************************/
static void DMMotorDecode(CANInstance *motor_can)
{
    uint16_t tmp; // 用于暂存解析值,稍后转换成float数据,避免多次创建临时变量
    uint8_t *rxbuff = motor_can->rx_buff;
    DMMotorInstance *motor = (DMMotorInstance *)motor_can->id; // 将can实例中保存的id转换成电机实例的指针
    DM_Motor_Measure_s *measure = &(motor->measure);

    DaemonReload(motor->daemon); // 喂狗

    measure->id = rxbuff[0] & 0x07;

    switch (rxbuff[0] >> 4)
    {
    case (0x08):
        measure->error = DM_Motor_Error_OVERVOLTAGE;
        break;
    case (0x09):
        measure->error = DM_Motor_Error_UNDERVOLTAGE;
        break;
    case (0x0A):
        measure->error = DM_Motor_Error_OVERCURRENT;
        break;
    case (0x0B):
        measure->error = DM_Motor_Error_OVERTEMPERATURE_MOS;
        break;
    case (0x0C):
        measure->error = DM_Motor_Error_OVERTEMPERATURE_Rotor;
        break;
    case (0x0D):
        measure->error = DM_Motor_Error_NOCOMMUNICATION;
        break;
    case (0x0E):
        measure->error = DM_Motor_Error_OVERLOAD;
        break;
    default:
        measure->error = DM_Motor_Error_NOERROR;
        break;
    }

    measure->last_angle = measure->angle;
    tmp = (uint16_t)((rxbuff[1] << 8) | rxbuff[2]);
    measure->angle = uint_to_float(tmp, DM_P_MIN, DM_P_MAX, 16);

    tmp = (uint16_t)((rxbuff[3] << 4) | rxbuff[4] >> 4);
    measure->speed = uint_to_float(tmp, DM_V_MIN, DM_V_MAX, 12);

    tmp = (uint16_t)(((rxbuff[4] & 0x0f) << 8) | rxbuff[5]);
    measure->torque = uint_to_float(tmp, DM_T_MIN, DM_T_MAX, 12);

    measure->temperature_MOS = rxbuff[6];
    measure->temperature_Rotor = rxbuff[7];
}

/***********************************************************************************************************************
 * @brief MIT控制模式,把mailbox里的5个量打包成8字节发出去
 **********************************************************************************************************************/
static void DMMotorControlMIT(DMMotorInstance *motor)
{
    uint16_t pos_tmp, vel_tmp, Kp_tmp, Kd_tmp, torque_tmp;

    LIMIT_MIN_MAX(motor->motor_send_mailbox.angle_des, DM_P_MIN, DM_P_MAX);
    LIMIT_MIN_MAX(motor->motor_send_mailbox.speed_des, DM_V_MIN, DM_V_MAX);
    LIMIT_MIN_MAX(motor->motor_send_mailbox.torque_des, DM_T_MIN, DM_T_MAX);
    LIMIT_MIN_MAX(motor->motor_send_mailbox.Kp, DM_KP_MIN, DM_KP_MAX);
    LIMIT_MIN_MAX(motor->motor_send_mailbox.Kd, DM_KD_MIN, DM_KD_MAX);

    pos_tmp = float_to_uint(motor->motor_send_mailbox.angle_des, DM_P_MIN, DM_P_MAX, 16);
    vel_tmp = float_to_uint(motor->motor_send_mailbox.speed_des, DM_V_MIN, DM_V_MAX, 12);
    torque_tmp = float_to_uint(motor->motor_send_mailbox.torque_des, DM_T_MIN, DM_T_MAX, 12);
    Kp_tmp = float_to_uint(motor->motor_send_mailbox.Kp, DM_KP_MIN, DM_KP_MAX, 12);
    Kd_tmp = float_to_uint(motor->motor_send_mailbox.Kd, DM_KD_MIN, DM_KD_MAX, 12);

    motor->motor_can_instace->tx_buff[0] = (uint8_t)(pos_tmp >> 8);
    motor->motor_can_instace->tx_buff[1] = (uint8_t)(pos_tmp);
    motor->motor_can_instace->tx_buff[2] = (uint8_t)(vel_tmp >> 4);
    motor->motor_can_instace->tx_buff[3] = (uint8_t)(((vel_tmp & 0xF) << 4) | (Kp_tmp >> 8));
    motor->motor_can_instace->tx_buff[4] = (uint8_t)(Kp_tmp);
    motor->motor_can_instace->tx_buff[5] = (uint8_t)(Kd_tmp >> 4);
    motor->motor_can_instace->tx_buff[6] = (uint8_t)(((Kd_tmp & 0xF) << 4) | (torque_tmp >> 8));
    motor->motor_can_instace->tx_buff[7] = (uint8_t)(torque_tmp);

    /* MIT模式的控制帧仲裁ID就是电机自身ID */
    motor->motor_can_instace->txconf.Identifier = motor->motor_can_instace->tx_id;
}

/***********************************************************************************************************************
 * @brief 电机丢失回调函数
 **********************************************************************************************************************/
static void DMMotorLostCallback(void *motor_ptr)
{
    LOGWARNING("[DMMotor] motor lost");
}

/***********************************************************************************************************************
 * @brief 电机初始化
 * @note  注意此处不发送任何使能/置零命令,电机保持失能状态;
 *        使能由DMMotorTask在检测到CAN通信正常后自动完成.
 **********************************************************************************************************************/
DMMotorInstance *DMMotorInit(Motor_Init_Config_s *config)
{
    if (idx >= DM_MOTOR_CNT) // 数组越界保护,电机数量超过DM_MOTOR_CNT时会走到这里
    {
        LOGERROR("[DMMotor] motor count exceed DM_MOTOR_CNT=%d", DM_MOTOR_CNT);
        return NULL;
    }

    DMMotorInstance *motor = (DMMotorInstance *)malloc(sizeof(DMMotorInstance));
    memset(motor, 0, sizeof(DMMotorInstance));

    motor->motor_settings = config->controller_setting_init_config;

    config->can_init_config.can_module_callback = DMMotorDecode;
    config->can_init_config.id = motor;
    config->can_init_config.rx_id = DM_FEEDBACK_ID_BASE + config->can_init_config.tx_id;
    motor->motor_can_instace = CANRegister(&config->can_init_config);

    PIDInit(&motor->motor_controller.angle_PID, &config->controller_param_init_config.angle_PID);
    PIDInit(&motor->motor_controller.speed_PID, &config->controller_param_init_config.speed_PID);
    motor->motor_controller.Kp = config->controller_param_init_config.Kp;
    motor->motor_controller.Kd = config->controller_param_init_config.Kd;

    Daemon_Init_Config_s conf = {
        .callback = DMMotorLostCallback,
        .owner_id = motor,
        .reload_count = 5,
    };
    motor->daemon = DaemonRegister(&conf);

    dm_motor_instance[idx++] = motor;
    return motor;
}

/***********************************************************************************************************************
 * @brief 设置电机模式(使能/失能/置零/清错)
 * @param cmd: 命令字
 * @param motor: 电机实例
 * @note 调用后建议延时0.1s再发控制帧
 **********************************************************************************************************************/
void DMMotorSetMode(DM_Motor_Mode_e cmd, DMMotorInstance *motor)
{
    motor->motor_can_instace->txconf.Identifier = DM_CMD_ID_BASE + motor->motor_can_instace->tx_id;

    memset(motor->motor_can_instace->tx_buff, 0xff, 7);  // 特殊命令帧前7字节全0xff
    motor->motor_can_instace->tx_buff[7] = (uint8_t)cmd; // 最后一位是命令字
    CANTransmit(motor->motor_can_instace, 1);
}

/***********************************************************************************************************************
 * @brief 接口函数,设置电机控制参数
 **********************************************************************************************************************/
void DMMotorSetRef(DMMotorInstance *motor, float _ref)
{
    motor->motor_controller.pid_ref = _ref;
}
void DMMotorSetAngle(DMMotorInstance *motor, float _angle)
{
    motor->motor_send_mailbox.angle_des = _angle;
}
void DMMotorSetSpeed(DMMotorInstance *motor, float _speed)
{
    motor->motor_send_mailbox.speed_des = _speed;
}
void DMMotorSetTorque(DMMotorInstance *motor, float _torque)
{
    motor->motor_send_mailbox.torque_des = _torque;
}
void DMMotorSetCoefficient(DMMotorInstance *motor, float _kp, float _kd)
{
    motor->motor_send_mailbox.Kp = _kp;
    motor->motor_send_mailbox.Kd = _kd;
}
void DMMotorSetCtrlType(DMMotorInstance *motor, DM_Motor_Ctrl_Type_e _type)
{
    motor->motor_ctrl_type = _type;
}

void DMMotorEnable(DMMotorInstance *motor)
{
    motor->stop_flag = MOTOR_ENALBED;
}

void DMMotorStop(DMMotorInstance *motor) // 不使用使能模式是因为需要收到反馈
{
    motor->stop_flag = MOTOR_STOP;
}

void DMMotorOuterLoop(DMMotorInstance *motor, Closeloop_Type_e type)
{
    motor->motor_settings.outer_loop_type = type;
}

/***********************************************************************************************************************
 * @brief 电机控制任务: 一个任务轮询总线上所有电机
 * @note  必须"一轮把所有电机发完,再统一延时",不能每发一个电机就延时一次,
 *        否则N个电机每个只能拿到 1/N 的控制频率.
 *        用vTaskDelayUntil保证周期恒定,不随本轮计算耗时漂移.
 **********************************************************************************************************************/
__attribute__((noreturn)) void DMMotorTask(void const *argument)
{
    DMMotorInstance *motor;
    Motor_Control_Setting_s *setting;
    Motor_Controller_s *motor_controller;
    DM_Motor_Measure_s *measure;
    float pid_measure, pid_ref;
    uint8_t i;

    TickType_t last_wake = xTaskGetTickCount();

    while (1)
    {
        for (i = 0; i < idx; i++)
        {
            motor = dm_motor_instance[i];
            setting = &motor->motor_settings;
            measure = &motor->measure;
            motor_controller = &motor->motor_controller;
            pid_ref = motor_controller->pid_ref;

        if (motor->motor_ctrl_type == DM_CTRL_TYPE_SMC)
        {
            /*******************************************************************
             * 滑模控制: 直接算力矩填进MIT帧的力矩字段(Kp=Kd=0)
             *******************************************************************/
            DMMotorSMCControl(motor);
        }
        else
        {
            /*******************************************************************
             * PID串级: 位置环/速度环算出力矩,同样填进MIT帧的力矩字段
             * (按DM_CTRL_TYPE_MIT或Pos/PosVel配置都会走到这条分支)
             *******************************************************************/

            /* 位置环 */
            if ((setting->close_loop_type & ANGLE_LOOP) &&
                setting->outer_loop_type == ANGLE_LOOP)
            {
                if (setting->angle_feedback_source == OTHER_FEED)
                    pid_measure = *motor_controller->other_angle_feedback_ptr;
                else
                    pid_measure = measure->angle;

                pid_ref = PIDCalculate(&motor_controller->angle_PID,
                                        pid_measure,
                                        pid_ref);
            }

            /* 速度环 */
            if ((setting->close_loop_type & SPEED_LOOP) &&
                (setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP)))
            {
                if (setting->speed_feedback_source == OTHER_FEED)
                    pid_measure = *motor_controller->other_speed_feedback_ptr;
                else
                    pid_measure = measure->speed;

                pid_ref = PIDCalculate(&motor_controller->speed_PID,
                                    pid_measure,
                                    pid_ref);
            }

            DMMotorSetTorque(motor, pid_ref);
            DMMotorSetCoefficient(motor,
                                motor_controller->Kp,
                                motor_controller->Kd);
        }

            /* 停止状态下力矩与刚度阻尼全部清零 */
            if (motor->stop_flag == MOTOR_STOP)
            {
                DMMotorSetTorque(motor, 0.0f);
                DMMotorSetCoefficient(motor, 0.0f, 0.0f);
            }

            /* 收不到反馈(daemon掉线)就把使能重发一遍;在线且还没使能过则使能一次 */
            if (DaemonIsOnline(motor->daemon) == 0)
            {
                motor->if_cmd = 0;
                DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
            }
            else if (motor->if_cmd == 0)
            {
                DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
                motor->if_cmd = 1;
            }

            /* 全部控制方式都按MIT帧发: 力矩在数据区低2字节,未用的PosVel/Vel分支属于
             * 参考工程里的死代码(发送前被无条件置为MIT),未移植 */
            DMMotorControlMIT(motor);

            if (motor->if_cmd)
                CANTransmit(motor->motor_can_instace, 1);
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(DM_CTRL_PERIOD_MS));
    }
}

/***********************************************************************************************************************
 * @brief 电机控制任务初始化
 **********************************************************************************************************************/
void DMMotorControlInit()
{
    if (!idx)
        return;

    osThreadDef(dmmotor, DMMotorTask, osPriorityNormal, 0, 256);
    osThreadCreate(osThread(dmmotor), NULL);
}
