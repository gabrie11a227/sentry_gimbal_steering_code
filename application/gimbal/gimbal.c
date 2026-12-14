/**
 * @file gimbal.c
 * @brief 基于rm-sentry的云台应用：消息中心目标、INS快照和DJIMotor闭环
 * @note PID及反向目标约定取自rm-sentry；仅CAN、ID和yaw机械归中值按旧舵轮硬件适配。
 *       机器人任务设置目标，原MotorControlTask计算PID并统一发送电流。
 */
#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "message_center.h"
#include <math.h>

#define GIMBAL_MOTOR_TIMEOUT_MS 20u ///< 两轴反馈最大有效期，ms。

/* ---- Pitch 速度环阶跃测试 ----------------------------------------------
 * 1 = 启用：pitch 外环切到 SPEED_LOOP，目标改为 ±GIMBAL_SPEED_STEP_RADPS 的方波；
 * 0 = 关闭：恢复角度+速度串级，遥控/视觉目标生效。
 * 只在架空、无弹、云台可在中位附近自由摆动时使用。 */
#ifndef GIMBAL_PITCH_SPEED_STEP_TEST
#define GIMBAL_PITCH_SPEED_STEP_TEST 1
#endif
#define GIMBAL_SPEED_STEP_RADPS     0.6f   ///< 方波幅值，rad/s；0.6约34deg/s
#define GIMBAL_SPEED_STEP_HALF_MS   500u   ///< 半周期，ms；0.6rad/s x 0.5s 约17deg，留在±20deg行程内
#define GIMBAL_SPEED_STEP_GUARD_DEG 20.0f  ///< 角度护栏，超过即输出0，防止撞限位
/* 电机指令为正时 Pitch 增大(实测)；motor_reverse_flag 会把步进值取反后再送环。 */
#define GIMBAL_STEP_CMD_SIGN        (-1.0f)

/* pitch速度环角速度反馈一阶低通：只滤pitch电机用的角速度，其它轴/视觉保持原值。 */
#define GIMBAL_PITCH_SPEED_LPF_HZ   30.0f
static float pitch_speed_filtered;      ///< 30Hz低通后的pitch角速度反馈，rad/s
static uint32_t pitch_speed_filtered_ms; ///< 上次滤波时间，ms

static attitude_t imu_snapshot;                   ///< 地址固定，作为OTHER_FEED反馈来源，不可改为任务栈变量。
static DJIMotorInstance *gimbal_yaw_motor;        ///< Yaw电机，由本应用设目标、MotorTask执行闭环。
static DJIMotorInstance *gimbal_pitch_motor;      ///< Pitch电机，保留原单角度环。
static Publisher_t *gimbal_feedback_publisher;    ///< gimbal_feed发布端，供CMD读取姿态及就绪状态。
static Subscriber_t *gimbal_command_subscriber;   ///< gimbal_cmd订阅端，不访问CMD私有状态。
static Gimbal_Upload_Data_s gimbal_feedback_data; ///< Ozone可整体展开，含本板IMU和执行层在线结果。
static Gimbal_Ctrl_Cmd_s gimbal_command;          ///< 本轮目标，缺失时不执行旧目标。
static float pitch_current_feedforward = -1500.0f; ///< pitch电流前馈，叠加速度环输出；-1500约为满量程的5%。

attitude_t *get_IMU_data(void)
{
    return &imu_snapshot;
}

void GimbalInit(void)
{
    INS_Init(); // 使用原BMI088/QuaternionEKF任务，不引入旧舵轮INS_task。
    Motor_Init_Config_s yaw_config = {
        .can_init_config =
            {
                .can_handle = GIMBAL_YAW_CAN_HANDLE,
                .tx_id = GIMBAL_YAW_MOTOR_ID,
            },
        .controller_param_init_config =
            {
                .angle_PID =
                    {
                        .Kp = 1.0f,
                        .Ki = 0,
                        .Kd = 1.2f,
                        .Improve = PID_Integral_Limit | PID_Derivative_On_Measurement,
                        .IntegralLimit = 200,
                        .MaxOut = 400,
                    },
                .speed_PID =
                    {
                        .Kp = 1550,
                        .Ki = 45,
                        .Kd = 0,
                        .Improve = PID_Integral_Limit | PID_Derivative_On_Measurement,
                        .IntegralLimit = 10000,
                        .MaxOut = 30000,
                    },
                .other_angle_feedback_ptr = &imu_snapshot.YawTotalAngle,
                .other_speed_feedback_ptr = &imu_snapshot.Gyro[2],
            },
        .controller_setting_init_config =
            {
                .angle_feedback_source = OTHER_FEED,
                .speed_feedback_source = OTHER_FEED,
                .outer_loop_type = ANGLE_LOOP,
                .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
                .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
            },
        .motor_type = GM6020,
    };
    Motor_Init_Config_s pitch_config = {
        .can_init_config =
            {
                .can_handle = GIMBAL_PITCH_CAN_HANDLE,
                .tx_id = GIMBAL_PITCH_MOTOR_ID,
            },
        .controller_param_init_config =
            {
                .angle_PID =
                    {
                        .Kp = 1,
                        .Ki = 0,
                        // 有了速度内环，阻尼由内环提供；外环D会和内环叠加，先置0。
                        .Kd = 0,
                        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                        .IntegralLimit = 200,
                        .MaxOut = 20,
                    },
                .speed_PID =
                    {
                        // 反馈是IMU角速度(rad/s)，与yaw同量纲；yaw用1550，pitch惯量不同先取低一档。
                        .Kp = 4500,
                        .Ki = 70000,
                        .Kd = 0,
                        .Improve = PID_Integral_Limit | PID_Derivative_On_Measurement,
                        .IntegralLimit = 100000,
                        .MaxOut = 30000,
                    },
                .current_feedforward_ptr = &pitch_current_feedforward, ///< pitch电流前馈
                .other_angle_feedback_ptr = &imu_snapshot.Pitch,  ///< pitch角度通道(绕X轴)
                .other_speed_feedback_ptr = &pitch_speed_filtered, ///< pitch角速度反馈(30Hz低通)
            },
        .controller_setting_init_config =
            {
                .angle_feedback_source = OTHER_FEED,
                .speed_feedback_source = OTHER_FEED,
                .feedforward_flag = CURRENT_FEEDFORWARD,
                .outer_loop_type = ANGLE_LOOP,
                .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
                .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
            },
        .motor_type = GM6020,
    }; ///< Pitch改为角度+速度串级：角度环输出作为速度环参考。
    gimbal_yaw_motor = DJIMotorInit(&yaw_config);
    gimbal_pitch_motor = DJIMotorInit(&pitch_config);
#if GIMBAL_PITCH_SPEED_STEP_TEST
    // 速度环阶跃：把pitch外环切成速度环，DJIMotorSetRef的值从此是rad/s参考。
    DJIMotorOuterLoop(gimbal_pitch_motor, SPEED_LOOP);
#endif
    DJIMotorStop(gimbal_yaw_motor);
    DJIMotorStop(gimbal_pitch_motor);
    gimbal_feedback_publisher = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_command_subscriber = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

/** @brief pitch速度环角速度反馈一阶低通(30Hz)，只在快照有效时调用。 */
static void UpdatePitchSpeedFilter(void)
{
    uint32_t now = HAL_GetTick();
    if (pitch_speed_filtered_ms == 0u)
    {
        pitch_speed_filtered = imu_snapshot.Gyro[0];
        pitch_speed_filtered_ms = now;
        return;
    }
    float dt_s = (now - pitch_speed_filtered_ms) * 0.001f;
    pitch_speed_filtered_ms = now;
    if (dt_s <= 0.0f || dt_s > 0.2f)
    {
        dt_s = 0.005f; // 首次调用或任务被长时间阻塞时，用标称5ms周期
    }
    const float rc = 1.0f / (2.0f * 3.14159265f * GIMBAL_PITCH_SPEED_LPF_HZ);
    const float alpha = dt_s / (rc + dt_s);
    pitch_speed_filtered += alpha * (imu_snapshot.Gyro[0] - pitch_speed_filtered);
}

/**
 * @brief 采集固定地址的INS快照与两轴反馈，更新执行层就绪状态。
 * @note 反馈临界区避免读取中途被CAN回调修改；不保证两电机同时采样。
 */
static void UpdateGimbalFeedback(void)
{
    uint8_t snapshot_ok = INS_GetSnapshot(&imu_snapshot);
    if (snapshot_ok)
    {
        UpdatePitchSpeedFilter();
    }
    uint8_t imu_online = snapshot_ok && isfinite(imu_snapshot.YawTotalAngle) &&
                         isfinite(imu_snapshot.Pitch) && isfinite(imu_snapshot.Gyro[0]) &&
                         isfinite(imu_snapshot.Gyro[2]);
    uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    uint8_t motors_online = gimbal_yaw_motor->feedback_seen && gimbal_pitch_motor->feedback_seen &&
                            (uint32_t)(HAL_GetTick() - gimbal_yaw_motor->last_rx_ms) <= GIMBAL_MOTOR_TIMEOUT_MS &&
                            (uint32_t)(HAL_GetTick() - gimbal_pitch_motor->last_rx_ms) <= GIMBAL_MOTOR_TIMEOUT_MS;
    gimbal_feedback_data.yaw_motor_single_round_angle = gimbal_yaw_motor->measure.angle_single_round;
    __set_PRIMASK(interrupt_mask);
    gimbal_feedback_data.online = motors_online && imu_online;
    gimbal_feedback_data.gimbal_imu_data = imu_snapshot;
}

/** @brief 判断姿态模式与目标是否可执行；消息存在性由任务入口单独检查。 */
static uint8_t IsGimbalTargetValid(void)
{
    return gimbal_feedback_data.online && isfinite(gimbal_command.yaw) && isfinite(gimbal_command.pitch) &&
           (gimbal_command.gimbal_mode == GIMBAL_GYRO_MODE || gimbal_command.gimbal_mode == GIMBAL_FREE_MODE);
}

#if GIMBAL_PITCH_SPEED_STEP_TEST
/**
 * @brief 产生速度环用的方波参考(rad/s)，正负对称，并在超角度时归零。
 * @note 起始相位为 +幅值；云台会在中位附近来回摆动，不会单向跑到底。
 */
static float PitchSpeedStepRef(void)
{
    static uint32_t start_tick;
    uint32_t now = HAL_GetTick();
    if (start_tick == 0)
    {
        start_tick = now;
    }
    uint32_t phase = (now - start_tick) % (2u * GIMBAL_SPEED_STEP_HALF_MS);
    float ref = (phase < GIMBAL_SPEED_STEP_HALF_MS) ? GIMBAL_SPEED_STEP_RADPS : -GIMBAL_SPEED_STEP_RADPS;
    /* motor_reverse_flag 会把本返回值取反后再送进速度环，护栏必须按取反后的
     * 实际指令判断方向，否则会把“往回”的那半当成“往外”拦掉，云台只往一边顶。
     * 实测：cmd 为正时 Pitch 增大；若实车相反，把 GIMBAL_STEP_CMD_SIGN 改 -1。 */
    float cmd = GIMBAL_STEP_CMD_SIGN * ref;
    if ((imu_snapshot.Pitch > GIMBAL_SPEED_STEP_GUARD_DEG && cmd > 0.0f) ||
        (imu_snapshot.Pitch < -GIMBAL_SPEED_STEP_GUARD_DEG && cmd < 0.0f))
    {
        ref = 0.0f;
    }
    return ref;
}
#endif

void GimbalTask(void)
{
    uint8_t command_valid = SubGetMessage(gimbal_command_subscriber, &gimbal_command);
    UpdateGimbalFeedback();
    // 首帧未到、任务消息缺失、INS/任一电机过期或目标非法时，两轴均保持零电流。
    if (command_valid && IsGimbalTargetValid())
    {
        DJIMotorSetRef(gimbal_yaw_motor, gimbal_command.yaw);
#if GIMBAL_PITCH_SPEED_STEP_TEST
        DJIMotorSetRef(gimbal_pitch_motor, PitchSpeedStepRef());
#else
        DJIMotorSetRef(gimbal_pitch_motor, gimbal_command.pitch);
#endif
        DJIMotorEnable(gimbal_yaw_motor);
        DJIMotorEnable(gimbal_pitch_motor);
    }
    else
    {
        DJIMotorStop(gimbal_yaw_motor);
        DJIMotorStop(gimbal_pitch_motor);
    }
    PubPushMessage(gimbal_feedback_publisher, &gimbal_feedback_data);
}
