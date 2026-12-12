/**
 ******************************************************************************
 * @file    ins_task.h
 * @author  Wang Hongxi
 * @author  annotation and modification by NeoZeng
 * @version V2.0.0
 * @date    2022/2/23
 * @brief
 ******************************************************************************
 * @attention INS任务的初始化不要放入实时系统!应该由application拥有实例,随后在
 *            应用层调用初始化函数.
 *
 ******************************************************************************
 */
#ifndef __INS_TASK_H
#define __INS_TASK_H

#include "stdint.h"
#include "BMI088driver.h"
#include "QuaternionEKF.h"

#define X 0
#define Y 1
#define Z 2

#define INS_TASK_PERIOD 1

/* BMI088 相对机身绕 Z 轴的安装角(度)，实车核对后用。默认 0 表示芯片与机身同向。
 *   0   : 芯片 X/Y 与机身 X/Y 同向；
 *   90  : 芯片绕 Z 逆时针转过 90°，机身 X = -芯片 Y、机身 Y = +芯片 X；
 *  -90  : 芯片绕 Z 顺时针转过 90°，机身 X = +芯片 Y、机身 Y = -芯片 X。
 * 90/-90 会让俯仰轴与横滚轴互换：陀螺和加速度计必须同时旋转，只改欧拉角输出
 * 会让 EKF 的陀螺积分与重力观测停在不同的轴上。 */
#ifndef IMU_MOUNT_YAW_DEG
#define IMU_MOUNT_YAW_DEG 0
#endif

typedef struct
{
    float Gyro[3];  // X/Y/Z角速度，rad/s
    float Accel[3]; // 加速度
    // 还需要增加角速度数据
    float Roll;
    float Pitch;
    float Yaw;           // 单圈航向，度
    float YawTotalAngle;  // 多圈连续航向，度
} attitude_t; // 最终解算得到的角度,以及yaw转动的总角度(方便多圈控制)

typedef struct
{
    float q[4]; // 四元数估计值

    float MotionAccel_b[3]; // 机体坐标加速度
    float MotionAccel_n[3]; // 绝对系加速度

    float AccelLPF; // 加速度低通滤波系数

    // bodyframe在绝对系的向量表示
    float xn[3];
    float yn[3];
    float zn[3];

    // 加速度在机体系和XY两轴的夹角
    // float atanxz;
    // float atanyz;

    // IMU量测值
    float Gyro[3];  // 角速度
    float Accel[3]; // 加速度
    // 位姿
    float Roll;
    float Pitch;
    float Yaw;
    float YawTotalAngle;

    uint8_t init;
} INS_t;

/* 用于修正安装误差的参数 */
typedef struct
{
    uint8_t flag;

    float scale[3];

    float Yaw;
    float Pitch;
    float Roll;
} IMU_Param_t;

/**
 * @brief 初始化惯导解算系统
 *
 */
attitude_t *INS_Init(void);

/**
 * @brief 此函数放入实时系统中,以1kHz频率运行
 *        p.s. osDelay(1);
 *
 */
void INS_Task(void);

/**
 * @brief 读取最近一次完整INS解算发布的角速度和姿态快照
 * @param snapshot 输出姿态结构；Gyro单位rad/s，Roll/Pitch/Yaw/YawTotalAngle单位度
 * @return uint8_t 1:已经发布数据且距发布不超过20ms；0:无有效发布、过期或参数为NULL
 * @note 传感器读取失败会撤销有效标志；本接口不额外校验浮点数范围，由底盘应用处理。
 * @attention 返回0时不得将snapshot参与控制。非NULL缓冲区仍可能被复制为上一次发布的旧值，
 *            不应像遥控快照接口一样假定失败时输出已清零。
 */
uint8_t INS_GetSnapshot(attitude_t *snapshot);

/**
 * @brief 四元数更新函数,即实现dq/dt=0.5Ωq
 *
 * @param q  四元数
 * @param gx
 * @param gy
 * @param gz
 * @param dt 距离上次调用的时间间隔
 */
void QuaternionUpdate(float *q, float gx, float gy, float gz, float dt);

/**
 * @brief 四元数转换成欧拉角 ZYX
 *
 * @param q
 * @param Yaw
 * @param Pitch
 * @param Roll
 */
void QuaternionToEularAngle(float *q, float *Yaw, float *Pitch, float *Roll);

/**
 * @brief ZYX欧拉角转换为四元数
 *
 * @param Yaw
 * @param Pitch
 * @param Roll
 * @param q
 */
void EularAngleToQuaternion(float Yaw, float Pitch, float Roll, float *q);

/**
 * @brief 机体系到惯性系的变换函数
 *
 * @param vecBF body frame
 * @param vecEF earth frame
 * @param q
 */
void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, float *q);

/**
 * @brief 惯性系转换到机体系
 *
 * @param vecEF
 * @param vecBF
 * @param q
 */
void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, float *q);

#endif
