# 两轴云台应用

`GimbalInit`注册INS、Yaw/Pitch电机和原消息话题，保留当前PID与CAN映射。
`GimbalTask`先读取命令，再由`UpdateGimbalFeedback`采集INS/电机；`IsGimbalTargetValid`检查本轮执行条件。
目标及反馈就绪时只设参考和使能，否则两轴零电流；实际PID/CAN输出由原MotorTask执行。

私有`gimbal_yaw_motor`、`gimbal_pitch_motor`明确区分两轴；`imu_snapshot`地址固定，
其字段地址被电机OTHER_FEED持有，不可替换成任务局部对象。
`gimbal_feedback_data`通过gimbal_feed发布；Ozone可直接添加整个
`gimbal_feedback_data.gimbal_imu_data`查看本板INS，不需要逐个添加角度。
本板反馈不表示已将完整云台IMU发送到底盘。

## 反馈通道

两轴都从`imu_snapshot`取OTHER_FEED，角度与角速度取同一根轴：

| 轴 | 角度反馈 | 角速度反馈 |
|---|---|---|
| Pitch | `imu_snapshot.Pitch` | `imu_snapshot.Gyro[0]` |
| Yaw | `imu_snapshot.YawTotalAngle` | `imu_snapshot.Gyro[2]` |

pitch轴不要指向`Roll`或`Gyro[1]`(横滚通道)，yaw轴不要指向`Gyro[0]/Gyro[1]`。

## 两轴的闭环结构

| 轴 | outer_loop_type | close_loop_type | 说明 |
|---|---|---|---|
| Pitch | `ANGLE_LOOP` | `ANGLE_LOOP \| SPEED_LOOP` | 角度+速度串级；角度环输出当速度环参考 |
| Yaw | `ANGLE_LOOP` | `ANGLE_LOOP \| SPEED_LOOP` | 沿用原rm-sentry串级 |

速度环反馈是IMU角速度(rad/s)，所以`speed_PID`的Kp量级远大于角度环；pitch的
`speed_PID`从yaw那组降一档起步(Kp 800 vs 1550)。外环`Kd`在串级下应由内环代替，
当前pitch角度环`Kd=0`，若出现超调优先加外环`Kp`而不是再加`D`。

速度环整定前先确认`Gyro[0]`符号与电机正方向一致：零力手动转动，看
`speed_PID.Measure`的正负；符号反了调参没有意义。
