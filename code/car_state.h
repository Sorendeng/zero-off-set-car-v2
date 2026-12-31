#ifndef CAR_STATE_H
#define CAR_STATE_H
#include "../libraries/zf_common/zf_common_typedef.h"
/* 主控拥有状态，显示模块只读取；10ms中断控制，主循环通过短临界区交换快照。 */
typedef struct
{
    uint8 imu_ok, imu_age;
    uint32 imu_samples;
    int16 acc_raw[3], gyro_raw[3];
    int32 acc_mg[3], gyro_mdps[3]; // 毫g、毫度/秒，保留传感器原生坐标轴
    int32 imu_yaw_mdeg; // 启动后累计总转角绝对值，毫度（三轴角速度矢量模，已扣零偏）
    uint8 imu_yaw_ready; // 静止零偏校准完成
    uint8 page; // 0摄像头，1测速，2参数，3IMU
    uint8 stop_reason;
    uint16 duty1, duty2;
    int32 target_counts;
    int32 speed1, speed2; // 计数/10ms，不是转每分钟
    uint32 camera_frames; // 已处理的完整帧数，用于区分配置成功与有图像
    uint8 first_gray;  // Raw mean of the first complete frame
    uint8 camera_ok;   // 摄像头初始化结果
    uint8 running;     // 是否允许输出电机PWM
    uint8 good_frames; // 连续识别成功次数
    uint8 frame_age;   // 距上一处理帧的10ms时基计数
    uint8 sharp_turn;
    int16 track_error;// 中线像素偏差，右正左负
    uint8 track_element; // 当前赛道元素：CAR_ELEM_*，仅用于显示/调试与控制分支
} car_state_t;

#endif
