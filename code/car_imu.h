#ifndef CAR_IMU_H
#define CAR_IMU_H
#include "car_state.h"
void car_imu_init(car_state_t *state); // 复用逐飞初始化，返回状态进入state
void car_imu_poll(car_state_t *state); // 主循环按10ms时基轮询，刷屏时可能延后
#endif
