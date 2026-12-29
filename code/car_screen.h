#ifndef CAR_SCREEN_H
#define CAR_SCREEN_H
#include "car_state.h"
void car_screen_camera_stats(void);
void car_screen_init(void); // SPI初始化、横屏320x240，按模式显示自检页
void car_screen_test_poll(void); // 只更新自检计数，不初始化其他外设
void car_screen_status(const car_state_t *state); // 停车预览：快照、帧状态、中线偏差、编码器
#endif
