#ifndef CAR_CONTROL_H
#define CAR_CONTROL_H
#include "car_state.h"
enum { CAR_STOPPED, CAR_RUN, CAR_DISABLED, CAR_NO_TRACK, CAR_NO_FRAME,
       CAR_MAIN_STALE, CAR_ENCODER_REVERSE, CAR_STALL, CAR_ENCODER_REVERSE1, CAR_ENCODER_REVERSE2 };
void car_control_init(void);
void car_control_tick(void); // CCU60_CH0，固定10ms；不刷屏、不处理图像
void car_control_publish(const car_state_t *state, unsigned char start, unsigned char stop);
void car_control_status(car_state_t *state);
unsigned int car_control_time(void); // 10ms时基计数，允许自然回绕
const char *car_control_reason(unsigned char reason);
#endif
