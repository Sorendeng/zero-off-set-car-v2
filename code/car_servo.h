#ifndef CAR_SERVO_H
#define CAR_SERVO_H
#include "car_state.h"
void car_servo_init(void); // 初始化P33.9，输出标称中位
void car_servo_update(const car_state_t *state); // 新帧纠偏、无有效图像回中、脉宽变化限速
void car_servo_set_pulse_us(int32 pulse); // 校准用直接脉宽接口，仍有机械/规格双重限幅
uint16 car_servo_pulse_us(void); // 当前命令脉宽，不是舵机位置反馈
#endif
