#ifndef CAR_CAMERA_H
#define CAR_CAMERA_H
#include "car_state.h"

/* 对外显示用的元素类型（与 car_camera.c 内部状态机对应） */
#define CAR_ELEM_NONE       0
#define CAR_ELEM_CROSS      1
#define CAR_ELEM_RING_LEFT  2
#define CAR_ELEM_RING_RIGHT 3

void car_camera_init(car_state_t *state);
void car_camera_poll(car_state_t *state);
// 返回最近完整帧快照；初始化成功不等于已经收到图像，需检查camera_frames。
const uint8 *car_camera_frame(void);
// 元素类型转成短字符串，给屏幕/调试用
const char *car_camera_element_name(uint8 element);
uint8 car_camera_row_count(void);
uint8 car_camera_row_edge(uint8 index, int16 *left, int16 *right, int16 *row_y);
#endif
