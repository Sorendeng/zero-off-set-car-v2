#ifndef CAR_CAMERA_H
#define CAR_CAMERA_H
#include "car_state.h"

#define CAR_CAMERA_THRESHOLD 205

/* 对外显示用的元素类型（与 car_camera.c 内部状态机对应） */
#define CAR_ELEM_NONE       0
#define CAR_ELEM_CROSS      1
/* 左侧环岛 5 个状态（0=不在环岛，1..4 为四个阶段）。 */
#define CAR_ELEM_RING_FIRST  2
#define CAR_ELEM_RING_ENTER  3
#define CAR_ELEM_RING_INSIDE 4
#define CAR_ELEM_RING_EXIT   5
void car_camera_init(car_state_t *state);
void car_camera_poll(car_state_t *state);
// 返回滤波补线后的二值快照；初始化成功不等于已经收到图像，需检查camera_frames。
const uint8 *car_camera_frame(void);
uint8 car_camera_mean(void);
const char *car_island_last(void);
int car_island_width(void);
uint8 car_left_branch(void);
uint8 car_camera_edges(int index, uint16 *left, uint16 *right, uint16 *y);
uint8 car_camera_read_settings(uint16 *lines, uint16 *gain, uint8 *mode);
// 元素类型转成短字符串，给屏幕/调试用
const char *car_camera_element_name(uint8 element);
#endif
