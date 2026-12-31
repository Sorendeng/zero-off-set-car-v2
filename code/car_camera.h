#ifndef CAR_CAMERA_H
#define CAR_CAMERA_H
#include "car_state.h"

#define CAR_CAMERA_THRESHOLD 205

/* 对外显示用的元素类型（与 car_camera.c 内部状态机对应） */
#define CAR_ELEM_NONE       0
#define CAR_ELEM_CROSS      1
/* 右侧环岛 6 个阶段 + 空闲；按图1→图2→图3顺序推进。 */
#define CAR_ELEM_RING_SEEN   2   /* 图1：右上闭环 */
#define CAR_ELEM_RING_FORK   3   /* 图2：右侧独立分岔 */
#define CAR_ELEM_RING_TURN   4   /* 图3：最终信号，强制右转 */
#define CAR_ELEM_RING_INSIDE 5   /* 环内沿中线 */
#define CAR_ELEM_RING_EXIT   6   /* 出环回直道 */
#define CAR_ELEM_RING_PASS   7   /* 第一次完整信号是出口：只经过不进入 */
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
