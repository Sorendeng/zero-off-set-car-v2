#ifndef CAR_KEYS_H
#define CAR_KEYS_H
#define CAR_KEY_START 1
#define CAR_KEY_STOP  2
#define CAR_KEY_PREV  4
#define CAR_KEY_NEXT  8
void car_keys_init(void);
void car_keys_tick(void); // 10ms中断扫描，30ms消抖，一次按下只产生一个事件
unsigned char car_keys_take_events(void); // 主循环取走事件
unsigned char car_keys_stop_pressed(void); // 停止不等待消抖
#endif
