#ifndef CAR_TRACK_H
#define CAR_TRACK_H
/* 主控对外入口；参数见board_config.h，硬件实现分别放在car_*.c中。 */
#include "board_config.h"
#include "car_screen.h"
void car_track_init(void);
void car_track_poll(void);

#endif
