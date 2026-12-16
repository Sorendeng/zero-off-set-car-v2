#ifndef CAR_ENCODER_H
#define CAR_ENCODER_H
#include "../libraries/zf_common/zf_common_typedef.h"
void car_encoder_init(void);
void car_encoder_poll(void);
extern volatile int32 car_encoder1_total;
extern volatile int32 car_encoder2_total;

extern volatile int32 car_encoder1_speed, car_encoder2_speed; // ¼ÆÊý/10ms
#endif
