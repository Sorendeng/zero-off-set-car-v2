#include "car_modules.h"

/* 1024线带方向编码器：只读原始计数，不把线数误当车轮每圈计数。
 * 由10ms定时中断采样；需确认传动比、安装位置和前进符号。
 */
volatile int32 car_encoder1_total;
volatile int32 car_encoder2_total;
volatile int32 car_encoder1_speed, car_encoder2_speed; // 有符号计数/10ms
static int16 previous1, previous2;
void car_encoder_init(void)
{
    encoder_dir_init(BOARD_ENCODER1, BOARD_ENCODER1_PULSE, BOARD_ENCODER1_DIR);
    encoder_dir_init(BOARD_ENCODER2, BOARD_ENCODER2_PULSE, BOARD_ENCODER2_DIR);
    previous1 = encoder_get_count(BOARD_ENCODER1);
    previous2 = encoder_get_count(BOARD_ENCODER2);
}
void car_encoder_poll(void)
{
    int16 now1 = encoder_get_count(BOARD_ENCODER1);
    int16 now2 = encoder_get_count(BOARD_ENCODER2);
    int16 delta1 = (int16)(now1 - previous1);
    int16 delta2 = (int16)(now2 - previous2);
    car_encoder1_speed = (int32)delta1 * CAR_ENCODER1_SIGN;
    car_encoder2_speed = (int32)delta2 * CAR_ENCODER2_SIGN;
    // 两次采样间变化须小于32768；用int64中间值防止累计有符号溢出。
    int64 total1 = (int64)car_encoder1_total + car_encoder1_speed;
    int64 total2 = (int64)car_encoder2_total + car_encoder2_speed;
    car_encoder1_total = (int32)(total1 > 2147483647LL ? 2147483647LL :
                                      total1 < -2147483648LL ? -2147483648LL : total1);
    car_encoder2_total = (int32)(total2 > 2147483647LL ? 2147483647LL :
                                      total2 < -2147483648LL ? -2147483648LL : total2);
    previous1 = now1;
    previous2 = now2;
}

