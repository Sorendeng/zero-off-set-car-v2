#include "car_modules.h"
static const gpio_pin_enum pins[4] = {BOARD_START_KEY, BOARD_STOP_KEY, BOARD_KEY3, BOARD_KEY4};
static uint8 count[4], held[4] = {1,1,1,1};
static volatile uint8 events;
void car_keys_init(void)
{
    uint8 i;
    for (i=0;i<4;++i) gpio_init(pins[i], GPI, 1, GPI_PULL_UP);
}
void car_keys_tick(void)
{
    uint8 i;
    // 停止按下即丢弃旧启动事件；启动键仍按住时必须先释放再重按。
    if (!gpio_get_level(BOARD_STOP_KEY))
    {
        events &= (uint8)~CAR_KEY_START;
        held[0] = 1;
    }
    for (i=0;i<4;++i)
    {
        if (gpio_get_level(pins[i])) { count[i]=0; held[i]=0; }
        else if (!held[i] && ++count[i]>=3) { held[i]=1; events |= (uint8)(1U<<i); }
    }
}
unsigned char car_keys_take_events(void)
{
    boolean saved = IfxCpu_disableInterrupts();
    uint8 value = events;
    events = 0;
    IfxCpu_restoreInterrupts(saved);
    return value;
}
unsigned char car_keys_stop_pressed(void) { return !gpio_get_level(BOARD_STOP_KEY); }
