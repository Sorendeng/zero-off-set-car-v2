#include "car_modules.h"
/* IMU660RB六轴：仅做诊断读取，不参与速度/方向控制，不积分成绝对航向。
 * 无磁力计，不能提供长期无漂移绝对航向；安装轴向与静止零偏仍需实测。
 * 主板INT未连接，使用轮询；SPI操作不放进控制ISR，避免阻塞电机控制。
 */
#if IMU660RB_USE_SOFT_IIC
#error This board uses IMU660RB hardware SPI, not software IIC
#endif
// 使用库引脚的同时约束其与用户原理图一致，防止修改库后默默接错。
typedef char imu_spi_matches_schematic[(IMU660RB_SPI == SPI_0 &&
    IMU660RB_SPC_PIN == SPI0_SCLK_P20_11 && IMU660RB_SDI_PIN == SPI0_MOSI_P20_14 &&
    IMU660RB_SDO_PIN == SPI0_MISO_P20_12 && IMU660RB_CS_PIN == P20_13) ? 1 : -1];
static uint32 last_sample_tick;
void car_imu_init(car_state_t *state)
{
    state->imu_ok = (imu660rb_init() == 0);
    state->imu_samples = 0;
    state->imu_age = 0;
    last_sample_tick = car_control_time();
}
void car_imu_poll(car_state_t *state)
{
    uint32 now = car_control_time();
    uint32 age = (uint32)(now - last_sample_tick);
    uint8 i;
    state->imu_age = (uint8)(age > 255 ? 255 : age);
    if (!state->imu_ok || age < 1) return;
    imu660rb_get_acc();
    imu660rb_get_gyro();
    state->acc_raw[0]=imu660rb_acc_x; state->acc_raw[1]=imu660rb_acc_y; state->acc_raw[2]=imu660rb_acc_z;
    state->gyro_raw[0]=imu660rb_gyro_x; state->gyro_raw[1]=imu660rb_gyro_y; state->gyro_raw[2]=imu660rb_gyro_z;
    for(i=0;i<3;++i)
    {
        // 使用库的量程换算函数，不硬编码灵敏度；屏幕用整数避免浮点printf。
        state->acc_mg[i]=(int32)(imu660rb_acc_transition(state->acc_raw[i])*1000.0f);
        state->gyro_mdps[i]=(int32)(imu660rb_gyro_transition(state->gyro_raw[i])*1000.0f);
    }
    if(state->imu_samples<0xFFFFFFFFU) ++state->imu_samples;
    last_sample_tick=now;
    state->imu_age=0;
    // 驱动读取函数无错误返回；samples表示调用次数，不保证硬件每次返回新数据。
}
