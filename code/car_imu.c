#include "car_modules.h"
#include <math.h>
/* IMU660RB六轴：静止时自动校准三轴零偏；启动后积分三轴角速度矢量模，
 * 得到“累计总转角”imu_yaw_mdeg（毫度）。不依赖安装轴向，不需要磁力计。
 * 没有做姿态融合/航向保持；该累计角仅用于环岛出环的主判据。
 * 主板INT未连接，使用轮询；SPI操作不放进控制ISR，避免阻塞电机控制。
 */
#if IMU660RB_USE_SOFT_IIC
#error This board uses IMU660RB hardware SPI, not software IIC
#endif
// 使用库引脚的同时约束其与用户原理图一致，防止修改库后默默接错。
typedef char imu_spi_matches_schematic[(IMU660RB_SPI == SPI_0 &&
    IMU660RB_SPC_PIN == SPI0_SCLK_P20_11 &&
    IMU660RB_SDI_PIN == SPI0_MOSI_P20_14 &&
    IMU660RB_SDO_PIN == SPI0_MISO_P20_12 &&
    IMU660RB_CS_PIN == P20_13) ? 1 : -1];
#define IMU_YAW_CAL_SAMPLES      30U    /* 静止校准样本（约0.3s@100Hz） */
#define IMU_YAW_DEADBAND_MDPS    300.0f /* 角速度矢量模低于0.3deg/s当作噪声 */

static uint32 last_sample_tick;
static float gyro_bias_sum[3];
static float gyro_bias_mdps[3];
static uint16 gyro_cal_samples;
static float yaw_mdeg_f;

void car_imu_init(car_state_t *state)
{
    uint8 i;
    state->imu_ok = (imu660rb_init() == 0);
    state->imu_samples = 0;
    state->imu_age = 0;
    state->imu_yaw_mdeg = 0;
    state->imu_yaw_ready = 0;
    for (i = 0; i < 3; ++i) { gyro_bias_sum[i] = 0; gyro_bias_mdps[i] = 0; }
    gyro_cal_samples = 0;
    yaw_mdeg_f = 0;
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

    if (!state->running)
    {
        /* 未发车前静止积分零偏（每轴平均），校准完成后 yaw_ready=1。 */
        if (gyro_cal_samples < 2000U)
        {
            for (i = 0; i < 3; ++i) gyro_bias_sum[i] += (float)state->gyro_mdps[i];
            ++gyro_cal_samples;
            for (i = 0; i < 3; ++i) gyro_bias_mdps[i] = gyro_bias_sum[i] / (float)gyro_cal_samples;
        }
        if (gyro_cal_samples >= IMU_YAW_CAL_SAMPLES) state->imu_yaw_ready = 1;
        yaw_mdeg_f = 0;
        state->imu_yaw_mdeg = 0;
    }
    else if (state->imu_yaw_ready)
    {
        float gx = (float)state->gyro_mdps[0] - gyro_bias_mdps[0];
        float gy = (float)state->gyro_mdps[1] - gyro_bias_mdps[1];
        float gz = (float)state->gyro_mdps[2] - gyro_bias_mdps[2];
        float rate = sqrtf(gx*gx + gy*gy + gz*gz);
        uint32 dt = age;
        if (dt > 5U) dt = 5U;   /* 主循环卡顿/刷屏时最多计50ms，避免一次积过头 */
        if (rate < IMU_YAW_DEADBAND_MDPS) rate = 0;
        else yaw_mdeg_f += rate * (float)dt * 0.01f;  /* mdps*10ms = 0.01 mdeg */
        state->imu_yaw_mdeg = (int32)(yaw_mdeg_f + 0.5f);
    }
    if(state->imu_samples<0xFFFFFFFFU) ++state->imu_samples;
    last_sample_tick=now;
    state->imu_age=0;
    // 驱动读取函数无错误返回；samples表示调用次数，不保证硬件每次返回新数据。
}
