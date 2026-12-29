#include "car_modules.h"
/* Futaba S-U400，普通PWM控制。P33.9经主板R34接舵机信号，电源独立7.4V。
 * 无位置反馈，软件只能知道命令脉宽；不能宣称实际车轮角度。
 * 初始化即输出中位；电机禁用不会禁止舵机。接连杆前需确认机械范围。
 */
static uint16 pulse_us = CAR_SERVO_CENTER_US;
static int32 target_us = CAR_SERVO_CENTER_US;
static int16 previous_error;
static uint32 previous_frame, last_tick, last_good_tick;
static uint8 tracking;
static uint32 pulse_to_duty(uint16 pulse)
{
    // 通用换算：duty=pulse_us*Hz*PWM_DUTY_MAX/1000000，四舍五入。
    // 50Hz且PWM量程10000时分辨率2us；不再用硬编码pulse/2。
    return (uint32)(((uint64)pulse * CAR_SERVO_HZ * PWM_DUTY_MAX + 500000U) / 1000000U);
}
void car_servo_set_pulse_us(int32 pulse)
{
    int32 low = CAR_SERVO_CENTER_US - CAR_SERVO_LIMIT_US;
    int32 high = CAR_SERVO_CENTER_US + CAR_SERVO_LIMIT_US;
    if(low < CAR_SERVO_MIN_US) low = CAR_SERVO_MIN_US;
    if(high > CAR_SERVO_MAX_US) high = CAR_SERVO_MAX_US;
    if(pulse < low) pulse = low;
    if(pulse > high) pulse = high;
    pulse_us = (uint16)pulse;
    pwm_set_duty(BOARD_SERVO_PWM, pulse_to_duty(pulse_us));
}
uint16 car_servo_pulse_us(void) { return pulse_us; }
void car_servo_init(void)
{
    pulse_us = CAR_SERVO_CENTER_US; target_us = pulse_us;
    previous_error = 0; previous_frame = 0; tracking = 0;
    last_tick = car_control_time();
    pwm_init(BOARD_SERVO_PWM, CAR_SERVO_HZ, pulse_to_duty(pulse_us));
}
void car_servo_update(const car_state_t *state)
{
    uint32 now = car_control_time();
    uint32 elapsed = (uint32)(now-last_tick);
    int32 step, next = pulse_us;
    /* Freeze the last issued pulse for up to 200 ms after a valid frame. */
    if(state->running && tracking && state->camera_ok && state->camera_frames &&
       !state->good_frames && state->frame_age < CAR_FRAME_TIMEOUT_MS / CAR_CONTROL_MS &&
       (uint32)(now-last_good_tick) < 200U / CAR_CONTROL_MS)
    {
        last_tick = now;
        return;
    }
    if(!state->camera_ok || !state->camera_frames || !state->good_frames ||
       state->frame_age >= CAR_FRAME_TIMEOUT_MS / CAR_CONTROL_MS)
    {
        target_us = CAR_SERVO_CENTER_US;
        tracking = 0; // 失去赛道后重置D项，恢复时避免第一次误差差分跳变
    }
    else if(state->camera_frames != previous_frame)
    {
        int32 derivative = tracking ? (int32)state->track_error - previous_error : 0;
        int32 correction = ((int32)state->track_error * (CAR_SERVO_KP + (state->sharp_turn ? 1 : 0)) + derivative * CAR_SERVO_KD) * CAR_SERVO_SIGN;
        if(correction > CAR_SERVO_LIMIT_US) correction = CAR_SERVO_LIMIT_US;
        if(correction < -CAR_SERVO_LIMIT_US) correction = -CAR_SERVO_LIMIT_US;
        target_us = CAR_SERVO_CENTER_US + correction;
        previous_error = state->track_error;
        previous_frame = state->camera_frames;
        last_good_tick = now;
        tracking = 1;
    }
    if(!elapsed) return; // 同一个10ms时基内不重复加快转向
    if(elapsed > 5) elapsed = 5; // 主循环长时间阻塞后，不一次跳过整个限速过程
    step = (int32)elapsed * CAR_SERVO_STEP_US;
    if(tracking && state->sharp_turn) step += step / 4;
    if(target_us > next) next += (target_us-next > step) ? step : target_us-next;
    else if(target_us < next) next -= (next-target_us > step) ? step : next-target_us;
    car_servo_set_pulse_us(next);
    last_tick = now;
}
