#include "car_modules.h"

/* 电机模块：仅封装方向脚、17kHz PWM及输出限幅，速度闭环在car_control模块实现。 */
void car_motor_init(void)
{
    gpio_init(BOARD_MOTOR1_DIR, GPO, CAR_MOTOR1_FORWARD, GPO_PUSH_PULL);
    gpio_init(BOARD_MOTOR2_DIR, GPO, CAR_MOTOR2_FORWARD, GPO_PUSH_PULL);
    pwm_init(BOARD_MOTOR1_PWM, 17000, 0);
    pwm_init(BOARD_MOTOR2_PWM, 17000, 0);
}
void car_motor_output_pair(unsigned int duty1, unsigned int duty2)
{
    if (!CAR_DRIVE_ENABLE) duty1 = duty2 = 0;
    if (duty1 > CAR_DUTY_LIMIT) duty1 = CAR_DUTY_LIMIT;
    if (duty2 > CAR_DUTY_LIMIT) duty2 = CAR_DUTY_LIMIT;
    pwm_set_duty(BOARD_MOTOR1_PWM, duty1);
    pwm_set_duty(BOARD_MOTOR2_PWM, duty2);
}
