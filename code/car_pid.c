#include "car_pid.h"
void car_pid_reset(car_pid_t *pid) { pid->integral = 0; pid->previous_error = 0; }
float car_pid_step(car_pid_t *pid, float target, float measured,
                   float kp, float ki, float kd, float limit)
{
    float error = target - measured;
    float next = pid->integral + ki * error;
    float output;
    if (next > limit) next = limit;
    if (next < -limit) next = -limit;
    output = kp * error + next + kd * (error - pid->previous_error);
    if (!((output > limit && error > 0) || (output < 0 && error < 0)))
        pid->integral = next;
    else output = kp * error + pid->integral + kd * (error - pid->previous_error);
    pid->previous_error = error;
    if (output > limit) output = limit;
    if (output < 0) output = 0;
    return output;
}
