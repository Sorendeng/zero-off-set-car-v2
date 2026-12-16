#ifndef CAR_PID_H
#define CAR_PID_H
/* 独立PID计算，不依赖硬件；积分与输出限幅，饱和时不继续同向积分。 */
typedef struct { float integral, previous_error; } car_pid_t;
void car_pid_reset(car_pid_t *pid);
float car_pid_step(car_pid_t *pid, float target, float measured,
                   float kp, float ki, float kd, float limit);
#endif
