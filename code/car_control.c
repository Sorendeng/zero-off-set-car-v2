#include "car_modules.h"
/* ISR拥有run/PID状态；主循环只在短临界区发布命令和读取快照。
 * 新帧超时、主循环停滞、停止键、反向测速、无反馈均取消运行。
 * 保护不是硬件急停，限流/过压/欠压仍需硬件及后续实测。
 */
static volatile uint32 ticks;
static volatile uint8 ready;
static volatile uint8 run, reason = CAR_STOPPED, valid, start_request, stop_request;
static volatile uint32 heartbeat, published_frames;
static uint32 frame_tick, last_frames;
static uint16 stall_ticks;
static uint16 start_boost_ticks;
static uint8 start_boost_active;
static uint16 launch_duty;
static uint8 reverse_ticks;
static int16 min_speed1, min_speed2, max_speed1, max_speed2;
static car_pid_t pid1, pid2;
static uint16 duty1, duty2;
static void stop_drive(uint8 why)
{
    run=0; reason=why; duty1=duty2=0; stall_ticks=0; start_boost_ticks=0; start_boost_active=0; reverse_ticks=0;
    car_pid_reset(&pid1); car_pid_reset(&pid2);
}
unsigned int car_control_time(void) { return ticks; }
void car_control_init(void)
{
    ready=1;
    pit_ms_init(CCU60_CH0, CAR_CONTROL_MS); // 初始化最后启动定时器
}
void car_control_publish(const car_state_t *state, unsigned char start, unsigned char stop)
{
    boolean saved=IfxCpu_disableInterrupts();
    heartbeat=ticks;
    published_frames=state->camera_frames;
    valid=state->camera_ok && state->good_frames>=3;
    if(start) start_request=1;
    if(stop) stop_request=1;
    IfxCpu_restoreInterrupts(saved);
}
void car_control_status(car_state_t *state)
{
    boolean saved=IfxCpu_disableInterrupts();
    state->running=run; state->stop_reason=reason;
    state->duty1=duty1; state->duty2=duty2;
    state->speed1=car_encoder1_speed; state->speed2=car_encoder2_speed;
    state->min_speed1=min_speed1; state->min_speed2=min_speed2;
    state->max_speed1=max_speed1; state->max_speed2=max_speed2;
    IfxCpu_restoreInterrupts(saved);
}
void car_control_tick(void)
{
    uint8 start, stop;
    if(!ready) return;
    ++ticks;
    car_encoder_poll();
    car_keys_tick();
    if(published_frames!=last_frames) { last_frames=published_frames; frame_tick=ticks; }
    start=start_request; stop=stop_request;
    start_request=stop_request=0;
    if(car_keys_stop_pressed() || stop) stop_drive(CAR_STOPPED);
    else if(start)
    {
        if(!CAR_DRIVE_ENABLE) stop_drive(CAR_DISABLED);
        else if(!valid) stop_drive(CAR_NO_TRACK);
        else if((uint32)(ticks-frame_tick)>=(CAR_FRAME_TIMEOUT_MS/CAR_CONTROL_MS)) stop_drive(CAR_NO_FRAME);
        else { run=1; reason=CAR_RUN;
               start_boost_active=1; launch_duty=CAR_START_BOOST_DUTY;
               start_boost_ticks=(uint16)(CAR_START_BOOST_MS/CAR_CONTROL_MS);
               stall_ticks=0; reverse_ticks=0; min_speed1=min_speed2=0; max_speed1=max_speed2=0; }
    }
    if(run)
    {
        if((uint32)(ticks-heartbeat)>=(CAR_MAIN_TIMEOUT_MS/CAR_CONTROL_MS)) stop_drive(CAR_MAIN_STALE);
        else if((uint32)(ticks-frame_tick)>=(CAR_FRAME_TIMEOUT_MS/CAR_CONTROL_MS)) stop_drive(CAR_NO_FRAME);
        else if(!valid) stop_drive(CAR_NO_TRACK);
        else if(car_encoder1_speed < -2 || car_encoder2_speed < -2)
        {
            if(++reverse_ticks >= (uint8)(CAR_ENCODER_REVERSE_MS/CAR_CONTROL_MS))
            {
                if(car_encoder1_speed < -2 && car_encoder2_speed < -2) stop_drive(CAR_ENCODER_REVERSE);
                else if(car_encoder1_speed < -2) stop_drive(CAR_ENCODER_REVERSE1);
                else stop_drive(CAR_ENCODER_REVERSE2);
            }
        }
        else reverse_ticks=0;
    }
    if(run)
    {
        duty1=(uint16)car_pid_step(&pid1,CAR_TARGET_COUNTS,(float)car_encoder1_speed,
                                  CAR_SPEED_KP,CAR_SPEED_KI,CAR_SPEED_KD,CAR_DUTY_LIMIT);
        duty2=(uint16)car_pid_step(&pid2,CAR_TARGET_COUNTS,(float)car_encoder2_speed,
                                  CAR_SPEED_KP,CAR_SPEED_KI,CAR_SPEED_KD,CAR_DUTY_LIMIT);
        if(start_boost_active)
        {
            if(duty1 < launch_duty) duty1=launch_duty;
            if(duty2 < launch_duty) duty2=launch_duty;
            if(car_encoder1_speed >= CAR_START_RELEASE_COUNTS &&
               car_encoder2_speed >= CAR_START_RELEASE_COUNTS)
            {
                /* 交回速度环：不能把积分预置成起步占空比。实测那样会继续加速到
                 * MAX 69/111 counts/10ms(目标20)，右轮更快并把左轮拖到反转。
                 * 这里只把PID自身积分限制在保守值，输出由 KP*误差 + 积分 重新计算。 */
                if(pid1.integral > (float)CAR_START_RELEASE_INTEGRAL_MAX) pid1.integral=(float)CAR_START_RELEASE_INTEGRAL_MAX;
                if(pid2.integral > (float)CAR_START_RELEASE_INTEGRAL_MAX) pid2.integral=(float)CAR_START_RELEASE_INTEGRAL_MAX;
                start_boost_active=0;
            }
            else if(--start_boost_ticks==0)
            {
                start_boost_ticks=(uint16)(CAR_START_BOOST_MS/CAR_CONTROL_MS);
                if(launch_duty < CAR_DUTY_LIMIT)
                {
                    launch_duty += CAR_START_BOOST_STEP;
                    if(launch_duty > CAR_DUTY_LIMIT) launch_duty=CAR_DUTY_LIMIT;
                }
            }
        }
        if(car_encoder1_speed < min_speed1) min_speed1=(int16)car_encoder1_speed;
        if(car_encoder2_speed < min_speed2) min_speed2=(int16)car_encoder2_speed;
        if(car_encoder1_speed > max_speed1) max_speed1=(int16)car_encoder1_speed;
        if(car_encoder2_speed > max_speed2) max_speed2=(int16)car_encoder2_speed;
        if(car_encoder1_speed==0 || car_encoder2_speed==0)
        {
            if(++stall_ticks>=CAR_STALL_MS/CAR_CONTROL_MS) stop_drive(CAR_STALL);
        }
        else stall_ticks=0;
    }
    car_motor_output_pair(duty1,duty2);
}
const char *car_control_reason(unsigned char why)
{
    static const char *names[]={"STOPPED","RUNNING","DRIVE DISABLED","NO TRACK",
      "NO NEW FRAME","MAIN TIMEOUT","ENCODER REVERSE","NO SPEED FEEDBACK",
      "ENCODER REVERSE1","ENCODER REVERSE2"};
    return why<sizeof(names)/sizeof(names[0]) ? names[why] : "UNKNOWN";
}
