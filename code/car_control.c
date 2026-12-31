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
static uint16 start_ticks;
static car_pid_t pid1, pid2;
static volatile uint8 turning, sharp, roundabout;
static uint32 run_start_tick;
static int speed_target(void)
{
    int target;
#if CAR_START_FORCE_SPEED_ENABLE
    /* 旧的强制目标窗口（当前关闭）。 */
    if (run && (uint32)(ticks - run_start_tick) < CAR_START_FORCE_SPEED_MS / CAR_CONTROL_MS)
        return CAR_START_FORCE_SPEED_COUNTS;
#endif
    if (roundabout) target = CAR_ROUNDABOUT_COUNTS;
    else if (sharp) target = CAR_SHARP_COUNTS;
    else target = turning ? CAR_TURN_COUNTS : CAR_TARGET_COUNTS;
#if CAR_START_SPEED_LIMIT_ENABLE
    /* 启动后0~5s限速：只对高于100的目标封顶；环岛80等低目标保持原值。 */
    if (run && (uint32)(ticks - run_start_tick) < CAR_START_SPEED_LIMIT_MS / CAR_CONTROL_MS &&
        target > CAR_START_SPEED_LIMIT_COUNTS)
        target = CAR_START_SPEED_LIMIT_COUNTS;
#endif
    return target;
}
static uint16 duty1, duty2;
static void stop_drive(uint8 why)
{
    run=0; reason=why; duty1=duty2=0; stall_ticks=0; start_ticks=0; roundabout=0; run_start_tick=0;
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
    if (state->good_frames || !run) sharp = state->good_frames && state->sharp_turn;
    turning = !state->good_frames || state->track_error > 8 || state->track_error < -8;
    roundabout = state->track_element >= CAR_ELEM_RING_TURN &&
                 state->track_element <= CAR_ELEM_RING_EXIT;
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
    state->target_counts=speed_target();
    state->speed1=car_encoder1_speed; state->speed2=car_encoder2_speed;
    IfxCpu_restoreInterrupts(saved);
}
void car_control_tick(void)
{
    uint8 start, stop;
    int32 forward1, forward2;
    if(!ready) return;
    ++ticks;
    car_encoder_poll();
    // Raw forward signs are (-,+). Keep display raw, normalize only for control.
    forward2 = car_encoder2_speed;
#if CAR_USE_SPEED2_FEEDBACK
    /* encoder1损坏：左右轮速度环都用speed2反馈，避免左轮PI无反馈积分到限幅。 */
    forward1 = forward2;
#else
    forward1 = -car_encoder1_speed;
#endif
    car_keys_tick();
    if(published_frames!=last_frames) { last_frames=published_frames; frame_tick=ticks; }
    start=start_request; stop=stop_request;
    start_request=stop_request=0;
    if(car_keys_stop_pressed() || stop) stop_drive(CAR_STOPPED);
    else if(start && !run)
    {
        if(!CAR_DRIVE_ENABLE) stop_drive(CAR_DISABLED);
        else if(!valid) stop_drive(CAR_NO_TRACK);
        else if((uint32)(ticks-frame_tick)>=(CAR_FRAME_TIMEOUT_MS/CAR_CONTROL_MS)) stop_drive(CAR_NO_FRAME);
        else { run=1; reason=CAR_RUN; start_ticks=0; run_start_tick=ticks; }
    }
    if(run)
    {
        if((uint32)(ticks-heartbeat)>=(CAR_MAIN_TIMEOUT_MS/CAR_CONTROL_MS)) stop_drive(CAR_MAIN_STALE);
        else if((uint32)(ticks-frame_tick)>=(CAR_FRAME_TIMEOUT_MS/CAR_CONTROL_MS)) stop_drive(CAR_NO_FRAME);
        /* Track validity gates startup only. */
        else if(forward1 < -2 || forward2 < -2) stop_drive(CAR_ENCODER_REVERSE);
    }
    if(run)
    {
        int target = speed_target();
        duty1=(uint16)car_pid_step(&pid1,target,(float)forward1,
                                  CAR_SPEED_KP,CAR_SPEED_KI,CAR_SPEED_KD,CAR_DUTY_LIMIT);
        duty2=(uint16)car_pid_step(&pid2,target,(float)forward2,
                                  CAR_SPEED_KP,CAR_SPEED_KI,CAR_SPEED_KD,CAR_DUTY_LIMIT);
        /* Trim only the faster wheel in turns, up to 2 percentage points.
         * Speed2共享时 forward1==forward2，差速修整自动为0，不会被坏编码器的0值误判。 */
        if(turning && forward1 >= 0 && forward2 >= 0)
        {
            int32 delta = forward1 - forward2;
            int32 trim = (delta < 0 ? -delta : delta) * 2;
            uint16 *fast = delta > 0 ? &duty1 : &duty2;
            if(trim > 200) trim = 200;
            *fast = *fast > trim ? (uint16)(*fast - trim) : 0;
        }
        if(start_ticks < CAR_START_MS/CAR_CONTROL_MS)
        {
            if(duty1 < CAR_START_DUTY) duty1=CAR_START_DUTY;
            if(duty2 < CAR_START_DUTY) duty2=CAR_START_DUTY;
            ++start_ticks;
        }
        /* 左轮编码器损坏：CAR_LEFT_STALL_PROTECT=0 时左轮零反馈不再触发停车；
         * 右轮 forward2==0 的无反馈保护仍然有效。 */
        if((CAR_LEFT_STALL_PROTECT && forward1==0) || forward2==0)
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
      "NO NEW FRAME","MAIN TIMEOUT","ENCODER REVERSE","NO SPEED FEEDBACK"};
    return why<sizeof(names)/sizeof(names[0]) ? names[why] : "UNKNOWN";
}
