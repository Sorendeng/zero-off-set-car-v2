#include "car_modules.h"
/* 主循环负责图像和停车界面；定时ISR负责测速、按键和电机PID。
 * 默认屏幕自检不进入本模块。电机总使能不在屏幕菜单开放。
 */
static car_state_t state;
static uint32 last_display;
void car_track_init(void)
{
    car_motor_init(); car_servo_init(); car_keys_init(); car_encoder_init();
    car_screen_init();
    ips200_show_string(0,0,"Camera initializing...");
    car_camera_init(&state);
    ips200_show_string(0,0,"IMU660RB initializing...   ");
    car_imu_init(&state);
    car_control_init();
    car_screen_status(&state);
}
void car_track_poll(void)
{
    uint8 events=car_keys_take_events();
    uint32 now=car_control_time();
    uint32 previous_frame = state.camera_frames;
    car_camera_poll(&state);
    car_imu_poll(&state);
    car_control_status(&state);
    if(!state.running)
    {
        if(events & CAR_KEY_NEXT) state.page=(uint8)((state.page+1)%4);
        if(events & CAR_KEY_PREV) state.page=(uint8)((state.page+3)%4);
    }
    car_control_publish(&state,events & CAR_KEY_START,events & CAR_KEY_STOP);
    car_servo_update(&state);
    // 启动请求发出后本轮不刷屏，等待ISR确认状态，避免启动时长时间阻塞。
    if(!(events & CAR_KEY_START) && (uint32)(now-last_display) >= (state.running ? 20U : 10U))
    {
        last_display=now;
        car_screen_status(&state);
        if (!state.running && !state.page && state.camera_frames && state.frame_age < CAR_FRAME_TIMEOUT_MS / CAR_CONTROL_MS)
            car_screen_camera_stats();
    }
    else if (!state.running && !state.page && !(events & CAR_KEY_START) &&
             previous_frame != state.camera_frames)
        car_screen_camera_stats();
}
