#include "car_modules.h"

/* IPS200可视化：屏幕自检 + 停车画面。行驶时停止刷屏，保留最后画面。
 * 白线为图像中心、红线为赛道拟合中心竖线；预览使用完整帧快照，不是边界逐行叠加。
 * 屏幕初始化使用库默认SPI引脚，与board_config的说明对应。
 */
void car_screen_init(void)
{
    ips200_init(IPS200_TYPE_SPI);
    ips200_set_dir(IPS200_CROSSWISE);
    ips200_set_font(IPS200_8X16_FONT);
    ips200_set_color(RGB565_WHITE, RGB565_BLACK);
    ips200_clear();
#if CAR_SCREEN_TEST
    {
        uint16 y;
        // 红绿蓝三条色带：检查屏幕色彩及SPI传输是否正常。
        for (y = 48; y < 88; ++y)
            ips200_draw_line(0, y, 319, y, RGB565_RED);
        for (y = 88; y < 128; ++y)
            ips200_draw_line(0, y, 319, y, RGB565_GREEN);
        for (y = 128; y < 168; ++y)
            ips200_draw_line(0, y, 319, y, RGB565_BLUE);
        ips200_show_string(8, 8, "IPS200 SPI 320x240");
        ips200_show_string(8, 28, "SCREEN TEST - MOTORS OFF");
        ips200_show_string(8, 176, "Colors: RED GREEN BLUE");
        ips200_show_string(8, 216, "Counter changing = loop running");
    }
#endif
}

void car_screen_test_poll(void)
{
    static uint8 ticks;
    static uint32 counter;
    if (++ticks >= 10)
    {
        ticks = 0;
        if (counter >= 999999) counter = 0;
        ips200_show_string(8, 196, "Counter:");
        ips200_show_uint(80, 196, ++counter, 6);
    }
}

/* 固定宽度文本：用空格覆盖旧内容，防止数字变短或状态切换后残留。
 * 8×16字体，横屏每行最多40个字符；这里只显示库支持的ASCII字符。
 */
static void screen_text(uint16 x, uint16 y, const char *text, uint8 columns)
{
    char line[41];
    uint8 i = 0;
    if (x >= 320 || y > 224) return;
    if (columns > (320 - x) / 8) columns = (uint8)((320 - x) / 8);
    if (columns > 40) columns = 40;
    while (i < columns && text[i]) { line[i] = text[i]; ++i; }
    while (i < columns) line[i++] = ' ';
    line[columns] = '\0';
    ips200_show_string(x, y, line);
}

/* 每处理一帧只刷新一行，避免每帧重画整幅预览。A=自动，M=手动。 */
void car_screen_camera_stats(void)
{
    char text[41];
    uint16 lines, gain;
    uint8 mode;
    if (car_camera_read_settings(&lines, &gain, &mode))
        snprintf(text, sizeof(text), "GRAY:%u EXP:%uL %c GAIN:%u %c",
                 (unsigned)car_camera_mean(), (unsigned)lines, (mode & 1) ? 'A' : 'M',
                 (unsigned)gain, (mode & 2) ? 'A' : 'M');
    else
        snprintf(text, sizeof(text), "GRAY:%u EXP:-- GAIN:--", (unsigned)car_camera_mean());
    screen_text(0, 174, text, 40);
}

/* 停车调试界面，320×240：左侧188×120图像，右侧状态，底部数值。
 * Refresh at 5 Hz while driving and 10 Hz while parked.
 * 没有完整帧时给出提示；收到图像后刷新整块图像，自然覆盖等待文字。
 */
void car_screen_status(const car_state_t *state)
{
    static uint8 layout_ready;
    static uint8 previous_page = 255;
    char text[41];
    uint8 fresh = state->camera_ok && state->camera_frames && state->frame_age < CAR_FRAME_TIMEOUT_MS / CAR_CONTROL_MS;
    if (!layout_ready || previous_page != state->page)
    {
        ips200_clear(); // 只在首次进入调试页清屏，避免每次更新整屏闪烁
        ips200_draw_line(0, 18, 319, 18, RGB565_BLUE);
        if (state->page == 0) ips200_draw_line(190, 22, 190, 144, RGB565_BLUE);
        ips200_draw_line(0, 148, 319, 148, RGB565_BLUE);
        layout_ready = 1;
        previous_page = state->page;
    }
    // 两个翻页键只在停车时有效；每次换页清屏，数值更新不整屏清除。
    if (state->page == 3)
    {
        screen_text(0,0,"4/4 IMU660RB - SENSOR AXES",40);
        screen_text(0,28,state->imu_ok ? "INIT:OK (reads not error-checked)" : "INIT:FAIL - check SPI0/power",40);
        if(state->imu_ok)
        {
            snprintf(text,sizeof(text),"ACC mg X:%ld",(long)state->acc_mg[0]); screen_text(0,52,text,40);
            snprintf(text,sizeof(text),"       Y:%ld",(long)state->acc_mg[1]); screen_text(0,72,text,40);
            snprintf(text,sizeof(text),"       Z:%ld",(long)state->acc_mg[2]); screen_text(0,92,text,40);
            snprintf(text,sizeof(text),"GYRO mdps X:%ld",(long)state->gyro_mdps[0]); screen_text(0,116,text,40);
            snprintf(text,sizeof(text),"          Y:%ld",(long)state->gyro_mdps[1]); screen_text(0,136,text,40);
            snprintf(text,sizeof(text),"          Z:%ld",(long)state->gyro_mdps[2]); screen_text(0,156,text,40);
            snprintf(text,sizeof(text),"READS:%lu",(unsigned long)state->imu_samples); screen_text(0,180,text,40);
        }
        snprintf(text,sizeof(text),"YAW:%ld mdeg RDY:%u",(long)state->imu_yaw_mdeg,(unsigned)state->imu_yaw_ready);
        screen_text(0,200,text,40);
        screen_text(0,220,"20.6 START 20.7 STOP 11.2< 11.3>",40);
        return;
    }
    if (state->page != 0)
    {
        screen_text(0,0,state->page==1 ? "2/4 SPEED - counts/10ms" : "3/4 PARAMETERS - READ ONLY",40);
        if(state->page==1)
        {
            snprintf(text,sizeof(text),"SPEED1:%ld SPEED2:%ld",(long)state->speed1,(long)state->speed2);
            screen_text(0,28,text,40);
            snprintf(text,sizeof(text),"TARGET:%d counts/10ms",(int)state->target_counts);
            screen_text(0,52,text,40);
            snprintf(text,sizeof(text),"PWM1:%u PWM2:%u /10000",(unsigned)state->duty1,(unsigned)state->duty2);
            screen_text(0,76,text,40);
            snprintf(text,sizeof(text),"ENC1:%ld",(long)car_encoder1_total); screen_text(0,100,text,40);
            snprintf(text,sizeof(text),"ENC2:%ld",(long)car_encoder2_total); screen_text(0,124,text,40);
            screen_text(0,152,car_control_reason(state->stop_reason),40);
            screen_text(0,176,CAR_DRIVE_ENABLE ? "DRIVE ENABLED" : "DRIVE DISABLED",40);
        }
        else
        {
            // 浮点格式化会增加嵌入式printf体积，这里按百分之一显示PID初值。
            snprintf(text,sizeof(text),"PID x100: P=%d I=%d D=%d",(int)(CAR_SPEED_KP*100),
                     (int)(CAR_SPEED_KI*100),(int)(CAR_SPEED_KD*100)); screen_text(0,28,text,40);
            snprintf(text,sizeof(text),"PERIOD:%dms PWM LIMIT:%d",CAR_CONTROL_MS,CAR_DUTY_LIMIT);
            screen_text(0,52,text,40);
            snprintf(text,sizeof(text),"SERVO:%dus LIMIT:+/-%dus",CAR_SERVO_CENTER_US,CAR_SERVO_LIMIT_US);
            screen_text(0,76,text,40);
            snprintf(text,sizeof(text),"ENC SIGN:%d,%d",CAR_ENCODER1_SIGN,CAR_ENCODER2_SIGN);
            screen_text(0,100,text,40);
            screen_text(0,124,"M1 PWM21.4 DIR21.5",40);
            screen_text(0,152,"M2 PWM21.2 DIR21.3",40);
            snprintf(text,sizeof(text),"SERVO CMD:%uus (no feedback)",(unsigned)car_servo_pulse_us());
            screen_text(0,176,text,40);
        }
        screen_text(0,220,"20.6 START 20.7 STOP 11.2< 11.3>",40);
        return;
    }
    snprintf(text, sizeof(text), "RIGHT:%s 1/4 CAM %s %s",
             !fresh ? "--" : car_left_branch() ? "Y" : "N",
             state->running ? "RUN" : "PARK",
             !state->camera_ok ? "--" : mt9v03x_config_bus() == MT9V03X_SCCB ? "SCCB" : "UART");
    screen_text(0, 0, text, 30);
    if (state->camera_ok && state->camera_frames)
    {
        uint16 x, y, left, right;
        int i, j;
        ips200_show_gray_image(0, 24, car_camera_frame(), MT9V03X_W, MT9V03X_H, 188, 120, 0);
        /* 中心位于第 93、94 列之间，用对称虚线标示。 */
        for (j = 24; j < 144; j += 8)
        {
            ips200_draw_line(93, j, 93, j + 2, RGB565_WHITE);
            ips200_draw_line(94, j, 94, j + 2, RGB565_WHITE);
        }
        if (fresh && state->good_frames)
        {
            int target = MT9V03X_W/2 + state->track_error;
            for (i = 0; car_camera_edges(i, &left, &right, &y); ++i)
            {
                y = (uint16)(24 + (uint32)y * 120 / MT9V03X_H);
                if (left) ips200_draw_point((uint16)((uint32)left * 188 / MT9V03X_W), y, RGB565_GREEN);
                if (right < MT9V03X_W-1) ips200_draw_point((uint16)((uint32)right * 188 / MT9V03X_W), y, RGB565_GREEN);
            }
            if (target < 0) target = 0;
            if (target >= MT9V03X_W) target = MT9V03X_W-1;
            x = (uint16)((uint32)target * 188 / MT9V03X_W);
            ips200_draw_line(x, 24, x, 143, RGB565_RED);
        }
    }
    else
    {
        screen_text(0, 56, state->camera_ok ? "WAIT FRAME" : "CAMERA INIT FAILED", 23);
        screen_text(0, 80, state->camera_ok ? "Check VSY/PCLK/data" : "Check power/config", 23);
    }
    screen_text(196, 24, !state->camera_ok ? "CAM:FAIL" :
                !state->camera_frames ? "CAM:WAIT" : fresh ? "CAM:OK" : "CAM:STALE", 15);
    screen_text(196, 48, "FRAME", 5);
    snprintf(text, sizeof(text), "%lu", (unsigned long)state->camera_frames);
    screen_text(196, 68, text, 15);
    screen_text(196, 96, "TRACK", 15);
    screen_text(196, 116, fresh && state->good_frames ? "OK" : "LOST", 15);
    if (fresh && state->good_frames) snprintf(text, sizeof(text), "ERROR:%d px", (int)state->track_error);
    else snprintf(text, sizeof(text), "ERROR:--");
    screen_text(0, 152, text, 20);
    if (fresh)
    {
        snprintf(text, sizeof(text), "START:%u TH:%u", (unsigned)state->first_gray,
                 (unsigned)CAR_CAMERA_THRESHOLD);
    }
    else
    {
        snprintf(text, sizeof(text), "START:--");
        screen_text(0, 174, "GRAY:-- EXP:-- GAIN:--", 40);
    }
    screen_text(160, 152, text, 20);
    if (state->running && fresh)
    {
        snprintf(text, sizeof(text), "GRAY:%u ROAD WIDTH:%d", (unsigned)car_camera_mean(), car_island_width());
        screen_text(0, 174, text, 40);
    }
    /* 同时显示当前赛道元素与停车原因，方便实车确认环岛/十字是否被正确识别 */
    if (state->running)
        snprintf(text, sizeof(text), "ELEM:%s LAST:%s",
                 car_camera_element_name(state->track_element), car_island_last());
    else
        snprintf(text, sizeof(text), "%s LAST:%s",
                 car_control_reason(state->stop_reason), car_island_last());
    screen_text(0,196,text,40);
    screen_text(0,220,"20.6 START 20.7 STOP 11.2< 11.3>",40);
}
