#include "car_modules.h"

/* IPS200可视化：屏幕自检 + 实时调试画面。
 * 白线为图像中心、红线为平均中线；预览使用完整帧快照，不是边界逐行叠加。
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

/* 调试界面，320×240：左侧188×120图像，右侧状态，底部数值。
 * 停车和行驶时都以约10Hz刷新；行驶时实时显示当前帧/误差/边界点。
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
        screen_text(0,200,"Raw sensor axes; no heading fusion",40);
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
            snprintf(text,sizeof(text),"TARGET:%d counts/10ms",CAR_TARGET_COUNTS);
            screen_text(0,52,text,40);
            snprintf(text,sizeof(text),"PWM1:%u PWM2:%u /10000",(unsigned)state->duty1,(unsigned)state->duty2);
            screen_text(0,76,text,40);
            snprintf(text,sizeof(text),"MIN S1:%d S2:%d",(int)state->min_speed1,(int)state->min_speed2); screen_text(0,100,text,40);
            snprintf(text,sizeof(text),"MAX S1:%d S2:%d",(int)state->max_speed1,(int)state->max_speed2); screen_text(0,124,text,40);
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
    screen_text(0, 0, "1/4 CAMERA - PARKED PREVIEW", 40);
    if (state->camera_ok && state->camera_frames)
    {
        // 显示应用层完整帧快照，DMA不会写入此快照。
        ips200_show_gray_image(0, 24, car_camera_frame(),
                              MT9V03X_W, MT9V03X_H, 188, 120, 0);
#if CAR_PREVIEW_OVERLAY
        /* ROI box: recognition only inside central 3/4 area (164x103) */
        ips200_draw_line(CAR_TRACK_ROI_LEFT, 24 + CAR_TRACK_ROI_TOP, CAR_TRACK_ROI_RIGHT_EX - 1, 24 + CAR_TRACK_ROI_TOP, RGB565_GREEN);
        ips200_draw_line(CAR_TRACK_ROI_LEFT, 24 + CAR_TRACK_ROI_BOTTOM_EX - 1, CAR_TRACK_ROI_RIGHT_EX - 1, 24 + CAR_TRACK_ROI_BOTTOM_EX - 1, RGB565_GREEN);
        ips200_draw_line(CAR_TRACK_ROI_LEFT, 24 + CAR_TRACK_ROI_TOP, CAR_TRACK_ROI_LEFT, 24 + CAR_TRACK_ROI_BOTTOM_EX - 1, RGB565_GREEN);
        ips200_draw_line(CAR_TRACK_ROI_RIGHT_EX - 1, 24 + CAR_TRACK_ROI_TOP, CAR_TRACK_ROI_RIGHT_EX - 1, 24 + CAR_TRACK_ROI_BOTTOM_EX - 1, RGB565_GREEN);
        /* Yellow dots: left/right track edges actually selected by the scanner */
        {
            uint8 i, n = car_camera_row_count();
            for (i = 0; i < n; ++i)
            {
                int16 e_l, e_r, e_y;
                if (car_camera_row_edge(i, &e_l, &e_r, &e_y))
                {
                    uint16 py = (uint16)(24 + e_y);
                    if (e_l >= CAR_TRACK_ROI_LEFT && e_l < CAR_TRACK_ROI_RIGHT_EX) ips200_draw_point((uint16)e_l, py, RGB565_YELLOW);
                    if (e_r >= CAR_TRACK_ROI_LEFT && e_r < CAR_TRACK_ROI_RIGHT_EX) ips200_draw_point((uint16)e_r, py, RGB565_YELLOW);
                }
            }
        }
        ips200_draw_line(94, 24, 94, 143, RGB565_WHITE);
        if (fresh && state->good_frames)
        {
            int32 x = ((int32)state->track_error + MT9V03X_W / 2) * 188 / MT9V03X_W;
            if (x < 0) x = 0;
            if (x > 187) x = 187;
            ips200_draw_line((uint16)x, 24, (uint16)x, 143, RGB565_RED);
        }
#endif
    }
    else
    {
        screen_text(0, 56, state->camera_ok ? "WAIT FRAME" : "CAMERA INIT FAILED", 23);
        screen_text(0, 80, state->camera_ok ? "Check VSY/PCLK/data" : "Check power/config", 23);
    }
    screen_text(196, 24, !state->camera_ok ? "CAM:FAIL" :
                !state->camera_frames ? "CAM:WAIT" : fresh ? "CAM:OK" : "CAM:STALE", 15);
    screen_text(196, 48, "FRAMES (total)", 15);
    snprintf(text, sizeof(text), "%lu", (unsigned long)state->camera_frames);
    screen_text(196, 68, text, 15);
    screen_text(196, 96, "TRACK", 15);
    screen_text(196, 116, fresh && state->good_frames ? "OK" : "LOST", 15);
    snprintf(text, sizeof(text), "ERROR:%d px T:%u", (int)state->track_error, (unsigned)state->otsu_threshold);
    screen_text(0, 152, text, 40);
    snprintf(text, sizeof(text), "E1:%ld E2:%ld", (long)car_encoder1_total,(long)car_encoder2_total);
    screen_text(0, 174, text, 40);
    /* 同时显示当前赛道元素与停车原因，方便实车确认环岛/十字是否被正确识别 */
    snprintf(text, sizeof(text), "ELEM:%s %s",
             car_camera_element_name(state->track_element),
             car_control_reason(state->stop_reason));
    screen_text(0,196,text,40);
    screen_text(0,220,"20.6 START 20.7 STOP 11.2< 11.3>",40);
}
