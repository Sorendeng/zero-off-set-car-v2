#include "car_modules.h"

#if MT9V03X_IMAGE_SIZE > 65535 || MT9V03X_H < 48 || MT9V03X_W < 24
#error Unsupported camera size
#endif
static uint8 frame_snapshot[MT9V03X_H][MT9V03X_W];
static callback_function library_vsync;
static uint32 last_frame_tick;
/* 已完成的 DMA 帧仍在使用时跳过新场同步，避免覆盖快照（沿用队友的保护逻辑）。
 * ISR 只做门控和库调用，不做拷贝、图像计算或刷屏。
 */
static void camera_vsync_guard(void)
{
    if (mt9v03x_finish_flag)
    {
        exti_flag_clear(MT9V03X_VSYNC_PIN);
        return;
    }
    library_vsync();
}

const uint8 *car_camera_frame(void)
{
    return frame_snapshot[0];
}

static uint8 raw_mean;

uint8 car_camera_mean(void) { return raw_mean; }

/* 只读 MT9V034，8 位寄存器地址，16 位数据高字节在前。 */
static uint16 camera_reg(soft_iic_info_struct *bus, uint8 reg)
{
    uint8 data[2];
    soft_iic_read_8bit_registers(bus, reg, data, 2);
    return (uint16)(((uint16)data[0] << 8) | data[1]);
}

uint8 car_camera_read_settings(uint16 *lines, uint16 *gain, uint8 *mode)
{
    static soft_iic_info_struct bus = {MT9V03X_COF_IIC_SCL, MT9V03X_COF_IIC_SDA,
                                       0x48, MT9V03X_COF_IIC_DELAY};
    uint16 ctrl, flags, g;
    uint8 b;
    /* UART 模式下不能占用配置线。先验证默认地址的芯片 ID。 */
    if (mt9v03x_config_bus() != MT9V03X_SCCB || camera_reg(&bus, 0x00) != 0x1324)
        return 0;
    ctrl = camera_reg(&bus, 0x07);
    flags = camera_reg(&bus, 0xAF);
    if (ctrl == 0xFFFF || !ctrl || flags == 0xFFFF) return 0;
    b = (uint8)(ctrl >> 15);
    *mode = (uint8)((flags >> (b ? 8 : 0)) & 3);
    /* 自动模式读取控制器输出，手动模式读取当前 A/B 组粗曝光和模拟增益。 */
    *lines = camera_reg(&bus, (*mode & 1) ? 0xBB : (b ? 0xD2 : 0x0B));
    g = camera_reg(&bus, (*mode & 2) ? 0xBA : (b ? 0x36 : 0x35));
    *gain = g & 0x7F;
    return *lines > 0 && *lines <= 32767 && *gain >= 16 && *gain <= 64;
}

static int left_edge[MT9V03X_H], right_edge[MT9V03X_H];
static int top_row;
#define LAST_X (MT9V03X_W - 1)
#define LAST_Y (MT9V03X_H - 1)

/* 在独立快照上原地二值化和滤波。原文上限为十个白邻点，八邻域不会填孔。 */
static void camera_filter(void)
{
    int x, y, k;
    uint32 gray_sum = 0;
    for (y = 0; y <= LAST_Y; ++y)
        for (x = 0; x <= LAST_X; ++x)
        {
            uint8 gray = frame_snapshot[y][x];
            gray_sum += gray;
            frame_snapshot[y][x] = gray > CAR_CAMERA_THRESHOLD ? 255 : 0;
        }
    raw_mean = (uint8)(gray_sum / MT9V03X_IMAGE_SIZE);
    for (y = 1; y < LAST_Y; ++y)
        for (x = 1; x < LAST_X; ++x)
        {
            int sum = -(int)frame_snapshot[y][x];
            for (k = y-1; k <= y+1; ++k)
                sum += frame_snapshot[k][x-1] + frame_snapshot[k][x] + frame_snapshot[k][x+1];
            if (sum <= 255) frame_snapshot[y][x] = 0;
            if (sum >= 2550) frame_snapshot[y][x] = 255;
        }
}

static void camera_search(void)
{
    int y, x, mid = MT9V03X_W / 2;
    for (y = 0; y <= LAST_Y; ++y) { left_edge[y] = 0; right_edge[y] = LAST_X; }
    top_row = MT9V03X_H;
    for (y = LAST_Y; y > 10; --y)
    {
        const uint8 *p = frame_snapshot[y];
        int l = mid, r = mid;
        if (y < MT9V03X_H - 40 && !p[mid] && !frame_snapshot[y-1][mid] &&
            !frame_snapshot[y-2][mid]) break;
        if (y < MT9V03X_H - 4)
        {
            if (left_edge[y+1]) l = left_edge[y+1] + 7;
            if (right_edge[y+1] != LAST_X) r = right_edge[y+1] - 7;
        }
        if (l > LAST_X) l = LAST_X;
        if (r < 0) r = 0;
        for (x = l; x > 2; --x)
            if (p[x] && !p[x-1] && !p[x-2]) { left_edge[y] = x-1; break; }
        for (x = r; x < LAST_X-2; ++x)
            if (p[x] && !p[x+1] && !p[x+2]) { right_edge[y] = x+1; break; }
        top_row = y;
    }
}

static int magnitude(int v) { return v < 0 ? -v : v; }

/* 沿稳定侧检查连续三段，另一侧按原文四种拐点的差值判断。 */
static int corner(const int *edge, int right, int upper)
{
    int y, k, step = upper ? -1 : 1;
    int tolerance = right && upper ? 5 : 3;
    int first = right && !upper ? 0 : 5;
    int rest = right && !upper ? 0 : (!right && upper ? 5 : 10);
    for (y = MT9V03X_H-5; y >= 10; --y)
    {
        for (k = 1; k <= 3; ++k)
        {
            int d = edge[y] - edge[y-k*step];
            if (right) d = -d;
            if (magnitude(edge[y+k*step] - edge[y+(k-1)*step]) > tolerance ||
                d < (k == 1 ? first : rest)) break;
        }
        if (k == 4) return y;
    }
    return 0;
}

static void bridge(int *edge, int y, int end)
{
    int x = edge[y], target = edge[end];
    int dx = magnitude(target-x), dy = y-end, step = target > x ? 1 : -1;
    int err = dx-dy;
    for (;;)
    {
        int twice = 2*err;
        edge[y] = x;
        frame_snapshot[y][x] = 0;
        if (x == target && y == end) break;
        if (twice > -dy) { err -= dy; x += step; }
        if (twice < dx) { err += dx; --y; }
    }
}

static uint8 camera_cross(void)
{
    int lb = corner(left_edge,0,0), lt = corner(left_edge,0,1);
    int rb = corner(right_edge,1,0), rt = corner(right_edge,1,1);
    if (lt < top_row || rt < top_row || lb <= lt || rb <= rt) return CAR_ELEM_NONE;
    bridge(left_edge,lb,lt);
    bridge(right_edge,rb,rt);
    return CAR_ELEM_CROSS;
}

uint8 car_camera_edges(int index, uint16 *left, uint16 *right, uint16 *y)
{
    int row;
    if (index < 0 || index > LAST_Y-top_row) return 0;
    row = LAST_Y-index;
    *left = (uint16)left_edge[row];
    *right = (uint16)right_edge[row];
    *y = (uint16)row;
    return 1;
}

/* 原文只建议用斜率或曲率。这里拟合双边有效行的中点直线，
 * 在可见段前方三分之一处计算像素误差，保留控制器原有的右正左负约定。 */
static uint8 road_width[MT9V03X_H];
static uint8 camera_line_error(int16 *error, car_state_t *state)
{
    int y, n = 0, near_y = 0, far_y = 0, filled = 0;
    float sx = 0, sy = 0, sxy = 0, syy = 0, slope, offset;
    for (y = LAST_Y; y >= top_row; --y)
    {
        int l = left_edge[y], r = right_edge[y], w = road_width[y];
        float x;
        if (l >= r) continue;
        if (!l || r == LAST_X)
        {
            /* Only infer an edge if the learned width would clip at the image border. */
            if (!state->running ||
                (state->track_element != CAR_ELEM_NONE &&
                 state->track_element < CAR_ELEM_RING_SEEN) ||
                !w || (!l && r == LAST_X) || r-l > w+8) continue;
            if (!l) l = r-w;
            else r = l+w;
            if (l+r < 0 || l+r > 2*LAST_X || !frame_snapshot[y][(l+r)/2]) continue;
            ++filled;
        }
        if (!n) near_y = y;
        far_y = y;
        x = (l+r-LAST_X)*0.5f;
        sx += x; sy += y; sxy += x*y; syy += y*y;
        ++n;
    }
    state->sharp_turn = 0;
    if (n < 3) return 0;
    slope = (n*sxy - sx*sy) / (n*syy - sy*sy);
    offset = sx/n + slope*((near_y+2*far_y)/3.0f - sy/n);
    /* Keep the centerline unchanged. Only boost steering on strong bends. */
    if (state->track_element == CAR_ELEM_NONE && n >= 12)
    {
        float shift = slope * (far_y - near_y);
        if (!filled && shift >= -10 && shift <= 10 && offset >= -8 && offset <= 8)
        {
            for (y=far_y; y<=near_y; ++y)
            {
                int w = right_edge[y]-left_edge[y];
                if (!left_edge[y] || right_edge[y] == LAST_X || w < 16) continue;
                road_width[y] = (uint8)(road_width[y] ? (3*road_width[y]+w+2)/4 : w);
            }
        }
        state->sharp_turn = (filled >= 6 && (offset <= -20 || offset >= 20)) ||
                            (shift < -24.0f && offset <= -12.0f) ||
                            (shift > 24.0f && offset >= 12.0f);
    }
    *error = (int16)(offset + (offset < 0 ? -0.5f : 0.5f));
    return 1;
}

/* ===================== 右侧环岛：6 状态 =====================
 *
 * 0 = 空闲：普通循迹 / 十字。
 * CAR_ELEM_RING_SEEN   (图1) 右上角出现封闭黑洞（扁圆环）——即将进入环岛的第一信号；
 *                            只确认、暂不转向。
 * CAR_ELEM_RING_FORK   (图2) 黑洞消失后，右侧出现由黑色楔形隔开的独立白岔路；
 *                            确认右侧分支是入环路线，仍沿中线。
 * CAR_ELEM_RING_TURN   (图3) 右侧分支的宽度明显变大（最终信号），
 *                            强制给右转偏置并保持一段帧数。
 * CAR_ELEM_RING_INSIDE      进入环内，恢复原有中线循迹，等左侧出口。
 * CAR_ELEM_RING_EXIT        左侧出口确认，继续沿中线并回原直道；直道稳定后锁定结束。
 *
 * 环岛一共六个状态阶段（+空闲），只使用摄像头图像和帧计数，不用陀螺仪/编码器里程。
 * 阈值是按实拍屏幕的 188x120 二值图量出的设计初值，必须按实车继续微调。
 */
#define RING_BAND_ROWS            16
#define RING_REFERENCE_FRAMES     3     /* 进入环岛前先学到稳定直道宽度 */

/* 图1：右上封闭黑洞 */
#define RING_HOLE_CONFIRM_HITS    2     /* 5 帧里至少 2 帧看到闭环 */
#define RING_HOLE_MIN_AREA        30
#define RING_HOLE_MAX_AREA        1500
#define RING_HOLE_MIN_WIDTH       12
#define RING_HOLE_MIN_HEIGHT      3
#define RING_HOLE_MIN_RATIO10     13    /* 宽*10 >= 高*13，容许一定形变 */
#define RING_HOLE_MAX_CX          120
#define RING_HOLE_MAX_CY          60
#define RING_HOLE_SCAN_TOP        14
#define RING_HOLE_SCAN_BOTTOM     56
#define RING_FLOOD_STACK          384   /* 小栈：只用于候选暗区的 scanline flood */

/* 图2：右侧独立岔路 */
#define RING_FORK_SCAN_TOP         50    /* 原20~60；按屏高120的1/4(30px)下移到50~90 */
#define RING_FORK_SCAN_BOTTOM      90
#define RING_FORK_MIN_WIDTH       5
#define RING_FORK_MIN_ROWS        2
#define RING_FORK_CONFIRM_HITS    2     /* 5 帧里至少 2 帧 */
#define RING_SEEN_TIMEOUT_FRAMES  120   /* 只见到闭环却等不到分岔，退回空闲 */

/* 图3：右侧分支显著变宽，才给最终右转 */
#define RING_FORK_TURN_WIDTH      26     /* 宽右岔最终阈值20→26：等分叉更宽再右转，避免过早切内圈 */
#define RING_FORK_FALLBACK_FRAMES 10    /* 形态不完美时，确认分岔后最多等10帧 */
#define RING_PASS_CLEAR_FRAMES    3     /* 出口后等到右岔信号连续消失3帧 */
#define RING_PASS_MAX_FRAMES      100   /* PASS 超时兜底 */
#define RING_POST_PASS_SETTLE_FRAMES 16   /* 速度70后按10×110/70≈16帧补偿，延后到原转向点 */
#define RING_POST_PASS_MAX_FRAMES 300     /* PASS后约6秒内找不到入口则锁定本轮，防普通转弯误触 */
#define RING_ENTRY_MAX_ERROR       16     /* 入口检测要求直道/小偏差，排除普通转弯 */
#define RING_ENTRY_WINDOW_TICKS   (4000U / CAR_CONTROL_MS)   /* 启动后0~4s允许环岛识别/入环 */
#define RING_EXIT_WINDOW_TICKS    (10000U / CAR_CONTROL_MS)  /* 启动后0~10s允许环内出环检测/补线 */
#define RING_TURN_FRAMES          20    /* 右转偏置保持帧数（50fps约0.4s） */
#define RING_TURN_BIAS            38    /* track_error=+38px（右正左负，舵机近满右） */

#define RING_INSIDE_MIN_FRAMES    30    /* 入环后至少30帧才认出口 */
#define RING_INSIDE_MAX_FRAMES    600
#define RING_CONFIRM_HITS         3     /* 出口确认：5帧里3帧 */
#define RING_EXIT_RECOVER_FRAMES  3
#define RING_EXIT_MAX_FRAMES      120
#define RING_HISTORY_MASK         31U

static uint8 ring_state;                /* 0=空闲或 CAR_ELEM_RING_SEEN..EXIT */
static uint8 ring_was_running;
static uint8 ring_done;                 /* 本轮已完成环岛，屏蔽再次入环 */
static uint8 ring_exit_skipped;         /* 第一次完整信号是出口，已直行跳过 */
static uint8 ring_history;
static uint8 ring_normal_count;
static uint8 ring_last_state;
static uint8 ring_left_now;
static uint32 ring_state_frame;
static uint32 ring_enter_frame;
static uint32 ring_start_tick;          /* 本轮按下 START 的10ms时基 */
static uint8 ring_wide_history;         /* 宽右岔(图3)确认，不依赖闭环黑洞 */

/* 直道基准：同一采样带内的平均宽度和左右位置，用于环内出口判断。 */
static int ring_lane_width;
static int ring_base_l;
static int ring_base_r;
static int ring_strip;
static uint8 ring_reference_frames;

/* flood 小栈：只存 (y<<8)|x；栈满/面积过大就放弃这一帧（不误报） */
static uint16 ring_flood_stack[RING_FLOOD_STACK];

const char *car_island_last(void)
{
    return car_camera_element_name(ring_last_state);
}

int car_island_width(void) { return ring_lane_width; }

uint8 car_left_branch(void) { return ring_left_now; }

static uint8 ring_ones(uint8 x)
{
    uint8 n = 0;
    while (x)
    {
        n = (uint8)(n + (x & 1U));
        x >>= 1;
    }
    return n;
}

static void ring_push(uint8 hit)
{
    ring_history = (uint8)(((ring_history << 1) | (hit ? 1U : 0U)) & RING_HISTORY_MASK);
}

static void ring_reset_reference(void)
{
    ring_lane_width = 0;
    ring_base_l = 0;
    ring_base_r = 0;
    ring_strip = 0;
    ring_reference_frames = 0;
    ring_left_now = 0;
}

/* 取16行的平均左右边界。平均包含出画行(left=0或right=LAST_X)，以识别白区
 * 扩出画面；n 只统计左右边都完整的行。 */
static uint8 ring_measure(int start, int *l, int *r, int *width, int *n)
{
    int y, sl = 0, sr = 0, rows = 0, white = 0;

    if (start < 0 || start + RING_BAND_ROWS > MT9V03X_H) return 0;
    for (y = start; y < start + RING_BAND_ROWS; ++y)
    {
        if (!frame_snapshot[y][MT9V03X_W / 2]) continue;
        ++white;
        sl += left_edge[y];
        sr += right_edge[y];
        if (left_edge[y] > 0 && right_edge[y] < LAST_X) ++rows;
    }
    *n = rows;
    if (white)
    {
        *l = sl / white;
        *r = sr / white;
        *width = *r - *l;
    }
    else
    {
        *l = 0;
        *r = 0;
        *width = 0;
    }
    return white >= 12;
}

static int ring_gap(void)
{
    int gap = ring_lane_width / 6;

    if (gap > ring_base_l * 2 / 3) gap = ring_base_l * 2 / 3;
    if (gap > (LAST_X - ring_base_r) * 2 / 3) gap = (LAST_X - ring_base_r) * 2 / 3;
    if (gap < 8) gap = 8;
    return gap;
}

/* 左出口开口：下边连续、上边突然向左展开的左边界拐点（右侧环岛镜像）。 */
static int ring_left_fork_row(void)
{
    int y, k, hits, jump = ring_lane_width / 8;

    if (jump < 10) jump = 10;
    for (y = 91; y >= 32; --y)
    {
        if (left_edge[y + 3] <= 2 || left_edge[y + 3] >= LAST_X - 2 ||
            magnitude(left_edge[y + 6] - left_edge[y + 3]) > 6) continue;
        hits = 0;
        for (k = 1; k <= 5; ++k)
        {
            int d = left_edge[y + 3] - left_edge[y - k];
            if (d >= jump && frame_snapshot[y - k][MT9V03X_W / 2]) ++hits;
        }
        if (hits >= 4) return y;
    }
    return 0;
}

/* -------------------- 图1：右上闭环黑洞检测 --------------------
 * 只对“被白色夹住的内部暗段”做 scanline flood，避免把普通外部黑区算进来。
 * 为省 RAM 不另开 visited 数组：访问过的黑像素临时置128，结束后整图还原。
 */
static uint8 ring_hole_seen(void)
{
    int y, x;
    uint8 found = 0;
    uint8 marked = 0;
    uint8 abort = 0;

    for (y = RING_HOLE_SCAN_TOP; y <= RING_HOLE_SCAN_BOTTOM && !found && !abort; ++y)
    {
        x = 3;
        while (x < LAST_X - 2 && !found && !abort)
        {
            int xs, xe, wl = 0, wr = 0, k;

            while (x < LAST_X - 2 && frame_snapshot[y][x] != 0) ++x;
            if (x >= LAST_X - 2) break;
            xs = x;
            while (x < MT9V03X_W && frame_snapshot[y][x] == 0) ++x;
            xe = x - 1;

            if (xs <= 2 || xe >= LAST_X - 2 || xe - xs + 1 < 4) continue;
            for (k = xs - 1; k >= 0 && frame_snapshot[y][k] == 255; --k) ++wl;
            for (k = xe + 1; k < MT9V03X_W && frame_snapshot[y][k] == 255; ++k) ++wr;
            if (wl < 3 || wr < 3) continue;

            {
                int top = 0, cnt = 0, minx = xs, maxx = xe, miny = y, maxy = y;
                int touch = 0, over = 0;

                ring_flood_stack[top++] = (uint16)((y << 8) | xs);
                marked = 1;
                while (top > 0 && !over)
                {
                    uint16 cell = ring_flood_stack[--top];
                    int cy = cell >> 8;
                    int cx = cell & 0xFF;
                    int xl, xr, i;

                    if (frame_snapshot[cy][cx] != 0) continue;
                    xl = cx; xr = cx;
                    while (xl > 0 && frame_snapshot[cy][xl - 1] == 0) --xl;
                    while (xr < LAST_X && frame_snapshot[cy][xr + 1] == 0) ++xr;
                    for (i = xl; i <= xr; ++i) frame_snapshot[cy][i] = 128;
                    cnt += xr - xl + 1;
                    if (xl < minx) minx = xl;
                    if (xr > maxx) maxx = xr;
                    if (cy < miny) miny = cy;
                    if (cy > maxy) maxy = cy;
                    if (xl == 0 || xr == LAST_X || cy == 0 || cy == LAST_Y) touch = 1;
                    if (cnt > RING_HOLE_MAX_AREA) over = 1;

                    if (!over)
                    {
                        for (i = 0; i < 2; ++i)
                        {
                            int yy = cy + (i ? 1 : -1);
                            int xx = xl;
                            if (yy < 0 || yy >= MT9V03X_H) continue;
                            while (xx <= xr)
                            {
                                if (frame_snapshot[yy][xx] == 0)
                                {
                                    if (top >= RING_FLOOD_STACK) { over = 1; break; }
                                    ring_flood_stack[top++] = (uint16)((yy << 8) | xx);
                                    while (xx <= xr && frame_snapshot[yy][xx] == 0) ++xx;
                                }
                                else ++xx;
                            }
                            if (over) break;
                        }
                    }
                }

                if (over) abort = 1;
                else if (!touch)
                {
                    int bw = maxx - minx + 1;
                    int bh = maxy - miny + 1;
                    int cx = (minx + maxx) / 2;
                    int cy = (miny + maxy) / 2;
                    if (cnt >= RING_HOLE_MIN_AREA && bw >= RING_HOLE_MIN_WIDTH &&
                        bh >= RING_HOLE_MIN_HEIGHT &&
                        bw * 10 >= bh * RING_HOLE_MIN_RATIO10 &&
                        cx > LAST_X - RING_HOLE_MAX_CX && cy < RING_HOLE_MAX_CY)
                        found = 1;
                }
            }
        }
    }

    if (marked)
    {
        for (y = 0; y < MT9V03X_H; ++y)
            for (x = 0; x < MT9V03X_W; ++x)
                if (frame_snapshot[y][x] == 128) frame_snapshot[y][x] = 0;
    }
    return found;
}

/* -------------------- 图2/图3：右侧独立白岔路 --------------------
 * 只看中心所在主白段的右侧：必须有被暗缝隔开的横向白段（长度>=5、暗缝>=3）。
 * 返回这样的行数和最大的右侧白段宽度。图2约18px；图3白肩34~42px。
 * 用 ring_row_white 做1px竖向补洞：拍摄/显示产生的单行横纹会把主白区切断，
 * 修补后它的宽度是0；不修补会被误当作“右侧大白肩”，导致图2就提前转向。
 */
static uint8 ring_row_white(int y, int x)
{
    if (frame_snapshot[y][x] == 255) return 1;
    if (y > 0 && y < LAST_Y && frame_snapshot[y - 1][x] == 255 &&
        frame_snapshot[y + 1][x] == 255) return 1;
    return 0;
}

static void ring_fork_metrics(int *row_count, int *max_width)
{
    int y, rows = 0, maxw = 0;

    for (y = RING_FORK_SCAN_TOP; y <= RING_FORK_SCAN_BOTTOM; ++y)
    {
        int main_l = MT9V03X_W / 2, main_r = main_l, x, best = 0;

        if (!ring_row_white(y, main_l)) continue;
        while (main_l > 0 && ring_row_white(y, main_l - 1)) --main_l;
        while (main_r < LAST_X && ring_row_white(y, main_r + 1)) ++main_r;
        if (main_r - main_l + 1 < 10) continue;

        x = main_r + 1;
        while (x <= LAST_X)
        {
            if (ring_row_white(y, x))
            {
                int s = x, w;
                while (x <= LAST_X && ring_row_white(y, x)) ++x;
                w = x - s;
                if (x <= LAST_X - 1 && w >= RING_FORK_MIN_WIDTH && s - main_r - 1 >= 3 && w > best)
                    best = w;
            }
            else ++x;
        }
        if (best >= RING_FORK_MIN_WIDTH)
        {
            ++rows;
            if (best > maxw) maxw = best;
        }
    }
    *row_count = rows;
    *max_width = maxw;
}

/* 仅在普通直道、识别有效且居中时学习/缓慢更新参考。 */
static void ring_update_reference(car_state_t *state, uint8 valid, int16 error)
{
    int l, r, width, n, start;

    if (!ring_lane_width)
    {
        for (start = 84; start >= 44; start -= 20)
        {
            if (!ring_measure(start, &l, &r, &width, &n)) continue;
            if (n < 12 || width < 30) continue;
            if (magnitude(l + r - LAST_X) > 28) continue;
            if (!valid || magnitude(error) > 16 || state->sharp_turn) continue;
            ring_strip = start;
            ring_base_l = l;
            ring_base_r = r;
            ring_lane_width = width;
            ring_reference_frames = 1;
            return;
        }
        return;
    }

    if (!ring_measure(ring_strip, &l, &r, &width, &n) || n < 10) return;
    if (!valid || magnitude(error) > 16 || state->sharp_turn) return;
    if (magnitude(width - ring_lane_width) > ring_gap()) return;
    if (magnitude(l + r - LAST_X) > 28) return;

    ring_lane_width = (7 * ring_lane_width + width + 4) / 8;
    ring_base_l = (7 * ring_base_l + l + 4) / 8;
    ring_base_r = (7 * ring_base_r + r + 4) / 8;
    if (ring_reference_frames < 250) ++ring_reference_frames;
}

/* 出环补线：R-EXIT 期间左侧开口会把普通双边中线拉偏。
 * 以右侧环内边界为锚，用出发前学到的逐行直道宽度 road_width[y] 合成虚拟左边界：
 *     left_virtual[y] = right_edge[y] - road_width[y]
 *     center[x] = right_edge[y] - road_width[y]/2
 * 只改变用于舵机的中线误差，不修改二值图、不写回 left_edge/right_edge。
 * 若右边锚点也不可用，调用者退回 error=0 的虚拟直道，不再使用被开口拉偏的双边中线。
 */
static uint8 ring_exit_guide_error(int16 *error)
{
    int y, n = 0, near_y = 0, far_y = 0;
    float sx = 0, sy = 0, sxy = 0, syy = 0, slope, offset;

    for (y = LAST_Y; y >= top_row; --y)
    {
        int r = right_edge[y], w = road_width[y];
        float x;

        if (w < 16 || r >= LAST_X - 2) continue;
        x = r - w * 0.5f - LAST_X * 0.5f;
        if (x < -100.0f || x > 100.0f) continue;
        if (!n) near_y = y;
        far_y = y;
        sx += x; sy += y; sxy += x * y; syy += y * y;
        ++n;
    }
    if (n < 3) return 0;
    slope = (n * sxy - sx * sy) / (n * syy - sy * sy);
    offset = sx / n + slope * ((near_y + 2 * far_y) / 3.0f - sy / n);
    if (offset > 60.0f) offset = 60.0f;
    if (offset < -60.0f) offset = -60.0f;
    *error = (int16)(offset + (offset < 0 ? -0.5f : 0.5f));
    return 1;
}

static void ring_update(car_state_t *state, uint32 frame, uint8 cross,
                        uint8 *valid, int16 *error)
{
    int l = 0, r = 0, width = 0, n = 0, gap;
    uint8 have;

#if !CAR_ROUNDABOUT_ENABLE
    (void)state; (void)frame; (void)cross; (void)valid; (void)error;
    ring_state = 0;
    ring_done = 1;
    ring_history = 0;
    ring_normal_count = 0;
    ring_left_now = 0;
    ring_exit_skipped = 0;
    return;
#endif

    if (!state->running)
    {
        ring_state = 0;
        ring_was_running = 0;
        ring_done = 0;
        ring_exit_skipped = 0;
        ring_history = 0;
        ring_wide_history = 0;
        ring_normal_count = 0;
        ring_state_frame = 0;
        ring_enter_frame = 0;
        ring_start_tick = 0;
        ring_reset_reference();
        return;
    }

    if (!ring_was_running)
    {
        ring_was_running = 1;
        ring_start_tick = car_control_time();  /* 本轮7s/12s时间窗起点 */
        ring_state = 0;
        ring_done = 0;
        ring_exit_skipped = 0;
        ring_last_state = 0;
        ring_history = 0;
        ring_wide_history = 0;
        ring_normal_count = 0;
        ring_state_frame = 0;
        ring_enter_frame = 0;
        ring_reset_reference();
    }

    {
        uint32 elapsed = (uint32)(car_control_time() - ring_start_tick);

        /* 严格时间窗：只有启动后0~12s才允许环岛相关代码。
         * 其中入口识别(闭环/岔路/PASS)只允许0~7s；7s后仍在TURN/INSIDE/EXIT才继续出环。 */
        if (elapsed >= RING_EXIT_WINDOW_TICKS)
        {
            if (ring_state != 0 || ring_exit_skipped)
            {
                ring_state = 0;
                ring_history = 0;
                ring_wide_history = 0;
                ring_normal_count = 0;
                ring_left_now = 0;
                ring_exit_skipped = 0;
                state->sharp_turn = 0;
            }
            ring_done = 1;
            return;
        }
        if (elapsed >= RING_ENTRY_WINDOW_TICKS &&
            (ring_state < CAR_ELEM_RING_TURN || ring_state == CAR_ELEM_RING_PASS))
        {
            if (ring_state != 0 || ring_exit_skipped)
            {
                ring_state = 0;
                ring_history = 0;
                ring_wide_history = 0;
                ring_normal_count = 0;
                ring_left_now = 0;
                ring_exit_skipped = 0;
                state->sharp_turn = 0;
            }
            ring_done = 1;
            return;
        }
    }

    /* 进入最终右转前，普通十字拥有最高优先级：发现十字立刻取消环岛候选。 */
    if (cross && (ring_state < CAR_ELEM_RING_TURN || ring_state == CAR_ELEM_RING_PASS))
    {
        ring_state = 0;
        ring_history = 0;
        ring_wide_history = 0;
        ring_normal_count = 0;
        ring_left_now = 0;
        return;
    }

    if (ring_state == 0)
    {
        uint8 hole = 0;
        if (ring_done) return;
        ring_update_reference(state, *valid, *error);
        if (!ring_lane_width || ring_reference_frames < RING_REFERENCE_FRAMES) return;

        if (ring_exit_skipped)
        {
            int rows, maxw;
            uint8 wide;

            /* PASS后先等出口并道/小分叉稳定，不能立刻把残留右岔当成入口。 */
            if ((uint32)(frame - ring_state_frame) < RING_POST_PASS_SETTLE_FRAMES)
            {
                ring_history = 0;
                ring_left_now = 0;
                return;
            }
            /* 只有约6秒的搜索窗口。错过真正入口或误触发后不能一直latch着，
             * 否则之后普通弯道的右岔会被当成环岛入口。 */
            if ((uint32)(frame - ring_state_frame) >= RING_POST_PASS_MAX_FRAMES)
            {
                ring_done = 1;
                ring_history = 0;
                ring_wide_history = 0;
                ring_left_now = 0;
                state->sharp_turn = 0;
                return;
            }

            /* 真正入口的最终信号是图3：右岔宽度已长到>=20px。
             * 不再认可>=5px的小分叉后靠10帧兜底转向（那会把出口并道分叉当入口）。
             * 同时要求非急弯、误差小，普通转弯不参与入口判定。 */
            ring_fork_metrics(&rows, &maxw);
            wide = (uint8)(rows >= RING_FORK_MIN_ROWS &&
                           maxw >= RING_FORK_TURN_WIDTH &&
                           *valid);
            ring_left_now = wide;
            ring_wide_history = (uint8)(((ring_wide_history << 1) | (wide ? 1U : 0U)) & RING_HISTORY_MASK);
            if (ring_ones(ring_wide_history) >= RING_FORK_CONFIRM_HITS)
            {
                ring_state = CAR_ELEM_RING_TURN;
                ring_state_frame = frame;
                ring_history = 0;
                ring_wide_history = 0;
                ring_normal_count = 0;
                ring_last_state = ring_state;
                state->sharp_turn = 1;
                *error = (int16)RING_TURN_BIAS;
                *valid = 1;
            }
            return;
        }

        /* 只能在直道/小偏差时启动环岛判定；普通急弯、十字由 cross 优先屏蔽。 */
        if (*valid && !state->sharp_turn && magnitude(*error) <= RING_ENTRY_MAX_ERROR)
            hole = ring_hole_seen();
        ring_left_now = hole;
        ring_push(hole);
        if (ring_ones(ring_history) >= RING_HOLE_CONFIRM_HITS)
        {
            ring_state = CAR_ELEM_RING_SEEN;
            ring_state_frame = frame;
            ring_history = 0;
            ring_wide_history = 0;
            ring_normal_count = 0;
            ring_last_state = ring_state;
            state->sharp_turn = 0;
            return;
        }

        /* 实测图2：车贴近边线时可能没有闭环黑洞(hole=False)，但右侧已有很宽的独立右岔。
         * 允许把宽度>=20px的右岔(图3最终信号)作为第一次"出口侧信号"跳过，不必死等闭环。
         * 跳过之后第二次宽右岔才进入 R-TURN；由 cross 优先和7s窗口限制误触。 */
        {
            int rows, maxw;
            uint8 wide;
            ring_fork_metrics(&rows, &maxw);
            wide = (uint8)(rows >= RING_FORK_MIN_ROWS &&
                           maxw >= RING_FORK_TURN_WIDTH &&
                           *valid);
            ring_wide_history = (uint8)(((ring_wide_history << 1) | (wide ? 1U : 0U)) & RING_HISTORY_MASK);
            if (ring_ones(ring_wide_history) >= RING_FORK_CONFIRM_HITS)
            {
                ring_exit_skipped = 1;
                ring_state = CAR_ELEM_RING_PASS;
                ring_state_frame = frame;
                ring_history = 0;
                ring_wide_history = 0;
                ring_normal_count = 0;
                ring_last_state = ring_state;
                state->sharp_turn = 0;
                ring_left_now = 0;
            }
        }
        return;
    }

    if (ring_state == CAR_ELEM_RING_SEEN)
    {
        uint8 hole = 0;
        if (*valid) hole = ring_hole_seen();

        if (!hole && *valid)
        {
            int rows, maxw, fork;
            ring_fork_metrics(&rows, &maxw);
            fork = rows >= RING_FORK_MIN_ROWS && maxw >= RING_FORK_MIN_WIDTH;
            ring_left_now = (uint8)fork;
            ring_push((uint8)fork);
            if (ring_ones(ring_history) >= RING_FORK_CONFIRM_HITS)
            {
                ring_state = CAR_ELEM_RING_FORK;
                ring_state_frame = frame;
                ring_history = 0;
                ring_normal_count = 0;
                ring_last_state = ring_state;
                state->sharp_turn = 0;
                return;
            }
        }
        else
        {
            ring_left_now = 0;
            ring_push(0);
        }

        if ((uint32)(frame - ring_state_frame) >= RING_SEEN_TIMEOUT_FRAMES)
        {
            ring_state = 0;
            ring_history = 0;
            ring_wide_history = 0;
            ring_normal_count = 0;
            ring_left_now = 0;
        }
        return;
    }

    if (ring_state == CAR_ELEM_RING_FORK)
    {
        int rows, maxw;
        ring_fork_metrics(&rows, &maxw);
        ring_left_now = (uint8)(rows >= RING_FORK_MIN_ROWS && maxw >= RING_FORK_MIN_WIDTH);

        if (maxw >= RING_FORK_TURN_WIDTH ||
            (uint32)(frame - ring_state_frame) >= RING_FORK_FALLBACK_FRAMES)
        {
            ring_state_frame = frame;
            ring_history = 0;
            ring_wide_history = 0;
            ring_normal_count = 0;

            /* 图5：沿直道向上先遇到的是出口，第一次完整序列不能拐进去。 */
            if (!ring_exit_skipped)
            {
                ring_exit_skipped = 1;
                ring_state = CAR_ELEM_RING_PASS;
                ring_last_state = ring_state;
                state->sharp_turn = 0;
                ring_left_now = 0;
                return;
            }

            ring_state = CAR_ELEM_RING_TURN;
            ring_last_state = ring_state;
            state->sharp_turn = 1;
            /* 图3已经出现，立刻开始右转；不能只靠原中线等它自己拐。 */
            *error = (int16)RING_TURN_BIAS;
            *valid = 1;
        }
        return;
    }

    if (ring_state == CAR_ELEM_RING_PASS)
    {
        int rows, maxw;
        uint8 fork_now;

        ring_fork_metrics(&rows, &maxw);
        fork_now = (uint8)(rows >= RING_FORK_MIN_ROWS && maxw >= RING_FORK_MIN_WIDTH);
        ring_left_now = fork_now;
        ring_normal_count = (uint8)(fork_now ? 0 : ring_normal_count + 1);

        /* 出口右侧的白岔消失后，主直道恢复；回到空闲，等真正的入环口。 */
        if (ring_normal_count >= RING_PASS_CLEAR_FRAMES ||
            (uint32)(frame - ring_state_frame) >= RING_PASS_MAX_FRAMES)
        {
            ring_state = 0;
            ring_history = 0;
            ring_wide_history = 0;
            ring_normal_count = 0;
            ring_state_frame = frame;
            ring_left_now = 0;
            state->sharp_turn = 0;
        }
        return;
    }

    if (ring_state == CAR_ELEM_RING_TURN)
    {
        if ((uint32)(frame - ring_state_frame) >= RING_TURN_FRAMES)
        {
            ring_state = CAR_ELEM_RING_INSIDE;
            ring_state_frame = frame;
            ring_enter_frame = frame;
            ring_history = 0;
            ring_normal_count = 0;
            ring_last_state = ring_state;
            return;
        }
        /* 强制右偏；帧超时/丢线也要让舵机执行这次入环打角。 */
        *error = (int16)RING_TURN_BIAS;
        *valid = 1;
        state->sharp_turn = 1;
        ring_left_now = 0;
        return;
    }

    if (ring_state == CAR_ELEM_RING_INSIDE)
    {
        uint8 open_left = 0;

        if ((uint32)(frame - ring_enter_frame) < RING_INSIDE_MIN_FRAMES)
        {
            ring_history = 0;
            ring_left_now = 0;
            return;
        }

        have = ring_measure(ring_strip, &l, &r, &width, &n);
        if (have && ring_lane_width)
        {
            gap = ring_gap();
            if (r < LAST_X - 2 && width > ring_lane_width + gap &&
                ring_base_l - l >= gap && r >= ring_base_r - 8)
                open_left = 1;
        }
        if (ring_lane_width && ring_left_fork_row()) open_left = 1;

        ring_push(open_left);
        ring_left_now = 0;
        if (ring_ones(ring_history) >= RING_CONFIRM_HITS)
        {
            ring_state = CAR_ELEM_RING_EXIT;
            ring_state_frame = frame;
            ring_history = 0;
            ring_normal_count = 0;
            ring_last_state = ring_state;
            return;
        }
        if ((uint32)(frame - ring_enter_frame) >= RING_INSIDE_MAX_FRAMES)
        {
            ring_state = CAR_ELEM_RING_EXIT;
            ring_state_frame = frame;
            ring_history = 0;
            ring_normal_count = 0;
            ring_last_state = ring_state;
        }
        return;
    }

    if (ring_state == CAR_ELEM_RING_EXIT)
    {
        int16 guide_error;
        if (ring_exit_guide_error(&guide_error))
        {
            *error = guide_error;
            *valid = 1;
        }
        else
        {
            /* 没有可靠右锚点时，按“回原直道”的虚拟直线走，不用被开口拉偏的旧中线。 */
            *error = 0;
            *valid = 1;
        }

        have = ring_measure(ring_strip, &l, &r, &width, &n);
        if (have && n >= 10)
        {
            gap = ring_gap();
            ring_normal_count = (uint8)((magnitude(width - ring_lane_width) <= gap &&
                                         magnitude(l + r - LAST_X) <= 28)
                                        ? ring_normal_count + 1 : 0);
        }
        else ring_normal_count = 0;

        if (ring_normal_count >= RING_EXIT_RECOVER_FRAMES ||
            (uint32)(frame - ring_state_frame) >= RING_EXIT_MAX_FRAMES)
        {
            ring_state = 0;
            ring_done = 1;
            ring_history = 0;
            ring_wide_history = 0;
            ring_normal_count = 0;
            ring_state_frame = frame;
            ring_left_now = 0;
            state->sharp_turn = 0;
        }
        return;
    }
}

const char *car_camera_element_name(uint8 element)
{
    static const char *names[] = {"NONE", "CROSS", "R-SEEN", "R-FORK", "R-TURN", "R-INSIDE", "R-EXIT", "R-PASS"};
    return element <= CAR_ELEM_RING_PASS ? names[element] : "NONE";
}

void car_camera_init(car_state_t *state)
{
    state->camera_ok = 0;
    state->camera_frames = 0;
    state->first_gray = 0;
    state->good_frames = 0;
    state->frame_age = 0;
    state->track_error = 0;
    state->track_element = CAR_ELEM_NONE;
    memset(road_width, 0, sizeof(road_width));
    ring_state = 0; ring_was_running = 0; ring_done = 0; ring_exit_skipped = 0; ring_history = 0; ring_wide_history = 0; ring_start_tick = 0;
    ring_normal_count = 0; ring_last_state = 0; ring_left_now = 0;
    ring_state_frame = 0; ring_enter_frame = 0; ring_reset_reference();
    memset(frame_snapshot, 0, sizeof(frame_snapshot));
    top_row = MT9V03X_H;
    if (mt9v03x_init() != 0) return;
    /* 保存库安装的 VSYNC 回调，再加门控；DMA/串口回调保持原样 */
    library_vsync = camera_vsync_handler;
    camera_vsync_handler = camera_vsync_guard;
    state->camera_ok = 1;
}

void car_camera_poll(car_state_t *state)
{
    uint32 age = (uint32)(car_control_time() - last_frame_tick);
    state->frame_age = (uint8)(age > 255 ? 255 : age);  /* 计数单位 10ms */

    if (state->camera_ok && mt9v03x_finish_flag)
    {
        uint8 valid;
        int16 error = 0;

        /* 标志为 1 时 DMA 已停止，VSYNC 门控阻止重启，复制快照不会被新帧覆盖 */
        memcpy(frame_snapshot, mt9v03x_image, sizeof(frame_snapshot));
        mt9v03x_finish_flag = 0;   /* 快照独立，允许下一次 VSYNC 启动 DMA */
        if (state->camera_frames < 0xFFFFFFFFU) ++state->camera_frames;

        camera_filter();
        if (state->camera_frames == 1) state->first_gray = raw_mean;
        camera_search();
        {
            uint8 cross = 0;
            if (ring_state < CAR_ELEM_RING_TURN || ring_state == CAR_ELEM_RING_PASS)
            {
                cross = camera_cross();
                if (cross) state->track_element = CAR_ELEM_CROSS;
                else state->track_element = ring_state ? ring_state : CAR_ELEM_NONE;
            }
            else state->track_element = ring_state;
            valid = camera_line_error(&error, state);
            ring_update(state, state->camera_frames, cross, &valid, &error);
            if (cross) state->track_element = CAR_ELEM_CROSS;
            else state->track_element = ring_state ? ring_state : CAR_ELEM_NONE;
            state->track_error = error;
        }
        if (!valid) state->good_frames = 0;
        else if (state->good_frames < 10) ++state->good_frames;
        state->frame_age = 0;
        last_frame_tick = car_control_time();
    }

    if (!state->camera_ok || state->frame_age >= CAR_FRAME_TIMEOUT_MS / CAR_CONTROL_MS)
    {
        state->good_frames = 0;
    }
}
