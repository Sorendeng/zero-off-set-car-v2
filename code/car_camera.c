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
                 state->track_element < CAR_ELEM_RING_FIRST) ||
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

/* ===================== 左侧环岛：5 状态 =====================
 *
 * 状态 0 = 不在环岛：普通循迹（CAR_ELEM_NONE / CAR_ELEM_CROSS）。
 * 状态 1 = L-FIRST：直道左侧第一个开口已确认。按图5的方向，先到这里的是
 *          出环口的对接口，不能拐进去；用右边界+直道宽度守直，等它收窄。
 * 状态 2 = L-ENTER：第一个开口收窄后的第二个左开口确认，开始入环，速度60。
 * 状态 3 = L-INSIDE：在环内沿摄像头中线循迹，等右侧出口。
 * 状态 4 = L-EXIT：右侧开口确认，沿中线并入原来的直道；直道稳定后结束。
 *         结束后本轮运行锁定，避免再次把同一开口识别为入口；停车再启动才复位。
 *
 * 只有摄像头。不使用陀螺仪、电磁或编码器里程判断元素。
 * 所有像素阈值/帧数都是图像几何尺寸相关的设计初值，必须按实车调参。
 */
#define RING_BAND_ROWS           16
#define RING_CONFIRM_HITS        3      /* 5 帧里至少 3 帧命中 */
#define RING_REFERENCE_FRAMES    3      /* 必须先看到稳定直道 */
#define RING_FIRST_CLEAR_FRAMES  3      /* 第一开口收窄到正常宽度的连续帧数 */
#define RING_ENTER_FRAMES        12     /* 入环状态持续帧数，之后转 INSIDE */
#define RING_INSIDE_MIN_FRAMES   30     /* 入环后至少这么多帧才认出口，防过早误判 */
#define RING_INSIDE_MAX_FRAMES   600    /* 环内超时，转 EXIT 找回直道 */
#define RING_EXIT_RECOVER_FRAMES 3      /* 出环后宽度恢复正常连续帧数 */
#define RING_EXIT_MAX_FRAMES     120    /* EXIT 超时，强制结束 */
#define RING_OPEN_HISTORY_MASK   31U

static uint8 ring_state;                /* 0=空闲；2..5 对应 L-FIRST..L-EXIT，共5种取值 */
static uint8 ring_was_running;
static uint8 ring_done;                 /* 本轮已完成环岛，屏蔽再次入环 */
static uint8 ring_history;
static uint8 ring_first_cleared;
static uint8 ring_normal_count;
static uint8 ring_last_state;
static uint8 ring_left_now;
static uint32 ring_state_frame;
static uint32 ring_enter_frame;

/* 直道基准：同一采样带内的平均宽度和左右位置。 */
static int ring_lane_width;
static int ring_base_l;
static int ring_base_r;
static int ring_strip;
static uint8 ring_reference_frames;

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
    ring_history = (uint8)(((ring_history << 1) | (hit ? 1U : 0U)) & RING_OPEN_HISTORY_MASK);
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

/* 取 16 行的平均左右边界。平均值包含出画的行（left=0 或 right=LAST_X），
 * 以识别左/右白区已经扩出画面的入口；n 仅记录两边都在画面的完整行数。 */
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

/* 右边界要在入口附近近似一条直线。普通左弯的右边一般也会弯，借此排除。 */
static int ring_right_straight(void)
{
    int y, first = -1, last = 0, good = 0, rise, span;

    if (ring_lane_width < 30) return 0;
    for (y = ring_strip - 24; y <= ring_strip + 10; ++y)
    {
        if (y < 0 || y > LAST_Y) continue;
        if (right_edge[y] < LAST_X && right_edge[y] > MT9V03X_W / 2)
        {
            if (first < 0) first = y;
            last = y;
        }
    }
    span = last - first;
    if (span < 24) return 0;
    rise = right_edge[last] - right_edge[first];
    if (rise < -6 || rise > span * 2) return 0;
    for (y = first; y <= last; ++y)
        if (right_edge[y] < LAST_X &&
            magnitude((right_edge[y] - right_edge[first]) * span - rise * (y - first)) <= 5 * span)
            ++good;
    return good * 5 >= 4 * (span + 1);
}

/* 右出口开口：下边连续、上边突然向右展开的右边界拐点。 */
static int ring_right_fork_row(void)
{
    int y, k, hits, jump = ring_lane_width / 8;

    if (jump < 10) jump = 10;
    for (y = 91; y >= 32; --y)
    {
        if (right_edge[y + 3] <= 2 || right_edge[y + 3] >= LAST_X - 2 ||
            magnitude(right_edge[y + 6] - right_edge[y + 3]) > 6) continue;
        hits = 0;
        for (k = 1; k <= 5; ++k)
        {
            int d = right_edge[y - k] - right_edge[y + 3];
            if (d >= jump && frame_snapshot[y - k][MT9V03X_W / 2]) ++hits;
        }
        if (hits >= 4) return y;
    }
    return 0;
}

/* 第一个开口是出环口：不能用普通中线（会被左侧白区拉进去）。
 * 只用仍连续的右边界 + 直道学到的逐行宽度，恢复“直走主道”的中线。 */
static uint8 ring_right_anchor_error(int16 *error)
{
    int y, n = 0, near_y = 0, far_y = 0;
    float sx = 0, sy = 0, sxy = 0, syy = 0, slope, offset;

    for (y = LAST_Y; y >= top_row; --y)
    {
        int r = right_edge[y], w = road_width[y], l;
        float x;
        if (r == LAST_X || w < 16 || !frame_snapshot[y][MT9V03X_W / 2]) continue;
        l = r - w;
        if (l < 0) continue;
        if (!n) near_y = y;
        far_y = y;
        x = (l + r - LAST_X) * 0.5f;
        sx += x; sy += y; sxy += x * y; syy += y * y;
        ++n;
    }
    if (n < 3) return 0;   /* 太少的点不合成中线 */
    slope = (n * sxy - sx * sy) / (n * syy - sy * sy);
    offset = sx / n + slope * ((near_y + 2 * far_y) / 3.0f - sy / n);
    *error = (int16)(offset + (offset < 0 ? -0.5f : 0.5f));
    return 1;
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

static void ring_update(car_state_t *state, uint32 frame, uint8 cross,
                        uint8 *valid, int16 *error)
{
    int l = 0, r = 0, width = 0, n = 0, gap, entry_gap;
    int wide = 0, normal = 0;
    uint8 have;

    if (!state->running)
    {
        ring_state = 0;
        ring_was_running = 0;
        ring_done = 0;
        ring_history = 0;
        ring_first_cleared = 0;
        ring_normal_count = 0;
        ring_state_frame = 0;
        ring_enter_frame = 0;
        ring_reset_reference();
        return;
    }

    if (!ring_was_running)
    {
        ring_was_running = 1;
        ring_state = 0;
        ring_done = 0;
        ring_last_state = 0;
        ring_history = 0;
        ring_first_cleared = 0;
        ring_normal_count = 0;
        ring_state_frame = 0;
        ring_enter_frame = 0;
        ring_reset_reference();
    }

    /* 普通十字不参与环岛判据；一旦进入环岛，后续帧才调用 camera_cross。 */
    if (cross && ring_state == 0)
    {
        ring_history = 0;
        ring_first_cleared = 0;
        ring_normal_count = 0;
        return;
    }

    if (ring_state == 0)
    {
        if (ring_done) return;
        ring_update_reference(state, *valid, *error);
        if (!ring_lane_width || ring_reference_frames < RING_REFERENCE_FRAMES) return;

        have = ring_measure(ring_strip, &l, &r, &width, &n);
        if (!have)
        {
            ring_history = 0;
            ring_left_now = 0;
            return;
        }
        gap = ring_gap();
        entry_gap = (5 * gap + 7) / 8;
        wide = width > ring_lane_width + entry_gap &&
               ring_base_l - l >= entry_gap &&
               magnitude(r - ring_base_r) <= 12 && r < LAST_X - 2;
        ring_left_now = (uint8)wide;

        ring_push((uint8)(wide && ring_right_straight() && *valid));
        if (ring_ones(ring_history) >= RING_CONFIRM_HITS)
        {
            ring_state = CAR_ELEM_RING_FIRST;
            ring_state_frame = frame;
            ring_history = 0;
            ring_normal_count = 0;
            ring_first_cleared = 0;
            ring_last_state = ring_state;
            state->sharp_turn = 0;
        }
        return;
    }

    if (ring_state == CAR_ELEM_RING_FIRST)
    {
        have = ring_measure(ring_strip, &l, &r, &width, &n);
        if (have)
        {
            gap = ring_gap();
            entry_gap = (5 * gap + 7) / 8;
            normal = n >= 10 && magnitude(width - ring_lane_width) <= gap &&
                     magnitude(l + r - LAST_X) <= 28;
            wide = width > ring_lane_width + entry_gap &&
                   ring_base_l - l >= entry_gap &&
                   magnitude(r - ring_base_r) <= 12 && r < LAST_X - 2;
        }
        ring_left_now = (uint8)wide;

        if (!ring_first_cleared)
        {
            ring_normal_count = (uint8)(normal ? ring_normal_count + 1 : 0);
            if (ring_normal_count >= RING_FIRST_CLEAR_FRAMES)
            {
                ring_first_cleared = 1;
                ring_history = 0;
                ring_normal_count = 0;
            }
        }
        else
        {
            ring_push((uint8)(wide && ring_right_straight() && *valid));
            if (ring_ones(ring_history) >= RING_CONFIRM_HITS)
            {
                ring_state = CAR_ELEM_RING_ENTER;
                ring_state_frame = frame;
                ring_enter_frame = frame;
                ring_history = 0;
                ring_normal_count = 0;
                ring_last_state = ring_state;
                state->sharp_turn = 0;
                return;
            }
        }

        /* 先经过的第一个左侧开口不进去，用右边界锚定直道。 */
        {
            int16 anchor;
            if (ring_right_anchor_error(&anchor))
            {
                *error = anchor;
                *valid = 1;
            }
            else if (*valid)
            {
                *error = 0;
            }
        }
        return;
    }

    if (ring_state == CAR_ELEM_RING_ENTER)
    {
        if ((uint32)(frame - ring_state_frame) >= RING_ENTER_FRAMES)
        {
            ring_state = CAR_ELEM_RING_INSIDE;
            ring_state_frame = frame;
            ring_history = 0;
            ring_normal_count = 0;
            ring_last_state = ring_state;
        }
        return;
    }

    if (ring_state == CAR_ELEM_RING_INSIDE)
    {
        uint8 open_right = 0;
        have = ring_measure(ring_strip, &l, &r, &width, &n);
        if (have && ring_lane_width)
        {
            gap = ring_gap();
            if (l > 2 && width > ring_lane_width + gap &&
                r - ring_base_r >= gap && l <= ring_base_l + 8)
                open_right = 1;
        }
        if (ring_lane_width && ring_right_fork_row()) open_right = 1;

        ring_push(open_right);
        ring_left_now = 0;
        if ((uint32)(frame - ring_enter_frame) >= RING_INSIDE_MIN_FRAMES &&
            ring_ones(ring_history) >= RING_CONFIRM_HITS)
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
        have = ring_measure(ring_strip, &l, &r, &width, &n);
        normal = 0;
        if (have && n >= 10)
        {
            gap = ring_gap();
            normal = magnitude(width - ring_lane_width) <= gap &&
                     magnitude(l + r - LAST_X) <= 28;
        }
        ring_normal_count = (uint8)(normal ? ring_normal_count + 1 : 0);

        if (ring_normal_count >= RING_EXIT_RECOVER_FRAMES ||
            (uint32)(frame - ring_state_frame) >= RING_EXIT_MAX_FRAMES)
        {
            ring_state = 0;
            ring_done = 1;
            ring_history = 0;
            ring_normal_count = 0;
            ring_first_cleared = 0;
            ring_state_frame = frame;
            state->sharp_turn = 0;
        }
        return;
    }
}

const char *car_camera_element_name(uint8 element)
{
    static const char *names[] = {"NONE", "CROSS", "L-FIRST", "L-ENTER", "L-INSIDE", "L-EXIT"};
    return element <= CAR_ELEM_RING_EXIT ? names[element] : "NONE";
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
    ring_state = 0; ring_was_running = 0; ring_done = 0; ring_history = 0;
    ring_first_cleared = 0; ring_normal_count = 0; ring_last_state = 0; ring_left_now = 0;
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
            if (ring_state)
                state->track_element = ring_state;
            else
            {
                cross = camera_cross();
                state->track_element = cross ? CAR_ELEM_CROSS : CAR_ELEM_NONE;
            }
            valid = camera_line_error(&error, state);
            ring_update(state, state->camera_frames, cross, &valid, &error);
            state->track_element = ring_state ? ring_state :
                                   (cross ? CAR_ELEM_CROSS : CAR_ELEM_NONE);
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
