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
                 state->track_element < CAR_ELEM_RING_WHITE) ||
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

/* =====================================================================
 * 右侧环岛新状态机：白夹角 → 黑尖角 → 陀螺仪主导出环 + 视觉辅助 + 补线
 * ---------------------------------------------------------------------
 * 完全替换旧的闭环/左岔/宽右岔状态机。检测顺序：
 *
 *  NONE
 *   1) 直道远处出现“白色夹角”：近尖顶的大白楔，顶端窄、向下快速展开
 *      且中心向右移（RING_WHITE_*，图1/2），只布防，不转向。
 *  R-WHITE
 *   2) 直道与右前分叉之间出现“黑色尖角”：画面靠上的暗缝+右白条，
 *      且暗区连通画面边界（图3/4）→ R-TURN。图1/2的闭合椭圆孔
 *      洪泛到不了边界，不会误当黑尖角。
 *  R-TURN
 *   固定向右 +38px、保持20帧，把车带进环岛。
 *  R-INSIDE
 *   入环后以 IMU 积分转角为主：从进入 R-TURN 时开始记录陀螺仪累计
 *   总转角。达到 RING_GYRO_EXIT_FORCE_MDEG 直接进 R-EXIT；
 *   达到 RING_GYRO_EXIT_ASSIST_MDEG 后，用视觉“白色夹角”确认提前出环。
 *  R-EXIT
 *   出环补线：用右侧边界减学到的直道宽度合成虚拟左边界/中线；
 *   原中线恢复（error较小）连续3帧或120帧超时后结束本轮。
 *
 * 时间窗：启动后0~5s可入口识别、0~15s可出环；超时锁定本轮。
 * 十字(cross)在进入 R-TURN 之前始终优先，cross 帧会立即清掉环岛候选。
 * 阈值是初始设计值，必须按实车画面/陀螺仪校准。
 * ===================================================================== */

#define RING_ENTRY_WINDOW_TICKS   (5000U / CAR_CONTROL_MS)
#define RING_EXIT_WINDOW_TICKS    (15000U / CAR_CONTROL_MS)

/* --- 第一信号：右侧白色夹角（图1/2 标定）
 * 图1/2 的实测外形是“近尖顶的大白楔”：顶端宽约10~20px，随后20行内
 * 展宽到100px以上，中心明显向右移，右边线向右下方大幅展开。
 * 不依赖闭合黑洞形状，也不再用“右侧多12px”这种容易误触的宽度差。 */
#define RING_WHITE_TIP_TOP          8
#define RING_WHITE_TIP_BOTTOM       44
#define RING_WHITE_TIP_MAX_WIDTH    28   /* 图1/2尖顶实测约10~20px */
#define RING_WHITE_FAN_MIN_WIDTH    80   /* 下方扇面最小宽度 */
#define RING_WHITE_FAN_MIN_GAIN     55   /* 相对尖顶的最小展宽 */
#define RING_WHITE_FAN_MAX_ROWS     26   /* 向下看多少行找扇面 */
#define RING_WHITE_CENTER_SHIFT     15   /* 扇面中心相对尖顶右移的最小像素 */
#define RING_WHITE_RIGHT_GROW       40   /* 右边线相对尖顶向右伸出的最小像素 */
#define RING_WHITE_CONFIRM_HITS     2    /* 5帧里至少2帧 */
#define RING_WHITE_STABLE_FRAMES    3    /* 先有3帧有效直道再接受白夹角 */
#define RING_WHITE_LOST_FRAMES      25   /* 布防后白楔连续丢失25帧则撤销 */
#define RING_ENTRY_MAX_ERROR        30   /* 图2误差17px，放宽到30px */

/* --- 转向信号：直道与右前分叉之间的黑色尖角（图3/4 标定）
 * 只在画面靠上的 y=22..48 找：中心主白段右侧隔一条暗缝有一根独立右白条。
 * 图1/2 的闭合椭圆孔虽然也是“主白+右白”，但它被白区完全包围，洪泛
 * 到不了画面边界，不能作为转向信号。图3/4 的黑尖角是开放连通的暗区。 */
#define RING_BLACK_SCAN_TOP        22
#define RING_BLACK_SCAN_BOTTOM     48
#define RING_BLACK_MIN_GAP          4   /* 图3/4 暗缝实测宽约14~21px */
#define RING_BLACK_MIN_WIDTH       12   /* 图3/4 右分支白条宽约30~57px */
#define RING_BLACK_CONFIRM_HITS     1   /* 开放黑角出现即作为转向信号 */
#define RING_FLOOD_STACK          384   /* uint16 栈，沿用省RAM的scanline flood */
#define RING_BLACK_OPEN_MAX_AREA  1500  /* 超过此面积仍未碰边界则也按连通处理 */

/* --- 入环打角 --- */
#define RING_TURN_FRAMES           20   /* 50fps约0.4s */
#define RING_TURN_BIAS             38   /* +38px = 向右 */

/* --- 出环：陀螺仪累计转角为主，视觉白夹角为辅助 --- */
#define RING_INSIDE_MIN_FRAMES     12   /* 入环后至少12帧才接受出环辅助 */
#define RING_GYRO_EXIT_ASSIST_MDEG 220000  /* 220度后允许视觉确认提前出环 */
#define RING_GYRO_EXIT_FORCE_MDEG  270000  /* 270度后陀螺仪强制出环 */
#define RING_EXIT_VISUAL_HITS      2    /* 视觉确认：5帧里至少2帧 */
#define RING_EXIT_RECOVER_ERROR    14   /* 原中线误差回到±14px内 */
#define RING_EXIT_RECOVER_FRAMES   3
#define RING_EXIT_MAX_FRAMES       120

#define RING_HISTORY_MASK          31U

static uint8 ring_state;                /* 0/NONE, WHITE, TURN, INSIDE, EXIT */
static uint8 ring_was_running;
static uint8 ring_done;
static uint8 ring_history;
static uint8 ring_normal_count;
static uint8 ring_last_state;
static uint8 ring_left_now;             /* 屏幕 RIGHT 指示灯：检测到的分叉提示 */
static uint8 ring_white_lost;           /* WHITE布防后，白楔连续丢失帧数 */
static uint32 ring_state_frame;
static uint32 ring_start_tick;
static int32 ring_yaw_start_mdeg;       /* 进入 R-TURN 时的陀螺仪累计角基线 */

const char *car_island_last(void)
{
    return car_camera_element_name(ring_last_state);
}

int car_island_width(void)
{
    int y, sum = 0, n = 0;
    for (y = 0; y < MT9V03X_H; ++y)
    {
        if (road_width[y]) { sum += road_width[y]; ++n; }
    }
    return n ? sum / n : 0;
}

uint8 car_left_branch(void) { return ring_left_now; }

static uint8 ring_ones(uint8 x)
{
    uint8 n = 0;
    while (x) { n = (uint8)(n + (x & 1U)); x >>= 1; }
    return n;
}

static void ring_push(uint8 hit)
{
    ring_history = (uint8)(((ring_history << 1) | (hit ? 1U : 0U)) & RING_HISTORY_MASK);
}

/* 1px横向扫描线/显示横纹的竖向补洞：上下都白也当白。 */
static uint8 ring_pixel_white(int y, int x)
{
    if (frame_snapshot[y][x] == 255) return 1;
    if (frame_snapshot[y][x] == 128) return 0;   /* 洪泛临时标记，不是白 */
    if (y > 0 && y < LAST_Y &&
        frame_snapshot[y - 1][x] == 255 && frame_snapshot[y + 1][x] == 255) return 1;
    return 0;
}

/* 第一信号：右侧白色夹角（由四张实拍照标定）。
 * 只用 camera_search 给出的左右边界：找顶宽<=28px的尖顶行，向下26行内
 * 同时满足：展宽到>=80px、增长>=55px、中心右移>=15px、右边线右移>=40px。
 * 图1/2：顶端宽约10~20px，20行后宽100+px，中心右移约24~34px，全部命中。
 * 它只是布防信号，绝不单独使舵机转向。 */
static uint8 ring_white_angle_seen(void)
{
    int y, k;

    for (y = RING_WHITE_TIP_TOP; y <= RING_WHITE_TIP_BOTTOM; ++y)
    {
        int l = left_edge[y], r = right_edge[y], w;
        if (l <= 2 || r >= LAST_X - 2 || r <= l) continue;
        w = r - l + 1;
        if (w > RING_WHITE_TIP_MAX_WIDTH) continue;

        for (k = 4; k <= RING_WHITE_FAN_MAX_ROWS; ++k)
        {
            int y2 = y + k, l2, r2, w2;
            if (y2 > LAST_Y - 4) break;
            l2 = left_edge[y2]; r2 = right_edge[y2];
            if (l2 <= 2 || r2 <= l2) continue;
            w2 = r2 - l2 + 1;
            if (w2 >= RING_WHITE_FAN_MIN_WIDTH &&
                w2 - w >= RING_WHITE_FAN_MIN_GAIN &&
                (l2 + r2) - (l + r) >= 2 * RING_WHITE_CENTER_SHIFT &&
                r2 - r >= RING_WHITE_RIGHT_GROW)
                return 1;
        }
    }
    return 0;
}

/* 从候选暗缝做 scanline flood：把已访问暗像素临时标128，检查能否到达
 * 画面任一边界（暗区是开放黑角）；0=被白区完全包围（闭合孔/假候选）。
 * 标记在 ring_black_angle_seen() 末尾统一恢复为0，不占大 visited 数组。 */
static uint16 ring_flood_stack[RING_FLOOD_STACK];

static uint8 ring_dark_reaches_edge(int sy, int sx)
{
    uint16 top = 0;
    uint32 count = 0;
    uint8 touch = 0, over = 0;

    if (frame_snapshot[sy][sx] != 0) return 0;
    ring_flood_stack[top++] = (uint16)((sy << 8) | sx);

    while (top > 0 && !touch && !over)
    {
        uint16 cell = ring_flood_stack[--top];
        int cy = cell >> 8, cx = cell & 0xFF;
        int xl, xr, i;

        if (frame_snapshot[cy][cx] != 0) continue;
        xl = xr = cx;
        while (xl > 0 && frame_snapshot[cy][xl - 1] == 0) --xl;
        while (xr < LAST_X && frame_snapshot[cy][xr + 1] == 0) ++xr;
        for (i = xl; i <= xr; ++i) frame_snapshot[cy][i] = 128;
        count += (uint32)(xr - xl + 1);
        if (xl == 0 || xr == LAST_X || cy == 0 || cy == LAST_Y) touch = 1;
        if (count > RING_BLACK_OPEN_MAX_AREA) over = 1;

        if (!touch && !over)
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
    return (uint8)(touch || over);
}

/* 转向信号：直道与右前分叉之间的黑色尖角（图3/4）。
 * 仅扫描 y=22..48：中心主白段右侧隔>=4px暗缝的独立右白条宽>=12px。
 * 对暗缝中心做连通性检查：必须能洪泛到画面边界（开放黑角）；
 * 图1/2 的闭合椭圆孔洪泛会被白区围住，不能触发转向。 */
static uint8 ring_black_angle_seen(void)
{
    int y, x;
    uint8 found = 0, marked = 0;

    for (y = RING_BLACK_SCAN_TOP; y <= RING_BLACK_SCAN_BOTTOM && !found; ++y)
    {
        int main_l = MT9V03X_W / 2, main_r = main_l;
        if (!ring_pixel_white(y, main_l)) continue;
        while (main_l > 0 && ring_pixel_white(y, main_l - 1)) --main_l;
        while (main_r < LAST_X && ring_pixel_white(y, main_r + 1)) ++main_r;
        if (main_r - main_l + 1 < 10) continue;

        x = main_r + 1;
        while (x <= LAST_X && !found)
        {
            if (ring_pixel_white(y, x))
            {
                int s = x, w;
                while (x <= LAST_X && ring_pixel_white(y, x)) ++x;
                w = x - s;
                if (s - main_r - 1 >= RING_BLACK_MIN_GAP && w >= RING_BLACK_MIN_WIDTH)
                {
                    int gx;
                    for (gx = main_r + 1; gx < s; ++gx)
                        if (frame_snapshot[y][gx] == 0) break;
                    if (gx < s)
                    {
                        marked = 1;
                        if (ring_dark_reaches_edge(y, gx)) found = 1;
                    }
                }
            }
            else ++x;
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

/* 出环补线（沿用之前方案的右侧镜像版）：
 * 以右侧环内边界为锚，用学到的逐行直道宽度合成虚拟左边界：
 *     left_virtual[y]  = right_edge[y] - road_width[y]
 *     center_abs[y]    = right_edge[y] - road_width[y]/2
 * 用直线拟合 center_abs 的前瞻值作为舵机误差；右边不可用时退回0虚拟直道。
 * 只改误差，不写二值图、不写回 left_edge/right_edge。 */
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
    uint32 elapsed;
    int32 yaw_delta;

    if (!state->running)
    {
        ring_state = 0;
        ring_was_running = 0;
        ring_done = 0;
        ring_history = 0;
        ring_normal_count = 0;
        ring_left_now = 0;
        ring_white_lost = 0;
        ring_state_frame = 0;
        ring_start_tick = 0;
        return;
    }

    if (!ring_was_running)
    {
        ring_was_running = 1;
        ring_start_tick = car_control_time();   /* 本轮启动后时间窗起点 */
        ring_state = 0;
        ring_done = 0;
        ring_last_state = 0;
        ring_history = 0;
        ring_normal_count = 0;
        ring_left_now = 0;
        ring_white_lost = 0;
        ring_state_frame = 0;
        ring_yaw_start_mdeg = 0;
    }

    elapsed = (uint32)(car_control_time() - ring_start_tick);

    /* 启动后0~10s总窗口：到10s立即结束全部环岛相关状态。 */
    if (elapsed >= RING_EXIT_WINDOW_TICKS)
    {
        if (ring_state != 0) state->sharp_turn = 0;
        ring_state = 0;
        ring_history = 0;
        ring_normal_count = 0;
        ring_left_now = 0;
        ring_done = 1;
        return;
    }
    /* 启动后0~4s入口识别窗口：4s后未进入R-TURN就锁定，不再识别入口。 */
    if (elapsed >= RING_ENTRY_WINDOW_TICKS && ring_state < CAR_ELEM_RING_TURN)
    {
        if (ring_state != 0) state->sharp_turn = 0;
        ring_state = 0;
        ring_history = 0;
        ring_left_now = 0;
        ring_done = 1;
        return;
    }

    /* 普通十字最高优先级：在最终转向之前发现十字，立即清候选，绝不触发环岛。 */
    if (cross && ring_state < CAR_ELEM_RING_TURN)
    {
        ring_state = 0;
        ring_history = 0;
        ring_left_now = 0;
        return;
    }

    /* ---------------- 空闲：等右侧白色夹角（只布防，不转向） ---------------- */
    if (ring_state == CAR_ELEM_NONE)
    {
        uint8 white = 0;
        if (ring_done) return;
        /* 需要陀螺仪在线且静止零偏校准完成，否则不进入环岛流程。 */
        if (!state->imu_ok || !state->imu_yaw_ready) return;
        if (state->good_frames < RING_WHITE_STABLE_FRAMES) return;
        if (*valid && magnitude(*error) <= RING_ENTRY_MAX_ERROR)
            white = ring_white_angle_seen();
        ring_left_now = white;
        ring_push(white);
        if (ring_ones(ring_history) >= RING_WHITE_CONFIRM_HITS)
        {
            ring_state = CAR_ELEM_RING_WHITE;
            ring_state_frame = frame;
            ring_history = 0;
            ring_white_lost = 0;
            ring_last_state = ring_state;
            state->sharp_turn = 0;
        }
        return;
    }

    /* ---------------- 白夹角已布防：等黑色尖角作为入环转向信号 ---------------- */
    if (ring_state == CAR_ELEM_RING_WHITE)
    {
        uint8 white = 0, black = 0;
        if (*valid) white = ring_white_angle_seen();
        if (white) ring_white_lost = 0;
        else if (ring_white_lost < 255) ++ring_white_lost;

        /* 一次误布防后不能一直挂着等转向：白楔持续消失就撤销。 */
        if (ring_white_lost > RING_WHITE_LOST_FRAMES)
        {
            ring_state = 0;
            ring_history = 0;
            ring_white_lost = 0;
            ring_left_now = 0;
            return;
        }

        /* 转向信号：只接受能连到画面边界的开放黑尖角，不接受闭合孔。 */
        if (*valid) black = ring_black_angle_seen();
        ring_left_now = black;
        ring_push(black);
        if (ring_ones(ring_history) >= RING_BLACK_CONFIRM_HITS)
        {
            ring_state = CAR_ELEM_RING_TURN;
            ring_state_frame = frame;
            ring_history = 0;
            ring_last_state = ring_state;
            ring_yaw_start_mdeg = state->imu_yaw_mdeg;   /* 陀螺仪积分基线 */
            state->sharp_turn = 1;
            *error = (int16)RING_TURN_BIAS;              /* 正=右转 */
            *valid = 1;
            ring_left_now = 0;
        }
        return;
    }

    /* ---------------- 入环打角：固定右偏20帧 ---------------- */
    if (ring_state == CAR_ELEM_RING_TURN)
    {
        if ((uint32)(frame - ring_state_frame) >= RING_TURN_FRAMES)
        {
            ring_state = CAR_ELEM_RING_INSIDE;
            ring_state_frame = frame;
            ring_history = 0;
            ring_normal_count = 0;
            ring_last_state = ring_state;
            return;
        }
        *error = (int16)RING_TURN_BIAS;
        *valid = 1;
        state->sharp_turn = 1;
        ring_left_now = 0;
        return;
    }

    /* ---------------- 环内：陀螺仪累计转角为主，视觉白夹角辅助 ---------------- */
    if (ring_state == CAR_ELEM_RING_INSIDE)
    {
        uint8 go_exit = 0;
        uint8 vis = 0;

        yaw_delta = state->imu_yaw_mdeg - ring_yaw_start_mdeg;
        if (yaw_delta < 0) yaw_delta = -yaw_delta;

        /* 主判据：陀螺仪累计总转角到达强制阈值，直接出环，不依赖视觉。 */
        if (yaw_delta >= RING_GYRO_EXIT_FORCE_MDEG)
            go_exit = 1;
        else if ((uint32)(frame - ring_state_frame) >= RING_INSIDE_MIN_FRAMES &&
                 yaw_delta >= RING_GYRO_EXIT_ASSIST_MDEG)
        {
            /* 辅助：仅在陀螺仪已累计足够角度后，白色夹角视觉可提前确认出环。 */
            if (*valid) vis = ring_white_angle_seen();
            ring_left_now = vis;
            ring_push(vis);
            if (ring_ones(ring_history) >= RING_EXIT_VISUAL_HITS)
                go_exit = 1;
        }
        else ring_history = 0;

        if (go_exit)
        {
            ring_state = CAR_ELEM_RING_EXIT;
            ring_state_frame = frame;
            ring_history = 0;
            ring_normal_count = 0;
            ring_last_state = ring_state;
            ring_left_now = 0;
        }
        return;
    }

    /* ---------------- 出环：右侧边界补线回直道 ---------------- */
    if (ring_state == CAR_ELEM_RING_EXIT)
    {
        int16 raw_error = *error;
        uint8 raw_valid = *valid;
        int16 guide_error;

        if (ring_exit_guide_error(&guide_error))
        {
            *error = guide_error;
            *valid = 1;
        }
        else
        {
            /* 没有可靠右锚点时，走原直道虚拟线，不用被开口拉偏的双边中线。 */
            *error = 0;
            *valid = 1;
        }

        if (raw_valid && magnitude(raw_error) <= RING_EXIT_RECOVER_ERROR)
            ++ring_normal_count;
        else
            ring_normal_count = 0;

        if (ring_normal_count >= RING_EXIT_RECOVER_FRAMES ||
            (uint32)(frame - ring_state_frame) >= RING_EXIT_MAX_FRAMES)
        {
            ring_state = 0;
            ring_done = 1;
            ring_history = 0;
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
    static const char *names[] = {"NONE", "CROSS", "R-WHITE", "R-TURN", "R-INSIDE", "R-EXIT"};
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
    ring_normal_count = 0; ring_last_state = 0; ring_left_now = 0; ring_white_lost = 0;
    ring_state_frame = 0; ring_start_tick = 0; ring_yaw_start_mdeg = 0;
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
            if (ring_state < CAR_ELEM_RING_TURN)
            {
                cross = camera_cross();
                state->track_element = cross ? CAR_ELEM_CROSS :
                                       (ring_state ? ring_state : CAR_ELEM_NONE);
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
