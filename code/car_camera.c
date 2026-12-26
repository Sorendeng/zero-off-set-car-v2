#include "car_modules.h"

/* 摄像头模块：白色赛道（44cm 宽，蓝色地面）逐行循迹 + 十字 / 环岛识别。
 *
 * 采集部分沿用逐飞 MT9V03X 库思路，并保留队友已有的 VSYNC 门控和独立快照：
 *   场同步中断只做 DMA 门控；主循环复制完整帧后再做识别，处理慢时主动跳帧。
 *
 * 与队友原版相比的改动（阈值全部在 board_config.h 的 CAR_TRACK_ 与 CAR_ELEM_ 宏中，需实车标定）：
 *   1. 扫描行加密到每 4 行一行，并上探到图像 1/3 高度，能更早看到元素；
 *   2. 单行白色段允许跨过几个像素的暗缝，抑制黑色固定胶带造成的假断裂；
 *   3. 每行自动学习“正常直道”的并集宽度/左右边线（滑动平均），元素判定用
 *      相对参考宽度的百分比，不写死像素宽度（换相机/改安装高度后仍有效）；
 *   4. 元素状态机：十字（直行通过）与左右环岛（入环偏向→环内循迹→对侧出口→出环恢复），
 *      带连续确认帧、超时、冷却、丢线复位等保护。
 *
 * 注意：环岛/十字的阈值均未实车验证；赛道宽 44cm 只作为标定记录，不直接参与运算，
 * 因为摄像头安装高度与俯仰角未标定，像素宽度只能靠上电学习得到。
 */

#if MT9V03X_W < 24 || MT9V03X_W > 752 || MT9V03X_H < 48 || MT9V03X_H > 480
#error Unsupported camera dimensions for this tracking algorithm
#endif
#if MT9V03X_IMAGE_SIZE > 65535
#error Camera image exceeds Seekfree DMA size limit
#endif

#define TRACK_ROW_STEP      (CAR_TRACK_ROW_STEP)
#define TRACK_ROW_BOTTOM    (CAR_TRACK_ROW_BOTTOM)
#define TRACK_ROW_TOP       (CAR_TRACK_ROW_TOP)
#define TRACK_ROW_COUNT     (((TRACK_ROW_BOTTOM - TRACK_ROW_TOP) / TRACK_ROW_STEP) + 1)
#define TRACK_ROI_LEFT      (CAR_TRACK_ROI_LEFT)
#define TRACK_ROI_RIGHT     (CAR_TRACK_ROI_RIGHT_EX)   /* exclusive */
#define TRACK_ROI_TOP       (CAR_TRACK_ROI_TOP)
#define TRACK_ROI_BOTTOM    (CAR_TRACK_ROI_BOTTOM_EX)  /* exclusive */

#if TRACK_ROW_COUNT < 4 || TRACK_ROW_STEP < 1
#error Invalid track scan row configuration
#endif
#if CAR_TRACK_MIN_WHITE_PX < 1 || CAR_TRACK_GAP_MERGE_PX < 0 || CAR_TRACK_UNION_GAP_PX < 0
#error Invalid track scan pixel threshold
#endif
#if CAR_TRACK_MIN_ROWS < 1 || CAR_TRACK_MIN_ROWS > TRACK_ROW_COUNT
#error Invalid CAR_TRACK_MIN_ROWS
#endif
#if CAR_TRACK_WIDE_PCT <= 100 || CAR_TRACK_WIDE_PCT > 400
#error CAR_TRACK_WIDE_PCT must be in (100, 400]
#endif
#if CAR_CROSS_WIDE_PCT < CAR_TRACK_WIDE_PCT || CAR_CROSS_WIDE_PCT > 400
#error CAR_CROSS_WIDE_PCT must be in [CAR_TRACK_WIDE_PCT, 400]
#endif
#if CAR_TRACK_EXPAND_PX < 0
#error CAR_TRACK_EXPAND_PX must be >= 0
#endif
#if TRACK_ROW_TOP < 0 || TRACK_ROW_BOTTOM >= MT9V03X_H || TRACK_ROW_BOTTOM <= TRACK_ROW_TOP
#error Track scan row range out of image
#endif
#if TRACK_ROI_LEFT < 0 || TRACK_ROI_RIGHT > MT9V03X_W || TRACK_ROI_TOP < 0 || TRACK_ROI_BOTTOM > MT9V03X_H
#error Track ROI out of image
#endif

#define TRACK_RUN_MAX       (6)    /* 单行最多记录的白色段数，超出按噪声忽略 */

typedef struct
{
    int16 left;        /* 赛道整体左边界(并集，含中央黑缝) */
    int16 right;       /* 赛道整体右边界(并集，含中央黑缝) */
    int16 union_left;  /* 选中段附近合并后的白色并集左边界(与left相同) */
    int16 union_right; /* 选中段附近合并后的白色并集右边界(与right相同) */
    uint8 valid;       /* 是否找到有效白色段（可用于求中线） */
    uint8 union_valid; /* 并集是否有效（用于元素识别） */
} camera_row_t;

/* 元素内部状态：环岛分入环偏向/环内/出环偏向三阶段 */
typedef enum
{
    ELEM_IDLE = 0,
    ELEM_CROSS,
    ELEM_RING_LEFT_ENTER,
    ELEM_RING_LEFT_INSIDE,
    ELEM_RING_LEFT_EXIT,
    ELEM_RING_RIGHT_ENTER,
    ELEM_RING_RIGHT_INSIDE,
    ELEM_RING_RIGHT_EXIT
} camera_elem_state_t;

/* 单帧元素线索：左右同时变宽 → 十字；仅一侧变宽 → 该侧为环岛入口 */
typedef struct
{
    uint8 wide_left;
    uint8 wide_right;
    uint8 wide_both;
} camera_clue_t;

static uint8 frame_snapshot[MT9V03X_H][MT9V03X_W];
static callback_function library_vsync;
static uint32 last_frame_tick;

static camera_row_t rows[TRACK_ROW_COUNT];
static int16 ref_left[TRACK_ROW_COUNT];   /* 正常直道学习到的并集左边界 */
static int16 ref_right[TRACK_ROW_COUNT];  /* 正常直道学习到的并集右边界 */
static uint8 ref_valid[TRACK_ROW_COUNT];
static uint16 learn_frames;               /* 学习期有效帧计数 */
static uint8 ref_ready;                   /* 参考边线学习完成，元素识别才开启 */

static camera_elem_state_t elem_state = ELEM_IDLE;
static uint16 elem_frames;                /* 当前状态已持续帧数 */
static uint16 elem_exit_frames;           /* 出口/退出特征连续帧数 */
static uint16 elem_confirm;               /* 候选元素连续确认帧数 */
static uint8 elem_candidate;              /* 正在确认的候选元素 */
static uint8 elem_confirm_type;           /* 候选元素的类型（去抖用） */
static uint16 elem_cooldown;              /* 元素结束后的屏蔽帧数 */
static uint8 lost_frames;                 /* 连续丢线帧数 */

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

/* 在一行内找白色段：
 *   - 阈值用整帧大津法(Otsu)算出的全局阈值（见 camera_otsu），像素 > 阈值判白；
 *   - 白色段之间允许跨过不超过 CAR_TRACK_GAP_MERGE_PX 的暗缝（黑色胶带）；
 *   - 取离上一行中线 seed 最近的白色段做循迹；
 *   - 把选中段附近的白色段并入“并集”，并集用于识别变宽（十字/环岛）。
 */
static uint8 otsu_threshold;   /* 最近一帧大津法阈值：pixel > threshold 判为白色赛道 */
static uint8 preview_lo = 0, preview_hi = 255; /* 自然灰阶映射用的ROI内2%/98%灰度端 */
static uint16 frame_hist[256]; /* 预览灰阶端与Otsu直方图共用；两者顺序执行，每次先 memset 重填 */

/* 大津法（Otsu）求整帧全局阈值：
 * 1) 统计整帧 0~255 灰度直方图；
 * 2) 依次把 t=0..255 当阈值，累计背景 wB 与灰度和 sumB，前景 = total-wB；
 * 3) 类间方差 = wB*wF*(meanB-meanF)^2，保留最大方差对应的 t；
 * 4) 全帧统一：pixel > t 为白色（赛道），否则为黑色（蓝色地面/阴影）。
 * 原来的逐行 min/max 中点阈值会被一行里的光斑和阴影拉偏，这里改为整帧一个阈值。
 */
/* 从原始ROI灰度直方图求2%/98%灰度端；在自然预览映射之前调用。 */
static void camera_preview_levels(void)
{
    uint32 total = (uint32)(TRACK_ROI_RIGHT - TRACK_ROI_LEFT) * (TRACK_ROI_BOTTOM - TRACK_ROI_TOP);
    uint32 acc = 0, tgt_lo = total * 2U / 100U, tgt_hi = total * 98U / 100U;
    int x, y, i;

    memset(frame_hist, 0, sizeof(frame_hist));
    for (y = TRACK_ROI_TOP; y < TRACK_ROI_BOTTOM; ++y)
    {
        const uint8 *line = frame_snapshot[y];
        for (x = TRACK_ROI_LEFT; x < TRACK_ROI_RIGHT; ++x) ++frame_hist[line[x]];
    }
    preview_lo = 0; preview_hi = 255;
    for (i = 0; i < 256; ++i) { acc += frame_hist[i]; if (acc >= tgt_lo) { preview_lo = (uint8)i; break; } }
    acc = 0;
    for (i = 0; i < 256; ++i) { acc += frame_hist[i]; if (acc >= tgt_hi) { preview_hi = (uint8)i; break; } }
}
static uint8 camera_otsu(void)
{
    uint32 total = (uint32)(TRACK_ROI_RIGHT - TRACK_ROI_LEFT) * (TRACK_ROI_BOTTOM - TRACK_ROI_TOP);
    uint32 sum_all = 0, sum_b = 0, w_b = 0;
    uint8 minv = 255, maxv = 0, first_t = 0, last_t = 0;
    float best_var = -1.0f;
    int x, y, t;

    memset(frame_hist, 0, sizeof(frame_hist));
    for (y = TRACK_ROI_TOP; y < TRACK_ROI_BOTTOM; ++y)
    {
        const uint8 *line = frame_snapshot[y];
        for (x = TRACK_ROI_LEFT; x < TRACK_ROI_RIGHT; ++x)
        {
            uint8 v = line[x];
            ++frame_hist[v];
            sum_all += v;
            if (v < minv) minv = v;
            if (v > maxv) maxv = v;
        }
    }
    if ((int)maxv - (int)minv < CAR_TRACK_MIN_CONTRAST)
    {
        otsu_threshold = 0;
        return 0;
    }

    for (t = 0; t < 255; ++t)        /* t=255 时前景为空，不参与比较 */
    {
        w_b += frame_hist[t];
        if (w_b == 0) continue;
        sum_b += (uint32)t * frame_hist[t];
        if (w_b >= total) break;      /* 全帧都在背景里，前景为空 */
        {
            float mean_b = (float)sum_b / (float)w_b;
            float mean_f = (float)(sum_all - sum_b) / (float)(total - w_b);
            float diff = mean_b - mean_f;
            float var = (float)w_b * (float)(total - w_b) * diff * diff;
            if (var > best_var)
            {
                best_var = var;
                first_t = (uint8)t;
                last_t = (uint8)t;
            }
            else if (var == best_var)
            {
                /* 直方图有空档/饱和时，多个相邻 t 的类间方差完全相等；
                 * 原来用 '>' 保留第一个最大值，会取到空档最左端(如 T=5)。
                 * 记录并列最大区间的右端，最后取区间中点作为阈值。 */
                last_t = (uint8)t;
            }
        }
    }
    if (best_var <= 0.0f)
    {
        otsu_threshold = 0;
        return 0;
    }
    otsu_threshold = (uint8)(((int)first_t + (int)last_t) / 2);
    return 1;
}
/* 自然灰阶变换：3x3 高斯去噪 + 线性灰阶映射，连续黑白灰层次。
 * 在识别之前调用，Otsu、逐行扫描和屏幕显示共用这张处理后的 frame_snapshot；
 * 不再像旧版那样“S曲线+锐化”只改显示。 */
static void camera_preview_natural(void)
{
    static uint8 prev_row[MT9V03X_W];
    static uint8 out_row[MT9V03X_W];
    int x, y;
    int lo = preview_lo, hi = preview_hi, span = hi - lo;
    if (!CAR_PREVIEW_NATURAL || span < 8) return;

    memcpy(prev_row, frame_snapshot[0], MT9V03X_W);
    for (y = 0; y < MT9V03X_H; ++y)
    {
        uint8 *cur = frame_snapshot[y];
        const uint8 *nxt = (y + 1 < MT9V03X_H) ? frame_snapshot[y + 1] : cur;
        for (x = 0; x < MT9V03X_W; ++x)
        {
            int xl = (x > 0) ? x - 1 : x;
            int xr = (x + 1 < MT9V03X_W) ? x + 1 : x;
            int sum = prev_row[xl] + 2 * prev_row[x] + prev_row[xr]
                    + 2 * (cur[xl] + 2 * cur[x] + cur[xr])
                    + nxt[xl] + 2 * nxt[x] + nxt[xr];
            int v = sum >> 4;                 /* 3x3 高斯 [1 2 1; 2 4 2; 1 2 1]/16 */
            if (v <= lo) v = 0;
            else if (v >= hi) v = 255;
            else v = (v - lo) * 255 / span;
            v = 16 + v * 223 / 255;           /* 16~239，不触顶不触底，保留灰阶 */
            out_row[x] = (uint8)v;
        }
        memcpy(prev_row, cur, MT9V03X_W);
        memcpy(cur, out_row, MT9V03X_W);
    }
}
/* Otsu 阈值之后把整帧变成纯白/纯黑二值图：屏幕所见即为逐行扫描用的 0/255 掩膜。 */
static void camera_binarize_preview(void)
{
    int x, y;
    for (y = 0; y < MT9V03X_H; ++y)
    {
        uint8 *line = frame_snapshot[y];
        for (x = 0; x < MT9V03X_W; ++x)
            line[x] = (uint8)(line[x] > otsu_threshold ? 255 : 0);
    }
}
static void camera_scan_row(int row, int16 seed, camera_row_t *out)
{
    const uint8 *line = frame_snapshot[row];
    int x, threshold = (int)otsu_threshold;
    int start, end, gap, width, center, distance;
    int best_start = -1, best_end = -1, best_distance = MT9V03X_W + 1;
    int16 run_start[TRACK_RUN_MAX], run_end[TRACK_RUN_MAX];
    int run_count = 0, i, changed;
    int union_start, union_end;

    out->valid = 0;
    out->union_valid = 0;
    out->left = 0;
    out->right = 0;
    out->union_left = 0;
    out->union_right = 0;

    x = TRACK_ROI_LEFT;
    while (x < TRACK_ROI_RIGHT && run_count < TRACK_RUN_MAX)
    {
        while (x < TRACK_ROI_RIGHT && line[x] <= threshold) ++x;
        if (x >= TRACK_ROI_RIGHT) break;

        start = x;
        end = x;
        while (x < TRACK_ROI_RIGHT)
        {
            if (line[x] > threshold)
            {
                end = x;
                ++x;
            }
            else
            {
                gap = 0;
                while ((x + gap) < TRACK_ROI_RIGHT && gap <= CAR_TRACK_GAP_MERGE_PX &&
                       line[x + gap] <= threshold)
                {
                    ++gap;
                }
                if (gap <= CAR_TRACK_GAP_MERGE_PX && (x + gap) < TRACK_ROI_RIGHT &&
                    line[x + gap] > threshold)
                {
                    x += gap;   /* 跨过胶带造成的暗缝 */
                }
                else
                {
                    break;
                }
            }
        }
        width = end - start + 1;
        if (width >= CAR_TRACK_MIN_WHITE_PX)
        {
            run_start[run_count] = (int16)start;
            run_end[run_count] = (int16)end;
            ++run_count;
        }
    }
    if (run_count == 0) return;

    for (i = 0; i < run_count; ++i)
    {
        center = (run_start[i] + run_end[i]) / 2;
        distance = center - seed;
        if (distance < 0) distance = -distance;
        if (distance < best_distance)
        {
            best_distance = distance;
            best_start = run_start[i];
            best_end = run_end[i];
        }
    }
    if (best_start < 0) return;

    out->left = (int16)best_start;
    out->right = (int16)best_end;
    out->valid = 1;

    /* 把选中白段附近(间距<=CAR_TRACK_UNION_GAP_PX)的白段并入并集：
     * 同一条白色赛道可能被中央黑线/胶带分成左右两半，整体边界应是并集的外边界。
     * 离赛道远的孤立白斑不并入；并集也继续供元素识别使用。 */
    union_start = best_start;
    union_end = best_end;
    changed = 1;
    while (changed)
    {
        changed = 0;
        for (i = 0; i < run_count; ++i)
        {
            if (run_end[i] < (union_start - CAR_TRACK_UNION_GAP_PX) ||
                run_start[i] > (union_end + CAR_TRACK_UNION_GAP_PX))
            {
                continue;
            }
            if (run_start[i] < union_start) { union_start = run_start[i]; changed = 1; }
            if (run_end[i] > union_end) { union_end = run_end[i]; changed = 1; }
        }
    }
    out->union_left = (int16)union_start;
    out->union_right = (int16)union_end;
    out->union_valid = 1;
    /* 中线用整条白色赛道的外边界中点：把中央黑线左右两半并入同一并集，
     * 不再只取离种子最近的一段白色(那只会是左半或右半，ERROR 会偏一侧)。 */
    out->left = out->union_left;
    out->right = out->union_right;
}

/* 从近到远逐行扫描；上一行中线作为下一行的搜索种子（与队友原版一致） */
static void camera_row_accept(int i, int16 *seed)
{
    int16 center, jump;
    if (!rows[i].valid) return;
    center = (int16)((rows[i].left + rows[i].right) / 2);
    jump = (int16)(center - *seed);
    if (jump < 0) jump = (int16)-jump;
    if (jump > CAR_TRACK_ROW_JUMP_MAX_PX)
    {
        rows[i].valid = 0;
        rows[i].union_valid = 0;
    }
    else
    {
        *seed = center;
    }
}

/* 以画面中央行为种子向上下扩展：先找中心行离画面中心最近的白段，
 * 再向上下逐行跟踪；避免底部反光或边缘白斑带偏中线。 */
static void camera_scan_rows(void)
{
    int i, mid, row;
    int16 seed = MT9V03X_W / 2;
    int16 middle_seed;

    memset(rows, 0, sizeof(rows));
    if (!camera_otsu()) return;
    if (CAR_PREVIEW_BINARY) camera_binarize_preview();   /* 屏幕与扫描共用同一二值掩膜 */

    mid = TRACK_ROW_COUNT / 2;
    row = TRACK_ROW_BOTTOM - mid * TRACK_ROW_STEP;
    camera_scan_row(row, seed, &rows[mid]);
    camera_row_accept(mid, &seed);
    middle_seed = seed;

    for (i = mid + 1; i < TRACK_ROW_COUNT; ++i)
    {
        row = TRACK_ROW_BOTTOM - i * TRACK_ROW_STEP;
        camera_scan_row(row, seed, &rows[i]);
        camera_row_accept(i, &seed);
    }

    seed = middle_seed;
    for (i = mid - 1; i >= 0; --i)
    {
        row = TRACK_ROW_BOTTOM - i * TRACK_ROW_STEP;
        camera_scan_row(row, seed, &rows[i]);
        camera_row_accept(i, &seed);
    }
}

/* 有效行中线求平均，再减图像中心得到转向误差（正=赛道偏右，需要向右转） */
/* 有效行中线排序后，去掉两端各 1/4 的离群行再求平均；避免个别行跳变拉动 ERROR */
static uint8 camera_line_error(int16 *error)
{
    int centers[TRACK_ROW_COUNT];
    int i, j, count = 0, sum = 0, drop;

    for (i = 0; i < TRACK_ROW_COUNT; ++i)
    {
        if (rows[i].valid)
        {
            centers[count++] = (rows[i].left + rows[i].right) / 2;
        }
    }
    if (count < CAR_TRACK_MIN_ROWS) return 0;

    for (i = 1; i < count; ++i)
    {
        int v = centers[i];
        j = i - 1;
        while (j >= 0 && centers[j] > v)
        {
            centers[j + 1] = centers[j];
            --j;
        }
        centers[j + 1] = v;
    }

    drop = count / 4;
    if (drop < 1) drop = 1;
    for (i = drop; i < count - drop; ++i) sum += centers[i];
    *error = (int16)((sum / (count - 2 * drop)) - (MT9V03X_W / 2));
    return 1;
}

/* 学习/更新每行正常直道参考边线；首次直接取当前值，之后做滑动平均 */
static void camera_learn_ref(void)
{
    int i;
    int16 delta;

    for (i = 0; i < TRACK_ROW_COUNT; ++i)
    {
        if (!rows[i].union_valid) continue;

        if (!ref_valid[i])
        {
            ref_left[i] = rows[i].union_left;
            ref_right[i] = rows[i].union_right;
            ref_valid[i] = 1;
        }
        else
        {
            delta = (int16)(rows[i].union_left - ref_left[i]);
            ref_left[i] = (int16)(ref_left[i] + delta / (1 << CAR_TRACK_REF_ALPHA_SHIFT));
            delta = (int16)(rows[i].union_right - ref_right[i]);
            ref_right[i] = (int16)(ref_right[i] + delta / (1 << CAR_TRACK_REF_ALPHA_SHIFT));
        }
    }
}

static uint8 camera_ref_count(void)
{
    int i;
    uint8 count = 0;

    for (i = 0; i < TRACK_ROW_COUNT; ++i)
    {
        if (ref_valid[i]) ++count;
    }
    return count;
}

/* 单帧元素线索：某行并集宽度达到参考宽度的 CAR_TRACK_WIDE_PCT% 后，
 * 再看左右边线相对参考外扩了多少，区分“双边变宽(十字)”和“单边变宽(环岛)”。
 */
static void camera_check_clue(camera_clue_t *clue)
{
    int i;
    int16 ref_width, width, dl, dr;
    uint8 left_expand, right_expand;

    memset(clue, 0, sizeof(*clue));
    for (i = 0; i < TRACK_ROW_COUNT; ++i)
    {
        if (!rows[i].union_valid || !ref_valid[i]) continue;

        ref_width = (int16)(ref_right[i] - ref_left[i] + 1);
        if (ref_width <= 0) continue;

        width = (int16)(rows[i].union_right - rows[i].union_left + 1);
        if (((int32)width * 100) < ((int32)ref_width * CAR_TRACK_WIDE_PCT)) continue;

        dl = (int16)(ref_left[i] - rows[i].union_left);    /* >0：左边界外扩 */
        dr = (int16)(rows[i].union_right - ref_right[i]);  /* >0：右边界外扩 */

        left_expand = (uint8)(dl >= CAR_TRACK_EXPAND_PX);
        right_expand = (uint8)(dr >= CAR_TRACK_EXPAND_PX);
        /* 白区贴到图像左右边缘说明已经扩出视野，也按该侧展开处理 */
        if (rows[i].union_left <= TRACK_ROI_LEFT + CAR_TRACK_EDGE_MARGIN) left_expand = 1;
        if (rows[i].union_right >= (TRACK_ROI_RIGHT - 1 - CAR_TRACK_EDGE_MARGIN)) right_expand = 1;

        /* 十字用更高的宽度门槛：双侧都外扩且宽度 >= CAR_CROSS_WIDE_PCT% 才算，
         * 防止弯道处赛道斜切画面造成的“透视变宽”被判成十字。 */
        if (left_expand && right_expand)
        {
            if (((int32)width * 100) >= ((int32)ref_width * CAR_CROSS_WIDE_PCT))
            {
                ++clue->wide_both;
            }
        }
        else if (left_expand) ++clue->wide_left;
        else if (right_expand) ++clue->wide_right;
    }
}

static void camera_enter_element(uint8 element)
{
    elem_frames = 0;
    elem_exit_frames = 0;
    if (element == CAR_ELEM_CROSS) elem_state = ELEM_CROSS;
    else if (element == CAR_ELEM_RING_LEFT) elem_state = ELEM_RING_LEFT_ENTER;
    else if (element == CAR_ELEM_RING_RIGHT) elem_state = ELEM_RING_RIGHT_ENTER;
    else elem_state = ELEM_IDLE;
}

/* 元素状态机：只会从 ELEM_IDLE 进入元素；每个阶段都有帧数上限/冷却保护 */
static void camera_element_update(const camera_clue_t *clue, uint8 track_valid)
{
    if (elem_cooldown > 0) --elem_cooldown;

    switch (elem_state)
    {
    case ELEM_IDLE:
        if (!CAR_ELEM_ENABLE || !ref_ready || !track_valid)
        {
            elem_candidate = CAR_ELEM_NONE;
            elem_confirm = 0;
            break;
        }
        if (elem_cooldown > 0)
        {
            elem_candidate = CAR_ELEM_NONE;
            elem_confirm = 0;
            break;
        }
        if (clue->wide_both >= CAR_CROSS_MIN_ROWS) elem_candidate = CAR_ELEM_CROSS;
        else if (clue->wide_left >= CAR_RING_MIN_ROWS) elem_candidate = CAR_ELEM_RING_LEFT;
        else if (clue->wide_right >= CAR_RING_MIN_ROWS) elem_candidate = CAR_ELEM_RING_RIGHT;
        else elem_candidate = CAR_ELEM_NONE;

        if (elem_candidate == CAR_ELEM_NONE)
        {
            elem_confirm = 0;
        }
        else
        {
            /* 同一元素连续出现若干帧才确认，抑制单帧噪声 */
            if (elem_candidate == elem_confirm_type && elem_confirm > 0)
            {
                ++elem_confirm;
            }
            else
            {
                elem_confirm_type = elem_candidate;
                elem_confirm = 1;
            }
            if (elem_confirm >= CAR_ELEM_CONFIRM_FRAMES)
            {
                camera_enter_element(elem_confirm_type);
                elem_confirm = 0;
                elem_candidate = CAR_ELEM_NONE;
            }
        }
        break;

    case ELEM_CROSS:
        ++elem_frames;
        if (clue->wide_both >= CAR_CROSS_MIN_ROWS) elem_exit_frames = 0;
        else ++elem_exit_frames;
        if (elem_frames >= CAR_CROSS_MAX_FRAMES ||
            (elem_frames >= CAR_CROSS_MIN_FRAMES && elem_exit_frames >= CAR_CROSS_EXIT_FRAMES))
        {
            elem_state = ELEM_IDLE;
            elem_cooldown = CAR_RING_COOLDOWN_FRAMES;
        }
        break;

    case ELEM_RING_LEFT_ENTER:
    case ELEM_RING_RIGHT_ENTER:
        ++elem_frames;
        if (elem_frames >= CAR_RING_ENTER_FRAMES)
        {
            elem_frames = 0;
            elem_exit_frames = 0;
            if (elem_state == ELEM_RING_LEFT_ENTER) elem_state = ELEM_RING_LEFT_INSIDE;
            else elem_state = ELEM_RING_RIGHT_INSIDE;
        }
        break;

    case ELEM_RING_LEFT_INSIDE:
    case ELEM_RING_RIGHT_INSIDE:
        ++elem_frames;
        /* 环内阶段：对侧出现出口变宽特征持续确认后进入出环；超时也强制出环 */
        if ((elem_state == ELEM_RING_LEFT_INSIDE && clue->wide_right >= CAR_RING_MIN_ROWS) ||
            (elem_state == ELEM_RING_RIGHT_INSIDE && clue->wide_left >= CAR_RING_MIN_ROWS))
        {
            ++elem_exit_frames;
        }
        else
        {
            elem_exit_frames = 0;
        }
        if ((elem_frames >= CAR_RING_INSIDE_MIN_FRAMES &&
             elem_exit_frames >= CAR_RING_EXIT_CONFIRM_FRAMES) ||
            elem_frames >= CAR_RING_INSIDE_MAX_FRAMES)
        {
            elem_frames = 0;
            elem_exit_frames = 0;
            if (elem_state == ELEM_RING_LEFT_INSIDE) elem_state = ELEM_RING_LEFT_EXIT;
            else elem_state = ELEM_RING_RIGHT_EXIT;
        }
        break;

    case ELEM_RING_LEFT_EXIT:
    case ELEM_RING_RIGHT_EXIT:
        ++elem_frames;
        if (elem_frames >= CAR_RING_EXIT_FRAMES)
        {
            elem_state = ELEM_IDLE;
            elem_cooldown = CAR_RING_COOLDOWN_FRAMES;
        }
        break;

    default:
        elem_state = ELEM_IDLE;
        break;
    }
}

static uint8 camera_public_element(void)
{
    switch (elem_state)
    {
    case ELEM_CROSS: return CAR_ELEM_CROSS;
    case ELEM_RING_LEFT_ENTER:
    case ELEM_RING_LEFT_INSIDE:
    case ELEM_RING_LEFT_EXIT: return CAR_ELEM_RING_LEFT;
    case ELEM_RING_RIGHT_ENTER:
    case ELEM_RING_RIGHT_INSIDE:
    case ELEM_RING_RIGHT_EXIT: return CAR_ELEM_RING_RIGHT;
    default: return CAR_ELEM_NONE;
    }
}

/* 按元素状态修改转向误差：
 * 十字直行（误差清零）；环岛入环向环岛一侧加偏差；出环向假设的对侧加偏差。
 * 注意：环岛“入环/出环”方向仅为按常见环岛布局的假设，必须实车核对。
 */
static int16 camera_element_error(int16 error)
{
    int32 value = (int32)error;

    switch (elem_state)
    {
    case ELEM_CROSS:
        value = 0;
        break;
    case ELEM_RING_LEFT_ENTER:
        value -= CAR_RING_ENTER_BIAS_PX;
        break;
    case ELEM_RING_RIGHT_ENTER:
        value += CAR_RING_ENTER_BIAS_PX;
        break;
    case ELEM_RING_LEFT_EXIT:
        value += CAR_RING_EXIT_BIAS_PX;
        break;
    case ELEM_RING_RIGHT_EXIT:
        value -= CAR_RING_EXIT_BIAS_PX;
        break;
    default:
        break;
    }
    if (value > (MT9V03X_W / 2)) value = MT9V03X_W / 2;
    if (value < -(MT9V03X_W / 2)) value = -(MT9V03X_W / 2);
    return (int16)value;
}

const char *car_camera_element_name(uint8 element)
{
    switch (element)
    {
    case CAR_ELEM_CROSS: return "CROSS";
    case CAR_ELEM_RING_LEFT: return "RING-L";
    case CAR_ELEM_RING_RIGHT: return "RING-R";
    default: return "NONE";
    }
}

void car_camera_init(car_state_t *state)
{
    state->camera_ok = 0;
    state->camera_frames = 0;
    state->good_frames = 0;
    state->frame_age = 0;
    state->track_error = 0;
    state->track_element = CAR_ELEM_NONE;
    state->otsu_threshold = 0;
    memset(frame_snapshot, 0, sizeof(frame_snapshot));
    memset(rows, 0, sizeof(rows));
    memset(ref_left, 0, sizeof(ref_left));
    memset(ref_right, 0, sizeof(ref_right));
    memset(ref_valid, 0, sizeof(ref_valid));
    learn_frames = 0;
    ref_ready = 0;
    elem_state = ELEM_IDLE;
    elem_frames = 0;
    elem_exit_frames = 0;
    elem_confirm = 0;
    elem_candidate = CAR_ELEM_NONE;
    elem_confirm_type = CAR_ELEM_NONE;
    elem_cooldown = 0;
    lost_frames = 0;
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
        camera_clue_t clue;
        uint8 valid;
        int16 error = 0;

        /* 标志为 1 时 DMA 已停止，VSYNC 门控阻止重启，复制快照不会被新帧覆盖 */
        memcpy(frame_snapshot, mt9v03x_image, sizeof(frame_snapshot));
        mt9v03x_finish_flag = 0;   /* 快照独立，允许下一次 VSYNC 启动 DMA */
        if (state->camera_frames < 0xFFFFFFFFU) ++state->camera_frames;

        camera_preview_levels();
        camera_preview_natural();
        camera_scan_rows();
        state->otsu_threshold = otsu_threshold;
        valid = camera_line_error(&error);
        memset(&clue, 0, sizeof(clue));

        if (!ref_ready)
        {
            /* 上电先用若干帧学习正常直道宽度，期间不识别元素 */
            if (valid)
            {
                camera_learn_ref();
                if (learn_frames < 0xFFFF) ++learn_frames;
            }
            if (learn_frames >= CAR_TRACK_LEARN_FRAMES &&
                camera_ref_count() >= CAR_TRACK_REF_MIN_ROWS)
            {
                ref_ready = 1;
            }
        }
        else
        {
            camera_check_clue(&clue);
            /* 只有本帧没有任何元素线索时才缓慢更新参考，防止元素处把参考带偏 */
            if (elem_state == ELEM_IDLE && elem_cooldown == 0 &&
                clue.wide_left == 0 && clue.wide_right == 0 && clue.wide_both == 0)
            {
                camera_learn_ref();
            }
        }

        camera_element_update(&clue, valid);

        if (valid)
        {
            error = camera_element_error(error);
            state->track_error = error;
            if (state->good_frames < 10) ++state->good_frames;
            lost_frames = 0;
        }
        else
        {
            /* 单帧丢线不立即停车：连续丢线达到阈值才清有效标志；
             * 期间保持最后有效转向，避免接缝/瞬时反光把行驶中的车停掉。 */
            if (lost_frames < 0xFF) ++lost_frames;
            if (lost_frames >= CAR_TRACK_LOST_STOP_FRAMES) state->good_frames = 0;
            /* 连续丢线后复位元素状态，防止卡在环岛/十字里永远不会退出 */
            if (lost_frames >= CAR_TRACK_LOST_RESET_FRAMES)
            {
                elem_state = ELEM_IDLE;
                elem_confirm = 0;
                elem_candidate = CAR_ELEM_NONE;
                elem_frames = 0;
                elem_exit_frames = 0;
            }
        }

        state->frame_age = 0;
        last_frame_tick = car_control_time();
    }

    if (!state->camera_ok || state->frame_age >= CAR_FRAME_TIMEOUT_MS / CAR_CONTROL_MS)
    {
        state->good_frames = 0;
    }
    state->track_element = camera_public_element();
}


/* 给屏幕画边界点用：返回本帧 ROI 内各行选中的左右边界（已做跳变过滤后的行） */
uint8 car_camera_row_count(void)
{
    return (uint8)TRACK_ROW_COUNT;
}
uint8 car_camera_row_edge(uint8 index, int16 *left, int16 *right, int16 *row_y)
{
    if (index >= TRACK_ROW_COUNT || !rows[index].valid) return 0;
    *left = rows[index].left;
    *right = rows[index].right;
    *row_y = (int16)(TRACK_ROW_BOTTOM - (int)index * TRACK_ROW_STEP);
    return 1;
}