#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H
/* 原理图唯一引脚表：主板V1.0 + DRV8701E双驱动板。
 * 已确认接口接线；正反方向、舵机中位、车速参数仍需实车校准。
 * 默认屏幕自检，禁止电机；不自动启用原理图上的所有接口。
 */
// 本次烧录配置：进入摄像头循迹模式并允许按启动键发车。
// 首次上电请架空车轮确认电机/舵机/编码器方向；若要纯屏幕自检，把 CAR_SCREEN_TEST 改回 1。
#define CAR_SCREEN_TEST        0
#define CAR_PREVIEW_NATURAL     1   // 1=自然灰阶预处理(3x3去噪+线性映射16~239), 识别与显示共用
#define CAR_PREVIEW_BINARY      1   // 1=Otsu阈值后整帧二值化(白255/黑0,与扫描同一掩膜); 逻辑不变
#define CAR_PREVIEW_OVERLAY     1   // 0=不显示调试叠加, 1=显示绿色ROI框/黄色边界点/白中心线/红ERROR线
#define CAR_DRIVE_ENABLE       1   // 总使能：0 禁止电机转动；1 才允许按启动键运行
#define CAR_MOTOR1_FORWARD     1   // 电机1前进时方向引脚的电平，需实车确认
#define CAR_MOTOR2_FORWARD     0   // 电机2前进电平；镜像安装可能与电机1相反
#define CAR_SERVO_CENTER_US    1520 // 舵机回中脉宽，单位微秒；S-U400标称中位，机械回中仍需校准
#define CAR_SERVO_LIMIT_US     200  // 相对中位最多偏移200微秒，限制转向幅度
#define CAR_SERVO_SIGN         1    // 纠偏方向：若转向反了，在1与-1之间切换
// Futaba S-U400：规格标称脉宽920/1520/2120us，支持周期3～30ms。
// 保留50Hz(20ms)，不使用S.BUS。机械连杆限位由CENTER/LIMIT进一步收窄。
#define CAR_SERVO_HZ           50
#define CAR_SERVO_MIN_US       920
#define CAR_SERVO_MAX_US       2120
#define CAR_SERVO_STEP_US      10 // 每10ms最多变化10us；软件限速，不是实测舵机速度
#define CAR_SERVO_KD           0  // 按相邻有效图像计算的D项，初始关闭，需实车整定
#define CAR_SERVO_KP           2    // 比例系数：偏差每增加1像素，脉宽变化2微秒

/* 速度单位统一为“编码器计数/10ms”，不假定1024线对应车轮一圈。
 * 以下为保守调试初值，非已验证参数；先确认两轮前进计数为正。
 */
#define CAR_CONTROL_MS        10
/* 2026-12-17 实车确认：前进时两路 SPEED 为负，因此两路计数符号取反 */
#define CAR_ENCODER1_SIGN    -1
#define CAR_ENCODER2_SIGN    1
#define CAR_TARGET_COUNTS     20
#define CAR_SPEED_KP          8.0f
#define CAR_SPEED_KI          1.0f
#define CAR_SPEED_KD          0.0f
#define CAR_DUTY_LIMIT        7000 // PWM量程10000，最多70%，不自动倒转制动
#define CAR_FRAME_TIMEOUT_MS  150
#define CAR_MAIN_TIMEOUT_MS   300
#define CAR_STALL_MS          2000 // 堵转保护；调车阶段放宽
#define CAR_ENCODER_REVERSE_MS 150   // 连续多少ms测到负速度才判反向；单拍抖动不立即停
#define CAR_START_BOOST_DUTY   2500 // 起步拉载初始占空比；逐阶加力直到两轮都转起来
#define CAR_START_BOOST_MS     200 // 起步拉载每阶保持时间(ms)
#define CAR_START_BOOST_STEP   600 // 每阶增加占空比；两轮都转起来前逐阶加力
#define CAR_START_RELEASE_INTEGRAL_MAX 600 // 交回速度环时积分上限，避免把起步25%占空比变成巨大积分导致超速
#define CAR_START_RELEASE_COUNTS 4 // 两轮速度均>=此值后交回速度环PID(带无扰积分交接)

/* ---------------- 摄像头循迹与赛道元素参数（白色赛道 44cm 宽） ----------------
 * 赛道实测宽度 44cm（白路、蓝色地面、无中心线；黑色细条是固定胶带）。
 * 摄像头高度/俯仰角未标定，因此不写死像素宽度：程序先用若干帧学习每一行的
 * 参考边线，再按“相对参考宽度的百分比”判断变宽。
 * 以下全部是初步值，必须按实车图像调整。
 */
#define CAR_TRACK_WIDTH_CM            44  // 实测赛道宽度(cm)，换相机/镜头后需重新确认
/* 识别ROI：原画面188×120的中央164×103=16892px，占16,892/22,560=74.9%≈3/4面积 */
#define CAR_TRACK_ROI_WIDTH_PX       164  // 中央ROI宽(px)
#define CAR_TRACK_ROI_HEIGHT_PX      103  // 中央ROI高(px)
#define CAR_TRACK_ROI_LEFT           ((MT9V03X_W - CAR_TRACK_ROI_WIDTH_PX) / 2)
#define CAR_TRACK_ROI_RIGHT_EX       (CAR_TRACK_ROI_LEFT + CAR_TRACK_ROI_WIDTH_PX)
#define CAR_TRACK_ROI_TOP            ((MT9V03X_H - CAR_TRACK_ROI_HEIGHT_PX) / 2)
#define CAR_TRACK_ROI_BOTTOM_EX      (CAR_TRACK_ROI_TOP + CAR_TRACK_ROI_HEIGHT_PX)
#define CAR_TRACK_ROW_STEP            4   // 行采样步长(px)
#define CAR_TRACK_ROW_TOP             (CAR_TRACK_ROI_TOP)   // ROI上沿(中央3/4面积)
#define CAR_TRACK_ROW_BOTTOM          (CAR_TRACK_ROI_BOTTOM_EX - 1)   // ROI下沿
#define CAR_TRACK_MIN_CONTRAST        35  // 整帧最大灰度差低于此值视为无对比度，不做Otsu分割
#define CAR_TRACK_MIN_WHITE_PX        8   // 白色段最小宽度(px)，过小按噪声丢弃
#define CAR_TRACK_MIN_ROWS            3   // 至少多少行有效才输出赛道中线
#define CAR_TRACK_GAP_MERGE_PX        3   // 单行内允许跨过的暗缝宽度(px)，对应黑色胶带
#define CAR_TRACK_UNION_GAP_PX        16  // 中线/元素：相邻白段并成同一白色赛道的最大间距(px)，给中央黑线留余量
#define CAR_TRACK_EDGE_MARGIN         2   // 白区贴到图像左右边界的判定余量(px)
#define CAR_TRACK_LEARN_FRAMES        10  // 上电先学习多少帧正常宽度，再开启元素识别
#define CAR_TRACK_ROW_JUMP_MAX_PX     40  // 相邻扫描行中线跳变超过此值判为错误分支
#define CAR_TRACK_REF_MIN_ROWS        8   // 参考边线至少覆盖多少行才开启元素识别
#define CAR_TRACK_REF_ALPHA_SHIFT     3   // 参考更新滑动平均：新值权重 1/(1<<shift)
#define CAR_TRACK_LOST_RESET_FRAMES   5   // 连续丢线多少帧后复位元素状态机
#define CAR_TRACK_LOST_STOP_FRAMES    5   // 连续丢线多少帧才判定无效停车；之前保持最后有效转向

/* 元素识别（十字 / 环岛），全部为实车调试初值。 */
#define CAR_ELEM_ENABLE               0   // 0 关闭元素识别（只做普通循迹）
#define CAR_ELEM_CONFIRM_FRAMES       2   // 同一元素连续出现多少帧才确认
#define CAR_TRACK_WIDE_PCT            140 // 并集宽度 >= 参考宽度的百分比才算“变宽”
#define CAR_CROSS_WIDE_PCT            170 // 十字要求更宽（>=170%），避免急弯透视变宽误判
#define CAR_TRACK_EXPAND_PX           6   // 边线相对参考外扩多少像素才算该侧展开
#define CAR_CROSS_MIN_ROWS            3   // 十字：左右同时展开的行数阈值
#define CAR_CROSS_MIN_FRAMES          3   // 十字状态最短保持帧数
#define CAR_CROSS_EXIT_FRAMES         2   // 连续多少帧不再“双边变宽”才退出十字
#define CAR_CROSS_MAX_FRAMES          200 // 十字状态最长保持帧数（超时退出）
#define CAR_RING_MIN_ROWS             2   // 环岛：单侧展开行数阈值
#define CAR_RING_ENTER_FRAMES         15  // 入环偏向持续帧数
#define CAR_RING_INSIDE_MIN_FRAMES    20  // 环内最少帧数，早于此不判出口
#define CAR_RING_INSIDE_MAX_FRAMES    600 // 环内最长帧数（超时强制出环）
#define CAR_RING_EXIT_CONFIRM_FRAMES  3   // 对侧“出口变宽”连续确认帧数
#define CAR_RING_EXIT_FRAMES          12  // 出环偏向持续帧数
#define CAR_RING_COOLDOWN_FRAMES      80  // 出环/十字后屏蔽元素识别的帧数
#define CAR_RING_ENTER_BIAS_PX        30  // 入环时附加的转向偏差（像素误差单位）
#define CAR_RING_EXIT_BIAS_PX         30  // 出环时附加的转向偏差（像素误差单位）

// 在编译期拒绝明显不合法的配置，避免错误的计数符号或PWM限幅。
#if (CAR_ENCODER1_SIGN != 1 && CAR_ENCODER1_SIGN != -1) || (CAR_ENCODER2_SIGN != 1 && CAR_ENCODER2_SIGN != -1)
#error Encoder signs must be +1 or -1
#endif
#if CAR_DUTY_LIMIT < 0 || CAR_DUTY_LIMIT > 10000 || CAR_TARGET_COUNTS <= 0
#error Invalid motor duty limit or target counts
#endif
#if CAR_CONTROL_MS != 10
#error PID gains and timing require a 10ms control period
#endif
#if CAR_SERVO_CENTER_US - CAR_SERVO_LIMIT_US < CAR_SERVO_MIN_US || CAR_SERVO_CENTER_US + CAR_SERVO_LIMIT_US > CAR_SERVO_MAX_US
#error Servo mechanical limits exceed the configured S-U400 pulse range
#endif

#if CAR_SERVO_HZ < 34 || CAR_SERVO_HZ > 333 || CAR_SERVO_STEP_US <= 0 || CAR_SERVO_LIMIT_US < 0
#error Invalid S-U400 frequency or mechanical range/slew setting
#endif
#if CAR_SERVO_SIGN != 1 && CAR_SERVO_SIGN != -1
#error Servo sign must be +1 or -1
#endif

#include "board_pins.h"

#endif
