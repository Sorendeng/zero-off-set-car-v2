#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H
/* 原理图唯一引脚表：主板V1.0 + DRV8701E双驱动板。
 * 已确认接口接线；正反方向、舵机中位、车速参数仍需实车校准。
 * 默认屏幕自检，禁止电机；不自动启用原理图上的所有接口。
 */
// 本次烧录配置：进入摄像头循迹模式并允许按启动键发车。
// 首次上电请架空车轮确认电机/舵机/编码器方向；若要纯屏幕自检，把 CAR_SCREEN_TEST 改回 1。
#define CAR_SCREEN_TEST        0
#define CAR_DRIVE_ENABLE       1   // 总使能：0 禁止电机转动；1 才允许按启动键运行
#define CAR_ROUNDABOUT_ENABLE  1   // 环岛识别/状态机总开关：1=启用新右环岛状态机
#define CAR_MOTOR1_FORWARD     0   // 电机1前进时方向引脚的电平，需实车确认
#define CAR_MOTOR2_FORWARD     1   // 电机2前进电平；镜像安装可能与电机1相反
#define CAR_SERVO_CENTER_US    1520 // 舵机回中脉宽，单位微秒；S-U400标称中位，机械回中仍需校准
#define CAR_SERVO_LIMIT_US     170  // 原200us的85%（最大转角缩至85%），限制转向幅度
#define CAR_SERVO_SIGN         -1    // 纠偏方向：若转向反了，在1与-1之间切换
// Futaba S-U400：规格标称脉宽920/1520/2120us，支持周期3～30ms。
// 保留50Hz(20ms)，不使用S.BUS。机械连杆限位由CENTER/LIMIT进一步收窄。
#define CAR_SERVO_HZ           50
#define CAR_SERVO_MIN_US       920
#define CAR_SERVO_MAX_US       2120
#define CAR_SERVO_STEP_US      20 // max pulse change per 10 ms (us)
#define CAR_SERVO_KD           0  // 按相邻有效图像计算的D项，初始关闭，需实车整定
#define CAR_SERVO_KP           5 // us per pixel

/* 速度单位统一为“编码器计数/10ms”，不假定1024线对应车轮一圈。
 * 以下为保守调试初值，非已验证参数；先确认两轮前进计数为正。
 */
#define CAR_CONTROL_MS        10
#define CAR_ENCODER1_SIGN     1
#define CAR_ENCODER2_SIGN     1
#define CAR_TARGET_COUNTS     175
#define CAR_TURN_COUNTS       135
#define CAR_SHARP_COUNTS      110
#define CAR_ROUNDABOUT_COUNTS 80 // 环岛内目标速度: 编码器计数/10ms（新状态机）
#define CAR_START_FORCE_SPEED_COUNTS 65 // 启动后强制速度目标（编码器计数/10ms）
#define CAR_START_FORCE_SPEED_MS 10000U // 原「启动后10s强制速度」窗口参数
#define CAR_START_FORCE_SPEED_ENABLE 0 // 启动后强制速度覆盖：0=关闭，所有时候按正常速度选择
#define CAR_START_SPEED_LIMIT_ENABLE 1 // 启动后0~5s速度上限开关
#define CAR_START_SPEED_LIMIT_COUNTS 100 // 启动后5s内最高目标速度（min，不是抬速）
#define CAR_START_SPEED_LIMIT_MS 5000U // 启动后0~5s速度上限窗口
#define CAR_SPEED_KP          8.0f
#define CAR_SPEED_KI          1.0f
#define CAR_SPEED_KD          0.0f
#define CAR_DUTY_LIMIT        3000 // 低速测试值30%；驱动板修复后先低速验证，再按实车逐步提高
#define CAR_START_DUTY        2000 // 启动瞬间强制占空比(20%)，低速起转；必须<=CAR_DUTY_LIMIT
#define CAR_START_MS          500  // 启动瞬间持续500ms；后轮架空确认方向和电流
#define CAR_FRAME_TIMEOUT_MS  150
#define CAR_MAIN_TIMEOUT_MS   300
#define CAR_STALL_MS          2000 // 2s：给从零起步的控制足够时间；起转后若仍无反馈即停
#define CAR_LEFT_STALL_PROTECT 0    // 左轮编码器已损坏：0=关闭左轮无反馈停车；右轮保护不受影响
#define CAR_USE_SPEED2_FEEDBACK 1   // 左轮编码器损坏：两个轮子的速度环都改用speed2(编码器2)反馈
// 在编译期拒绝明显不合法的配置，避免错误的计数符号或PWM限幅。
#if (CAR_ENCODER1_SIGN != 1 && CAR_ENCODER1_SIGN != -1) || (CAR_ENCODER2_SIGN != 1 && CAR_ENCODER2_SIGN != -1)
#error Encoder signs must be +1 or -1
#endif
#if CAR_DUTY_LIMIT < 0 || CAR_DUTY_LIMIT > 10000 || CAR_TARGET_COUNTS <= 0 || CAR_SHARP_COUNTS <= 0 || CAR_SHARP_COUNTS >= CAR_TURN_COUNTS || CAR_TURN_COUNTS >= CAR_TARGET_COUNTS
#error Invalid motor duty limit or target counts
#endif
#if CAR_ROUNDABOUT_COUNTS <= 0 || CAR_ROUNDABOUT_COUNTS > CAR_TARGET_COUNTS
#error Invalid roundabout target speed
#endif
#if CAR_START_DUTY < 0 || CAR_START_DUTY > CAR_DUTY_LIMIT || CAR_START_MS < 0
#error Invalid motor start kick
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
