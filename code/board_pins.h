#ifndef BOARD_PINS_H
#define BOARD_PINS_H
#include "board_core_pins.h"
#include "../libraries/zf_device/zf_device_imu660rb.h"
/* 板卡接口引脚总表：依据实际原理图连线，而非右侧通用参考表。
 * 来源：SCH_Schematic1_2026-12-02.pdf 与 SCH_Schematic1_驱动_2026-12-02.pdf，第1页。
 * 电机接口1/2脚为PWM1/PWM2，3/4脚GND，5/6脚DIR1/DIR2。
 * 这里只提供逐飞枚举/宏的语义别名，不重新实现任何驱动。
 * 单独包含本文件时也能解析其驱动接口类型。
 */
#include "../libraries/zf_driver/zf_driver_gpio.h"
#include "../libraries/zf_driver/zf_driver_pwm.h"
#include "../libraries/zf_driver/zf_driver_encoder.h"
#include "../libraries/zf_driver/zf_driver_adc.h"
#include "../libraries/zf_driver/zf_driver_uart.h"
#include "../libraries/zf_driver/zf_driver_spi.h"
#include "../libraries/zf_device/zf_device_ips200.h"
#include "../libraries/zf_device/zf_device_mt9v03x.h"
// 已按Gerber串联电阻网络复核：1脚经R37到P21.4，2脚经R35到P21.2，
// 5脚经R38到P21.5，6脚经R36到P21.3；对应驱动板EN1/EN2/PH1/PH2。
// 执行器：电机EN接PWM，PH接方向；不把PH当第二路PWM。
#define BOARD_MOTOR1_PWM ATOM0_CH2_P21_4
#define BOARD_MOTOR2_PWM ATOM0_CH0_P21_2
#define BOARD_MOTOR1_DIR P21_5
#define BOARD_MOTOR2_DIR P21_3
#define BOARD_SERVO_PWM ATOM1_CH1_P33_9
#define BOARD_START_KEY P20_6
#define BOARD_STOP_KEY P20_7
// 逐飞带方向编码器：初始化第一个信号参数是脉冲，第二个是方向。
// 主板编码器插座的物理脚号：1=GND，2=3.3V，3=脉冲，4=方向。
#define BOARD_ENCODER1 TIM4_ENCODER
#define BOARD_ENCODER1_PULSE TIM4_ENCODER_CH1_P02_8
#define BOARD_ENCODER1_DIR TIM4_ENCODER_CH2_P00_9
#define BOARD_ENCODER2 TIM6_ENCODER
#define BOARD_ENCODER2_PULSE TIM6_ENCODER_CH1_P20_3
#define BOARD_ENCODER2_DIR TIM6_ENCODER_CH2_P20_0
// 屏幕和摄像头引脚沿用zf_device驱动头文件，避免重复定义却未生效。
// IPS200：SCL15.3 SDA15.5 RST15.1 DC15.0 CS15.2 BL15.4。
// MT9V034：D0-D7=P00.0-P00.7 PCLK02.1 VSY02.0 TX02.2 RX02.3。


// 屏幕：直接引用逐飞IPS200宏；实际生效配置在zf_device_ips200.h。
#define BOARD_SCREEN_SPI IPS200_SPI
#define BOARD_SCREEN_SCK IPS200_SCL_PIN_SPI
#define BOARD_SCREEN_MOSI IPS200_SDA_PIN_SPI
#define BOARD_SCREEN_RST IPS200_RST_PIN_SPI
#define BOARD_SCREEN_DC IPS200_DC_PIN_SPI
#define BOARD_SCREEN_CS IPS200_CS_PIN_SPI
#define BOARD_SCREEN_BL IPS200_BLk_PIN_SPI
// 摄像头：直接引用MT9V03X驱动，数据口必须连续，不可任意分配。
#define BOARD_CAMERA_DATA MT9V03X_DATA_PIN
#define BOARD_CAMERA_PCLK MT9V03X_PCLK_PIN
#define BOARD_CAMERA_VSYNC MT9V03X_VSYNC_PIN
#define BOARD_CAMERA_UART MT9V03X_COF_UART
#define BOARD_CAMERA_TX MT9V03X_COF_UART_RX // MCU发往摄像头RX，P02.2
#define BOARD_CAMERA_RX MT9V03X_COF_UART_TX // MCU接收摄像头TX，P02.3
// 其余两个实体按键：目前仅定义，不启动业务。
#define BOARD_KEY3 P11_2
#define BOARD_KEY4 P11_3
// 蜂鸣器按实际电路接P33.10；右侧参考引脚表写11.11，与实际电路不一致。
#define BOARD_BUZZER P33_10
#define BOARD_BATTERY_ADC ADC0_CH11_A11
// 电压采样：R2=39k，R3=10k，理论还原系数4.9；ADC参考电压需实测确认。
#define BOARD_BATTERY_DIVIDER 4.9f
// IMU660RB六轴SPI接口：复用逐飞库引脚宏，已接入初始化和轮询诊断。
#define BOARD_IMU_SPI IMU660RB_SPI
#define BOARD_IMU_SCK IMU660RB_SPC_PIN
#define BOARD_IMU_MOSI IMU660RB_SDI_PIN
#define BOARD_IMU_MISO IMU660RB_SDO_PIN
#define BOARD_IMU_CS IMU660RB_CS_PIN
// 实际IMU接口未连接INT，不使用右侧参考表中的15.4，避免与屏幕背光冲突。
// 无线SPI接口：可复用逐飞SPI/WiFi驱动，模块型号确认后再初始化。
#define BOARD_RADIO_SPI SPI_3
#define BOARD_RADIO_SCK SPI3_SCLK_P22_3
#define BOARD_RADIO_MOSI SPI3_MOSI_P22_0
#define BOARD_RADIO_MISO SPI3_MISO_P22_1
#define BOARD_RADIO_CS P22_2
#define BOARD_RADIO_RST P23_1
#define BOARD_RADIO_IRQ P15_8
// 无线串口接口：P10.5/P10.6也是启动相关引脚，外设电平需注意。
#define BOARD_RADIO_UART UART_2
#define BOARD_RADIO_TX UART2_TX_P10_5
#define BOARD_RADIO_RX UART2_RX_P10_6
#define BOARD_RADIO_RTS P10_2
#define BOARD_RADIO_UART_RST P11_6
/* 预留引脚接入规则：
 * 1. 只有实际接上外设后，才在本文件添加按功能命名的别名。
 * 2. 确认所选脚没有被屏幕、摄像头、电机等接口占用，并核对电气限制。
 * 3. 在对应外设模块中调用逐飞库初始化，不在本头文件执行初始化。
 * 示例仅作说明，下面没有启用新的引脚或功能：
 *   #define BOARD_EXTRA_KEY BOARD_GPIO_P33_4
 *   gpio_init(BOARD_EXTRA_KEY, GPI, 1, GPI_PULL_UP);
 * 此示例假设按键另一端接GND；实际接线不同则输入模式也需调整。
 * IMU已启用诊断；无线接口虽未启用业务也已有接线，均不能当作空闲脚。
 */
// 核心板空闲引脚直接使用逐飞gpio_pin_enum中的Pxx_x，不另造一套编号。
// 电源指示灯均接电源轨，不是可编程GPIO。供电/GND/未连接脚不定义为输出。

#endif
