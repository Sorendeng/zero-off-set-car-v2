#ifndef BOARD_CORE_PINS_H
#define BOARD_CORE_PINS_H
/* 核心板U3全部122个插针位置：来自用户主板原理图第1页。
 * BOARD_CORE_POS_xxx：核心板连接器上的物理位置，不能传给GPIO函数。
 * BOARD_GPIO_Pxx_x：逐飞gpio_pin_enum别名，可传给gpio_init等函数。
 * BOARD_ADC_Axx：逐飞ADC通道别名，可传给adc_init等函数。
 * 预留脚不批量设置为输出，也不统一配置上下拉；保持现有启动状态。
 * “未连接”仅描述所提供主板原理图，不保证核心板内部没有其他连接。
 * 后续接外设：先检查限制与占用，再在board_pins.h添加功能别名，
 * 最后在对应模块中调用逐飞初始化函数；不在引脚总表中执行初始化。
 * 此文件只定义，不初始化；GPIO/PWM/SPI等复用功能仍由对应库选择。
 * 电源/GND/ESR仅记录位置，不伪造为GPIO。不是芯片封装引脚编号。
 */
#include "../libraries/zf_driver/zf_driver_gpio.h"
#include "../libraries/zf_driver/zf_driver_adc.h"

#define BOARD_CORE_POS_GND_1        1   // GND：地线，不配置GPIO
#define BOARD_CORE_POS_VCC_2        2   // VCC：主板接VCC5V，不配置GPIO
#define BOARD_CORE_POS_GND_3        3   // GND：地线，不配置GPIO
#define BOARD_CORE_POS_VCC_4        4   // VCC：主板接VCC5V，不配置GPIO
#define BOARD_CORE_POS_A21          5   // A21：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A21             ADC1_CH5_A21 // 预留，当前不初始化
#define BOARD_CORE_POS_A20          6   // A20：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A20             ADC1_CH4_A20 // 预留，当前不初始化
#define BOARD_CORE_POS_A17          7   // A17：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A17             ADC1_CH1_A17 // 预留，当前不初始化
#define BOARD_CORE_POS_A16          8   // A16：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A16             ADC1_CH0_A16 // 预留，当前不初始化
#define BOARD_CORE_POS_A13          9   // A13：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A13             ADC0_CH13_A13 // 预留，当前不初始化
#define BOARD_CORE_POS_A12          10  // A12：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A12             ADC0_CH12_A12 // 预留，当前不初始化
#define BOARD_CORE_POS_A11          11  // A11：电池电压采样
#define BOARD_ADC_A11             ADC0_CH11_A11
#define BOARD_CORE_POS_A10          12  // A10：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A10             ADC0_CH10_A10 // 预留，当前不初始化
#define BOARD_CORE_POS_A8           13  // A8：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A8              ADC0_CH8_A8 // 预留，当前不初始化
#define BOARD_CORE_POS_A7           14  // A7：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A7              ADC0_CH7_A7 // 预留，当前不初始化
#define BOARD_CORE_POS_A6           15  // A6：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A6              ADC0_CH6_A6 // 预留，当前不初始化
#define BOARD_CORE_POS_A5           16  // A5：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A5              ADC0_CH5_A5 // 预留，当前不初始化
#define BOARD_CORE_POS_A4           17  // A4：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A4              ADC0_CH4_A4 // 预留，当前不初始化
#define BOARD_CORE_POS_A3           18  // A3：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A3              ADC0_CH3_A3 // 预留，当前不初始化
#define BOARD_CORE_POS_A2           19  // A2：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A2              ADC0_CH2_A2 // 预留，当前不初始化
#define BOARD_CORE_POS_A1           20  // A1：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A1              ADC0_CH1_A1 // 预留，当前不初始化
#define BOARD_CORE_POS_A0           21  // A0：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A0              ADC0_CH0_A0 // 预留，当前不初始化
#define BOARD_CORE_POS_P33_4        22  // 33.4：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P33_4          P33_4 // 预留，当前不初始化
#define BOARD_CORE_POS_P33_5        23  // 33.5：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P33_5          P33_5 // 预留，当前不初始化
#define BOARD_CORE_POS_P33_6        24  // 33.6：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P33_6          P33_6 // 预留，当前不初始化
#define BOARD_CORE_POS_P33_7        25  // 33.7：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P33_7          P33_7 // 预留，当前不初始化
#define BOARD_CORE_POS_P33_8        26  // 33.8：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P33_8          P33_8 // 预留，当前不初始化
#define BOARD_CORE_POS_P33_9        27  // 33.9：舵机
#define BOARD_GPIO_P33_9          P33_9
#define BOARD_CORE_POS_P33_10       28  // 33.10：蜂鸣器
#define BOARD_GPIO_P33_10         P33_10
#define BOARD_CORE_POS_P33_11       29  // 33.11：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P33_11         P33_11 // 预留，当前不初始化
#define BOARD_CORE_POS_P33_12       30  // 33.12：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P33_12         P33_12 // 预留，当前不初始化
#define BOARD_CORE_POS_P33_13       31  // 33.13：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P33_13         P33_13 // 预留，当前不初始化
#define BOARD_CORE_POS_P32_4        32  // 32.4：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P32_4          P32_4 // 预留，当前不初始化
#define BOARD_CORE_POS_P23_1        33  // 23.1：无线SPI复位
#define BOARD_GPIO_P23_1          P23_1
#define BOARD_CORE_POS_P22_0        34  // 22.0：无线SPI MOSI
#define BOARD_GPIO_P22_0          P22_0
#define BOARD_CORE_POS_P22_1        35  // 22.1：无线SPI MISO
#define BOARD_GPIO_P22_1          P22_1
#define BOARD_CORE_POS_P22_2        36  // 22.2：无线SPI CS
#define BOARD_GPIO_P22_2          P22_2
#define BOARD_CORE_POS_P22_3        37  // 22.3：无线SPI SCK
#define BOARD_GPIO_P22_3          P22_3
#define BOARD_CORE_POS_P21_2        38  // 21.2：电机2 PWM
#define BOARD_GPIO_P21_2          P21_2
#define BOARD_CORE_POS_P21_3        39  // 21.3：电机2方向
#define BOARD_GPIO_P21_3          P21_3
#define BOARD_CORE_POS_P21_4        40  // 21.4：电机1 PWM
#define BOARD_GPIO_P21_4          P21_4
#define BOARD_CORE_POS_P21_5        41  // 21.5：电机1方向
#define BOARD_GPIO_P21_5          P21_5
#define BOARD_CORE_POS_P21_6        42  // 21.6：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制；TC264DA不可用，按实际芯片核对
#define BOARD_GPIO_P21_6          P21_6 // 预留，当前不初始化
#define BOARD_CORE_POS_P21_7        43  // 21.7：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P21_7          P21_7 // 预留，当前不初始化
#define BOARD_CORE_POS_P20_0        44  // 20.0：编码器2方向
#define BOARD_GPIO_P20_0          P20_0
#define BOARD_CORE_POS_P20_2        45  // 20.2：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制；只能输入
#define BOARD_GPIO_P20_2          P20_2 // 预留，当前不初始化
#define BOARD_CORE_POS_P20_3        46  // 20.3：编码器2脉冲
#define BOARD_GPIO_P20_3          P20_3
#define BOARD_CORE_POS_ESR1         47  // ESR1：系统复位相关信号，不配置普通GPIO
#define BOARD_CORE_POS_ESR0         48  // ESR0：系统复位相关信号，不配置普通GPIO
#define BOARD_CORE_POS_P20_6        49  // 20.6：启动按键
#define BOARD_GPIO_P20_6          P20_6
#define BOARD_CORE_POS_P20_7        50  // 20.7：停止按键
#define BOARD_GPIO_P20_7          P20_7
#define BOARD_CORE_POS_P20_8        51  // 20.8：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P20_8          P20_8 // 预留，当前不初始化
#define BOARD_CORE_POS_P20_9        52  // 20.9：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P20_9          P20_9 // 预留，当前不初始化
#define BOARD_CORE_POS_P20_10       53  // 20.10：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P20_10         P20_10 // 预留，当前不初始化
#define BOARD_CORE_POS_P20_11       54  // 20.11：IMU SCK
#define BOARD_GPIO_P20_11         P20_11
#define BOARD_CORE_POS_P20_12       55  // 20.12：IMU MISO
#define BOARD_GPIO_P20_12         P20_12
#define BOARD_CORE_POS_P20_13       56  // 20.13：IMU CS
#define BOARD_GPIO_P20_13         P20_13
#define BOARD_CORE_POS_P20_14       57  // 20.14：IMU MOSI
#define BOARD_GPIO_P20_14         P20_14
#define BOARD_CORE_POS_P15_0        58  // 15.0：屏幕DC
#define BOARD_GPIO_P15_0          P15_0
#define BOARD_CORE_POS_P15_1        59  // 15.1：屏幕RST
#define BOARD_GPIO_P15_1          P15_1
#define BOARD_CORE_POS_P15_2        60  // 15.2：屏幕CS
#define BOARD_GPIO_P15_2          P15_2
#define BOARD_CORE_POS_P15_3        61  // 15.3：屏幕SCK
#define BOARD_GPIO_P15_3          P15_3
#define BOARD_CORE_POS_P15_4        62  // 15.4：屏幕背光
#define BOARD_GPIO_P15_4          P15_4
#define BOARD_CORE_POS_P15_5        63  // 15.5：屏幕MOSI
#define BOARD_GPIO_P15_5          P15_5
#define BOARD_CORE_POS_P15_6        64  // 15.6：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P15_6          P15_6 // 预留，当前不初始化
#define BOARD_CORE_POS_P15_7        65  // 15.7：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P15_7          P15_7 // 预留，当前不初始化
#define BOARD_CORE_POS_P15_8        66  // 15.8：无线SPI IRQ
#define BOARD_GPIO_P15_8          P15_8
#define BOARD_CORE_POS_P14_0        67  // 14.0：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P14_0          P14_0 // 预留，当前不初始化
#define BOARD_CORE_POS_P14_1        68  // 14.1：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P14_1          P14_1 // 预留，当前不初始化
#define BOARD_CORE_POS_P14_2        69  // 14.2：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制；启动相关脚
#define BOARD_GPIO_P14_2          P14_2 // 预留，当前不初始化
#define BOARD_CORE_POS_P14_3        70  // 14.3：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制；启动相关脚
#define BOARD_GPIO_P14_3          P14_3 // 预留，当前不初始化
#define BOARD_CORE_POS_P14_4        71  // 14.4：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制；启动相关脚
#define BOARD_GPIO_P14_4          P14_4 // 预留，当前不初始化
#define BOARD_CORE_POS_P14_5        72  // 14.5：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制；启动相关脚
#define BOARD_GPIO_P14_5          P14_5 // 预留，当前不初始化
#define BOARD_CORE_POS_P14_6        73  // 14.6：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制；启动相关脚
#define BOARD_GPIO_P14_6          P14_6 // 预留，当前不初始化
#define BOARD_CORE_POS_P13_0        74  // 13.0：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P13_0          P13_0 // 预留，当前不初始化
#define BOARD_CORE_POS_P13_1        75  // 13.1：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P13_1          P13_1 // 预留，当前不初始化
#define BOARD_CORE_POS_P13_2        76  // 13.2：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P13_2          P13_2 // 预留，当前不初始化
#define BOARD_CORE_POS_P13_3        77  // 13.3：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P13_3          P13_3 // 预留，当前不初始化
#define BOARD_CORE_POS_P11_2        78  // 11.2：按键3
#define BOARD_GPIO_P11_2          P11_2
#define BOARD_CORE_POS_P11_3        79  // 11.3：按键4
#define BOARD_GPIO_P11_3          P11_3
#define BOARD_CORE_POS_P11_6        80  // 11.6：无线UART复位
#define BOARD_GPIO_P11_6          P11_6
#define BOARD_CORE_POS_P11_9        81  // 11.9：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P11_9          P11_9 // 预留，当前不初始化
#define BOARD_CORE_POS_P11_10       82  // 11.10：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P11_10         P11_10 // 预留，当前不初始化
#define BOARD_CORE_POS_P11_11       83  // 11.11：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P11_11         P11_11 // 预留，当前不初始化
#define BOARD_CORE_POS_P11_12       84  // 11.12：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P11_12         P11_12 // 预留，当前不初始化
#define BOARD_CORE_POS_P10_1        85  // 10.1：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P10_1          P10_1 // 预留，当前不初始化
#define BOARD_CORE_POS_P10_2        86  // 10.2：无线UART RTS
#define BOARD_GPIO_P10_2          P10_2
#define BOARD_CORE_POS_P10_3        87  // 10.3：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P10_3          P10_3 // 预留，当前不初始化
#define BOARD_CORE_POS_P10_5        88  // 10.5：无线UART TX，启动相关脚
#define BOARD_GPIO_P10_5          P10_5
#define BOARD_CORE_POS_P10_6        89  // 10.6：无线UART RX，启动相关脚
#define BOARD_GPIO_P10_6          P10_6
#define BOARD_CORE_POS_P02_0        90  // 02.0：摄像头VSY
#define BOARD_GPIO_P02_0          P02_0
#define BOARD_CORE_POS_P02_1        91  // 02.1：摄像头PCLK
#define BOARD_GPIO_P02_1          P02_1
#define BOARD_CORE_POS_P02_2        92  // 02.2：摄像头配置TX
#define BOARD_GPIO_P02_2          P02_2
#define BOARD_CORE_POS_P02_3        93  // 02.3：摄像头配置RX
#define BOARD_GPIO_P02_3          P02_3
#define BOARD_CORE_POS_P02_4        94  // 02.4：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P02_4          P02_4 // 预留，当前不初始化
#define BOARD_CORE_POS_P02_5        95  // 02.5：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P02_5          P02_5 // 预留，当前不初始化
#define BOARD_CORE_POS_P02_6        96  // 02.6：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P02_6          P02_6 // 预留，当前不初始化
#define BOARD_CORE_POS_P02_7        97  // 02.7：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P02_7          P02_7 // 预留，当前不初始化
#define BOARD_CORE_POS_P02_8        98  // 02.8：编码器1脉冲
#define BOARD_GPIO_P02_8          P02_8
#define BOARD_CORE_POS_P00_0        99  // 00.0：摄像头D0
#define BOARD_GPIO_P00_0          P00_0
#define BOARD_CORE_POS_P00_1        100 // 00.1：摄像头D1
#define BOARD_GPIO_P00_1          P00_1
#define BOARD_CORE_POS_P00_2        101 // 00.2：摄像头D2
#define BOARD_GPIO_P00_2          P00_2
#define BOARD_CORE_POS_P00_3        102 // 00.3：摄像头D3
#define BOARD_GPIO_P00_3          P00_3
#define BOARD_CORE_POS_P00_4        103 // 00.4：摄像头D4
#define BOARD_GPIO_P00_4          P00_4
#define BOARD_CORE_POS_P00_5        104 // 00.5：摄像头D5
#define BOARD_GPIO_P00_5          P00_5
#define BOARD_CORE_POS_P00_6        105 // 00.6：摄像头D6
#define BOARD_GPIO_P00_6          P00_6
#define BOARD_CORE_POS_P00_7        106 // 00.7：摄像头D7
#define BOARD_GPIO_P00_7          P00_7
#define BOARD_CORE_POS_P00_8        107 // 00.8：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P00_8          P00_8 // 预留，当前不初始化
#define BOARD_CORE_POS_P00_9        108 // 00.9：编码器1方向
#define BOARD_GPIO_P00_9          P00_9
#define BOARD_CORE_POS_P00_12       109 // 00.12：预留：原理图未连接主板外设，仅定义、不初始化；使用前核对芯片限制
#define BOARD_GPIO_P00_12         P00_12 // 预留，当前不初始化
#define BOARD_CORE_POS_A49          110 // A49：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A49             ADC2_CH15_A49 // 预留，当前不初始化
#define BOARD_CORE_POS_A48          111 // A48：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A48             ADC2_CH14_A48 // 预留，当前不初始化
#define BOARD_CORE_POS_A47          112 // A47：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A47             ADC2_CH13_A47 // 预留，当前不初始化
#define BOARD_CORE_POS_A46          113 // A46：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A46             ADC2_CH12_A46 // 预留，当前不初始化
#define BOARD_CORE_POS_A45          114 // A45：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A45             ADC2_CH11_A45 // 预留，当前不初始化
#define BOARD_CORE_POS_A44          115 // A44：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A44             ADC2_CH10_A44 // 预留，当前不初始化
#define BOARD_CORE_POS_A39          116 // A39：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A39             ADC2_CH7_A39 // 预留，当前不初始化
#define BOARD_CORE_POS_A38          117 // A38：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A38             ADC2_CH6_A38 // 预留，当前不初始化
#define BOARD_CORE_POS_A37          118 // A37：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A37             ADC2_CH5_A37 // 预留，当前不初始化
#define BOARD_CORE_POS_A36          119 // A36：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A36             ADC2_CH4_A36 // 预留，当前不初始化
#define BOARD_CORE_POS_A35          120 // A35：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A35             ADC2_CH3_A35 // 预留，当前不初始化
#define BOARD_CORE_POS_A25          121 // A25：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A25             ADC1_CH9_A25 // 预留，当前不初始化
#define BOARD_CORE_POS_A24          122 // A24：预留：原理图未连接主板外设，仅定义、不初始化；可按需配置ADC
#define BOARD_ADC_A24             ADC1_CH8_A24 // 预留，当前不初始化

#endif
