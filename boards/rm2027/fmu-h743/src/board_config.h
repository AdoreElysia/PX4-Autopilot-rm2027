/****************************************************************************
 *
 *   Copyright (c) 2021 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file board_config.h
 *
 * Board internal definitions
 */

#pragma once

/****************************************************************************************************
 * Included Files
 ****************************************************************************************************/

#include <px4_platform_common/px4_config.h>
#include <nuttx/compiler.h>
#include <stdint.h>

#include <stm32_gpio.h>

/****************************************************************************************************
 * Definitions
 ****************************************************************************************************/

/* ★ 参数存储：片内 flash 最后一个 128K 扇区
 *
 * 本板无 SD 卡、无 USB：参数没有别的落盘方式。不开这个 ⇒ 每次上电参数全丢、
 * 标定白做（加计/陀螺零偏、磁罗盘、RC 校准全部每次重新来）。
 *
 * 配套关系（三处必须一致，改一处就要改另外两处）：
 *   script.ld:      FLASH ORIGIN=0x08000000 LENGTH=1920K  （0x08000000~0x081DFFFF）
 *   src/init.c:     params_sector_map = {15, 128*1024, 0x081E0000}
 *   board_config.h: FLASH_BASED_PARAMS（本行）
 *
 *   扇区 15 = 0x081E0000~0x081FFFFF = 128K → 正好接在 app 区之后，
 *   到 2MB flash 末尾为止，不重叠也不浪费。
 *
 * ⚠ script.ld 的 LENGTH 就是「不许越界」的硬约束：app 一旦超过 1920K，
 *   链接器会直接报错（region FLASH overflowed），不会静默踩到参数区。
 *
 * ⚠ 本 commit 去掉 bootloader 后，ORIGIN 从 0x08020000 变成 0x08000000、
 *   LENGTH 从 1792K 变成 1920K，所以上面的数字跟着更新；
 *   params_sector_map 不变（扇区 15 始终在 app 区之外）。
 *   若将来恢复 bootloader，同步改成 ORIGIN=0x08020000 / LENGTH=1792K。
 */
#define FLASH_BASED_PARAMS


/* LEDs are driven with push open drain to support Anode to 5V or 3.3V */

#define GPIO_nLED_BLUE          /* PE3 */  (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_50MHz|GPIO_OUTPUT_SET|GPIO_PORTE|GPIO_PIN3)
#define GPIO_nLED_GREEN         /* PE4 */  (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_50MHz|GPIO_OUTPUT_SET|GPIO_PORTE|GPIO_PIN4)

#define BOARD_HAS_CONTROL_STATUS_LEDS   1
#define BOARD_ARMED_STATE_LED           1 // Green LED
#define BOARD_OVERLOAD_LED              0 // Blue LED


/*
 * ADC channels
 *
 * These are the channel numbers of the ADCs of the microcontroller that
 * can be used by the Px4 Firmware in the adc driver
 */

/* ADC defines to be used in sensors.cpp to read from a particular channel */
#define ADC1_CH(n)                  (n)

/* Define GPIO pins used as ADC N.B. Channel numbers must match below  */
/* ★ 本板只有两路 ADC 引脚（模板 matek 有 6 路）
 *
 *   PC4 = ADC12_INP4   ← 电池电压（VIN 分压 R32=47K / R33=4.7K）
 *   PC5 = ADC12_INP8   ← ⚠ 空通道：网表里只连到 MCU，没有采样电阻
 *                         （占位用，见下方 CURRENT_CHANNEL 的说明）
 *
 *   ⚠ 这里的顺序必须与下面 ADC_CHANNELS 的通道号逻辑一致：
 *     ADC_CHANNELS 是位掩码 (1<<CH)，而本数组是引脚列表。
 *     PX4 的 board_adc 驱动按数组顺序配置引脚，按位掩码读通道。
 *     两者必须描述同一组物理引脚，否则读到的通道会错位。
 */
#define PX4_ADC_GPIO  \
	/* PC5  */  GPIO_ADC12_INP8, \
	/* PC4  */  GPIO_ADC12_INP4

/* Define Channel numbers must match above GPIO pin IN(n)*/
/* ★ 本板两路 ADC：电池电压 + 电流采样。
 *
 *   电压：VIN → R32 47K → PC4/ADC1_IN4 → R33 4.7K → GND
 *         分压比 = (47 + 4.7) / 4.7 = 11
 *   电流：PC5 = ADC2_IN8（2026-11-28 新板才接上；旧板 PC1 是占位）。
 *
 *   ⚠ CURRENT 通道（PC5）在本板【没有采样硬件】：
 *     ProDoc_FMU_2_2026-11-28 网表反查，ADC2_IN8(PC5) 只连到 U1.33（MCU 自己），
 *     没有分流电阻、没有霍尔、没有任何电流检测电路。
 *     这个通道采到的只是悬空引脚的随机噪声。
 *
 *   ⇒ rc.board_defaults 里设了 param set BAT1_A_PER_V 0，
 *     噪声 × 0 = 0，电流恒为 0，不会给 EKF/commander 假数据。
 *
 *   ⚠ 通道【保留】而不删掉的理由：
 *     将来若加电流采样硬件，只需改 BAT1_A_PER_V 和这里的引脚，
 *     不必再动 ADC_CHANNELS 的位掩码 / PX4_ADC_GPIO 的数组长度（两者必须一致，
 *     删一个就要同步改另一个，很容易漏）。
 */
#define ADC_BATTERY_VOLTAGE_CHANNEL     ADC1_CH(4)    /* PC4，VIN 分压 47K/4.7K */
#define ADC_BATTERY_CURRENT_CHANNEL     ADC1_CH(8)    /* PC5，⚠ 无采样硬件，BAT1_A_PER_V=0 */

/* VREF+ 没有外接 3.3V，只挂了 C31，设计意图是使用 STM32H7 内部 VREFBUF。
 * 在 board_app_initialize() 里使能 VREFBUF，输出 2.5V（VSCALE=000）。
 * ⚠ 不能写 3.3f：VREFBUF 只支持 2.5V / 2.048V / 1.8V 三档。 */
#define BOARD_ADC_USE_VREFBUF           1
#define BOARD_ADC_POS_REF_V             2.5f

/* v2 板电池电压检测有效 */
#define BOARD_ADC_BRICK_VALID           1

#define ADC_CHANNELS \
	((1 << ADC_BATTERY_VOLTAGE_CHANNEL) | \
	 (1 << ADC_BATTERY_CURRENT_CHANNEL))

/* 本板无 CAN：CAN Silence 定义已移除 */


/* PWM
 */
/* 4 路 DShot（TIM1 CH3/CH2 + TIM8 CH3/CH4），见 src/timer_config.cpp。
 * 模板 matek 是 12 路，本板只有 4 个 ESC 座。 */
#define DIRECT_PWM_OUTPUT_CHANNELS   4


/* Spare GPIO */

#define GPIO_VIDEO_PWR          /* PD10 */  (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTD|GPIO_PIN10)
#define GPIO_VIDEO_CAM          /* PD11 */  (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTD|GPIO_PIN11)
// #define GPIO_PG15               /* PG15 */  (GPIO_INPUT|GPIO_PULLUP|GPIO_PORTG|GPIO_PIN15)


/* Tone alarm output */

#define GPIO_TONE_ALARM_IDLE    /* PA15 */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTA|GPIO_PIN15)
#define GPIO_TONE_ALARM_GPIO    /* PA15 */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTA|GPIO_PIN15)

// #define TONE_ALARM_TIMER        2  /* Timer 2 */
// #define TONE_ALARM_CHANNEL      1  /* PA15 GPIO_TIM2_CH1OUT_2 */
// #define GPIO_TONE_ALARM_IDLE    /* PA15 */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTA|GPIO_PIN15)
// #define GPIO_TONE_ALARM         GPIO_TIM2_CH1OUT_2


/* 本板无 USB：OTG_FS 与 VBUS 定义已移除 */


/* 板载测距（U3，实物 VL53L1X）的 XSHUT（PC13）—— 必须由软件主动拉高
 *
 *   ⚠ 硬件坑：PC13 上电后是 ANALOG + IDR=0，XSHUT 为低电平，
 *     VL53 一直处于 RESET 态。原理图 R17 的 10K 上拉没起作用。
 *     不拉高 ⇒ i2cdetect 能 ACK，但寄存器全部不响应（全部读 0）。
 *
 *   ⚠ 型号：原理图符号标 VL53L3CXV0DH/1，实物是 VL53L1X（pin to pin）。
 *     软件按 L1X 编（16 位寄存器地址 + 大端），用上游 vl53l1x 驱动。
 *
 *   拉高后需等 ≥ 1 ms 才能访问 I2C（L1X 数据手册），init.c 里留了 10 ms。
 *   注意 XSHUT 跳变本身不等于可用：驱动还要等 FIRMWARE__SYSTEM_STATUS bit0。
 */
#define GPIO_VL53_XSHUT (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_SET|GPIO_PORTC|GPIO_PIN13)

/* 板载光流 PMW3901MB 的 NRESET（PB1）—— 必须由软件主动拉高
 *
 * ★ 2026-12-04 排查结论：这是新板光流完全没数据（quality=0、delta=(0,0)）的根因。
 *
 *   硬件事实（网表 ProDoc_FMU_2_2026-11-28 反查）：
 *     U2.7 (NRESET) -> U1.35 (PB1，MCU 的 GPIO)
 *     ⚠ 这条线上【没有任何外部上拉电阻】，只有 MCU 自己。
 *
 *   问题：PMW3901 的 NRESET 是【低有效】。PB1 上电默认是模拟输入/浮空，
 *         悬空电平被芯片内部下拉拉低 ⇒ 光流芯片【一直处于复位态】。
 *
 *   实测症状（全部吻合"芯片在复位"）：
 *     Product_ID  (0x00) = 0x49   ✅ 复位态下 ID 寄存器仍可读（这掩盖了问题）
 *     Power_Up_Reset (0x3A) = 0x00  ❌ 正常应 0x5A，写不进去
 *     Shutter (0x0D/0E) = 0x0000    ❌ 快门为 0 = 从未曝光
 *     RawData_Sum (0x0A) = 0xFF     ❌ 像素阵列无输出
 *     Observation (0x1F/20) = 0     ❌ 无观测数据
 *     delta=(0,0) qual=0            ❌ 无运动数据
 *
 *   ⚠ 为什么旧板没这问题：旧板用的是【带 LDO 的成品模块】，
 *     模块内部 NRESET 自带 10K 上拉；新板是【裸芯片直接贴】，
 *     NRESET 只连到 MCU，没有上拉。
 *     所以这是硬件设计差异，必须由软件补上拉。
 *
 *   修法：配成输出并置高，见 init.c 的 stm32_boardinitialize()。
 *   ⚠ PMW3901 数据手册要求：NRESET 释放后需 >= 5ms 才能访问 SPI，这里留 10ms。
 */
#define GPIO_FLOW_NRESET (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_SET|GPIO_PORTB|GPIO_PIN1)

/* High-resolution timer */
#define HRT_TIMER               2  /* use timer8 for the HRT */
#define HRT_TIMER_CHANNEL       1  /* use capture/compare channel 3 */


/* RC Serial port */
#define RC_SERIAL_PORT          "/dev/ttyS4"
#define BOARD_SUPPORTS_RC_SERIAL_PORT_OUTPUT

// #define GPIO_RSSI_IN            /* PC5  */ (GPIO_INPUT|GPIO_PULLUP|GPIO_PORTC|GPIO_PIN5)


/* SD Card */
/* 本板无 SD 卡槽 */

/* This board provides a DMA pool and APIs */
#define BOARD_DMA_ALLOC_POOL_SIZE 5120

/* This board provides the board_on_reset interface */
#define BOARD_HAS_ON_RESET 1


#define PX4_GPIO_INIT_LIST { \
		PX4_ADC_GPIO, \
		GPIO_nLED_BLUE, \
		GPIO_nLED_GREEN, \
		GPIO_TONE_ALARM_IDLE, \
		GPIO_VIDEO_PWR, \
		GPIO_VIDEO_CAM, \
	}

#define BOARD_ENABLE_CONSOLE_BUFFER

#define BOARD_NUM_IO_TIMERS 4


__BEGIN_DECLS

/****************************************************************************************************
 * Public Types
 ****************************************************************************************************/

/****************************************************************************************************
 * Public data
 ****************************************************************************************************/

#ifndef __ASSEMBLY__

/****************************************************************************************************
 * Public Functions
 ****************************************************************************************************/

/****************************************************************************
 * Name: stm32_sdio_initialize
 *
 * Description:
 *   Initialize SDIO-based MMC/SD card support
 *
 ****************************************************************************/

int stm32_sdio_initialize(void);

/****************************************************************************************************
 * Name: stm32_spiinitialize
 *
 * Description:
 *   Called to configure SPI chip select GPIO pins for the board.
 *
 ****************************************************************************************************/

extern void stm32_spiinitialize(void);


extern void board_peripheral_reset(int ms);

#include <px4_platform_common/board_common.h>

#endif /* __ASSEMBLY__ */

__END_DECLS
