/************************************************************************************
 * nuttx-configs/px4_fmu-v6u/include/board.h
 *
 *   Copyright (C) 2016-2019 Gregory Nutt. All rights reserved.
 *   Authors: David Sidrane <david.sidrane@nscdg.com>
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
 * 3. Neither the name NuttX nor the names of its contributors may be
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
 ************************************************************************************/
#ifndef __NUTTX_CONFIG_MATEKH743SLIM_INCLUDE_BOARD_H
#define __NUTTX_CONFIG_MATEKH743SLIM_INCLUDE_BOARD_H

/************************************************************************************
 * Included Files
 ************************************************************************************/

#include "board_dma_map.h"

#include <nuttx/config.h>

#ifndef __ASSEMBLY__
# include <stdint.h>
#endif

#include "stm32_rcc.h"
#include "stm32_sdmmc.h"

/************************************************************************************
 * Pre-processor Definitions
 ************************************************************************************/

/* Clocking *************************************************************************/
/* rm2027/fmu-h743 板的时钟源
 *
 *   X1: 25 MHz 晶振（HSE）—— 这是本板与 matek/h743-slim 模板的第一处硬件差异
 *
 * 可用的时钟源：
 *
 *   HSI: 64 MHz RC（出厂校准）
 *   HSE: 25 MHz 晶振
 *
 * ⚠ 为什么必须改：模板是 8MHz，PLL 按 M=1/N=120 算。
 *   若本板 25MHz 仍用模板参数，SYSCLK = 25/1*120/2 = 1500MHz，
 *   远超 480MHz 上限，芯片会立刻 double fault。
 */

#define STM32_BOARD_XTAL        25000000ul

#define STM32_HSI_FREQUENCY     16000000ul
#define STM32_LSI_FREQUENCY     32000
#define STM32_HSE_FREQUENCY     STM32_BOARD_XTAL
#define STM32_LSE_FREQUENCY     32768

/* Main PLL Configuration.
 *
 * PLL source is HSE = 25,000,000
 *
 * PLL_VCOx = (STM32_HSE_FREQUENCY / PLLM) * PLLN
 * Subject to:
 *
 *     1 <= PLLM <= 63
 *     4 <= PLLN <= 512
 *   150 MHz <= PLL_VCOL <= 420MHz
 *   192 MHz <= PLL_VCOH <= 836MHz
 *
 * SYSCLK  = PLL_VCO / PLLP
 * CPUCLK  = SYSCLK / D1CPRE
 * Subject to
 *
 *   PLLP1   = {2, 4, 6, 8, ..., 128}
 *   PLLP2,3 = {2, 3, 4, ..., 128}
 *   CPUCLK <= 480 MHz
 */

#define STM32_BOARD_USEHSE

#define STM32_PLLCFG_PLLSRC      RCC_PLLCKSELR_PLLSRC_HSE

/* PLL1, wide 4 - 8 MHz input, enable DIVP, DIVQ, DIVR
 *
 *   ⚠ 25MHz 晶振：PLL1M 必须 ≥ 4 才能把参考频率降到 4-8MHz 档
 *     （RCC_PLLCFGR_PLL1RGE_4_8_MHZ）。模板的 M=1 是给 8MHz 用的。
 *
 *   PLL1M = 5  → 参考 = 25,000,000 / 5 = 5 MHz（落在 4-8MHz 档，RGE 不用改）
 *   PLL1N = 192 → PLL1_VCO = 5 MHz * 192 = 960 MHz
 *
 *   PLL1P = PLL1_VCO/2  = 960 MHz / 2   = 480 MHz   ← SYSCLK
 *   PLL1Q = PLL1_VCO/4  = 960 MHz / 4   = 240 MHz
 *   PLL1R = PLL1_VCO/8  = 960 MHz / 8   = 120 MHz
 *
 *   ★ 三个输出与模板（8MHz/M1/N120）完全一致 —— 这是刻意的，
 *     保证 SPI/ADC/USB 等外设的时钟不变，减少变量。
 */

#define STM32_PLLCFG_PLL1CFG    (RCC_PLLCFGR_PLL1VCOSEL_WIDE | \
				 RCC_PLLCFGR_PLL1RGE_4_8_MHZ | \
				 RCC_PLLCFGR_DIVP1EN | \
				 RCC_PLLCFGR_DIVQ1EN | \
				 RCC_PLLCFGR_DIVR1EN)
#define STM32_PLLCFG_PLL1M       RCC_PLLCKSELR_DIVM1(5)
#define STM32_PLLCFG_PLL1N       RCC_PLL1DIVR_N1(192)
#define STM32_PLLCFG_PLL1P       RCC_PLL1DIVR_P1(2)
#define STM32_PLLCFG_PLL1Q       RCC_PLL1DIVR_Q1(4)
#define STM32_PLLCFG_PLL1R       RCC_PLL1DIVR_R1(8)

#define STM32_VCO1_FREQUENCY     ((STM32_HSE_FREQUENCY / 5) * 192)
#define STM32_PLL1P_FREQUENCY    (STM32_VCO1_FREQUENCY / 2)
#define STM32_PLL1Q_FREQUENCY    (STM32_VCO1_FREQUENCY / 4)
#define STM32_PLL1R_FREQUENCY    (STM32_VCO1_FREQUENCY / 8)

/* PLL2
 *
 *   25MHz: M=5 → 5MHz, N=96 → VCO 480MHz, P=Q=R=5 → 96 MHz
 *   ★ 输出 96/96/96 与模板一致（SPI123 / SPI45 / ADC 的时钟源）
 *     模板原式：M=2, N=48 → VCO 192MHz, /2 = 96MHz
 */

#define STM32_PLLCFG_PLL2CFG     (RCC_PLLCFGR_PLL2VCOSEL_WIDE | \
				  RCC_PLLCFGR_PLL2RGE_4_8_MHZ | \
				  RCC_PLLCFGR_DIVP2EN | \
				  RCC_PLLCFGR_DIVQ2EN | \
				  RCC_PLLCFGR_DIVR2EN)
#define STM32_PLLCFG_PLL2M       RCC_PLLCKSELR_DIVM2(5)
#define STM32_PLLCFG_PLL2N       RCC_PLL2DIVR_N2(96)
#define STM32_PLLCFG_PLL2P       RCC_PLL2DIVR_P2(5)
#define STM32_PLLCFG_PLL2Q       RCC_PLL2DIVR_Q2(5)
#define STM32_PLLCFG_PLL2R       RCC_PLL2DIVR_R2(5)

#define STM32_VCO2_FREQUENCY     ((STM32_HSE_FREQUENCY / 5) * 96)
#define STM32_PLL2P_FREQUENCY    (STM32_VCO2_FREQUENCY / 5)
#define STM32_PLL2Q_FREQUENCY    (STM32_VCO2_FREQUENCY / 5)
#define STM32_PLL2R_FREQUENCY    (STM32_VCO2_FREQUENCY / 5)

/* PLL3
 *
 *   25MHz: M=5 → 5MHz, N=96 → VCO 480MHz, P=5→96, Q=10→48, R=5→96
 *   ★ 输出 96/48/96 与模板一致（USB/SDMMC 用；本板两者都没接，但保持合法）
 */

#define STM32_PLLCFG_PLL3CFG    (RCC_PLLCFGR_PLL3VCOSEL_WIDE | \
				 RCC_PLLCFGR_PLL3RGE_4_8_MHZ | \
				 RCC_PLLCFGR_DIVQ3EN)
#define STM32_PLLCFG_PLL3M      RCC_PLLCKSELR_DIVM3(5)
#define STM32_PLLCFG_PLL3N      RCC_PLL3DIVR_N3(96)
#define STM32_PLLCFG_PLL3P      RCC_PLL3DIVR_P3(5)
#define STM32_PLLCFG_PLL3Q      RCC_PLL3DIVR_Q3(10)
#define STM32_PLLCFG_PLL3R      RCC_PLL3DIVR_R3(5)

#define STM32_VCO3_FREQUENCY    ((STM32_HSE_FREQUENCY / 5) * 96)
#define STM32_PLL3P_FREQUENCY   (STM32_VCO3_FREQUENCY / 5)
#define STM32_PLL3Q_FREQUENCY   (STM32_VCO3_FREQUENCY / 10)
#define STM32_PLL3R_FREQUENCY   (STM32_VCO3_FREQUENCY / 5)

/* SYSCLK = PLL1P = 480MHz
 * CPUCLK = SYSCLK / 1 = 480 MHz
 */

#define STM32_RCC_D1CFGR_D1CPRE  (RCC_D1CFGR_D1CPRE_SYSCLK)
#define STM32_SYSCLK_FREQUENCY   (STM32_PLL1P_FREQUENCY)
#define STM32_CPUCLK_FREQUENCY   (STM32_SYSCLK_FREQUENCY / 1)

/* Configure Clock Assignments */

/* AHB clock (HCLK) is SYSCLK/2 (240 MHz max)
 * HCLK1 = HCLK2 = HCLK3 = HCLK4 = 240
 */

#define STM32_RCC_D1CFGR_HPRE   RCC_D1CFGR_HPRE_SYSCLKd2        /* HCLK  = SYSCLK / 2 */
#define STM32_ACLK_FREQUENCY    (STM32_CPUCLK_FREQUENCY / 2)    /* ACLK in D1, HCLK3 in D1 */
#define STM32_HCLK_FREQUENCY    (STM32_CPUCLK_FREQUENCY / 2)    /* HCLK in D2, HCLK4 in D3 */
#define STM32_BOARD_HCLK        STM32_HCLK_FREQUENCY            /* same as above, to satisfy compiler */

/* APB1 clock (PCLK1) is HCLK/2 (120 MHz) */

#define STM32_RCC_D2CFGR_D2PPRE1  RCC_D2CFGR_D2PPRE1_HCLKd2       /* PCLK1 = HCLK / 2 */
#define STM32_PCLK1_FREQUENCY     (STM32_HCLK_FREQUENCY/2)

/* APB2 clock (PCLK2) is HCLK/2 (120 MHz) */

#define STM32_RCC_D2CFGR_D2PPRE2  RCC_D2CFGR_D2PPRE2_HCLKd2       /* PCLK2 = HCLK / 2 */
#define STM32_PCLK2_FREQUENCY     (STM32_HCLK_FREQUENCY/2)

/* APB3 clock (PCLK3) is HCLK/2 (120 MHz) */

#define STM32_RCC_D1CFGR_D1PPRE   RCC_D1CFGR_D1PPRE_HCLKd2        /* PCLK3 = HCLK / 2 */
#define STM32_PCLK3_FREQUENCY     (STM32_HCLK_FREQUENCY/2)

/* APB4 clock (PCLK4) is HCLK/4 (120 MHz) */

#define STM32_RCC_D3CFGR_D3PPRE   RCC_D3CFGR_D3PPRE_HCLKd2       /* PCLK4 = HCLK / 2 */
#define STM32_PCLK4_FREQUENCY     (STM32_HCLK_FREQUENCY/2)

/* Timer clock frequencies */

/* Timers driven from APB1 will be twice PCLK1 */

#define STM32_APB1_TIM2_CLKIN   (2*STM32_PCLK1_FREQUENCY)
#define STM32_APB1_TIM3_CLKIN   (2*STM32_PCLK1_FREQUENCY)
#define STM32_APB1_TIM4_CLKIN   (2*STM32_PCLK1_FREQUENCY)
#define STM32_APB1_TIM5_CLKIN   (2*STM32_PCLK1_FREQUENCY)
#define STM32_APB1_TIM6_CLKIN   (2*STM32_PCLK1_FREQUENCY)
#define STM32_APB1_TIM7_CLKIN   (2*STM32_PCLK1_FREQUENCY)
#define STM32_APB1_TIM12_CLKIN  (2*STM32_PCLK1_FREQUENCY)
#define STM32_APB1_TIM13_CLKIN  (2*STM32_PCLK1_FREQUENCY)
#define STM32_APB1_TIM14_CLKIN  (2*STM32_PCLK1_FREQUENCY)

/* Timers driven from APB2 will be twice PCLK2 */

#define STM32_APB2_TIM1_CLKIN   (2*STM32_PCLK2_FREQUENCY)
#define STM32_APB2_TIM8_CLKIN   (2*STM32_PCLK2_FREQUENCY)
#define STM32_APB2_TIM15_CLKIN  (2*STM32_PCLK2_FREQUENCY)
#define STM32_APB2_TIM16_CLKIN  (2*STM32_PCLK2_FREQUENCY)
#define STM32_APB2_TIM17_CLKIN  (2*STM32_PCLK2_FREQUENCY)

/* Kernel Clock Configuration
 *
 * Note: look at Table 54 in ST Manual
 */

/* I2C123 clock source */

#define STM32_RCC_D2CCIP2R_I2C123SRC RCC_D2CCIP2R_I2C123SEL_HSI

/* I2C4 clock source */

#define STM32_RCC_D3CCIPR_I2C4SRC    RCC_D3CCIPR_I2C4SEL_HSI

/* SPI123 clock source */

#define STM32_RCC_D2CCIP1R_SPI123SRC RCC_D2CCIP1R_SPI123SEL_PLL2

/* SPI45 clock source */

#define STM32_RCC_D2CCIP1R_SPI45SRC  RCC_D2CCIP1R_SPI45SEL_PLL2

/* SPI6 clock source */

#define STM32_RCC_D3CCIPR_SPI6SRC    RCC_D3CCIPR_SPI6SEL_PLL2

/* USB 1 and 2 clock source */

#define STM32_RCC_D2CCIP2R_USBSRC    RCC_D2CCIP2R_USBSEL_PLL3

/* ADC 1 2 3 clock source */

#define STM32_RCC_D3CCIPR_ADCSRC     RCC_D3CCIPR_ADCSEL_PLL2

/* FDCAN 1 clock source */

#define STM32_RCC_D2CCIP1R_FDCANSEL  RCC_D2CCIP1R_FDCANSEL_HSE   /* FDCAN 1 2 clock source */

#define STM32_FDCANCLK               STM32_HSE_FREQUENCY

/* FLASH wait states
 *
 *  ------------ ---------- -----------
 *  Vcore        MAX ACLK   WAIT STATES
 *  ------------ ---------- -----------
 *  1.15-1.26 V     70 MHz    0
 *  (VOS1 level)   140 MHz    1
 *                 210 MHz    2
 *  1.05-1.15 V     55 MHz    0
 *  (VOS2 level)   110 MHz    1
 *                 165 MHz    2
 *                 220 MHz    3
 *  0.95-1.05 V     45 MHz    0
 *  (VOS3 level)    90 MHz    1
 *                 135 MHz    2
 *                 180 MHz    3
 *                 225 MHz    4
 *  ------------ ---------- -----------
 */

#define BOARD_FLASH_WAITSTATES 2

/* SDMMC definitions ********************************************************/

/* Init 480kHz, freq = PLL1Q/(2*div)  div =  PLL1Q/(2*freq) */

#define STM32_SDMMC_INIT_CLKDIV     (300 << STM32_SDMMC_CLKCR_CLKDIV_SHIFT)

/* 20 MHz Max for now - more reliable on some boards than 25 MHz
 * 20 MHz = PLL1Q/(2*div), div =  PLL1Q/(2*freq), div = 6 = 240 / 40
 */

#if defined(CONFIG_STM32H7_SDMMC_XDMA) || defined(CONFIG_STM32H7_SDMMC_IDMA)
#  define STM32_SDMMC_MMCXFR_CLKDIV   (6 << STM32_SDMMC_CLKCR_CLKDIV_SHIFT)
#else
#  define STM32_SDMMC_MMCXFR_CLKDIV   (100 << STM32_SDMMC_CLKCR_CLKDIV_SHIFT)
#endif
#if defined(CONFIG_STM32H7_SDMMC_XDMA) || defined(CONFIG_STM32H7_SDMMC_IDMA)
#  define STM32_SDMMC_SDXFR_CLKDIV    (6 << STM32_SDMMC_CLKCR_CLKDIV_SHIFT)
#else
#  define STM32_SDMMC_SDXFR_CLKDIV    (100 << STM32_SDMMC_CLKCR_CLKDIV_SHIFT)
#endif

#define STM32_SDMMC_CLKCR_EDGE      STM32_SDMMC_CLKCR_NEGEDGE

/* LED definitions ******************************************************************/
/* The board has two, LED_GREEN a Green LED and LED_BLUE a Blue LED,
 * that can be controlled by software.
 *
 * If CONFIG_ARCH_LEDS is not defined, then the user can control the LEDs in any way.
 * The following definitions are used to access individual LEDs.
 */

/* LED index values for use with board_userled() */

#define BOARD_LED1        0
#define BOARD_LED2        1
#define BOARD_NLEDS       2

#define BOARD_LED_BLUE    BOARD_LED1
#define BOARD_LED_GREEN   BOARD_LED2

/* LED bits for use with board_userled_all() */

#define BOARD_LED1_BIT    (1 << BOARD_LED1)
#define BOARD_LED2_BIT    (1 << BOARD_LED2)

/* If CONFIG_ARCH_LEDS is defined, the usage by the board port is defined in
 * include/board.h and src/stm32_leds.c. The LEDs are used to encode OS-related
 * events as follows:
 *
 *
 *   SYMBOL                     Meaning                      LED state
 *                                                        Red   Green Blue
 *   ----------------------  --------------------------  ------ ------ ----*/

#define LED_STARTED        0 /* NuttX has been started   OFF    OFF   OFF  */
#define LED_HEAPALLOCATE   1 /* Heap has been allocated  OFF    OFF   ON   */
#define LED_IRQSENABLED    2 /* Interrupts enabled       OFF    ON    OFF  */
#define LED_STACKCREATED   3 /* Idle stack created       OFF    ON    ON   */
#define LED_INIRQ          4 /* In an interrupt          N/C    N/C   GLOW */
#define LED_SIGNAL         5 /* In a signal handler      N/C    GLOW  N/C  */
#define LED_ASSERTION      6 /* An assertion failed      GLOW   N/C   GLOW */
#define LED_PANIC          7 /* The system has crashed   Blink  OFF   N/C  */
#define LED_IDLE           8 /* MCU is is sleep mode     ON     OFF   OFF  */

/* Thus if the Green LED is statically on, NuttX has successfully booted and
 * is, apparently, running normally.  If the Red LED is flashing at
 * approximately 2Hz, then a fatal error has been detected and the system
 * has halted.
 */

/* Alternate function pin selections ************************************************/

#define GPIO_USART1_RX   GPIO_USART1_RX_2   /* PA10 */
#define GPIO_USART1_TX   GPIO_USART1_TX_2   /* PA9  */

#define GPIO_USART2_RX   GPIO_USART2_RX_1   /* PA3  ← 本板（网表 U21.2） */
#define GPIO_USART2_TX   GPIO_USART2_TX_2   /* PD5  */

#define GPIO_USART3_RX   GPIO_USART3_RX_3   /* PD9  */
#define GPIO_USART3_TX   GPIO_USART3_TX_3   /* PD8  */

#define GPIO_UART4_RX    GPIO_UART4_RX_3    /* PB8  */
#define GPIO_UART4_TX    GPIO_UART4_TX_3    /* PB9  */

/* ★ 本板 UART5 = RC 输入（DBUS / W.BUS）
 *   模板 matek 没有使用 UART5，所以没有这两个定义。
 *   引脚来自本板网表：RX=PD2, TX=PC12。
 *
 *   ⚠ DBUS 只需要 RX（单线单向），TX 不接也可以，
 *     但定义出来不影响，且 NuttX 要求成对声明。 */
#define GPIO_UART5_RX    GPIO_UART5_RX_3    /* PD2  */
#define GPIO_UART5_TX    GPIO_UART5_TX_3    /* PC12 */

#define GPIO_USART6_RX   GPIO_USART6_RX_1   /* PC7  */
#define GPIO_USART6_TX   GPIO_USART6_TX_1   /* PC6  */

#define GPIO_UART7_RX    GPIO_UART7_RX_3    /* PE7  */
#define GPIO_UART7_TX    GPIO_UART7_TX_3    /* PE8  */
#define GPIO_UART7_RTS   GPIO_UART7_RTS_1   /* PE9  */
#define GPIO_UART7_CTS   GPIO_UART7_CTS_1   /* PE10 */

#define GPIO_UART8_RX    GPIO_UART8_RX_1    /* PE0  */
#define GPIO_UART8_TX    GPIO_UART8_TX_1    /* PE1  */


/* CAN
 *
 * CAN1 is routed to transceiver.
 */

#define GPIO_CAN1_RX     GPIO_CAN1_RX_3     /* PD0  */
#define GPIO_CAN1_TX     GPIO_CAN1_TX_3     /* PD1  */

/* SPI
 *
 * SPI1 is MPU6000
 * SPI2 is MAX7456
 * SPI3 is extern with PD4 and PE2 as CS
 * SPI4 is ICM20602
 */

#define ADJ_SLEW_RATE(p) (((p) & ~GPIO_SPEED_MASK) | (GPIO_SPEED_2MHz))

/* ★ SPI1 = 板载光流 PMW3901MB（U2，焊在板上）
 *   2026-12-04 从 EasyEDA 原理图（ProDoc_FMU_2_2026-11-28，U2 那段）实读：
 *
 *     U2.17 SCLK → 网络 SPI1_SCK  → MCU PB3 (pin 89)
 *     U2.18 MISO → 网络 SPI1_MISO → MCU PA6 (pin 30)
 *     U2.16 MOSI → 网络 SPI1_MOSI → MCU PD7 (pin 88)
 *     U2.19 NCS  → 网络 NCS       → MCU PD1 (pin 82)  ← 片选
 *     U2.15 MOTION → 网络 MOTION  → MCU PB4 (pin 90)
 *
 *   ⚠ SCK 是 **PB3**，对应 GPIO_SPI1_SCK_2（_1 是 PA5）。
 *     早先写 GPIO_SPI1_SCK_1/PA5 是照抄模板 matek，本板不是这个脚。
 *   ⚠ NCS 落在 PD1，与 board.h 的 GPIO_CAN1_TX（CAN1_TX_3）同脚。
 *     本板不使用 CAN，所以不冲突；但若将来要开 CAN1，必须换脚。
 *   ⚠ 光流之前在 SPI3（PC10/PC11/PB2）是错的 —— 那颗芯片根本不在 SPI3 上，
 *     probe 永远读不到 0x49，导致 sensor_optical_flow 从不发布。
 */
#define GPIO_SPI1_MISO   GPIO_SPI1_MISO_1               /* PA6 ← U2.18 */
#define GPIO_SPI1_MOSI   GPIO_SPI1_MOSI_3               /* PD7 ← U2.16 */
#define GPIO_SPI1_SCK    ADJ_SLEW_RATE(GPIO_SPI1_SCK_2) /* PB3 ← U2.17 */

/* ★ 本板 SPI2 = Bosch BMI088（主 IMU）
 *   模板 matek 用的是 PB13/PB14/PB15，本板是 PD3/PC2/PC3。
 *   引脚来自本板网表；AF 复用号由 GPIO_SPI2_*_n 的 _n 后缀决定，
 *   这里选的是与引脚物理位置匹配的那一组。 */
#define GPIO_SPI2_MISO   GPIO_SPI2_MISO_2               /* PC2  ← 本板 */
#define GPIO_SPI2_MOSI   GPIO_SPI2_MOSI_3               /* PC3  ← 本板 */
#define GPIO_SPI2_SCK    ADJ_SLEW_RATE(GPIO_SPI2_SCK_5) /* PD3  ← 本板 */

/* ★ 本板 SPI3 = 外挂光流 PMW3901MB
 *   模板 matek 是 PB3/PB4/PB5，本板是 PC10/PC11/PB2。
 *   引脚来自本板网表（5 孔排针：GND / SCK / MISO / MOSI / PE14）。
 *
 *   ⚠ 这个排针没有 3.3V，模块 VIN 要从旁边 3.3V_H7 焊盘飞线。
 *   ⚠ PMW3901 芯片 VDD 是 1.8~2.1V，模块自带 LDO；VRE 是 LDO 输出，别喂 3.3V。
 */
#define GPIO_SPI3_MISO   GPIO_SPI3_MISO_2               /* PC11 ← 本板 */
#define GPIO_SPI3_MOSI   GPIO_SPI3_MOSI_3               /* PB2  ← 本板(AF7) */
#define GPIO_SPI3_SCK    ADJ_SLEW_RATE(GPIO_SPI3_SCK_2) /* PC10 ← 本板 */

/* ★ 2026-11-28 新板新增/变更的 GPIO
 *   来源：ProDoc_FMU_2_2026-11-28.epro2（PCB 网表）
 *
 *   ⚠ 注意：新板的光流 CS 从 PE14 改到了 PD1（网络名 NCS），
 *     这个改动在 src/spi.cpp 的 initSPIDevice 里体现（CS 用 GPIO::PortD/Pin1）。
 *     PE14 在新板上是 TIM1_CH4（ESC 备用通道）。
 */

/* 光流 PMW3901 的 MOTION（数据就绪）中断脚：PB4
 * ⚠ 驱动当前是 100Hz 轮询，不依赖此中断；若将来要改成中断驱动会用到。 */
#define GPIO_FLOW_MOTION        /* PB4 */  (GPIO_INPUT|GPIO_PULLDOWN|GPIO_PORTB|GPIO_PIN4)

/* 板载测距的 GPIO1 中断脚：PB5（原理图网络名 GPIO_VL）
 *
 * ★ 2026-12-04 按 EasyEDA 原理图（U3 那段）核实：
 *     U3.7 = GPIO1 → 网络 GPIO_VL → R18 10K 上拉到 3.3V_H7
 *
 *   GPIO1 是**传感器自己输出的中断/数据就绪信号**，不是使能脚。
 *   所以这里必须配成输入：若按推挽输出驱动高电平，传感器拉低中断时
 *   是两边推挽对顶，有烧脚风险。
 *
 *   上游 vl53l1x 驱动不接中断（它轮询寄存器判断数据就绪），
 *   本定义目前只给「以后改成中断驱动」留位，别处不要配置它。
 *
 *   ⚠ XSHUT 是另一个脚：PC13，见 board_config.h 的 GPIO_VL53_XSHUT。 */
#define GPIO_VL_IRQ             /* PB5 */  (GPIO_INPUT|GPIO_PULLUP|GPIO_PORTB|GPIO_PIN5)

/* PB8：TIM16_CH1 / 网络名 TIM16_CH1
 *
 * ★ 2026-12-04 按原理图核实：PB8 在网表里叫 TIM16_CH1。
 *   本板没有蜂鸣器（蜂鸣器占位是 PA15 的 GPIO_TONE_ALARM，见 board_config.h），
 *   也没有 LED PWM（led_pwm_timers 只象征性挂了 Timer16，无通道）。
 *   ⇒ 用途仍未确定：可能是预留的 PWM 输出（如舵机/云台）。
 *
 * ⚠ 注意 PB8 在本文件 :382 还被定义为 GPIO_UART4_RX（UART4_RX_3），
 *   而 defconfig 里 CONFIG_STM32H7_UART4=y 是开着的。
 *   两者不能同时用：若要拿 PB8 做 TIM16 PWM，必须先关 UART4
 *   或确认 UART4 用的是别的 RX 引脚。
 *
 *   ⚠ 在这条冲突解决前，不要定义任何 PB8 的 GPIO 宏。 */


#define GPIO_SPI4_MISO   GPIO_SPI4_MISO_1               /* PE13 */
#define GPIO_SPI4_MOSI   GPIO_SPI4_MOSI_1               /* PE14 */
#define GPIO_SPI4_SCK    ADJ_SLEW_RATE(GPIO_SPI4_SCK_1) /* PE12 */

/* I2C
 *
 *   The optional _GPIO configurations allow the I2C driver to manually
 *   reset the bus to clear stuck slaves.  They match the pin configuration,
 *   but are normally-high GPIOs.
 *
 */

#define GPIO_I2C1_SCL GPIO_I2C1_SCL_1       /* PB6  */
#define GPIO_I2C1_SDA GPIO_I2C1_SDA_1       /* PB7  */

#define GPIO_I2C1_SCL_GPIO                  (GPIO_OUTPUT | GPIO_OPENDRAIN | GPIO_SPEED_50MHz | GPIO_OUTPUT_SET | GPIO_PORTB | GPIO_PIN6)
#define GPIO_I2C1_SDA_GPIO                  (GPIO_OUTPUT | GPIO_OPENDRAIN | GPIO_SPEED_50MHz | GPIO_OUTPUT_SET | GPIO_PORTB | GPIO_PIN7)

#define GPIO_I2C2_SCL GPIO_I2C2_SCL_1       /* PB10 */
#define GPIO_I2C2_SDA GPIO_I2C2_SDA_1       /* PB11 */

#define GPIO_I2C2_SCL_GPIO                  (GPIO_OUTPUT | GPIO_OPENDRAIN | GPIO_SPEED_50MHz | GPIO_OUTPUT_SET | GPIO_PORTB | GPIO_PIN10)
#define GPIO_I2C2_SDA_GPIO                  (GPIO_OUTPUT | GPIO_OPENDRAIN | GPIO_SPEED_50MHz | GPIO_OUTPUT_SET | GPIO_PORTB | GPIO_PIN11)

/* SDMMC1
 *
 *      SDMMC1_D0                          PC8
 *      SDMMC1_D1                          PC9
 *      SDMMC1_D2                          PC10
 *      SDMMC1_D3                          PC11
 *      SDMMC1_CK                          PC12
 *      SDMMC1_CMD                         PD2
 */

// #define GPIO_SDMMC1_D0   GPIO_SDMMC1_D0    /* PC8  */
// #define GPIO_SDMMC1_D1   GPIO_SDMMC1_D1    /* PC9  */
// #define GPIO_SDMMC1_D2   GPIO_SDMMC1_D2    /* PC10 */
// #define GPIO_SDMMC1_D3   GPIO_SDMMC1_D3    /* PC11 */
// #define GPIO_SDMMC1_CK   GPIO_SDMMC1_CK    /* PC12 */
// #define GPIO_SDMMC1_CMD  GPIO_SDMMC1_CMD   /* PD2  */


/* USB
 *
 *      OTG_FS_DM                           PA11
 *      OTG_FS_DP                           PA12
 *      VBUS                                PA9
 */


/* Board provides GPIO or other Hardware for signaling to timing analyzer */

#if defined(CONFIG_BOARD_USE_PROBES)
# include "stm32_gpio.h"
# define PROBE_N(n) (1<<((n)-1))
# define PROBE_1    (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTI|GPIO_PIN0)   /* PI0 AUX1 */
# define PROBE_2    (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTH|GPIO_PIN12)  /* PH12 AUX2 */
# define PROBE_3    (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTH|GPIO_PIN11)  /* PH11 AUX3 */
# define PROBE_4    (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTH|GPIO_PIN10)  /* PH10 AUX4 */
# define PROBE_5    (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTD|GPIO_PIN13)  /* PD13 AUX5 */
# define PROBE_6    (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTD|GPIO_PIN14)  /* PD14 AUX6 */
# define PROBE_7    (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTH|GPIO_PIN6)   /* PH6  AUX7 */
# define PROBE_8    (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTH|GPIO_PIN9)   /* PH9  AUX8 */
# define PROBE_9    (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTE|GPIO_PIN11)  /* PE11  CAP1 */

# define PROBE_INIT(mask) \
	do { \
		if ((mask)& PROBE_N(1)) { stm32_configgpio(PROBE_1); } \
		if ((mask)& PROBE_N(2)) { stm32_configgpio(PROBE_2); } \
		if ((mask)& PROBE_N(3)) { stm32_configgpio(PROBE_3); } \
		if ((mask)& PROBE_N(4)) { stm32_configgpio(PROBE_4); } \
		if ((mask)& PROBE_N(5)) { stm32_configgpio(PROBE_5); } \
		if ((mask)& PROBE_N(6)) { stm32_configgpio(PROBE_6); } \
		if ((mask)& PROBE_N(7)) { stm32_configgpio(PROBE_7); } \
		if ((mask)& PROBE_N(8)) { stm32_configgpio(PROBE_8); } \
		if ((mask)& PROBE_N(9)) { stm32_configgpio(PROBE_9); } \
	} while(0)

# define PROBE(n,s)  do {stm32_gpiowrite(PROBE_##n,(s));}while(0)
# define PROBE_MARK(n) PROBE(n,false);PROBE(n,true)
#else
# define PROBE_INIT(mask)
# define PROBE(n,s)
# define PROBE_MARK(n)
#endif

#endif  /*__NUTTX_CONFIG_MATEKH743SLIM_INCLUDE_BOARD_H  */
