/****************************************************************************
 *
 *   Copyright (C) 2021 PX4 Development Team. All rights reserved.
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

#include <px4_arch/spi_hw_description.h>
#include <drivers/drv_sensor.h>
#include <nuttx/spi/spi.h>


/* rm2027/fmu-h743 SPI 总线登记
 *
 * 模板（matek/h743-slim）在这里挂了 6 个器件：
 *   SPI1: MPU6000(PC15/PB2)、ICM42688P(PC15/PB2)   ← Matek 的板载 IMU
 *   SPI2: ATXXXX OSD(PB12)
 *   SPI3: 外部总线（PD4/PE2）
 *   SPI4: ICM20602(PE11)、ICM42605(PC13)、ICM42688P(PC13)
 * 这些都不是本板的器件，全部移除。
 *
 * 本阶段只保留一条空总线，原因：
 *   px4_spi_bus_t 的定义在 px4_platform_common/spi.h 里被 #if CONFIG_SPI 包住，
 *   而 PX4 上游的 platforms/nuttx/src/px4/stm/stm32_common/spi/spi.cpp
 *   无条件引用 px4_spi_bus_t ⇒ 一条 SPI 都不开时上游代码编不过。
 *
 * ⚠ validateSPIConfig() 是 constexpr 断言，要求两边严格一致：
 *   「defconfig 开了 SPI 但板级表里没有对应 bus」会编译失败。
 *   所以总线条目要先存在，设备（initSPIDevice）可以后加。
 *   ⚠ 但它【不检查】设备对应的驱动是否存在 —— 这是为什么模板的 6 个假设备
 *     能一路编译通过，直到运行时 start 才暴露。所以这里必须手动清干净。
 *
 * 每个传感器在它自己的 commit 里加 initSPIDevice，例如：
 *   BMI088 → SPI2, CS=PC0/PC1, DRDY=PE3/PE4
 *   PMW3901 → SPI3, CS=PD1
 */
constexpr px4_spi_bus_t px4_spi_buses[SPI_BUS_MAX_BUS_ITEMS] = {
	initSPIBus(SPI::Bus::SPI2, {
		// BMI088 是双 die 器件：加速度计和陀螺仪各有独立的 CS 与 DRDY。
		// 驱动按 devtype 分支（BMI088.cpp:43/46）。
		//
		// 加速度计：CS = PC0 (CSB1)，DRDY = PE3 (INT1)
		// ⚠ 2026-11-28 新板额外引出了 INT2(PE2) 和 INT4(PE5)，
		//   但驱动只用一根 DRDY 就够（INT1 给 accel、INT3 给 gyro），
		//   多出来的两根先不声明，将来要做双中断/FIFO 水印时再加。
		initSPIDevice(DRV_ACC_DEVTYPE_BMI088, SPI::CS{GPIO::PortC, GPIO::Pin0}, SPI::DRDY{GPIO::PortE, GPIO::Pin3}),
		// 陀螺仪：  CS = PC1 (CSB2)，DRDY = PE4 (INT3)
		initSPIDevice(DRV_GYR_DEVTYPE_BMI088, SPI::CS{GPIO::PortC, GPIO::Pin1}, SPI::DRDY{GPIO::PortE, GPIO::Pin4}),
	}),
	/* SPI1 = 板载光流 PMW3901MB（U2，焊在板上）
	 *
	 *   SCK=PB3  MISO=PA6  MOSI=PD7   CS=PD1（网络名 NCS）
	 *
	 * ★ 2026-12-04 从 EasyEDA 原理图（ProDoc_FMU_2_2026-11-28，U2 那段）实读。
	 *   ⚠ 之前这条总线写成 SPI3（PC10/PC11/PB2）是【错的】：
	 *     这颗芯片物理上挂在 SPI1，所以 probe 读 0x00 永远拿不到 0x49，
	 *     sensor_optical_flow 从不发布（listener 显示 "never published"）。
	 *
	 *   引脚对应（原理图 U2 → MCU）：
	 *     U2.17 SCLK → SPI1_SCK  → PB3 (pin 89)
	 *     U2.18 MISO → SPI1_MISO → PA6 (pin 30)
	 *     U2.16 MOSI → SPI1_MOSI → PD7 (pin 88)
	 *     U2.19 NCS  → NCS       → PD1 (pin 82)
	 *     U2.15 MOTION → MOTION  → PB4 (pin 90)
	 *
	 * 【为什么 CS 用普通 GPIO 而不是硬件 NSS】
	 *   PMW3901 是单从机，不需要硬件 NSS；PX4 的 SPI 驱动层用 CS{port,pin}
	 *   直接操作 GPIO 拉片选，和 BMI088 的两条 CS 同一套机制。
	 *
	 * ⚠ CS = PD1 与 board.h 的 GPIO_CAN1_TX（CAN1_TX_3）同脚。
	 *   本板不用 CAN，不冲突；将来若开 CAN1 必须换脚。
	 *
	 * 【MOTION（数据就绪）接在 PB4】
	 *   驱动当前是 100 Hz 定时轮询（PMW3901_SAMPLE_INTERVAL），不依赖中断，
	 *   所以这里不声明 DRDY。将来若要改成中断驱动，
	 *   加上 SPI::DRDY{GPIO::PortB, GPIO::Pin4} 即可。
	 *
	 * probe 判据：读寄存器 0x00（Product_ID）应等于 0x49。
	 *   读不到先怀疑 SPI 模式（驱动写死 Mode 0，2 MHz），不是焊接。
	 */
	initSPIBus(SPI::Bus::SPI1, {
		initSPIDevice(DRV_FLOW_DEVTYPE_PMW3901, SPI::CS{GPIO::PortD, GPIO::Pin1}),
	}),
};

static constexpr bool unused = validateSPIConfig(px4_spi_buses);
