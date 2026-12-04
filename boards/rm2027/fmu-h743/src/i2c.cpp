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

#include <px4_arch/i2c_hw_description.h>

constexpr px4_i2c_bus_t px4_i2c_buses[I2C_BUS_MAX_BUS_ITEMS] = {
	/* I2C1 = 板载激光测距（U3，焊死，非外挂模块）
	 *
	 *   SCL   = PB6  (网络 IIC1_SCL)
	 *   SDA   = PB7  (网络 IIC1_SDA)
	 *   XSHUT = PC13 (见 board_config.h 的 GPIO_VL53_XSHUT，init.c 拉高释放复位)
	 *   GPIO1 = PB5  (网络 GPIO_VL，中断脚，上游驱动不用)
	 *   供电  = 3.3V_H7，不是 5V
	 *
	 * ★ 器件型号（2026-12-04 按原理图核实）
	 *   原理图符号标的是 VL53L3CXV0DH/1，实物焊的是 **VL53L1X**
	 *   （两者 pin to pin 兼容，所以原理图没改）。软件必须按 L1X 编：
	 *   L1X 用 16 位寄存器地址，L0X 用 8 位，L3CX 的 API 又与 L1X 不同。
	 *   识别依据：MODEL_ID(0x010F) 读回 0xEA = L1X（L0X 是 0xEE）。
	 *
	 * ★ 上拉（原理图实读）
	 *   IIC1_SCL 经 R16 4.7K、IIC1_SDA 经 R3 4.7K 上拉到 3.3V_H7。
	 *   XSHUT 经 R17 10K 上拉、GPIO1 经 R18 10K 上拉。
	 *
	 * ⚠ 改为 Internal：板载器件，不是外部座。
	 * ⚠ XSHUT 仍要软件拉高：PC13 上电是 ANALOG + IDR=0，
	 *   R17 的 10K 上拉不足以让芯片先启动（旧板实测）。见 init.c。 */
	initI2CBusInternal(1),

	/* I2C2 = 板载气压计 SPA06（地址 0x77，不是驱动默认的 0x76）
	 *   本阶段不接（气流干扰，用户决定放最后）。总线先留着。 */
	initI2CBusInternal(2),
};
