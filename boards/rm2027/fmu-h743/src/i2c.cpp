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
	/* I2C1 = 板载激光测距 VL53L0CXV0DH/1（U3，焊死，非外挂模块）
	 *
	 *   SCL   = PB6  (网络 IIC1_SCL，R16 4.7k 上拉到 3.3V_H7)
	 *   SDA   = PB7  (网络 IIC1_SDA，R3  4.7k 上拉到 3.3V_H7)
	 *   XSHUT = PC13 (见 board_config.h 的 GPIO_VL53_XSHUT，init.c 拉高释放复位)
	 *   GPIO1 = PB5  (R18 10k 下拉，中断脚，本驱动不用)
	 *   供电  = 3.3V_H7，不是 5V
	 *
	 * ⚠ 改为 Internal：板载器件，不是外部座。
	 * ⚠ XSHUT 必须软件拉高：PC13 上电是 ANALOG + IDR=0，R17 的 10k 上拉没起作用。
	 *   不拉高 ⇒ i2cdetect 能 ACK 但寄存器全不响应。见 init.c。 */
	initI2CBusInternal(1),

	/* I2C2 = 板载气压计 SPA06（地址 0x77，不是驱动默认的 0x76）
	 *   本阶段不接（气流干扰，用户决定放最后）。总线先留着。 */
	initI2CBusInternal(2),
};
