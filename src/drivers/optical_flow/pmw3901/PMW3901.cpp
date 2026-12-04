/****************************************************************************
 *
 *   Copyright (c) 2018 PX4 Development Team. All rights reserved.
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

#include "PMW3901.hpp"

static constexpr uint32_t TIME_us_TSWW = 11; //  - actually 10.5us

PMW3901::PMW3901(const I2CSPIDriverConfig &config) :
	SPI(config),
	I2CSPIDriver(config),
	_sample_perf(perf_alloc(PC_ELAPSED, "pmw3901: read")),
	_comms_errors(perf_alloc(PC_COUNT, "pmw3901: com err")),
	_yaw_rotation(config.rotation)
{
}

PMW3901::~PMW3901()
{
	// free perf counters
	perf_free(_sample_perf);
	perf_free(_comms_errors);
}

int
PMW3901::sensorInit()
{
	uint8_t data[5] {};

	// Power on reset
	writeRegister(0x3A, 0x5A);
	usleep(5000);

	// Reading the motion registers one time
	readRegister(0x02, &data[0], 1);
	readRegister(0x03, &data[1], 1);
	readRegister(0x04, &data[2], 1);
	readRegister(0x05, &data[3], 1);
	readRegister(0x06, &data[4], 1);

	usleep(1000);

	// set performance optimization registers
	// from PixArt PMW3901MB Optical Motion Tracking chip demo kit V3.20 (21 Aug 2018)
	unsigned char v = 0;
	unsigned char c1 = 0;
	unsigned char c2 = 0;

	writeRegister(0x7F, 0x00);
	writeRegister(0x55, 0x01);
	writeRegister(0x50, 0x07);
	writeRegister(0x7f, 0x0e);
	writeRegister(0x43, 0x10);

	readRegister(0x67, &v, 1);

	// if bit7 is set
	if (v & (1 << 7)) {
		writeRegister(0x48, 0x04);

	} else {
		writeRegister(0x48, 0x02);
	}

	writeRegister(0x7F, 0x00);
	writeRegister(0x51, 0x7b);
	writeRegister(0x50, 0x00);
	writeRegister(0x55, 0x00);

	writeRegister(0x7F, 0x0e);
	readRegister(0x73, &v, 1);

	if (v == 0) {
		readRegister(0x70, &c1, 1);

		if (c1 <= 28) {
			c1 = c1 + 14;

		} else {
			c1 = c1 + 11;
		}

		if (c1 > 0x3F) {
			c1 = 0x3F;
		}

		readRegister(0x71, &c2, 1);
		c2 = ((unsigned short)c2 * 45) / 100;

		writeRegister(0x7f, 0x00);
		writeRegister(0x61, 0xAD);
		writeRegister(0x51, 0x70);
		writeRegister(0x7f, 0x0e);
		writeRegister(0x70, c1);
		writeRegister(0x71, c2);
	}

	writeRegister(0x7F, 0x00);
	writeRegister(0x61, 0xAD);
	writeRegister(0x7F, 0x03);
	writeRegister(0x40, 0x00);
	writeRegister(0x7F, 0x05);
	writeRegister(0x41, 0xB3);
	writeRegister(0x43, 0xF1);
	writeRegister(0x45, 0x14);
	writeRegister(0x5B, 0x32);
	writeRegister(0x5F, 0x34);
	writeRegister(0x7B, 0x08);
	writeRegister(0x7F, 0x06);
	writeRegister(0x44, 0x1B);
	writeRegister(0x40, 0xBF);
	writeRegister(0x4E, 0x3F);
	writeRegister(0x7F, 0x08);
	writeRegister(0x65, 0x20);
	writeRegister(0x6A, 0x18);
	writeRegister(0x7F, 0x09);
	writeRegister(0x4F, 0xAF);
	writeRegister(0x5F, 0x40);
	writeRegister(0x48, 0x80);
	writeRegister(0x49, 0x80);
	writeRegister(0x57, 0x77);
	writeRegister(0x60, 0x78);
	writeRegister(0x61, 0x78);
	writeRegister(0x62, 0x08);
	writeRegister(0x63, 0x50);
	writeRegister(0x7F, 0x0A);
	writeRegister(0x45, 0x60);
	writeRegister(0x7F, 0x00);
	writeRegister(0x4D, 0x11);
	writeRegister(0x55, 0x80);
	writeRegister(0x74, 0x21);
	writeRegister(0x75, 0x1F);
	writeRegister(0x4A, 0x78);
	writeRegister(0x4B, 0x78);
	writeRegister(0x44, 0x08);
	writeRegister(0x45, 0x50);
	writeRegister(0x64, 0xFF);
	writeRegister(0x65, 0x1F);
	writeRegister(0x7F, 0x14);
	writeRegister(0x65, 0x67);
	writeRegister(0x66, 0x08);
	writeRegister(0x63, 0x70);
	writeRegister(0x7F, 0x15);
	writeRegister(0x48, 0x48);
	writeRegister(0x7F, 0x07);
	writeRegister(0x41, 0x0D);
	writeRegister(0x43, 0x14);
	writeRegister(0x4B, 0x0E);
	writeRegister(0x45, 0x0F);
	writeRegister(0x44, 0x42);
	writeRegister(0x4C, 0x80);
	writeRegister(0x7F, 0x10);
	writeRegister(0x5B, 0x02);
	writeRegister(0x7F, 0x07);
	writeRegister(0x40, 0x41);
	writeRegister(0x70, 0x00);

	px4_usleep(10000); // delay 10ms

	writeRegister(0x32, 0x44);
	writeRegister(0x7F, 0x07);
	writeRegister(0x40, 0x40);
	writeRegister(0x7F, 0x06);
	writeRegister(0x62, 0xF0);
	writeRegister(0x63, 0x00);
	writeRegister(0x7F, 0x0D);
	writeRegister(0x48, 0xC0);
	writeRegister(0x6F, 0xD5);
	writeRegister(0x7F, 0x00);
	writeRegister(0x5B, 0xA0);
	writeRegister(0x4E, 0xA8);
	writeRegister(0x5A, 0x50);
	writeRegister(0x40, 0x80);

	return PX4_OK;
}

int
PMW3901::init()
{
	/* For devices competing with NuttX SPI drivers on a bus (Crazyflie SD Card expansion board) */
	SPI::set_lockmode(LOCK_THREADS);

	/* do SPI init (and probe) first */
	if (SPI::init() != OK) {
		return PX4_ERROR;
	}

	sensorInit();

	_previous_collect_timestamp = hrt_absolute_time();

	start();

	return PX4_OK;
}

int
PMW3901::probe()
{
	uint8_t data[2] {};

	readRegister(0x00, &data[0], 1); // chip id

	// Test the SPI communication, checking chipId and inverse chipId
	if (data[0] == 0x49) {
		return OK;
	}

	// not found on any address
	return -EIO;
}

int
PMW3901::readRegister(unsigned reg, uint8_t *data, unsigned count)
{
	uint8_t cmd[5];	// read up to 4 bytes

	cmd[0] = DIR_READ(reg);

	int ret = transfer(&cmd[0], &cmd[0], count + 1);

	if (OK != ret) {
		perf_count(_comms_errors);
		DEVICE_LOG("spi::transfer returned %d", ret);
		return ret;
	}

	memcpy(&data[0], &cmd[1], count);

	return ret;
}

int
PMW3901::writeRegister(unsigned reg, uint8_t data)
{
	uint8_t cmd[2]; 						// write 1 byte
	int ret;

	cmd[0] = DIR_WRITE(reg);
	cmd[1] = data;

	ret = transfer(&cmd[0], nullptr, 2);

	if (OK != ret) {
		perf_count(_comms_errors);
		DEVICE_LOG("spi::transfer returned %d", ret);
		return ret;
	}

	px4_usleep(TIME_us_TSWW);

	return ret;
}

void
PMW3901::RunImpl()
{
	perf_begin(_sample_perf);

	int16_t delta_x_raw = 0;
	int16_t delta_y_raw = 0;
	uint8_t qual = 0;
	float delta_x = 0.0f;
	float delta_y = 0.0f;

	uint64_t timestamp = hrt_absolute_time();
	uint64_t dt_flow = timestamp - _previous_collect_timestamp;
	_previous_collect_timestamp = timestamp;

	_flow_dt_sum_usec += dt_flow;

	readMotionCount(delta_x_raw, delta_y_raw, qual);

	if (qual > 0) {
		_flow_sum_x += delta_x_raw;
		_flow_sum_y += delta_y_raw;
		_flow_sample_counter ++;
		_flow_quality_sum += qual;
	}

	// returns if the collect time has not been reached
	if (_flow_dt_sum_usec < _collect_time) {
		return;
	}

	delta_x = (float)_flow_sum_x / 385.0f;		// proportional factor + convert from pixels to radians
	delta_y = (float)_flow_sum_y / 385.0f;		// proportional factor + convert from pixels to radians

	sensor_optical_flow_s report{};
	report.timestamp_sample = timestamp;
	report.device_id = get_device_id();

	report.pixel_flow[0] = static_cast<float>(delta_x);
	report.pixel_flow[1] = static_cast<float>(delta_y);

	// rotate measurements in yaw from sensor frame to body frame
	float zeroval = 0.0f;
	rotate_3f(_yaw_rotation, report.pixel_flow[0], report.pixel_flow[1], zeroval);

	report.integration_timespan_us = _flow_dt_sum_usec; 	// microseconds

	report.quality = _flow_sample_counter > 0 ? _flow_quality_sum / _flow_sample_counter : 0;

	/* No gyro on this board */
	report.delta_angle[0] = NAN;
	report.delta_angle[1] = NAN;
	report.delta_angle[2] = NAN;

	// set (conservative) specs according to datasheet
	report.max_flow_rate = 5.0f;       // Datasheet: 7.4 rad/s
	report.min_ground_distance = 0.1f; // Datasheet: 80mm
	report.max_ground_distance = 30.0f; // Datasheet: infinity

	_flow_dt_sum_usec = 0;
	_flow_sum_x = 0;
	_flow_sum_y = 0;
	_flow_sample_counter = 0;
	_flow_quality_sum = 0;

	report.timestamp = hrt_absolute_time();
	_sensor_optical_flow_pub.publish(report);

	perf_end(_sample_perf);
}

int
PMW3901::readMotionCount(int16_t &deltaX, int16_t &deltaY, uint8_t &qual)
{
	uint8_t data[12] = { DIR_READ(0x02), 0, DIR_READ(0x03), 0, DIR_READ(0x04), 0,
			     DIR_READ(0x05), 0, DIR_READ(0x06), 0, DIR_READ(0x07), 0
			   };

	int ret = transfer(&data[0], &data[0], 12);

	if (OK != ret) {
		qual = 0;
		perf_count(_comms_errors);
		DEVICE_LOG("spi::transfer returned %d", ret);
		return ret;
	}

	deltaX = ((int16_t)data[5] << 8) | data[3];
	deltaY = ((int16_t)data[9] << 8) | data[7];

	// If the reported flow is impossibly large, we just got garbage from the SPI
	if (deltaX > 240 || deltaY > 240 || deltaX < -240 || deltaY < -240) {
		qual = 0;

	} else {
		qual = data[11];
	}

	ret = OK;

	return ret;
}

void
PMW3901::start()
{
	// schedule a cycle to start things
	ScheduleOnInterval(PMW3901_SAMPLE_INTERVAL, PMW3901_US);
}

void
PMW3901::stop()
{
	ScheduleClear();
}

void
PMW3901::print_status()
{
	I2CSPIDriverBase::print_status();
	perf_print_counter(_sample_perf);
	perf_print_counter(_comms_errors);

	/* ★ 2026-12-04：status 里附带寄存器 dump。
	 * 排查 quality=0 时这是唯一能看到芯片内部状态的途径
	 * （sensor_optical_flow 话题只暴露驱动加工后的结果）。
	 * 判读方式见 dumpRegisters() 的注释。
	 * ⚠ 注意这是阻塞式读取（15 个寄存器 + 8 次运动读，约 0.5 s），
	 *   只用于调试，不要放进周期路径。 */
	dumpRegisters();
}

/*
 * ★ 诊断（2026-12-04）：
 * quality=0 且 pixel_flow=[0,0] 时，光看 sensor_optical_flow 话题分不清是
 *   (a) 芯片没在测量（初始化没生效 / 芯片被复位）
 *   (b) 芯片在测量但视野里没有可跟踪的纹理（SQUAL=0）
 *   (c) 有数据但驱动读错了寄存器
 * 直接读芯片内部的几个关键寄存器就能区分：
 *
 *   0x00 Product_ID      应为 0x49 —— 通信与芯片身份
 *   0x02/0x03 Motion      运动像素低/高字节
 *   0x04/0x05 Delta_X     相对位移
 *   0x06/0x07 Delta_Y     相对位移
 *   0x07 SQUAL            表面质量（0 = 看不到纹理）
 *   0x0A RawData_Sum      原始数据求和 —— 完全无光时为 0
 *   0x0B RawData_Max      原始数据最大值
 *   0x0C RawData_Min      原始数据最小值
 *   0x0D Shutter_Upper    快门（曝光）上限 —— 全黑时会顶到最大值
 *   0x0E Shutter_Lower    快门下界
 *   0x1F/0x20 Observation 观测窗口（应为非 0）
 *   0x3A Power_Up_Reset   读回应为 0x5A 说明上次复位成功
 *
 * 判读：
 *   · 0x00 读不到 0x49       → 通信/片选问题
 *   · RawData_Sum 全 0        → 完全没有光（镜头被挡 / 没供电到位 / 镜头盖没撕）
 *   · Shutter 顶到 0x1FFF     → 曝光到极限仍然太暗
 *   · SQUAL=0 但 RawData 正常 → 表面无纹理，属于物理条件
 *   · 0x1F/0x20 为 0          → 芯片没真正开始测量（初始化失败）
 */
int
PMW3901::dumpRegisters()
{
	static constexpr struct {
		uint8_t reg;
		const char *name;
	} regs[] = {
		{0x00, "Product_ID     (expect 0x49)"},
		{0x02, "Motion         (lo)"},
		{0x03, "Motion         (hi)"},
		{0x04, "Delta_X        (lo)"},
		{0x05, "Delta_X        (hi)"},
		{0x06, "Delta_Y        (lo)"},
		{0x07, "Delta_Y_SQUAL  (hi / surface quality)"},
		{0x0A, "RawData_Sum"},
		{0x0B, "RawData_Max"},
		{0x0C, "RawData_Min"},
		{0x0D, "Shutter_Upper"},
		{0x0E, "Shutter_Lower"},
		{0x1F, "Observation    (lo, expect non-zero)"},
		{0x20, "Observation    (hi, expect non-zero)"},
		{0x3A, "Power_Up_Reset (expect 0x5A)"},
	};

	PX4_INFO("=== PMW3901 register dump (SPI bus) ===");

	for (const auto &r : regs) {
		uint8_t v = 0;
		const int ret = readRegister(r.reg, &v, 1);

		if (ret != OK) {
			PX4_ERR("  0x%02X %-40s read failed (%d)", r.reg, r.name, ret);

		} else {
			PX4_INFO("  0x%02X %-40s = 0x%02X (%u)", r.reg, r.name, v, v);
		}
	}

	/* 连续读 8 次 0x02..0x07（一次 12 字节传输，和驱动正常读法一致），
	 * 看数据是不是一直不动。若 dump 时手在移动板子而这里没变化，
	 * 说明芯片确实没有更新运动数据。 */
	PX4_INFO("--- readMotionCount x8 (move the board during this) ---");

	for (int i = 0; i < 8; i++) {
		int16_t dx = 0;
		int16_t dy = 0;
		uint8_t q = 0;
		const int ret = readMotionCount(dx, dy, q);

		if (ret == OK) {
			PX4_INFO("  #%d  delta=(%d, %d)  qual=%u", i, (int)dx, (int)dy, (unsigned)q);

		} else {
			PX4_ERR("  #%d  readMotionCount failed (%d)", i, ret);
		}

		px4_usleep(50000);
	}

	PX4_INFO("=== end dump ===");
	return PX4_OK;
}

/* 重新跑一遍初始化序列。
 * 用途：PMW3901 如果被意外复位（电源抖动 / SPI 时序毛刺），
 *      寄存器会回到默认值，表现就是 quality 一直是 0。
 *      手动重跑 sensorInit() 可以把配置灌回去，不用重启飞控。 */
int
PMW3901::reinit()
{
	PX4_INFO("re-running sensorInit()...");
	const int ret = sensorInit();

	if (ret == PX4_OK) {
		PX4_INFO("sensorInit() done");
		_previous_collect_timestamp = hrt_absolute_time();
		_flow_dt_sum_usec = 0;
		_flow_sum_x = 0;
		_flow_sum_y = 0;
		_flow_sample_counter = 0;
		_flow_quality_sum = 0;

	} else {
		PX4_ERR("sensorInit() returned %d", ret);
	}

	return ret;
}
