/* SPDX-License-Identifier: BSD-3-Clause OR GPL-2.0 */
/**
 * Parts of this file are created by GenAI by using GitHub Copilot.
 *
 * This file is provided under a dual BSD/GPLv2 license.  When using or
 * redistributing this file, you may do so under either license.
 *
 * GPL LICENSE
 * Copyright (c) 2023,2025,2026 Robert Bosch GmbH. All rights reserved.
 *
 * This file is free software licensed under the terms of version 2
 * of the GNU General Public License, available from the file LICENSE-GPL
 * in the main directory of this source tree.
 *
 * BSD LICENSE
 * Copyright (c) 2023,2025,2026 Robert Bosch GmbH. All rights reserved.
 *
 * BSD-3-Clause
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 **/

#ifndef _SMI230_H
#define _SMI230_H

#include <linux/kernel.h>
#include <linux/types.h>
#include <linux/device.h>
#include <linux/iio/iio.h>
#include <linux/regmap.h>
#include <linux/hrtimer.h>
#include <linux/ktime.h>
#include <linux/irq.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>
#include <linux/of.h>
#include <linux/interrupt.h>
#include <linux/version.h>
#include <linux/iio/trigger.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/of_irq.h>

/* Added in Linux 6.11. */
#ifndef aligned_s64
#define aligned_s64 s64 __aligned(8)
#endif

/* Named IRQ: 0 if it is not described, else the IRQ or a negative error. */
static inline int smi230_get_irq(struct device_node *np, const char *name)
{
	int index, irq;

	if (!np)
		return 0;
	index = of_property_match_string(np, "interrupt-names", name);
	if (index == -EINVAL || index == -ENODATA)
		return 0;
	if (index < 0)
		return index;
	irq = of_irq_get(np, index);

	return irq ? irq : -EINVAL;
}

/* INTx pin level bit for a Linux IRQ trigger type: 1 = active high. */
static inline int smi230_irq_active_level(unsigned int irq_type)
{
	switch (irq_type) {
	case IRQ_TYPE_EDGE_RISING:
	case IRQ_TYPE_LEVEL_HIGH:
		return 1;
	case IRQ_TYPE_EDGE_FALLING:
	case IRQ_TYPE_LEVEL_LOW:
		return 0;
	default:
		return -EINVAL;
	}
}

/*
 * On I2C the soft reset restarts the slave, which may not acknowledge the
 * command; adapters report that with one of these codes. Anything else, such
 * as a timeout or a lost arbitration, is a failed write.
 */
static inline bool smi230_i2c_nack(int ret)
{
	return ret == -EREMOTEIO || ret == -ENXIO || ret == -EIO;
}

/*
 * An interrupt whose data-ready flag has already cleared is only a sample if
 * one is due: the hard interrupt came at least 3/4 of the output period after
 * the last one taken as data ready. Glitches on the interrupt line and other
 * sources whose flag has cleared come sooner. last_ns 0 means no sample yet,
 * period_ns 0 an unknown rate.
 */
static inline bool smi230_drdy_due(s64 irq_ns, s64 last_ns, s64 period_ns)
{
	return !last_ns || !period_ns ||
	       irq_ns - last_ns >= period_ns - period_ns / 4;
}

/* FIFO level snapshots drained per call before deferring to fifo_work. */
#define SMI230_FIFO_DRAIN_PASSES 2
/* Time after which fifo_work offers held samples to the IIO buffer again. */
#define SMI230_FIFO_RETRY_MS 10
/* FIFO parser results. */
#define SMI230_FIFO_OVERFLOW BIT(0)
#define SMI230_FIFO_MALFORMED BIT(1)

/*
 * Estimate acquisition times for n > 0 FIFO samples, oldest first, read from
 * a FIFO level snapshot: the level was read between t0 and snapshot ns.
 * Sample i is at first + i * step, the newest at the snapshot. *last is the
 * time of the last sample read before (0 = no timeline yet) and is advanced
 * to the newest sample.
 *
 * The newest sample was taken between t0 - period and the snapshot. A level
 * read that took longer than half a period, e.g. in a preempted worker, gives
 * a late snapshot: the batch would be placed late, leaving a gap before it,
 * and the next batch would be squeezed against it. The newest sample is then
 * placed where the samples continue the timeline, within those bounds; a
 * loss before the batch still shows as a gap.
 *
 * A stop-at-full FIFO that overflowed holds the frames that directly follow
 * the last ones read, so they continue that timeline; the frames lost
 * after them end no earlier than the snapshot, where *last is then moved. A
 * batch that would not be after *last is spread evenly over (*last, snapshot]
 * to keep the output monotonic; if the clock went backwards the timeline
 * restarts.
 */
static inline s64 smi230_fifo_timeline(s64 *last, int n, s64 t0, s64 snapshot,
				       s64 period, bool overflow, s64 *step)
{
	s64 first;

	if (*last && !overflow && snapshot - t0 > period / 2)
		snapshot = clamp(*last + n * period, t0 - period, snapshot);
	first = snapshot - (n - 1) * period;

	*step = period;
	if (*last && overflow)
		first = *last + period;
	if (*last && (first <= *last || first + (n - 1) * period > snapshot)) {
		if (snapshot - *last >= n) {
			*step = div_s64(snapshot - *last, n);
			first = *last + *step;
		} else {
			first = snapshot - (n - 1) * period;
		}
	}
	*last = overflow ? snapshot : first + (n - 1) * *step;

	return first;
}

/*
 * The samples of one FIFO level snapshot, kept in fifo_sample_buf: sample i
 * was taken at first + i * step. Those from pos on are held, as the IIO buffer
 * has not taken them yet. The FIFO is read only when no sample is held, so a
 * sample is given up only once the IIO buffer has it, whatever its length and
 * fill level are.
 */
struct smi230_fifo_batch {
	int pos;
	int count;
	s64 first;
	s64 step;
};

static inline bool smi230_fifo_batch_held(const struct smi230_fifo_batch *batch)
{
	return batch->pos < batch->count;
}

#define SMI230_ACC_CHIP_ID_REG 0x00
#define SMI230_ACC_ERR_REG 0x02
#define SMI230_ACC_STATUS_REG 0x03
#define SMI230_ACC_X_LSB_REG 0x12
#define SMI230_ACC_X_MSB_REG 0x13
#define SMI230_ACC_Y_LSB_REG 0x14
#define SMI230_ACC_Y_MSB_REG 0x15
#define SMI230_ACC_Z_LSB_REG 0x16
#define SMI230_ACC_Z_MSB_REG 0x17
#define SMI230_ACC_SENSORTIME_0_REG 0x18
#define SMI230_ACC_SENSORTIME_1_REG 0x19
#define SMI230_ACC_SENSORTIME_2_REG 0x1A
#define SMI230_ACC_INT_STAT_0_REG 0x1C
#define SMI230_ACC_INT_STAT_1_REG 0x1D
#define SMI230_SYNC_X_LSB_REG 0x1E
#define SMI230_SYNC_X_MSB_REG 0x1F
#define SMI230_SYNC_Y_LSB_REG 0x20
#define SMI230_SYNC_Y_MSB_REG 0x21
#define SMI230_TEMP_MSB_REG 0x22
#define SMI230_TEMP_LSB_REG 0x23
/* TEMP_MSB == 0x80 (raw -1024..-1017) marks an invalid reading */
#define SMI230_TEMP_INVALID_MAX (-1017)
#define SMI230_SYNC_Z_LSB_REG 0x27
#define SMI230_SYNC_Z_MSB_REG 0x28
#define SMI230_REG_ORIENT_HIGHG_OUT_REG 0x29
#define SMI230_ACC_INTERNAL_STAT_REG 0x2A
#define SMI230_ACC_CONF_REG 0x40
#define SMI230_ACC_RANGE_REG 0x41
#define SMI230_ACC_INT1_IO_CONF_REG 0x53
#define SMI230_ACC_INT2_IO_CONF_REG 0x54
#define SMI230_ACC_INT_LATCH_CONF_REG 0x55
#define SMI230_ACC_INT1_MAP_REG 0x56
#define SMI230_ACC_INT2_MAP_REG 0x57
#define SMI230_ACC_INT1_INT2_MAP_DATA_REG 0x58
#define SMI230_ACC_INIT_CTRL_REG 0x59
#define SMI230_ACC_SELF_TEST_REG 0x6D
#define SMI230_ACC_PWR_CONF_REG 0x7C
#define SMI230_ACC_PWR_CTRL_REG 0x7D
#define SMI230_ACC_SOFTRESET_REG 0x7E

#define SMI230_ACC_CHIP_ID 0x1F
#define SMI230_ACC_I2C_ADDR_PRIMARY 0x18
#define SMI230_ACC_I2C_ADDR_SECONDARY 0x19
#define SMI230_ACC_RESERVED_5B_REG 0x5B
#define SMI230_ACC_RESERVED_5C_REG 0x5C
#define SMI230_ACC_FEATURE_CFG_REG 0x5E
#define SMI230_ACC_DATA_READY_INT 0x80
#define SMI230_ACC_POWER_MODE_CONFIG_DELAY 30
#define SMI230_ACC_ODR_CHANGE_CONFIG_DELAY 30
#define SMI230_ACC_BW_OSR4 0x00
#define SMI230_ACC_BW_OSR2 0x01
#define SMI230_ACC_BW_NORMAL 0x02

#define SMI230_ACC_RANGE_2G 0x00
#define SMI230_ACC_RANGE_4G 0x01
#define SMI230_ACC_RANGE_8G 0x02
#define SMI230_ACC_RANGE_16G 0x03

#define SMI230_ACC_ODR_12_5_HZ 0x05
#define SMI230_ACC_ODR_25_HZ 0x06
#define SMI230_ACC_ODR_50_HZ 0x07
#define SMI230_ACC_ODR_100_HZ 0x08
#define SMI230_ACC_ODR_200_HZ 0x09
#define SMI230_ACC_ODR_400_HZ 0x0A
#define SMI230_ACC_ODR_800_HZ 0x0B
#define SMI230_ACC_ODR_1600_HZ 0x0C

#define SMI230_ACC_SWITCH_OFF_SELF_TEST 0x00
#define SMI230_ACC_POSITIVE_SELF_TEST 0x0D
#define SMI230_ACC_NEGATIVE_SELF_TEST 0x09

#define SMI230_ACC_PM_ACTIVE 0x00
#define SMI230_ACC_PM_SUSPEND 0x03

#define SMI230_ACC_POWER_DISABLE 0x00
#define SMI230_ACC_POWER_ENABLE 0x04

#define SMI230_ACC_INTA_DISABLE 0x00
#define SMI230_ACC_INTA_ENABLE 0x01
#define SMI230_ACC_INTB_DISABLE 0x00
#define SMI230_ACC_INTB_ENABLE 0x02

#define SMI230_ACC_STREAM_MODE 0x00
#define SMI230_ACC_FIFO_MODE 0x01
#define SMI230_ACC_MAX_FIFO_BYTES 1024
/* Maximum watermark; a full FIFO holds more frames. */
#define SMI230_ACC_MAX_FIFO_FRAME 98
#define SMI230_ACC_FIFO_FRAME_LENGTH 7
#define SMI230_ACC_FIFO_SAMPLE_CAPACITY \
	DIV_ROUND_UP(SMI230_ACC_MAX_FIFO_BYTES, SMI230_ACC_FIFO_FRAME_LENGTH)
#define SMI230_ACC_FIFO_LENGTH_MASK GENMASK(13, 0)
#define SMI230_ACC_FIFO_WTM_0_ADDR 0x46
#define SMI230_ACC_FIFO_DATA_LENGTH 0x02
#define SMI230_ACC_SENSOR_TIME_LENGTH 3
#define SMI230_ACC_FIFO_LENGTH_0_ADDR 0x24
#define SMI230_ACC_FIFO_DATA_ADDR 0x26
#define SMI230_ACC_FIFO_CONFIG_0_ADDR 0x48
#define SMI230_ACC_FIFO_CONFIG_1_ADDR 0x49
#define SMI230_ACC_FIFO_DATA_FRAME_HEADER 0x84

#define SMI230_ACC_FIFO_HEADER_SENS_TIME_FRM 0x44
#define SMI230_ACC_FIFO_HEADER_SKIP_FRM 0x40
#define SMI230_ACC_FIFO_HEADER_INPUT_CFG_FRM 0x48
#define SMI230_ACC_FIFO_SAMPLE_DROP_FRM 0x50
/* Bits 1:0 of a header carry INT tags or are reserved. */
#define SMI230_ACC_FIFO_HEADER_MASK 0xFC
/* Header returned when reading past the valid FIFO data. */
#define SMI230_ACC_FIFO_HEADER_OVER_READ 0x80
#define SMI230_ACC_SOFT_RESET_CMD 0xB6
#define SMI230_ACC_FIFO_FLUSH_CMD 0xB0

#define SMI230_CONFIG_STREAM_SIZE 6144

//###################################### GYRO ##############################################

#define SMI230_GYRO_CHIP_ID_REG 0x00
#define SMI230_GYRO_X_LSB_REG 0x02
#define SMI230_GYRO_X_MSB_REG 0x03
#define SMI230_GYRO_Y_LSB_REG 0x04
#define SMI230_GYRO_Y_MSB_REG 0x05
#define SMI230_GYRO_Z_LSB_REG 0x06
#define SMI230_GYRO_Z_MSB_REG 0x07
#define SMI230_GYRO_INT_STAT_1_REG 0x0A
#define SMI230_GYRO_RANGE_REG 0x0F
#define SMI230_GYRO_BANDWIDTH_REG 0x10
#define SMI230_GYRO_LPM1_REG 0x11
#define SMI230_GYRO_RATE_HBW_REG 0x13
#define SMI230_GYRO_SOFTRESET_REG 0x14
#define SMI230_GYRO_SOFT_RESET_CMD 0xB6
/* Recommended wait after a soft reset (TCD 7.18). */
#define SMI230_GYRO_SOFT_RESET_DELAY 200
#define SMI230_GYRO_INT_CTRL_REG 0x15
#define SMI230_GYRO_INT3_INT4_IO_CONF_REG 0x16
#define SMI230_GYRO_INT3_INT4_IO_MAP_REG 0x18
#define SMI230_GYRO_WM_INT_REG 0x1E
#define SMI230_GYRO_FIFO_EXT_INT_S_REG 0x34
#define SMI230_GYRO_SELF_TEST_REG 0x3C
#define SMI230_GYRO_CHIP_ID 0x0F
#define SMI230_GYRO_I2C_ADDR_PRIMARY 0x68
#define SMI230_GYRO_I2C_ADDR_SECONDARY 0x69

#define SMI230_GYRO_FIFO_STATUS_ADDR 0x0E
#define SMI230_GYRO_FIFO_FRAME_COUNT_MASK GENMASK(6, 0)
#define SMI230_GYRO_FIFO_OVERRUN BIT(7)
#define SMI230_GYRO_FIFO_CONFIG_0_ADDR 0x3D
#define SMI230_GYRO_FIFO_CONFIG_1_ADDR 0x3E
#define SMI230_GYRO_FIFO_DATA_ADDR 0x3F

#define SMI230_GYRO_INT_STAT_DRDY 0x80
#define SMI230_GYRO_INT_STAT_FIFO 0x10

#define SMI230_GYRO_FIFO_FRAME_LENGTH 6
// 0x8C instead 0x80 to fix FIFO Data Inconsistency
#define SMI230_GYRO_STREAM_MODE 0x8C

// 0x4C instead 0x40 to fix FIFO Data Inconsistency
#define SMI230_GYRO_FIFO_MODE 0x4c

/* Maximum watermark; a full FIFO holds more frames. */
#define SMI230_GYRO_MAX_FIFO_FRAME 98
#define SMI230_GYRO_FIFO_CAPACITY_FRAME 100
#define SMI230_GYRO_MAX_FIFO_BYTES \
	(SMI230_GYRO_FIFO_CAPACITY_FRAME * SMI230_GYRO_FIFO_FRAME_LENGTH)

#define SMI230_W_FIFO_EMPTY INT8_C(1)

#define SMI230_GYRO_RANGE_2000_DPS 0x00
#define SMI230_GYRO_RANGE_1000_DPS 0x01
#define SMI230_GYRO_RANGE_500_DPS 0x02
#define SMI230_GYRO_RANGE_250_DPS 0x03
#define SMI230_GYRO_RANGE_125_DPS 0x04
#define SMI230_GYRO_BW_523_ODR_2000_HZ 0x00
#define SMI230_GYRO_BW_230_ODR_2000_HZ 0x01
#define SMI230_GYRO_BW_116_ODR_1000_HZ 0x02
#define SMI230_GYRO_BW_47_ODR_400_HZ 0x03
#define SMI230_GYRO_BW_23_ODR_200_HZ 0x04
#define SMI230_GYRO_BW_12_ODR_100_HZ 0x05
#define SMI230_GYRO_BW_64_ODR_200_HZ 0x06
#define SMI230_GYRO_BW_32_ODR_100_HZ 0x07
#define SMI230_GYRO_ODR_RESET_VAL 0x80
#define SMI230_GYRO_PM_NORMAL 0x00
#define SMI230_GYRO_PM_DEEP_SUSPEND 0x20
#define SMI230_GYRO_PM_SUSPEND 0x80
#define SMI230_GYRO_DRDY_INT_DISABLE_VAL 0x00
#define SMI230_GYRO_DRDY_INT_ENABLE_VAL 0x80
#define SMI230_GYRO_FIFO_INT_DISABLE_VAL 0x00
#define SMI230_GYRO_FIFO_INT_ENABLE_VAL 0x40
#define SMI230_GYRO_MAP_DRDY_TO_INT3 0x01
#define SMI230_GYRO_MAP_DRDY_TO_INT4 0x80
#define SMI230_GYRO_MAP_DRDY_TO_BOTH_INT3_INT4 0x81
#define SMI230_GYRO_MAP_FIFO_TO_BOTH_INT3_INT4 0x24
/*
 * Wait after a gyroscope power-mode change for the MEMS resonator to spin up.
 * The datasheet start-up time (ts,up) is up to 200 ms from POR and a cold
 * suspend->normal spin-up settles well within this. This wall-clock wait covers
 * the analog spin-up only; the digital bandwidth low-pass filter settles over
 * its first output samples once the data path starts, which a pre-sampling delay
 * cannot remove. That per-sample transient is handled separately by discarding
 * frames for SMI230_GYRO_SETTLING_DISCARD_MS after the data path is enabled
 * (see below).
 */
#define SMI230_GYRO_POWER_MODE_CONFIG_DELAY 60
/* New data interrupt pulse: 280 to 400 us (TCD 7.5.2), with margin. */
#define SMI230_GYRO_DRDY_PULSE_MAX_US 500
/* Leaving deep suspend takes up to 200 ms (TCD 7.3.2). */
#define SMI230_GYRO_DEEP_SUSPEND_WAKE_DELAY 200
/* Configuration registers saved across deep suspend. */
#define SMI230_GYRO_DEEP_CTX_REGS 10
#define SMI230_GYRO_ODR_CHANGE_CONFIG_DELAY 30
/*
 * Wall-clock window during which gyroscope frames are discarded after the data
 * path starts streaming. Once streaming starts the bandwidth low-pass filter
 * settles over its first output samples, producing a decaying transient (several
 * rad/s) that decays below the valid threshold within ~70 ms at the native
 * 100 Hz output. The discard is expressed as a time window, not a frame count,
 * so it self-adapts to the frame delivery rate.
 *
 * The window is armed at buffer post-enable (smi230gyro_buffer_postenable),
 * i.e. the moment the data path actually starts streaming - not at the
 * power-mode change and not on the first delivered frame - and frames are
 * dropped while their delivery time is within the absolute deadline. This
 * anchor is correct for every scan mode:
 *   - drdy/hw_fifo: frames arrive at the native ODR (~100 Hz) right after
 *     stream start, so ~15 frames fall inside the window and the transient is
 *     removed.
 *   - sw_timer: the trigger polls as slow as 1 Hz and its first poll lands one
 *     period after stream start; at low rates that first sample is already past
 *     the window (and already settled, since the sensor has run internally at
 *     100 Hz since power-on), so nothing is dropped and fused sensors are not
 *     starved. Anchoring at power-on instead would let the window expire before
 *     the first drdy frame (transient leaks); anchoring on the first frame
 *     instead would drop the only timely sample at 1 Hz and starve fused
 *     sensors (no output within the 2 s CTS window).
 *
 * Discarding in the data path removes the transient uniformly for every
 * consumer (HAL normal and direct channels, raw IIO buffer). 150 ms gives ~2x
 * margin over the ~70 ms transient.
 */
#define SMI230_GYRO_SETTLING_DISCARD_MS 150
#define SMI230_GYRO_RANGE_MASK 0x07
#define SMI230_GYRO_BW_MASK 0x0F
#define SMI230_GYRO_POWER_MASK 0xA0
#define SMI230_GYRO_POWER_POS 5
#define SMI230_GYRO_DATA_EN_MASK 0x80
#define SMI230_GYRO_DATA_EN_POS 7
#define SMI230_GYRO_FIFO_EN_MASK 0x40
#define SMI230_GYRO_FIFO_EN_POS 6
#define SMI230_GYRO_INT3_LVL_MASK 0x01
#define SMI230_GYRO_INT3_OD_MASK 0x02
#define SMI230_GYRO_INT4_LVL_MASK 0x04
#define SMI230_GYRO_INT4_OD_MASK 0x08
#define SMI230_GYRO_INT3_OD_POS 1
#define SMI230_GYRO_INT4_LVL_POS 2
#define SMI230_GYRO_INT4_OD_POS 3
#define SMI230_GYRO_INT_EN_MASK 0x80
#define SMI230_GYRO_INT_EN_POS 7
#define SMI230_GYRO_INT3_MAP_MASK 0x01
#define SMI230_GYRO_INT4_MAP_MASK 0x80
#define SMI230_GYRO_FIFO_INT3_MAP_MASK 0x04
#define SMI230_GYRO_FIFO_INT4_MAP_MASK 0x20
#define SMI230_GYRO_INT3_MAP_POS 0
#define SMI230_GYRO_INT4_MAP_POS 7
#define SMI230_GYRO_FIFO_INT3_MAP_POS 2
#define SMI230_GYRO_FIFO_INT4_MAP_POS 5
#define SMI230_GYRO_SELF_TEST_EN_MASK 0x01
#define SMI230_GYRO_SELF_TEST_RDY_MASK 0x02
#define SMI230_GYRO_SELF_TEST_RESULT_MASK 0x04
#define SMI230_GYRO_SELF_TEST_FUNCTION_MASK 0x08
#define SMI230_GYRO_SELF_TEST_RDY_POS 1
#define SMI230_GYRO_SELF_TEST_RESULT_POS 2
#define SMI230_GYRO_SELF_TEST_FUNCTION_POS 3
/* TCD 7.16.2: wait at least 50 ms after triggering the BIST. */
#define SMI230_GYRO_BIST_DELAY_MS 50
#define SMI230_GYRO_BIST_POLL_US 5000
#define SMI230_GYRO_BIST_TIMEOUT_US 100000

#define SMI230_INT_MODE_PUSH_PULL 0
#define SMI230_INT_MODE_OPEN_DRAIN 1
#define SMI230_INT_ACTIVE_LOW 0
#define SMI230_INT_ACTIVE_HIGH 1

#define SMI230_ANYMOTION_ADR 0x00
#define SMI230_DATA_SYNC_ADR 0x02
#define SMI230_HIGH_G_TH_ADR 0x03
#define SMI230_HIGH_G_EN_ADR 0x04
#define SMI230_HIGH_G_DUR_ADR 0x05
#define SMI230_LOW_G_TH_ADR 0x06
#define SMI230_LOW_G_EN_ADR 0x07
#define SMI230_LOW_G_DUR_ADR 0x08
#define SMI230_ORIENT_EN_ADR 0x09
#define SMI230_ORIENT_HYST_ADR 0x0A
#define SMI230_NOMOTION_ADR 0x0B

/* Fields of the high-g, low-g and orientation feature words. */
#define SMI230_HIGH_G_TH_MASK GENMASK(14, 0)
#define SMI230_HIGH_G_HYST_MASK GENMASK(11, 0)
#define SMI230_HIGH_G_X_EN BIT(12)
#define SMI230_HIGH_G_Y_EN BIT(13)
#define SMI230_HIGH_G_Z_EN BIT(14)
#define SMI230_HIGH_G_AXES_EN GENMASK(14, 12)
#define SMI230_HIGH_G_EN BIT(15)
#define SMI230_HIGH_G_DUR_MASK GENMASK(11, 0)
#define SMI230_LOW_G_TH_MASK GENMASK(14, 0)
#define SMI230_LOW_G_HYST_MASK GENMASK(11, 0)
#define SMI230_LOW_G_EN BIT(12)
#define SMI230_LOW_G_DUR_MASK GENMASK(11, 0)
#define SMI230_ORIENT_EN BIT(0)
#define SMI230_ORIENT_UD_EN BIT(1)
#define SMI230_ORIENT_MODE_MASK GENMASK(3, 2)
#define SMI230_ORIENT_BLOCKING_MASK GENMASK(5, 4)
#define SMI230_ORIENT_THETA_MASK GENMASK(11, 6)
#define SMI230_ORIENT_HYST_MASK GENMASK(10, 0)

/* SMI230_REG_ORIENT_HIGHG_OUT_REG */
#define SMI230_ORIENT_PL_MASK GENMASK(1, 0)
#define SMI230_ORIENT_FACE_DOWN BIT(2)
#define SMI230_HIGH_G_AXES_MASK GENMASK(5, 3)
#define SMI230_HIGH_G_NEGATIVE BIT(6)

/* INTx_MAP bits of all feature interrupts except data sync. */
#define SMI230_ACC_FEATURE_INT_MAP 0x3E

/*
 * The data-sync interrupt is preceded by six or seven short pulses about 50 us
 * apart (100 or 150 us where pulses are missing); it follows 0.27 to 0.33 ms
 * after the first one, as measured at 100, 200 and 400 Hz. QUIET is the time
 * without a pulse after which they have ended, BURST bounds the wait for it.
 */
#define SMI230_DATA_SYNC_BURST_US 600
#define SMI230_DATA_SYNC_QUIET_US 200
#define SMI230_DATA_SYNC_OFF 0x00
#define SMI230_DATA_SYNC_400HZ 0x01
#define SMI230_DATA_SYNC_1000HZ 0x02
#define SMI230_DATA_SYNC_2000HZ 0x03
#define SMI230_DATA_SYNC_100HZ 0x04
#define SMI230_DATA_SYNC_200HZ 0x05

#define SMI230_CONFIG_STATUS_MASK 0x07
#define SMI230_FEATURE_REG_BASE 0x10

/*
 * Any-motion (words 0x00, 0x01) and no-motion (0x0B, 0x0C) share one layout:
 * threshold and enable in the first word, duration and axes in the second.
 */
#define SMI230_MOTION_TH_MASK GENMASK(10, 0)
#define SMI230_MOTION_EN BIT(11)
#define SMI230_MOTION_DUR_MASK GENMASK(12, 0)
#define SMI230_MOTION_X_EN BIT(13)
#define SMI230_MOTION_Y_EN BIT(14)
#define SMI230_MOTION_Z_EN BIT(15)
#define SMI230_MOTION_AXES_EN GENMASK(15, 13)

struct smi230_sensor_data {
	s16 x;
	s16 y;
	s16 z;
};

/*
 * in_anglvel scales in rad/s per LSB, (dps * pi / 180) / 2^15, as
 * IIO_VAL_INT_PLUS_NANO pairs for 125, 250, 500, 1000 and 2000 dps.
 */
static inline const int *smi230_gyro_scales(int *length)
{
	static const int scales[] = {
		0, 66579, /* 125 dps */
		0, 133158, /* 250 dps */
		0, 266316, /* 500 dps */
		0, 532632, /* 1000 dps */
		0, 1065264, /* 2000 dps */
	};

	*length = ARRAY_SIZE(scales);
	return scales;
}

/* in_anglvel scale in nano rad/s per LSB for a gyro RANGE register value. */
static inline int smi230_gyro_scale_nano(unsigned int range)
{
	int length;
	const int *scales = smi230_gyro_scales(&length);

	/* RANGE counts down from 2000 dps (0) to 125 dps (4). */
	if (range > SMI230_GYRO_RANGE_125_DPS)
		return -EINVAL;
	return scales[2 * (SMI230_GYRO_RANGE_125_DPS - range) + 1];
}

enum {
	SMI230_ACC_X,
	SMI230_ACC_Y,
	SMI230_ACC_Z,
#ifdef CONFIG_SMI230_DATA_SYNC
	DSYNC_GYRO_X,
	DSYNC_GYRO_Y,
	DSYNC_GYRO_Z,
#endif
	SMI230_ACC_TEMP,
	SMI230_SCAN_TIMESTAMP,
};

union smi230acc_fifo_config0 {
	struct {
		u8 mode : 1; /*! FIFO mode */
		u8 be1 : 1; /*! must be 1 */
		u8 reserved : 6; /*! Reserved */
	} fields;
	int value;
};

union smi230acc_fifo_config1 {
	struct {
		u8 reserved : 2; /*! Reserved */
		u8 int2_en : 1; /*! enable storing of captured interrupt events at pin INT1 */
		u8 int1_en : 1; /*! enable storing of captured interrupt events at pin INT2 */
		u8 be1 : 2; /*! must be 1 */
		u8 acc_en : 1; /*! enables storing of accelerometer sensor data */
		u8 reserved2 : 1; /*! Reserved */
	} fields;
	int value;
};

union smi230acc_int_status0 {
	struct {
		u8 data_sync_out : 1; /*! data_sync interrupt */
		u8 any_mot_out : 1; /*! any-motion interrupt */
		u8 high_g_out : 1; /*! high-g interrupt */
		u8 low_g_out : 1; /*! low-g interrupt */
		u8 orient_out : 1; /*! orientation interrupt */
		u8 no_mot_out : 1; /*! no-motion interrupt */
		u8 reserved : 2; /*! reserved*/
	} fields;
	int value;
};

union smi230acc_int_status1 {
	struct {
		u8 fful_int : 1; /*! FIFO full interrupt */
		u8 fwm_int : 1; /*! FIFO watermark interrupt */
		u8 reserved : 5; /*! Reserved */
		u8 drdy : 1; /*! new data interrupt */
	} fields;
	int value;
};

union smi230acc_acc_conf {
	struct {
		u8 odr : 4; /*! Output data rate */
		u8 bw : 3; /*! filter setting */
		u8 reserved : 1; /*! Reserved */
	} fields;
	int value;
};

union smi230acc_pwr_conf {
	struct {
		u8 pwr_conf : 3; /*! acc_pwr_save */
		u8 reserved : 5; /*! Reserved */
	} fields;
	int value;
};

union smi230acc_range {
	struct {
		u8 range : 2; /*! acc_range */
		u8 reserved : 6; /*! Reserved */
	} fields;
	int value;
};

union smi230acc_pwr_ctrl {
	struct {
		u8 pwr_ctrl : 8; /*! acc_pwr_ctrl */
	} fields;
	int value;
};

union smi230acc_data_int_mapping {
	struct {
		u8 int1_fful : 1; /*! map fifo full to int1*/
		u8 int1_fwm : 1; /*! map fifo wm to int1*/
		u8 int1_drdy : 1; /*! map data ready to int1*/
		u8 reserved1 : 1; /*! Reserved */
		u8 int2_fful : 1; /*! map fifo full to int2*/
		u8 int2_fwm : 1; /*! map fifo wm to int2*/
		u8 int2_drdy : 1; /*! map data ready to int2*/
		u8 reserved2 : 1; /*! Reserved */
	} fields;
	int value;
};

union smi230acc_feature_int1_mapping {
	struct {
		u8 data_sync_out : 1; /*! map data sync to int1*/
		u8 any_mot_out : 1; /*! map any motion to int1*/
		u8 high_g_out : 1; /*! map high g to int1*/
		u8 low_g_out : 1; /*! map low g to int1 */
		u8 orient_out : 1; /*! map orientation full to int1*/
		u8 no_mot_out : 1; /*! map no motionto int1*/
		u8 reserved : 2; /*! Reserved*/
	} fields;
	int value;
};

union smi230acc_feature_int2_mapping {
	struct {
		u8 data_sync_out : 1; /*! map data sync to int2*/
		u8 any_mot_out : 1; /*! map any motion to int2*/
		u8 high_g_out : 1; /*! map high g to int2*/
		u8 low_g_out : 1; /*! map low g to int2*/
		u8 orient_out : 1; /*! map orientation full to int2*/
		u8 no_mot_out : 1; /*! map no motionto int2*/
		u8 reserved : 2; /*! Reserved*/
	} fields;
	int value;
};

union smi230acc_int1_conf {
	struct {
		u8 reserved1 : 1; /*!Reserved*/
		u8 int1_lvl : 1; /*! configures active state */
		u8 int1_od : 1; /*! configures pin behavior*/
		u8 int1_out : 1; /*! enable INT1 as output pin*/
		u8 int1_in : 1; /*! enable INT1 as input pin*/
		u8 reserved2 : 3; /*! Reserved */
	} fields;
	int value;
};

union smi230acc_int2_conf {
	struct {
		u8 reserved1 : 1; /*!Reserved*/
		u8 int2_lvl : 1; /*! configures active state */
		u8 int2_od : 1; /*! configures pin behavior*/
		u8 int2_out : 1; /*! enable INT1 as output pin*/
		u8 int2_in : 1; /*! enable INT1 as input pin*/
		u8 reserved2 : 3; /*! Reserved */
	} fields;
	int value;
};

struct smi230acc_cfg {
	union smi230acc_pwr_conf pwr_conf;
	union smi230acc_pwr_ctrl pwr_ctrl;
	union smi230acc_acc_conf acc_conf;
	union smi230acc_range range;
	union smi230acc_data_int_mapping data_int_mapping;
	union smi230acc_feature_int1_mapping feature_int1_mapping;
	union smi230acc_feature_int2_mapping feature_int2_mapping;
	union smi230acc_int1_conf int1_conf;
	union smi230acc_int2_conf int2_conf;
	union smi230acc_fifo_config0 fifo_config0;
	union smi230acc_fifo_config1 fifo_config1;
	u16 fifo_wm_in_frame;
	int irq;
	u8 irq_lvl;
};

#if LINUX_VERSION_CODE < KERNEL_VERSION(5, 19, 0)
#define iio_device_get_current_mode(indio_dev) (indio_dev)->currentmode
#endif

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 2, 0)
/* Prefixed so a vendor backport of the 6.2 helpers cannot collide. */
static inline int smi230_claim_buffer_mode(struct iio_dev *indio_dev)
{
	mutex_lock(&indio_dev->mlock);

	if (iio_buffer_enabled(indio_dev))
		return 0;

	mutex_unlock(&indio_dev->mlock);
	return -EBUSY;
}

static inline void smi230_release_buffer_mode(struct iio_dev *indio_dev)
{
	mutex_unlock(&indio_dev->mlock);
}

#define iio_device_claim_buffer_mode smi230_claim_buffer_mode
#define iio_device_release_buffer_mode smi230_release_buffer_mode
#endif

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 15, 0)
static inline bool iio_device_claim_direct(struct iio_dev *indio_dev)
{
	return !iio_device_claim_direct_mode(indio_dev);
}

#define iio_device_release_direct(indio_dev) \
	iio_device_release_direct_mode(indio_dev)
#endif

/*
 * Result of the last completed self test. Writing 1 to self_test runs it;
 * reading returns the result without accessing the sensor.
 */
enum smi230_self_test {
	SMI230_SELF_TEST_NOT_RUN,
	SMI230_SELF_TEST_PASSED,
	SMI230_SELF_TEST_FAILED,
};

/* Returned by the self-test functions when the test ran and did not pass. */
#define SMI230_SELF_TEST_FAIL 1

static inline ssize_t smi230_self_test_show(enum smi230_self_test result,
					    char *buf)
{
	static const char *const names[] = {
		[SMI230_SELF_TEST_NOT_RUN] = "not_run",
		[SMI230_SELF_TEST_PASSED] = "passed",
		[SMI230_SELF_TEST_FAILED] = "failed",
	};

	return sysfs_emit(buf, "%s\n", names[result]);
}

/* Only a completed run, passed or failed, replaces the stored result. */
static inline void smi230_self_test_record(enum smi230_self_test *result,
					   int ret)
{
	if (ret >= 0)
		WRITE_ONCE(*result, ret ? SMI230_SELF_TEST_FAILED :
					  SMI230_SELF_TEST_PASSED);
}

/*
 * What delivers the samples of one IIO device: the device trigger, driven by
 * the host interrupt or by the polling timer, and the work that continues a
 * FIFO drain. The accelerometer and the gyroscope each have one.
 */
struct smi230_producers {
	struct iio_trigger *trig;
	/* Serializes the timer attributes; not taken by suspend and resume. */
	struct mutex timer_lock;
	/* Polls trig every timer_period while timer_enable is set. */
	struct hrtimer timer;
	bool timer_enable;
	ktime_t timer_period;
	/* FIFO samples on their way to the IIO buffer, under the IIO mlock. */
	struct smi230_fifo_batch fifo_batch;
	/* The FIFO interrupt is unmapped because samples were held. */
	bool fifo_irq_off;
	/*
	 * Continues a drain that used up its passes, or that stopped because
	 * the IIO buffer was full.
	 */
	struct delayed_work fifo_work;
	/* Stopped by suspend and not yet restarted by resume. */
	bool pm_paused;
};

static inline enum hrtimer_restart smi230_timer_callback(struct hrtimer *t)
{
	struct smi230_producers *p =
		container_of(t, struct smi230_producers, timer);

	iio_trigger_poll(p->trig);

	hrtimer_forward_now(t, p->timer_period);
	return HRTIMER_RESTART;
}

/* Shortest polling period: the fastest output data rate, 2000 Hz. */
#define SMI230_TIMER_PERIOD_MIN_NS (500 * NSEC_PER_USEC)

/* The polling timer is off by default and has a period of 10 ms. */
static inline void smi230_timer_setup(struct smi230_producers *p)
{
	mutex_init(&p->timer_lock);
	p->timer_period = 10 * NSEC_PER_MSEC;
	p->timer_enable = false;
	hrtimer_init(&p->timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	p->timer.function = smi230_timer_callback;
}

/*
 * devm action; runs after IIO unregister, when sysfs can no longer re-arm the
 * timer and no read can ask for held FIFO samples, which re-arms fifo_work.
 */
static inline void smi230_cancel_producers(void *arg)
{
	struct smi230_producers *p = arg;

	hrtimer_cancel(&p->timer);
	cancel_delayed_work_sync(&p->fifo_work);
}

/*
 * Held FIFO samples wait for the consumer to read. Nothing tells the driver
 * when it has, and the FIFO interrupt is unmapped meanwhile, so fifo_work has
 * to try again, also to map it again. Called with buffer mode claimed, or
 * while the interrupt is off and the work cancelled.
 */
static inline void smi230_fifo_retry(struct smi230_producers *p)
{
	if (smi230_fifo_batch_held(&p->fifo_batch) || p->fifo_irq_off)
		schedule_delayed_work(&p->fifo_work,
				      msecs_to_jiffies(SMI230_FIFO_RETRY_MS));
}

/*
 * While samples are held, the FIFO is not read and stays at the watermark,
 * which keeps the interrupt pin asserted: a level triggered host interrupt
 * would fire without end. The FIFO interrupt is therefore unmapped while
 * samples are held, and mapped again by the first drain or flush that finds
 * none held. The FIFO may be at the watermark then: it was not read while
 * samples were held, or samples arrived since. Whether mapping a condition
 * that holds gives an edge is not specified, and without one an edge
 * triggered stream would stall: if at_wm() finds the FIFO at the watermark,
 * or cannot read its level, fifo_work drains it at once. map() writes the
 * mapping of the sensor.
 */
static inline void smi230_fifo_irq_update(struct smi230_producers *p,
					  void *data,
					  int (*map)(void *data, bool on),
					  bool (*at_wm)(void *data))
{
	if (smi230_fifo_batch_held(&p->fifo_batch)) {
		if (!p->fifo_irq_off && !map(data, false))
			p->fifo_irq_off = true;
	} else if (p->fifo_irq_off && !map(data, true)) {
		p->fifo_irq_off = false;
		if (at_wm(data))
			schedule_delayed_work(&p->fifo_work, 0);
	}
	smi230_fifo_retry(p);
}

static inline ssize_t smi230_timer_enable_show(struct smi230_producers *p,
					       char *buf)
{
	return sprintf(buf, "%u\n", p->timer_enable ? 1 : 0);
}

/* allowed: whether this build can deliver polled samples. */
static inline ssize_t smi230_timer_enable_store(struct smi230_producers *p,
						const char *buf, size_t len,
						bool allowed)
{
	unsigned long val;

	if (kstrtoul(buf, 10, &val) || val > 1)
		return -EINVAL;
	if (val && !allowed)
		return -EOPNOTSUPP;

	mutex_lock(&p->timer_lock);
	p->timer_enable = val;
	if (!val)
		hrtimer_cancel(&p->timer);
	/* After a failed resume, the next successful resume starts it. */
	else if (!p->pm_paused)
		hrtimer_start(&p->timer, p->timer_period, HRTIMER_MODE_REL);
	mutex_unlock(&p->timer_lock);

	return len;
}

static inline ssize_t smi230_timer_period_show(struct smi230_producers *p,
					       char *buf)
{
	return sprintf(buf, "%lld ns\n", p->timer_period);
}

static inline ssize_t smi230_timer_period_store(struct smi230_producers *p,
						const char *buf, size_t len)
{
	unsigned long long ns;

	if (kstrtoull(buf, 10, &ns))
		return -EINVAL;

	if (ns < SMI230_TIMER_PERIOD_MIN_NS || ns > KTIME_MAX)
		return -EINVAL;

	mutex_lock(&p->timer_lock);
	/* The callback reads the period: stop it before the period changes. */
	hrtimer_cancel(&p->timer);
	/* Not ktime_set(): its nanoseconds are unsigned long, 32 bits on ARM. */
	p->timer_period = ns_to_ktime(ns);
	if (p->timer_enable && !p->pm_paused)
		hrtimer_start(&p->timer, p->timer_period, HRTIMER_MODE_REL);
	mutex_unlock(&p->timer_lock);

	return len;
}

/*
 * Stop everything that delivers samples before the sensor is suspended.
 * User space is frozen during system sleep, so timer_enable is stable.
 */
static inline void smi230_pause_producers(struct iio_dev *indio_dev,
					  struct smi230_producers *p, int irq)
{
	if (p->timer_enable)
		hrtimer_cancel(&p->timer);
	if (!p->pm_paused && irq > 0)
		disable_irq(irq);
	cancel_delayed_work_sync(&p->fifo_work);
	/* The timer only wakes the poll thread; wait for that thread too. */
	if (iio_buffer_enabled(indio_dev) &&
	    iio_device_get_current_mode(indio_dev) == INDIO_BUFFER_TRIGGERED &&
	    indio_dev->pollfunc->irq > 0)
		synchronize_irq(indio_dev->pollfunc->irq);
	p->pm_paused = true;
}

static inline void smi230_restart_producers(struct smi230_producers *p, int irq)
{
	p->pm_paused = false;
	if (p->timer_enable)
		hrtimer_start(&p->timer, p->timer_period, HRTIMER_MODE_REL);
	/* The pause cancelled the work that delivers held FIFO samples. */
	smi230_fifo_retry(p);
	if (irq > 0)
		enable_irq(irq);
}

struct smi230acc_data {
	struct device *dev;
	struct regmap *regmap;
	struct smi230_producers prod;
	/*
	 * Feature memory, range, ACC_CONF, power mode and the self test; taken
	 * after the IIO mlock and before the gyro sync lock.
	 */
	struct mutex feat_lock;
	enum smi230_self_test self_test;
	/* ud_en as last written, under feat_lock; tells if orient_fud is valid. */
	bool orient_ud_en;
	struct smi230acc_cfg cfg;
	union smi230acc_int_status0 int_status0;
	union smi230acc_int_status1 int_status1;
	/* Monotonic time of the last hard interrupt. */
	atomic64_t irq_ns;
	/* irq_ns of the last interrupt taken as data ready; 0 = none yet. */
	s64 drdy_irq_ns;
	/* Time of the last FIFO sample read; 0 restarts the timeline. */
	s64 last_timestamp;
	/* Nominal sample period the FIFO timeline was built with. */
	s64 fifo_period;
	struct iio_dev *indio_dev;
	/* Time stamp of the last synchronized sample, in the IIO clock. */
	s64 last_data_sync_timestamp;
	/* Monotonic time of the status read that took that sample. */
	s64 sync_read_ns;
	/* Period of the synchronized output; 0 while data sync is off. */
	s64 sync_period_ns;
	/* irq_ns of the last interrupt taken as a synchronized sample. */
	s64 sync_irq_ns;
	u8 pm_saved_pwr;
	/* Temperature read with the FIFO samples of prod.fifo_batch. */
	int fifo_temp;
	u8 fifo_buf[SMI230_ACC_MAX_FIFO_BYTES];
	struct smi230_sensor_data
		fifo_sample_buf[SMI230_ACC_FIFO_SAMPLE_CAPACITY];
	/* Largest scan: every data channel plus an 8-byte aligned timestamp. */
	struct {
		s16 chans[SMI230_SCAN_TIMESTAMP];
		aligned_s64 timestamp;
	} scan;
};

enum {
	SMI230_GYRO_X,
	SMI230_GYRO_Y,
	SMI230_GYRO_Z,
};

union smi230gyro_fifo_config1 {
	struct {
		u8 reserved : 6; /*! Reserved */
		u8 fixbit : 2; /*! as work around of the FIFO Data Inconsistency, not defined in TCD */
		u8 fifo_mode : 2; /*! fifo_mode */
	} fields;
	int value;
};

union smi230gyro_int_status1 {
	struct {
		u8 reserved1 : 4; /*! Reserved */
		u8 fifo_int : 1; /*! FIFO  interrupt */
		u8 reserved2 : 2; /*! Reserved */
		u8 data_int : 1; /*! new data interrupt */
	} fields;
	int value;
};

union smi230gyro_bw_odr {
	struct {
		u8 bw : 4; /*! bw_odr */
		u8 reserved : 4; /*! Reserved */
	} fields;
	int value;
};

union smi230gyro_lpm1 {
	struct {
		u8 pwr : 8; /*! power mode */
	} fields;
	int value;
};

union smi230gyro_range {
	struct {
		u8 range : 3; /*! range */
		u8 reserved : 5; /*! Reserved */
	} fields;
	int value;
};

union smi230gyro_data_int_mapping {
	struct {
		u8 int3_data : 1; /*! Map new data interrupt to the INT3  */
		u8 reserved1 : 1; /*! Reserved */
		u8 int3_fifo : 1; /*! Map FIFO interrupt to the INT3  */
		u8 reserved2 : 2; /*! Reserved */
		u8 int4_fifo : 1; /*! Map FIFO interrupt to the INT4 */
		u8 reserved3 : 1; /*! Reserved */
		u8 int4_data : 1; /*! Map new data interrupt to the INT4*/
	} fields;
	int value;
};

union smi230gyro_int_conf {
	struct {
		u8 int3_lvl : 1; /*! Active level for INT3 */
		u8 int3_od : 1; /*! Behavior for INT3 pin */
		u8 int4_lvl : 1; /*! Active level for INT4 */
		u8 int4_od : 1; /*! Behavior for INT4 */
		u8 reserved : 4; /*! Reserved */
	} fields;
	int value;
};

union smi230gyro_int_ctrl {
	struct {
		u8 reserved : 6; /*! Reserved */
		u8 fifo_en : 1; /*! enables the FIFO interrupt */
		u8 data_en : 1; /*! enables the new data interrupt */
	} fields;
	int value;
};

struct smi230gyro_cfg {
	union smi230gyro_bw_odr bw_odr;
	union smi230gyro_lpm1 pwr_ctrl;
	union smi230gyro_range range;
	union smi230gyro_data_int_mapping data_int_mapping;
	union smi230gyro_int_conf int_conf;
	union smi230gyro_int_ctrl int_ctrl;
	union smi230gyro_fifo_config1 fifo_config1;
	u16 fifo_wm_in_frame;
	int irq;
	u8 irq_lvl;
};

struct smi230gyro_data {
	struct device *dev;
	struct regmap *regmap;
	struct smi230_producers prod;
	struct smi230gyro_cfg cfg;
	/* Serializes power mode changes, the deep-suspend context and BIST. */
	struct mutex pwr_lock;
	enum smi230_self_test self_test;
	/* Deep suspend loses the configuration; restored on the next wake. */
	u8 deep_ctx[SMI230_GYRO_DEEP_CTX_REGS];
	bool deep_ctx_saved;
	/* Time of the last FIFO sample read; 0 restarts the timeline. */
	s64 last_timestamp;
	/* Nominal sample period the FIFO timeline was built with. */
	s64 fifo_period;
	struct iio_dev *indio_dev;
	/*
	 * Monotonic deadline (ns) until which gyroscope frames are dropped to
	 * skip the filter-settling transient after a wake into normal mode or
	 * a stream start; 0 = disabled.
	 */
	atomic64_t discard_until_ns;
	union smi230gyro_int_status1 int_status1;
	/* Monotonic time of the last hard interrupt. */
	atomic64_t irq_ns;
	/* irq_ns of the last interrupt taken as data ready; 0 = none yet. */
	s64 drdy_irq_ns;
	u8 pm_saved_pwr;
	u8 fifo_buf[SMI230_GYRO_MAX_FIFO_BYTES];
	struct smi230_sensor_data
		fifo_sample_buf[SMI230_GYRO_FIFO_CAPACITY_FRAME];
	/* Largest scan: every data channel plus an 8-byte aligned timestamp. */
	struct {
		s16 chans[SMI230_GYRO_Z + 1];
		aligned_s64 timestamp;
	} scan;
};

int smi230acc_core_probe(struct device *dev, struct regmap *regmap);

int smi230acc_core_suspend(struct device *dev);

int smi230acc_core_resume(struct device *dev);

int smi230gyro_core_probe(struct device *dev, struct regmap *regmap);

int smi230gyro_core_suspend(struct device *dev);

int smi230gyro_core_resume(struct device *dev);

int smi230gyro_sync_cfg_read(unsigned int reg, unsigned int *val);

int smi230gyro_sync_cfg_write(unsigned int reg, unsigned int val);

int smi230gyro_sync_get_data(struct smi230_sensor_data *gyro);

bool smi230gyro_sync_settling(void);

int smi230gyro_sync_publish(struct smi230gyro_data *data);

#endif /* _SMI230_H */
