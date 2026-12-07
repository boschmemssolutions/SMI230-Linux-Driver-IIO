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

#include <linux/delay.h>
#include <linux/regmap.h>
#include <linux/string.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/of_irq.h>
#include <linux/of_gpio.h>
#include <linux/version.h>

#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>
#include <linux/iio/kfifo_buf.h>
#include <linux/iio/buffer.h>
#include <linux/iio/trigger.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/triggered_buffer.h>

#include "smi230.h"

/* In data_sync mode the ODR is configured on the accelerometer via
 * data_sync_odr and the sampling_frequency handlers are compiled out,
 * so do not advertise the standard ABI either - otherwise the sysfs
 * file exists but every read/write fails.
 */
#ifdef CONFIG_SMI230_DATA_SYNC
#define SMI230GYRO_SAMP_FREQ_INFO_MASK 0
#else
#define SMI230GYRO_SAMP_FREQ_INFO_MASK BIT(IIO_CHAN_INFO_SAMP_FREQ)
#endif

#define SMI230GYRO_DATA_CHANNEL(_type, _axis, _index)                          \
	{                                                                      \
		.type = _type, .modified = 1, .channel2 = IIO_MOD_##_axis,     \
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),                  \
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |         \
					    BIT(IIO_CHAN_INFO_ENABLE) |        \
					    SMI230GYRO_SAMP_FREQ_INFO_MASK,    \
		.info_mask_shared_by_type_available =                          \
			BIT(IIO_CHAN_INFO_ENABLE) | BIT(IIO_CHAN_INFO_SCALE) | \
			SMI230GYRO_SAMP_FREQ_INFO_MASK,                        \
		.scan_index = _index,                                          \
		.scan_type = {                                                 \
			.sign = 's',                                           \
			.realbits = 16,                                        \
			.storagebits = 16,                                     \
			.endianness = IIO_LE,                                  \
		},                                                             \
	}

static const struct iio_chan_spec smi230gyro_channels[] = {
	SMI230GYRO_DATA_CHANNEL(IIO_ANGL_VEL, X, SMI230_GYRO_X),
	SMI230GYRO_DATA_CHANNEL(IIO_ANGL_VEL, Y, SMI230_GYRO_Y),
	SMI230GYRO_DATA_CHANNEL(IIO_ANGL_VEL, Z, SMI230_GYRO_Z),
	IIO_CHAN_SOFT_TIMESTAMP(SMI230_SCAN_TIMESTAMP),
};

/* Gyro paired with the accelerometer for data sync; one SMI230 per system. */
static DEFINE_MUTEX(smi230gyro_sync_lock);
static struct smi230gyro_data *smi230gyro_sync_dev;

static int smi230gyro_cfg_read(struct smi230gyro_data *data, unsigned int reg,
			       unsigned int *val);
static int smi230gyro_cfg_write(struct smi230gyro_data *data, unsigned int reg,
				unsigned int val);
static int smi230_gyro_get_data(const struct smi230gyro_data *data,
				struct smi230_sensor_data *gyro);

/* Configuration register of the gyro paired for data sync. */
int smi230gyro_sync_cfg_read(unsigned int reg, unsigned int *val)
{
	int ret = -ENODEV;

	mutex_lock(&smi230gyro_sync_lock);
	if (smi230gyro_sync_dev)
		ret = smi230gyro_cfg_read(smi230gyro_sync_dev, reg, val);
	mutex_unlock(&smi230gyro_sync_lock);

	return ret;
}

int smi230gyro_sync_cfg_write(unsigned int reg, unsigned int val)
{
	int ret = -ENODEV;

	mutex_lock(&smi230gyro_sync_lock);
	if (smi230gyro_sync_dev)
		ret = smi230gyro_cfg_write(smi230gyro_sync_dev, reg, val);
	mutex_unlock(&smi230gyro_sync_lock);

	return ret;
}

/* Angular rate sample of the gyro paired for data sync. */
int smi230gyro_sync_get_data(struct smi230_sensor_data *gyro)
{
	int ret = -ENODEV;

	mutex_lock(&smi230gyro_sync_lock);
	if (smi230gyro_sync_dev)
		ret = smi230_gyro_get_data(smi230gyro_sync_dev, gyro);
	mutex_unlock(&smi230gyro_sync_lock);

	return ret;
}

static void smi230gyro_sync_unpublish(void *data)
{
	mutex_lock(&smi230gyro_sync_lock);
	if (smi230gyro_sync_dev == data)
		smi230gyro_sync_dev = NULL;
	mutex_unlock(&smi230gyro_sync_lock);
}

int smi230gyro_sync_publish(struct smi230gyro_data *data)
{
	int ret = 0;

	if (!IS_ENABLED(CONFIG_SMI230_DATA_SYNC))
		return 0;

	mutex_lock(&smi230gyro_sync_lock);
	if (smi230gyro_sync_dev)
		ret = -EBUSY;
	else
		smi230gyro_sync_dev = data;
	mutex_unlock(&smi230gyro_sync_lock);
	if (ret)
		return dev_err_probe(data->dev, ret,
				     "data sync supports one SMI230 only\n");

	return devm_add_action_or_reset(data->dev, smi230gyro_sync_unpublish,
					data);
}

static int smi230_gyro_get_data(const struct smi230gyro_data *data,
				struct smi230_sensor_data *gyro)
{
	int ret;
	u8 val[6];

	ret = regmap_bulk_read(data->regmap, SMI230_GYRO_X_LSB_REG, val, 6);
	if (ret)
		return ret;

	gyro->x = (s16)(val[1] << 8) | (val[0]); /* Data in X axis */

	gyro->y = (s16)(val[3] << 8) | (val[2]); /* Data in Y axis */

	gyro->z = (s16)(val[5] << 8) | (val[4]); /* Data in Z axis */

	return 0;
}

static int smi230gyro_set_bw(struct smi230gyro_data *data, u8 bw)
{
	int ret;
	data->cfg.bw_odr.fields.bw = bw;
	ret = smi230gyro_cfg_write(data, SMI230_GYRO_BANDWIDTH_REG,
				   data->cfg.bw_odr.value);
	if (ret)
		return ret;

	msleep(SMI230_GYRO_ODR_CHANGE_CONFIG_DELAY);
	return 0;
}

/*
 * Bandwidth and output data rate settings in the order of
 * in_anglvel_sampling_frequency_available: the BANDWIDTH register value, the
 * sampling_frequency value (the wider bandwidth of a rate is the rate plus
 * one), the sample period and the name in the legacy bw_odr attribute.
 */
static const struct {
	u8 bw;
	int hz;
	int period_ns;
	const char *name;
} smi230gyro_odrs[] = {
	{ SMI230_GYRO_BW_12_ODR_100_HZ, 100, 10000000, "bw12_odr100" },
	{ SMI230_GYRO_BW_23_ODR_200_HZ, 200, 5000000, "bw23_odr200" },
	{ SMI230_GYRO_BW_47_ODR_400_HZ, 400, 2500000, "bw47_odr400" },
	{ SMI230_GYRO_BW_116_ODR_1000_HZ, 1000, 1000000, "bw116_odr1000" },
	{ SMI230_GYRO_BW_230_ODR_2000_HZ, 2000, 500000, "bw230_odr2000" },
	{ SMI230_GYRO_BW_523_ODR_2000_HZ, 2001, 500000, "bw523_odr2000" },
	{ SMI230_GYRO_BW_32_ODR_100_HZ, 101, 10000000, "bw32_odr100" },
	{ SMI230_GYRO_BW_64_ODR_200_HZ, 201, 5000000, "bw64_odr200" },
};

/* Index into smi230gyro_odrs for a BANDWIDTH register value, or -EINVAL. */
static int smi230gyro_odr_index(unsigned int bw)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(smi230gyro_odrs); i++)
		if (smi230gyro_odrs[i].bw == bw)
			return i;
	return -EINVAL;
}

#ifndef CONFIG_SMI230_DATA_SYNC
static ssize_t bw_odr_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);

	ret = smi230gyro_cfg_read(data, SMI230_GYRO_BANDWIDTH_REG,
				  &data->cfg.bw_odr.value);
	if (ret)
		return ret;

	ret = smi230gyro_odr_index(data->cfg.bw_odr.fields.bw);
	if (ret < 0)
		return sprintf(buf, "error\n");

	return sprintf(buf, "%s\n", smi230gyro_odrs[ret].name);
}

static ssize_t smi230gyro_get_sampling_frequency(struct smi230gyro_data *data,
						 int *val, int *val2)
{
	int ret;

	ret = smi230gyro_cfg_read(data, SMI230_GYRO_BANDWIDTH_REG,
				  &data->cfg.bw_odr.value);
	if (ret)
		return ret;

	ret = smi230gyro_odr_index(data->cfg.bw_odr.fields.bw);
	if (ret < 0)
		return ret;

	*val = smi230gyro_odrs[ret].hz;
	return 0;
}

static ssize_t bw_odr_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	int ret, i;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);

	if (iio_buffer_enabled(indio_dev))
		return -EBUSY;

	for (i = 0; i < ARRAY_SIZE(smi230gyro_odrs); i++) {
		const char *name = smi230gyro_odrs[i].name;

		if (!strncmp(buf, name, strlen(name)))
			break;
	}
	if (i == ARRAY_SIZE(smi230gyro_odrs))
		return -EINVAL;

	ret = smi230gyro_set_bw(data, smi230gyro_odrs[i].bw);
	if (ret)
		return ret;

	return count;
}

static ssize_t smi230gyro_set_sampling_frequency(struct smi230gyro_data *data,
						 int val, int val2)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(smi230gyro_odrs); i++)
		if (smi230gyro_odrs[i].hz == val)
			return smi230gyro_set_bw(data, smi230gyro_odrs[i].bw);

	dev_info(data->dev, "GYRO write_odr: val2=%d out of range\n", val2);
	return -EINVAL;
}

#endif

static ssize_t pwr_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);

	/* LPM1 reads back as normal while in deep suspend. */
	switch (data->cfg.pwr_ctrl.fields.pwr) {
	case SMI230_GYRO_PM_NORMAL:
		return sprintf(buf, "normal\n");
	case SMI230_GYRO_PM_SUSPEND:
		return sprintf(buf, "suspend\n");
	case SMI230_GYRO_PM_DEEP_SUSPEND:
		return sprintf(buf, "deep_suspend\n");
	default:
		return sprintf(buf, "error\n");
	}

	return 0;
}

static int smi230gyro_get_enable(struct smi230gyro_data *data, int *val)
{
	switch (data->cfg.pwr_ctrl.fields.pwr) {
	case SMI230_GYRO_PM_NORMAL:
		*val = 1;
		break;
	case SMI230_GYRO_PM_SUSPEND:
		*val = 0;
		break;
	case SMI230_GYRO_PM_DEEP_SUSPEND:
		*val = 2;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static void smi230gyro_arm_settling(struct smi230gyro_data *data)
{
	s64 until = ktime_get_ns() +
		    (s64)SMI230_GYRO_SETTLING_DISCARD_MS * NSEC_PER_MSEC;

	/* No samples until a deep-suspend configuration is restored. */
	lockdep_assert_held(&data->pwr_lock);
	if (data->deep_ctx_saved)
		until = S64_MAX;
	atomic64_set(&data->discard_until_ns, until);
}

static int smi230gyro_write_power(struct smi230gyro_data *data, u8 pwr)
{
	union smi230gyro_lpm1 pwr_ctrl = data->cfg.pwr_ctrl;
	bool wake = pwr == SMI230_GYRO_PM_NORMAL &&
		    pwr_ctrl.fields.pwr != SMI230_GYRO_PM_NORMAL;
	bool deep_wake = wake &&
			 pwr_ctrl.fields.pwr == SMI230_GYRO_PM_DEEP_SUSPEND;
	int ret;

	/* Hold back samples through the start-up delay as well. */
	if (wake)
		atomic64_set(&data->discard_until_ns, S64_MAX);

	pwr_ctrl.fields.pwr = pwr;
	ret = regmap_write(data->regmap, SMI230_GYRO_LPM1_REG, pwr_ctrl.value);
	if (ret) {
		/* The sensor may have woken anyway. */
		if (wake)
			smi230gyro_arm_settling(data);
		return ret;
	}
	data->cfg.pwr_ctrl = pwr_ctrl;

	/*
	 * The gyroscope needs its datasheet start-up time to spin up and let the
	 * internal low-pass filter settle after a power-mode change. Without this
	 * wait the first samples read after switching to normal mode contain a
	 * large decaying transient (several rad/s). Block here, mirroring the
	 * accelerometer power path, so data delivered to user space is valid.
	 */
	if (pwr == SMI230_GYRO_PM_NORMAL) {
		msleep(deep_wake ? SMI230_GYRO_DEEP_SUSPEND_WAKE_DELAY :
				   SMI230_GYRO_POWER_MODE_CONFIG_DELAY);
		/* Only a real wake restarts the filter transient. */
		if (wake)
			smi230gyro_arm_settling(data);
	} else if (!data->deep_ctx_saved) {
		atomic64_set(&data->discard_until_ns, 0);
	}

	return 0;
}

/* Configuration registers lost in deep suspend; interrupts come last. */
static const struct {
	u8 reg;
	u8 mask;
} smi230gyro_deep_ctx[] = {
	{ SMI230_GYRO_RANGE_REG, 0xFF },
	/* Bit 7 is reserved. */
	{ SMI230_GYRO_BANDWIDTH_REG, 0x0F },
	{ SMI230_GYRO_RATE_HBW_REG, 0xFF },
	{ SMI230_GYRO_FIFO_EXT_INT_S_REG, 0xFF },
	{ SMI230_GYRO_FIFO_CONFIG_0_ADDR, 0xFF },
	{ SMI230_GYRO_FIFO_CONFIG_1_ADDR, 0xFF },
	{ SMI230_GYRO_WM_INT_REG, 0xFF },
	{ SMI230_GYRO_INT3_INT4_IO_CONF_REG, 0xFF },
	{ SMI230_GYRO_INT3_INT4_IO_MAP_REG, 0xFF },
	{ SMI230_GYRO_INT_CTRL_REG, 0xFF },
};

static_assert(ARRAY_SIZE(smi230gyro_deep_ctx) == SMI230_GYRO_DEEP_CTX_REGS);

static int smi230gyro_save_deep_ctx(struct smi230gyro_data *data)
{
	unsigned int val;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(smi230gyro_deep_ctx); i++) {
		ret = regmap_read(data->regmap, smi230gyro_deep_ctx[i].reg,
				  &val);
		if (ret)
			return ret;
		data->deep_ctx[i] = val;
	}
	data->deep_ctx_saved = true;
	atomic64_set(&data->discard_until_ns, S64_MAX);

	return 0;
}

static int smi230gyro_restore_deep_ctx(struct smi230gyro_data *data)
{
	unsigned int val;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(smi230gyro_deep_ctx); i++) {
		u8 reg = smi230gyro_deep_ctx[i].reg;
		u8 mask = smi230gyro_deep_ctx[i].mask;
		u8 saved = data->deep_ctx[i] & mask;

		ret = regmap_write(data->regmap, reg, saved);
		if (!ret)
			ret = regmap_read(data->regmap, reg, &val);
		if (ret)
			return ret;
		if ((val & mask) != saved) {
			dev_err(data->dev,
				"gyro reg 0x%02x restored as 0x%02x, expected 0x%02x\n",
				reg, val, saved);
			return -EIO;
		}
	}
	data->deep_ctx_saved = false;

	return 0;
}

/*
 * A gyroscope that enters suspend during its new data pulse holds the
 * interrupt pin active until it wakes. On INT3 this stops the data
 * synchronization of the accelerometer until the accelerometer is reset, so
 * a data-sync build keeps the new data interrupt off while the gyroscope is
 * not in normal mode.
 */
static int smi230gyro_sync_drdy_enable(struct smi230gyro_data *data,
				       bool enable)
{
	union smi230gyro_int_ctrl int_ctrl;
	unsigned int val;
	int ret;

	if (!IS_ENABLED(CONFIG_SMI230_DATA_SYNC))
		return 0;

	ret = regmap_read(data->regmap, SMI230_GYRO_INT_CTRL_REG, &val);
	if (ret)
		return ret;
	int_ctrl.value = val;
	int_ctrl.fields.data_en = enable;
	ret = regmap_write(data->regmap, SMI230_GYRO_INT_CTRL_REG,
			   int_ctrl.value);
	if (ret)
		return ret;

	/* Let a pulse that has already begun end. */
	if (!enable)
		usleep_range(SMI230_GYRO_DRDY_PULSE_MAX_US,
			     2 * SMI230_GYRO_DRDY_PULSE_MAX_US);

	return 0;
}

static int __smi230gyro_set_power(struct smi230gyro_data *data, u8 pwr)
{
	u8 cur = data->cfg.pwr_ctrl.fields.pwr;
	bool leave_normal;
	int ret;

	lockdep_assert_held(&data->pwr_lock);

	/* Suspend and deep suspend can only be left to normal mode. */
	if (cur != SMI230_GYRO_PM_NORMAL && pwr != SMI230_GYRO_PM_NORMAL &&
	    cur != pwr) {
		ret = __smi230gyro_set_power(data, SMI230_GYRO_PM_NORMAL);
		if (ret)
			return ret;
		cur = SMI230_GYRO_PM_NORMAL;
	}

	/* A backup not yet restored is still the configuration to keep. */
	if (pwr == SMI230_GYRO_PM_DEEP_SUSPEND &&
	    cur == SMI230_GYRO_PM_NORMAL && !data->deep_ctx_saved) {
		ret = smi230gyro_save_deep_ctx(data);
		if (ret)
			return ret;
	}

	/* After the backup, which keeps the interrupt enabled for the wake. */
	leave_normal = cur == SMI230_GYRO_PM_NORMAL &&
		       pwr != SMI230_GYRO_PM_NORMAL;
	if (leave_normal) {
		ret = smi230gyro_sync_drdy_enable(data, false);
		if (ret)
			return ret;
	}

	ret = smi230gyro_write_power(data, pwr);
	if (ret) {
		if (leave_normal)
			smi230gyro_sync_drdy_enable(data, true);
		return ret;
	}

	if (pwr != SMI230_GYRO_PM_NORMAL)
		return 0;

	/* A failed restore is retried on the next request for normal mode. */
	if (data->deep_ctx_saved) {
		ret = smi230gyro_restore_deep_ctx(data);
		if (ret)
			return ret;
		smi230gyro_arm_settling(data);
	}

	return smi230gyro_sync_drdy_enable(data, true);
}

static int smi230gyro_set_power(struct smi230gyro_data *data, u8 pwr)
{
	int ret;

	mutex_lock(&data->pwr_lock);
	ret = __smi230gyro_set_power(data, pwr);
	mutex_unlock(&data->pwr_lock);

	return ret;
}

static int smi230gyro_deep_ctx_index(unsigned int reg)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(smi230gyro_deep_ctx); i++)
		if (smi230gyro_deep_ctx[i].reg == reg)
			return i;
	return -1;
}

/* While a deep-suspend backup is pending it holds the configuration. */
static int smi230gyro_cfg_read(struct smi230gyro_data *data, unsigned int reg,
			       unsigned int *val)
{
	int i = smi230gyro_deep_ctx_index(reg);
	int ret = 0;

	mutex_lock(&data->pwr_lock);
	if (i >= 0 && data->deep_ctx_saved)
		*val = data->deep_ctx[i];
	else
		ret = regmap_read(data->regmap, reg, val);
	mutex_unlock(&data->pwr_lock);

	return ret;
}

static int smi230gyro_cfg_write(struct smi230gyro_data *data, unsigned int reg,
				unsigned int val)
{
	int i = smi230gyro_deep_ctx_index(reg);
	int ret = 0;

	mutex_lock(&data->pwr_lock);
	if (i >= 0 && data->deep_ctx_saved)
		data->deep_ctx[i] = val;
	else
		ret = regmap_write(data->regmap, reg, val);
	mutex_unlock(&data->pwr_lock);

	return ret;
}

static ssize_t pwr_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);
	u8 pwr;

	if (strncmp(buf, "normal", 6) == 0)
		pwr = SMI230_GYRO_PM_NORMAL;
	else if (strncmp(buf, "suspend", 7) == 0)
		pwr = SMI230_GYRO_PM_SUSPEND;
	else if (strncmp(buf, "deep_suspend", 12) == 0)
		pwr = SMI230_GYRO_PM_DEEP_SUSPEND;
	else
		return -EINVAL;

	ret = smi230gyro_set_power(data, pwr);
	if (ret)
		return ret;
	return count;
}

static int smi230gyro_set_enable(struct smi230gyro_data *data, int enable_val)
{
	switch (enable_val) {
	case 0:
		return smi230gyro_set_power(data, SMI230_GYRO_PM_SUSPEND);
	case 1:
		return smi230gyro_set_power(data, SMI230_GYRO_PM_NORMAL);
	case 2:
		return smi230gyro_set_power(data, SMI230_GYRO_PM_DEEP_SUSPEND);
	default:
		return -EINVAL;
	}
	return 0;
}

static ssize_t range_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);

	ret = smi230gyro_cfg_read(data, SMI230_GYRO_RANGE_REG,
				  &data->cfg.range.value);
	if (ret)
		return ret;

	switch (data->cfg.range.fields.range) {
	case SMI230_GYRO_RANGE_2000_DPS:
		return sprintf(buf, "2000DPS\n");
	case SMI230_GYRO_RANGE_1000_DPS:
		return sprintf(buf, "1000DPS\n");
	case SMI230_GYRO_RANGE_500_DPS:
		return sprintf(buf, "500DPS\n");
	case SMI230_GYRO_RANGE_250_DPS:
		return sprintf(buf, "250DPS\n");
	case SMI230_GYRO_RANGE_125_DPS:
		return sprintf(buf, "125DPS\n");
	default:
		return -EINVAL;
	}

	return 0;
}

static int smi230gyro_set_range(struct smi230gyro_data *data, u8 range)
{
	int ret;
	data->cfg.range.fields.range = range;
	ret = smi230gyro_cfg_write(data, SMI230_GYRO_RANGE_REG,
				   data->cfg.range.value);
	if (ret)
		return ret;
	return 0;
}

static ssize_t range_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);

	if (strncmp(buf, "2000DPS", 7) == 0)
		data->cfg.range.fields.range = SMI230_GYRO_RANGE_2000_DPS;
	else if (strncmp(buf, "1000DPS", 7) == 0)
		data->cfg.range.fields.range = SMI230_GYRO_RANGE_1000_DPS;
	else if (strncmp(buf, "500DPS", 6) == 0)
		data->cfg.range.fields.range = SMI230_GYRO_RANGE_500_DPS;
	else if (strncmp(buf, "250DPS", 6) == 0)
		data->cfg.range.fields.range = SMI230_GYRO_RANGE_250_DPS;
	else if (strncmp(buf, "125DPS", 6) == 0)
		data->cfg.range.fields.range = SMI230_GYRO_RANGE_125_DPS;
	else
		return -EINVAL;

	ret = smi230gyro_set_range(data, data->cfg.range.fields.range);
	if (ret)
		return ret;

	msleep(SMI230_GYRO_POWER_MODE_CONFIG_DELAY);

	return count;
}

static ssize_t fifo_wm_frame_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	int ret, fifo_wm_frame;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);

	ret = smi230gyro_cfg_read(data, SMI230_GYRO_FIFO_CONFIG_0_ADDR,
				  &fifo_wm_frame);
	if (ret)
		return ret;

	data->cfg.fifo_wm_in_frame = (u16)fifo_wm_frame;
	return sprintf(buf, "%d frames\n", data->cfg.fifo_wm_in_frame);

	return 0;
}

static int smi230gyro_set_fifo_wm(struct smi230gyro_data *data, u16 fifo_wm)
{
	int ret, fifo_wm_in_frame;

	fifo_wm_in_frame = fifo_wm;
	ret = smi230gyro_cfg_write(data, SMI230_GYRO_FIFO_CONFIG_0_ADDR,
				   fifo_wm_in_frame);
	if (ret)
		return ret;
	data->cfg.fifo_wm_in_frame = fifo_wm;

	return 0;
}

static ssize_t fifo_wm_frame_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);
	u16 fifo_wm;

	ret = kstrtou16(buf, 10, &fifo_wm);
	if (ret)
		return -EINVAL;

	if (!fifo_wm || fifo_wm > SMI230_GYRO_MAX_FIFO_FRAME)
		return -EINVAL;
	ret = smi230gyro_set_fifo_wm(data, fifo_wm);
	if (ret)
		return ret;

	return count;
}

static int smi230gyro_hwfifo_set_watermark(struct iio_dev *indio_dev,
					   unsigned int val)
{
	struct smi230gyro_data *data = iio_priv(indio_dev);

	// to avoid CTS timeout
	while (val > SMI230_GYRO_MAX_FIFO_FRAME)
		val = (val + 1) / 2;

	if (val <= 0)
		val = 1;

	return smi230gyro_set_fifo_wm(data, val);
}

static ssize_t reg_dump_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	int ret, val = 0;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);

	int i;

	for (i = 0; i <= 0x3F; i++) {
		ret = regmap_read(data->regmap, i, &val);
		if (ret)
			return ret;
		printk("0x%x = 0x%x", i, val);
		if (i % 15 == 0)
			printk("\n");
	}

	return sprintf(buf, "check system log\n");

	return 0;
}

/*
 * TCD 7.16.2: the BIST does not move the sensing element. Returns 0 if
 * passed, SMI230_SELF_TEST_FAIL if failed, or a negative error code.
 */
static int smi230gyro_self_test(struct smi230gyro_data *data)
{
	unsigned int val;
	int ret;

	lockdep_assert_held(&data->pwr_lock);

	ret = regmap_write(data->regmap, SMI230_GYRO_SELF_TEST_REG,
			   SMI230_GYRO_SELF_TEST_EN_MASK);
	if (ret)
		return ret;

	msleep(SMI230_GYRO_BIST_DELAY_MS);

	ret = regmap_read_poll_timeout(data->regmap, SMI230_GYRO_SELF_TEST_REG,
				       val,
				       val & SMI230_GYRO_SELF_TEST_RDY_MASK,
				       SMI230_GYRO_BIST_POLL_US,
				       SMI230_GYRO_BIST_TIMEOUT_US);
	if (ret)
		return ret;

	return val & SMI230_GYRO_SELF_TEST_RESULT_MASK ? SMI230_SELF_TEST_FAIL :
							 0;
}

static ssize_t self_test_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct smi230gyro_data *data = iio_priv(dev_to_iio_dev(dev));

	return smi230_self_test_show(READ_ONCE(data->self_test), buf);
}

/* Runs only while the buffer is disabled and the gyro is in normal mode. */
static ssize_t self_test_store(struct device *dev,
			       struct device_attribute *attr, const char *buf,
			       size_t count)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);
	int ret;

	if (!sysfs_streq(buf, "1"))
		return -EINVAL;
	if (!iio_device_claim_direct(indio_dev))
		return -EBUSY;

	mutex_lock(&data->pwr_lock);
	if (data->cfg.pwr_ctrl.fields.pwr != SMI230_GYRO_PM_NORMAL)
		ret = -EBUSY;
	else
		ret = smi230gyro_self_test(data);
	smi230_self_test_record(&data->self_test, ret);
	mutex_unlock(&data->pwr_lock);
	iio_device_release_direct(indio_dev);

	return ret < 0 ? ret : count;
}

static ssize_t timer_enable_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct smi230gyro_data *data = iio_priv(dev_to_iio_dev(dev));

	return smi230_timer_enable_show(&data->prod, buf);
}

static ssize_t timer_enable_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t len)
{
	struct smi230gyro_data *data = iio_priv(dev_to_iio_dev(dev));

	return smi230_timer_enable_store(&data->prod, buf, len, true);
}

static ssize_t timer_period_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct smi230gyro_data *data = iio_priv(dev_to_iio_dev(dev));

	return smi230_timer_period_show(&data->prod, buf);
}

static ssize_t timer_period_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t len)
{
	struct smi230gyro_data *data = iio_priv(dev_to_iio_dev(dev));

	return smi230_timer_period_store(&data->prod, buf, len);
}

static int smi230gyro_read_raw(struct iio_dev *indio_dev,
			       struct iio_chan_spec const *chan, int *val,
			       int *val2, long mask)
{
	int ret;
	struct smi230gyro_data *data = iio_priv(indio_dev);
	struct smi230_sensor_data gyro_val;

	switch (mask) {
	case IIO_CHAN_INFO_ENABLE:
		ret = smi230gyro_get_enable(data, val);
		if (ret)
			return ret;
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_RAW:
		ret = smi230_gyro_get_data(data, &gyro_val);
		if (ret)
			return ret;
		switch (chan->channel2) {
		case IIO_MOD_X:
			*val = gyro_val.x;
			break;
		case IIO_MOD_Y:
			*val = gyro_val.y;
			break;
		case IIO_MOD_Z:
			*val = gyro_val.z;
			break;
		}
		return IIO_VAL_INT;
#ifndef CONFIG_SMI230_DATA_SYNC
	case IIO_CHAN_INFO_SAMP_FREQ:
		ret = smi230gyro_get_sampling_frequency(data, val, val2);
		if (ret)
			return ret;
		return IIO_VAL_INT;
#endif
	case IIO_CHAN_INFO_SCALE:
		ret = smi230gyro_cfg_read(data, SMI230_GYRO_RANGE_REG,
					  &data->cfg.range.value);
		if (ret)
			return ret;
		/* IIO ABI requires in_anglvel_* scale in rad/s per LSB. */
		ret = smi230_gyro_scale_nano(data->cfg.range.fields.range);
		if (ret < 0)
			return ret;
		*val = 0;
		*val2 = ret;
		return IIO_VAL_INT_PLUS_NANO;
	}

	return -EINVAL;
}

static int smi230gyro_write_raw(struct iio_dev *indio_dev,
				struct iio_chan_spec const *chan, int val,
				int val2, long mask)
{
	int ret;
	struct smi230gyro_data *data = iio_priv(indio_dev);
	switch (mask) {
	case IIO_CHAN_INFO_ENABLE:
		return smi230gyro_set_enable(data, val);
#ifndef CONFIG_SMI230_DATA_SYNC
	case IIO_CHAN_INFO_SAMP_FREQ:
		if (iio_buffer_enabled(indio_dev))
			return -EBUSY;
		return smi230gyro_set_sampling_frequency(data, val, val2);
#endif
	case IIO_CHAN_INFO_SCALE:
		/* Match on rad/s scale (micro), i.e. dps-scale * pi/180. */
		if (val == 0 && val2 > 0) {
			if (val2 >= 61 && val2 <= 71)
				data->cfg.range.fields.range =
					SMI230_GYRO_RANGE_125_DPS;
			else if (val2 >= 128 && val2 <= 138)
				data->cfg.range.fields.range =
					SMI230_GYRO_RANGE_250_DPS;
			else if (val2 >= 261 && val2 <= 271)
				data->cfg.range.fields.range =
					SMI230_GYRO_RANGE_500_DPS;
			else if (val2 >= 527 && val2 <= 537)
				data->cfg.range.fields.range =
					SMI230_GYRO_RANGE_1000_DPS;
			else if (val2 >= 1060 && val2 <= 1070)
				data->cfg.range.fields.range =
					SMI230_GYRO_RANGE_2000_DPS;
			else {
				dev_info(
					data->dev,
					"GYRO write_scale: val2=%d out of range\n",
					val2);
				return -EINVAL;
			}
		} else {
			dev_info(
				data->dev,
				"GYRO write_scale: invalid val=%d or val2=%d\n",
				val, val2);
			return -EINVAL;
		}

		ret = smi230gyro_set_range(data, data->cfg.range.fields.range);
		if (ret)
			return ret;
		msleep(SMI230_GYRO_POWER_MODE_CONFIG_DELAY);
		break;

	default:
		return -EINVAL;
	}
	return 0;
}

static int en_val[] = { 0, 1, 2 };
static int freq_val[ARRAY_SIZE(smi230gyro_odrs)];

static int smi230gyro_read_avail(struct iio_dev *indio_dev,
				 struct iio_chan_spec const *chan,
				 const int **vals, int *type, int *length,
				 long mask)
{
	int i;

	switch (mask) {
	case IIO_CHAN_INFO_ENABLE:
		*vals = en_val;
		*length = 3;
		*type = IIO_VAL_INT;
		return IIO_AVAIL_LIST;
	case IIO_CHAN_INFO_SCALE:
		*vals = smi230_gyro_scales(length);
		*type = IIO_VAL_INT_PLUS_NANO;
		return IIO_AVAIL_LIST;
	case IIO_CHAN_INFO_SAMP_FREQ:
		for (i = 0; i < ARRAY_SIZE(smi230gyro_odrs); i++)
			freq_val[i] = smi230gyro_odrs[i].hz;
		*vals = freq_val;
		*length = ARRAY_SIZE(freq_val);
		*type = IIO_VAL_INT;
		return IIO_AVAIL_LIST;
	default:
		return -EINVAL;
	}
}

#ifndef CONFIG_SMI230_DATA_SYNC
//Legeacy Interface, keep it for convenience
static IIO_DEVICE_ATTR_RW(bw_odr, 0);
#endif
//Legeacy Interface, keep it for convenience
static IIO_DEVICE_ATTR_RW(pwr, 0);
//Legeacy Interface, keep it for convenience
static IIO_DEVICE_ATTR_RW(range, 0);
static IIO_DEVICE_ATTR_RW(fifo_wm_frame, 0);
static IIO_DEVICE_ATTR_RO(reg_dump, 0);
static IIO_DEVICE_ATTR_RW(self_test, 0);
static IIO_DEVICE_ATTR_RW(timer_enable, 0);
static IIO_DEVICE_ATTR_RW(timer_period, 0);

static struct attribute *smi230gyro_basic_attrs[] = {
#ifndef CONFIG_SMI230_DATA_SYNC
	&iio_dev_attr_bw_odr.dev_attr.attr,
#endif
	&iio_dev_attr_pwr.dev_attr.attr,
	&iio_dev_attr_range.dev_attr.attr,
	&iio_dev_attr_fifo_wm_frame.dev_attr.attr,
	&iio_dev_attr_reg_dump.dev_attr.attr,
	&iio_dev_attr_self_test.dev_attr.attr,
	&iio_dev_attr_timer_enable.dev_attr.attr,
	&iio_dev_attr_timer_period.dev_attr.attr,
	NULL,
};

static const struct attribute_group smi230gyro_basic_attrs_group = {
	.name = "smi230gyro_basic",
	.attrs = smi230gyro_basic_attrs,
};

/* Raw register access for debugging and tests; bypasses the driver state. */
static int smi230gyro_debugfs_reg_access(struct iio_dev *indio_dev,
					 unsigned int reg,
					 unsigned int writeval,
					 unsigned int *readval)
{
	struct smi230gyro_data *data = iio_priv(indio_dev);

	if (reg > SMI230_GYRO_FIFO_DATA_ADDR)
		return -EINVAL;
	if (readval)
		return regmap_read(data->regmap, reg, readval);
	return regmap_write(data->regmap, reg, writeval);
}

static int smi230gyro_hwfifo_flush_to_buffer(struct iio_dev *indio_dev,
					     unsigned int count);

static const struct iio_info smi230gyro_info = {
	.read_raw = smi230gyro_read_raw,
	.write_raw = smi230gyro_write_raw,
	.read_avail = smi230gyro_read_avail,
	.hwfifo_set_watermark = smi230gyro_hwfifo_set_watermark,
	.hwfifo_flush_to_buffer = smi230gyro_hwfifo_flush_to_buffer,
	.debugfs_reg_access = smi230gyro_debugfs_reg_access,
	.attrs = &smi230gyro_basic_attrs_group,
};

/*
 * Return true if the current frame falls inside the settling window and should
 * be dropped. The window is armed when the gyro wakes into normal mode and at
 * buffer post-enable, and compared against absolute time, so it self-adapts to
 * the frame delivery rate: many frames are dropped at the native ODR in
 * drdy/hw_fifo, while slow sw_timer polling whose first sample already lands
 * past the window drops nothing. Clears the deadline once elapsed.
 */
static bool smi230gyro_drop_settling_frame(struct smi230gyro_data *data)
{
	s64 deadline = atomic64_read(&data->discard_until_ns);

	if (!deadline)
		return false;
	if (ktime_get_ns() < deadline)
		return true;
	/* Leave a window that was re-armed since the read above. */
	atomic64_cmpxchg(&data->discard_until_ns, deadline, 0);
	return false;
}

/* True while the data-sync gyro is inside its settling window. */
bool smi230gyro_sync_settling(void)
{
	bool settling = false;

	mutex_lock(&smi230gyro_sync_lock);
	if (smi230gyro_sync_dev)
		settling = smi230gyro_drop_settling_frame(smi230gyro_sync_dev);
	mutex_unlock(&smi230gyro_sync_lock);

	return settling;
}

static int smi230gyro_data_ready_handler(struct smi230gyro_data *data,
					 struct iio_dev *indio_dev)
{
	int ret, chan;
	int i = 0;
	s16 sample;
	s64 timestamp;
	struct smi230_sensor_data gyro_val;

	if (indio_dev->active_scan_mask == NULL)
		return 0;

	timestamp = iio_get_time_ns(indio_dev);
	ret = smi230_gyro_get_data(data, &gyro_val);
	if (ret) {
		return ret;
	}

	if (indio_dev->active_scan_mask != NULL) {
		memset(&data->scan, 0, sizeof(data->scan));
		for_each_set_bit(chan, indio_dev->active_scan_mask,
				 indio_dev->masklength) {
			switch (chan) {
			case SMI230_GYRO_X:
				sample = gyro_val.x;
				break;
			case SMI230_GYRO_Y:
				sample = gyro_val.y;
				break;
			case SMI230_GYRO_Z:
				sample = gyro_val.z;
				break;
			default:

				return -EINVAL;
			}
			data->scan.chans[i++] = sample;
		}

		if (smi230gyro_drop_settling_frame(data))
			return 0;

		iio_push_to_buffers_with_timestamp(indio_dev, &data->scan,
						   timestamp);
	}

	return 0;
}

static int smi230gyro_extract_sample(u8 *fifo_buf,
				     struct smi230_sensor_data *fifo_sample_buf,
				     u16 fifo_length_in_bytes, int capacity)
{
	int i, j = 0;

	for (i = 0; i + SMI230_GYRO_FIFO_FRAME_LENGTH <= fifo_length_in_bytes;
	     i += SMI230_GYRO_FIFO_FRAME_LENGTH) {
		if (WARN_ON_ONCE(j >= capacity))
			break;
		fifo_sample_buf[j].x = (s16)(fifo_buf[i + 1] << 8) |
				       (fifo_buf[i]);
		fifo_sample_buf[j].y = (s16)(fifo_buf[i + 3] << 8) |
				       (fifo_buf[i + 2]);
		fifo_sample_buf[j].z = (s16)(fifo_buf[i + 5] << 8) |
				       (fifo_buf[i + 4]);
		j++;
	}

	return j;
}

static int smi230gyro_get_fifo_length_in_frames(struct smi230gyro_data *data,
						u16 *fifo_length_in_frames,
						bool *overrun)
{
	int ret, status;

	ret = regmap_read(data->regmap, SMI230_GYRO_FIFO_STATUS_ADDR, &status);
	if (ret)
		return ret;

	*fifo_length_in_frames = status & SMI230_GYRO_FIFO_FRAME_COUNT_MASK;
	if (*fifo_length_in_frames > SMI230_GYRO_FIFO_CAPACITY_FRAME) {
		dev_warn_ratelimited(data->dev, "invalid FIFO frame count %u\n",
				     *fifo_length_in_frames);
		return -EIO;
	}
	if (overrun)
		*overrun = status & SMI230_GYRO_FIFO_OVERRUN;

	return 0;
}

/* Nominal sample period in ns for the configured ODR, 0 if unknown. */
static s64 smi230gyro_period_ns(struct smi230gyro_data *data)
{
	int i = smi230gyro_odr_index(data->cfg.bw_odr.fields.bw);

	return i < 0 ? 0 : smi230gyro_odrs[i].period_ns;
}

/*
 * Move the samples of the batch to the IIO buffer, oldest first, until it is
 * full. Returns the number of samples moved; the others stay held.
 */
static int smi230gyro_fifo_push(struct smi230gyro_data *data,
				struct iio_dev *indio_dev)
{
	struct smi230_fifo_batch *batch = &data->prod.fifo_batch;
	int j, chan, moved = 0;
	s16 sample;
	s64 ts;

	for (; batch->pos < batch->count; batch->pos++, moved++) {
		j = 0;
		memset(&data->scan, 0, sizeof(data->scan));
		for_each_set_bit(chan, indio_dev->active_scan_mask,
				 indio_dev->masklength) {
			switch (chan) {
			case SMI230_GYRO_X:
				sample = data->fifo_sample_buf[batch->pos].x;
				break;
			case SMI230_GYRO_Y:
				sample = data->fifo_sample_buf[batch->pos].y;
				break;
			case SMI230_GYRO_Z:
				sample = data->fifo_sample_buf[batch->pos].z;
				break;
			default:
				/* Not a FIFO channel: nothing to publish */
				batch->pos = batch->count;
				return moved;
			}
			data->scan.chans[j++] = sample;
		}
		ts = batch->first + batch->pos * batch->step;
		if (iio_push_to_buffers_with_timestamp(indio_dev, &data->scan,
						       ts))
			break;
	}

	return moved;
}

/*
 * Read every frame of a FIFO level snapshot, read between t0 and snapshot ns,
 * into the batch, which holds no sample. Only whole frames are read: the rest of a
 * partially read frame is lost (TCD 7.8.2).
 */
static int smi230gyro_fifo_read(struct smi230gyro_data *data, u16 frames,
				bool overrun, s64 t0, s64 snapshot)
{
	struct smi230_fifo_batch *batch = &data->prod.fifo_batch;
	u16 len = frames * SMI230_GYRO_FIFO_FRAME_LENGTH;
	s64 first, step, period;
	int ret, count;

	ret = regmap_bulk_read(data->regmap, SMI230_GYRO_FIFO_DATA_ADDR,
			       data->fifo_buf, len);
	/*
	 * Frames may be lost on a failure. last_timestamp stays: the next
	 * snapshot is timed by itself, and smi230_fifo_timeline() never places
	 * it before the last frame read.
	 */
	if (ret)
		return ret;

	count = smi230gyro_extract_sample(data->fifo_buf, data->fifo_sample_buf,
					  len,
					  ARRAY_SIZE(data->fifo_sample_buf));
	if (count) {
		period = smi230gyro_period_ns(data);
		if (period != data->fifo_period) {
			data->fifo_period = period;
			data->last_timestamp = 0;
		}
		first = smi230_fifo_timeline(&data->last_timestamp, count, t0,
					     snapshot, period, overrun, &step);
		/* Frames read inside the settling window are not published. */
		if (!smi230gyro_drop_settling_frame(data)) {
			batch->pos = 0;
			batch->count = count;
			batch->first = first;
			batch->step = step;
		}
	}

	/*
	 * The sticky overrun flag only clears with a FIFO reset. All frames
	 * of the snapshot are in the batch, so the reset loses none of them.
	 */
	if (overrun)
		ret = smi230gyro_cfg_write(data, SMI230_GYRO_FIFO_CONFIG_1_ADDR,
					   data->cfg.fifo_config1.value);

	return ret;
}

/* Map the FIFO interrupt to the interrupt pin, or unmap it. */
static int smi230gyro_fifo_irq_map(void *arg, bool on)
{
	struct smi230gyro_data *data = arg;
	union smi230gyro_data_int_mapping map = data->cfg.data_int_mapping;
	int ret;

	/* As in smi230gyro_enable_fifo() */
	if (IS_ENABLED(CONFIG_SMI230_GYRO_INT3))
		map.fields.int3_fifo = on;
	else if (IS_ENABLED(CONFIG_SMI230_GYRO_INT4))
		map.fields.int4_fifo = on;
	else
		return 0;

	ret = smi230gyro_cfg_write(data, SMI230_GYRO_INT3_INT4_IO_MAP_REG,
				   map.value);
	if (!ret)
		data->cfg.data_int_mapping = map;
	return ret;
}

/* True if the FIFO is at the watermark, or its level cannot be read. */
static bool smi230gyro_fifo_at_wm(void *arg)
{
	struct smi230gyro_data *data = arg;
	u16 frames;

	return smi230gyro_get_fifo_length_in_frames(data, &frames, NULL) ||
	       frames >= max_t(u16, data->cfg.fifo_wm_in_frame, 1);
}

/*
 * Drain the FIFO in up to SMI230_FIFO_DRAIN_PASSES level snapshots. If the
 * level is still at the watermark afterwards, fifo_work continues, as the IRQ
 * line may not see another edge while the watermark stays asserted; a smaller
 * remainder waits for the next watermark IRQ. A snapshot the IIO buffer has
 * no room for stays held and ends the drain; fifo_work offers it again.
 * Buffer mode is held throughout, so a batch read from one stream cannot be
 * published into the next.
 */
static int smi230gyro_fifo_drain(struct smi230gyro_data *data,
				 struct iio_dev *indio_dev)
{
	struct smi230_fifo_batch *batch = &data->prod.fifo_batch;
	u16 frames, wm = max_t(u16, data->cfg.fifo_wm_in_frame, 1);
	bool overrun;
	int ret, pass;
	s64 t0;

	ret = iio_device_claim_buffer_mode(indio_dev);
	if (ret)
		return ret;
	/* Queued work may outlive the FIFO stream it was scheduled for. */
	if (iio_device_get_current_mode(indio_dev) != INDIO_BUFFER_SOFTWARE)
		goto release;

	smi230gyro_fifo_push(data, indio_dev);
	for (pass = 0; pass < SMI230_FIFO_DRAIN_PASSES; pass++) {
		if (smi230_fifo_batch_held(batch))
			goto out;
		t0 = iio_get_time_ns(indio_dev);
		ret = smi230gyro_get_fifo_length_in_frames(data, &frames,
							   &overrun);
		if (ret || !frames)
			goto out;
		ret = smi230gyro_fifo_read(data, frames, overrun, t0,
					   iio_get_time_ns(indio_dev));
		smi230gyro_fifo_push(data, indio_dev);
		if (ret)
			goto out;
	}

	if (smi230_fifo_batch_held(batch))
		goto out;
	ret = smi230gyro_get_fifo_length_in_frames(data, &frames, NULL);
	if (!ret && frames >= wm)
		schedule_delayed_work(&data->prod.fifo_work, 0);
out:
	smi230_fifo_irq_update(&data->prod, data, smi230gyro_fifo_irq_map,
			       smi230gyro_fifo_at_wm);
release:
	iio_device_release_buffer_mode(indio_dev);

	return ret;
}

static void smi230gyro_fifo_work(struct work_struct *work)
{
	struct smi230gyro_data *data =
		container_of(work, struct smi230gyro_data, prod.fifo_work.work);

	smi230gyro_fifo_drain(data, data->indio_dev);
}

/*
 * Move the samples batched so far to the IIO buffer, before the watermark is
 * reached. The IIO core calls this when a read finds fewer samples in the
 * buffer than requested, e.g. the non-blocking read of an Android flush,
 * which must deliver all samples batched so far.
 *
 * count, the number of samples the read still asks for, is not a limit here:
 * the whole FIFO level snapshot is read, as the interrupt does, which times
 * the samples exactly. Those the IIO buffer has no room for stay held; the
 * next read or fifo_work moves them. Returns the number of samples moved.
 */
static int smi230gyro_hwfifo_flush_to_buffer(struct iio_dev *indio_dev,
					     unsigned int count)
{
	struct smi230gyro_data *data = iio_priv(indio_dev);
	int ret = 0, moved;
	bool overrun;
	u16 frames;
	s64 t0;

	if (!count || iio_device_claim_buffer_mode(indio_dev))
		return 0;
	if (iio_device_get_current_mode(indio_dev) != INDIO_BUFFER_SOFTWARE)
		goto release;

	moved = smi230gyro_fifo_push(data, indio_dev);
	if (!smi230_fifo_batch_held(&data->prod.fifo_batch)) {
		t0 = iio_get_time_ns(indio_dev);
		ret = smi230gyro_get_fifo_length_in_frames(data, &frames,
							   &overrun);
		if (!ret && frames) {
			ret = smi230gyro_fifo_read(data, frames, overrun, t0,
						   iio_get_time_ns(indio_dev));
			moved += smi230gyro_fifo_push(data, indio_dev);
		}
	}
	smi230_fifo_irq_update(&data->prod, data, smi230gyro_fifo_irq_map,
			       smi230gyro_fifo_at_wm);
	/* An error only counts if nothing was flushed */
	if (moved)
		ret = moved;
release:
	iio_device_release_buffer_mode(indio_dev);

	return ret;
}

static irqreturn_t smi230gyro_trigger_handler(int irq, void *p)
{
	struct iio_poll_func *pf = p;
	struct iio_dev *indio_dev = pf->indio_dev;
	struct smi230gyro_data *data = iio_priv(indio_dev);
	smi230gyro_data_ready_handler(data, indio_dev);
	iio_trigger_notify_done(indio_dev->trig);
	return IRQ_HANDLED;
}

static irqreturn_t smi230gyro_irq_handler(int irq, void *p)
{
	struct smi230gyro_data *data = iio_priv(p);

	atomic64_set(&data->irq_ns, ktime_get_ns());
	return IRQ_WAKE_THREAD;
}

/* True while the new data interrupt can assert the host interrupt pin. */
static bool smi230gyro_drdy_routed(const struct smi230gyro_data *data)
{
	/* In data-sync builds INT3 feeds the accelerometer, not the host. */
	if (IS_ENABLED(CONFIG_SMI230_DATA_SYNC) ||
	    !data->cfg.int_ctrl.fields.data_en)
		return false;
	if (IS_ENABLED(CONFIG_SMI230_GYRO_INT3))
		return data->cfg.data_int_mapping.fields.int3_data;
	return data->cfg.data_int_mapping.fields.int4_data;
}

static irqreturn_t smi230gyro_irq_thread_handler(int irq, void *private)
{
	int ret, int_status1;
	struct iio_dev *indio_dev = private;
	struct smi230gyro_data *data = iio_priv(indio_dev);
	s64 irq_ns = atomic64_read(&data->irq_ns);

	ret = regmap_read(data->regmap, SMI230_GYRO_INT_STAT_1_REG,
			  &int_status1);
	if (ret)
		return IRQ_NONE;
	data->int_status1.value = int_status1;

	/*
	 * The new data flag only lasts as long as the interrupt pulse, 280 to
	 * 400 us (TCD 7.5.2), so a late status read finds it gone. With no
	 * FIFO interrupt pending, an interrupt on a pin that carries new data
	 * is a sample, provided that one is due.
	 */
	if (data->int_status1.fields.fifo_int)
		smi230gyro_fifo_drain(data, indio_dev);
	else if (data->int_status1.fields.data_int ||
		 (smi230gyro_drdy_routed(data) &&
		  smi230_drdy_due(irq_ns, data->drdy_irq_ns,
				  smi230gyro_period_ns(data)))) {
		data->drdy_irq_ns = irq_ns;
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 4, 0)
		iio_trigger_poll_chained(data->prod.trig);
#else
		iio_trigger_poll_nested(data->prod.trig);
#endif
	}
	return IRQ_HANDLED;
}

static int smi230gyro_config_interrupt_pin(struct smi230gyro_data *data,
					   struct iio_dev *indio_dev)
{
	int ret;

	if (IS_ENABLED(CONFIG_SMI230_DATA_SYNC)) {
		data->cfg.int_conf.fields.int3_od = SMI230_INT_MODE_PUSH_PULL;
		data->cfg.int_conf.fields.int3_lvl = data->cfg.irq_lvl;
		ret = regmap_write(data->regmap,
				   SMI230_GYRO_INT3_INT4_IO_CONF_REG,
				   data->cfg.int_conf.value);
		if (ret)
			return ret;
		data->cfg.data_int_mapping.fields.int3_data = 1;
		ret = regmap_write(data->regmap,
				   SMI230_GYRO_INT3_INT4_IO_MAP_REG,
				   data->cfg.data_int_mapping.value);
		if (ret)
			return ret;
		data->cfg.int_ctrl.fields.data_en = 1;
		ret = regmap_write(data->regmap, SMI230_GYRO_INT_CTRL_REG,
				   data->cfg.int_ctrl.value);
		if (ret)
			return ret;
	} else {
		if (IS_ENABLED(CONFIG_SMI230_GYRO_INT3)) {
			data->cfg.int_conf.fields.int3_od =
				SMI230_INT_MODE_PUSH_PULL;
			data->cfg.int_conf.fields.int3_lvl = data->cfg.irq_lvl;
			ret = regmap_write(data->regmap,
					   SMI230_GYRO_INT3_INT4_IO_CONF_REG,
					   data->cfg.int_conf.value);
			if (ret)
				return ret;

		} else if (IS_ENABLED(CONFIG_SMI230_GYRO_INT4)) {
			data->cfg.int_conf.fields.int4_od =
				SMI230_INT_MODE_PUSH_PULL;
			data->cfg.int_conf.fields.int4_lvl = data->cfg.irq_lvl;
			ret = regmap_write(data->regmap,
					   SMI230_GYRO_INT3_INT4_IO_CONF_REG,
					   data->cfg.int_conf.value);
			if (ret)
				return ret;
		}
	}

	return 0;
}

static int smi230gyro_request_irq(struct smi230gyro_data *data,
				  struct iio_dev *indio_dev)
{
	int ret, irq, irq_type, lvl;
	struct irq_data *desc;

	irq = smi230_get_irq(data->dev->of_node, "GYRO_INT");
	if (irq < 0)
		return dev_err_probe(data->dev, irq,
				     "GYRO Failed to get IRQ\n");
	if (!irq) {
		if (!IS_ENABLED(CONFIG_SMI230_DATA_SYNC)) {
			dev_info(data->dev,
				 "no GYRO_INT, buffering needs the timer\n");
			return 0;
		}
		/* Data sync still needs INT3 driving the accelerometer INT1. */
		data->cfg.irq_lvl = 1;
		ret = smi230gyro_config_interrupt_pin(data, indio_dev);
		if (ret)
			return dev_err_probe(
				data->dev, ret,
				"GYRO Failed to config interrupt pin\n");
		return 0;
	}

	desc = irq_get_irq_data(irq);
	if (!desc)
		return dev_err_probe(data->dev, -EINVAL,
				     "GYRO Could not find IRQ %d\n", irq);

	irq_type = irqd_get_trigger_type(desc);
	lvl = smi230_irq_active_level(irq_type);
	if (lvl < 0)
		return dev_err_probe(data->dev, lvl,
				     "GYRO unsupported IRQ trigger type %d\n",
				     irq_type);
	data->cfg.irq_lvl = lvl;

	ret = devm_request_threaded_irq(data->dev, irq, smi230gyro_irq_handler,
					smi230gyro_irq_thread_handler,
					irq_type | IRQF_ONESHOT |
						IRQF_NO_AUTOEN,
					indio_dev->name, indio_dev);
	if (ret)
		return dev_err_probe(data->dev, ret,
				     "GYRO Failed to request IRQ\n");
	data->cfg.irq = irq;

	ret = smi230gyro_config_interrupt_pin(data, indio_dev);
	if (ret)
		return dev_err_probe(data->dev, ret,
				     "GYRO Failed to config interrupt pin\n");

	return 0;
}

static int smi230gyro_enable_fifo(struct smi230gyro_data *data, bool enable)
{
	int ret, val;

	if (IS_ENABLED(CONFIG_SMI230_GYRO_INT3)) {
		if (enable) {
			data->cfg.data_int_mapping.fields.int3_fifo = 1;
			data->cfg.data_int_mapping.fields.int3_data = 0;
		} else {
			data->cfg.data_int_mapping.fields.int3_fifo = 0;
			data->cfg.data_int_mapping.fields.int3_data = 1;
		}

	} else if (IS_ENABLED(CONFIG_SMI230_GYRO_INT4)) {
		if (enable) {
			data->cfg.data_int_mapping.fields.int4_fifo = 1;
			data->cfg.data_int_mapping.fields.int4_data = 0;
		} else {
			data->cfg.data_int_mapping.fields.int4_fifo = 0;
			data->cfg.data_int_mapping.fields.int4_data = 1;
		}
	}

	ret = smi230gyro_cfg_write(data, SMI230_GYRO_INT3_INT4_IO_MAP_REG,
				   data->cfg.data_int_mapping.value);
	if (ret)
		return ret;
	/* The mapping written above is not one of held samples */
	data->prod.fifo_irq_off = false;

	if (enable) {
		/* A new stream: nothing is carried over from the last one */
		data->last_timestamp = 0;
		data->prod.fifo_batch.count = 0;
	}

	// set FIFO mode and clear the FIFO
	data->cfg.fifo_config1.value = enable ? SMI230_GYRO_FIFO_MODE : 0;

	ret = smi230gyro_cfg_write(data, SMI230_GYRO_FIFO_CONFIG_1_ADDR,
				   data->cfg.fifo_config1.value);
	if (ret)
		return ret;

	//enable fifo
	ret = smi230gyro_cfg_read(data, SMI230_GYRO_INT_CTRL_REG, &val);
	if (ret)
		return ret;
	data->cfg.int_ctrl.value = val;

	data->cfg.int_ctrl.fields.fifo_en = enable ? 1 : 0;
	return smi230gyro_cfg_write(data, SMI230_GYRO_INT_CTRL_REG,
				    data->cfg.int_ctrl.value);
}

static int smi230gyro_config_fifo(struct smi230gyro_data *data)
{
	int ret;

	ret = regmap_write(data->regmap, SMI230_GYRO_WM_INT_REG, 0x88);
	if (ret)
		return ret;

	return 0;
}

static int smi230gyro_load_default_config(struct smi230gyro_data *data)
{
	int ret;

	ret = regmap_read(data->regmap, SMI230_GYRO_BANDWIDTH_REG,
			  &(data->cfg.bw_odr.value));
	if (ret)
		return ret;
	ret = regmap_read(data->regmap, SMI230_GYRO_RANGE_REG,
			  &(data->cfg.range.value));
	if (ret)
		return ret;

	return 0;
}

/*
 * The gyroscope keeps its registers and internal state across a module
 * reload, including what another build or an aborted session left behind.
 * A soft reset puts it into normal mode with the default configuration.
 */
static int smi230gyro_soft_reset(struct smi230gyro_data *data)
{
	unsigned int chip_id;
	int ret;

	ret = regmap_write(data->regmap, SMI230_GYRO_SOFTRESET_REG,
			   SMI230_GYRO_SOFT_RESET_CMD);
	/* On I2C the reset restarts the slave, which may NACK the command. */
	if (ret && !(IS_ENABLED(CONFIG_SMI230_I2C) && smi230_i2c_nack(ret)))
		return ret;

	msleep(SMI230_GYRO_SOFT_RESET_DELAY);

	/* Shows that the sensor answers again. */
	return regmap_read(data->regmap, SMI230_GYRO_CHIP_ID_REG, &chip_id);
}

static int smi230gyro_init(struct smi230gyro_data *data,
			   struct iio_dev *indio_dev)
{
	int ret;

	ret = smi230gyro_soft_reset(data);
	if (ret)
		return ret;

	ret = smi230gyro_load_default_config(data);
	if (ret)
		return ret;
	ret = smi230gyro_set_bw(data, SMI230_GYRO_BW_12_ODR_100_HZ);
	if (ret)
		return ret;

	ret = smi230gyro_request_irq(data, indio_dev);
	if (ret)
		return ret;

	ret = smi230gyro_config_fifo(data);
	if (ret)
		return ret;

	ret = smi230gyro_set_fifo_wm(data, 10);
	if (ret)
		return ret;

	ret = smi230gyro_set_power(data, SMI230_GYRO_PM_SUSPEND);
	if (ret)
		return ret;
	return 0;
}

static int smi230gyro_buffer_postenable(struct iio_dev *indio_dev)
{
	struct smi230gyro_data *data = iio_priv(indio_dev);

	/* Stream start: frames from here on may still be settling. */
	mutex_lock(&data->pwr_lock);
	smi230gyro_arm_settling(data);
	mutex_unlock(&data->pwr_lock);

	if (iio_device_get_current_mode(indio_dev) == INDIO_BUFFER_TRIGGERED)
		return 0;
	/* The hardware FIFO is drained from the IRQ only. */
	if (data->cfg.irq <= 0)
		return -EOPNOTSUPP;
	dev_info(data->dev, "enable hw fifo\n");
	return smi230gyro_enable_fifo(data, true);
}

static int smi230gyro_buffer_predisable(struct iio_dev *indio_dev)
{
	struct smi230gyro_data *data = iio_priv(indio_dev);

	if (iio_device_get_current_mode(indio_dev) == INDIO_BUFFER_TRIGGERED)
		return 0;
	dev_info(data->dev, "disable hw fifo\n");
	return smi230gyro_enable_fifo(data, false);
}

static ssize_t hwfifo_watermark_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);

	return snprintf(buf, PAGE_SIZE, "%d\n", data->cfg.fifo_wm_in_frame);
}

static ssize_t hwfifo_fill_level_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	int ret, fill_level;
	u16 fifo_length_in_frames;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);
	ret = smi230gyro_get_fifo_length_in_frames(data, &fifo_length_in_frames,
						   NULL);
	if (ret)
		return ret;
	fill_level = fifo_length_in_frames;

	return snprintf(buf, PAGE_SIZE, "%d\n", fill_level);
}

static ssize_t hwfifo_enabled_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);

	if (data->cfg.fifo_config1.value)
		return sprintf(buf, "1\n");
	else
		return sprintf(buf, "0\n");
}

static int smi230gyro_set_trigger_state(struct iio_trigger *trig, bool enable)
{
	int ret, val;
	union smi230gyro_int_ctrl int_ctrl;

	struct iio_dev *indio_dev = iio_trigger_get_drvdata(trig);
	struct smi230gyro_data *data = iio_priv(indio_dev);

	if (IS_ENABLED(CONFIG_SMI230_DATA_SYNC))
		return 0;

	if (data->prod.timer_enable) {
		return 0;
	}

	if (enable) {
		if (IS_ENABLED(CONFIG_SMI230_GYRO_INT3))
			data->cfg.data_int_mapping.fields.int3_data = 1;
		else if (IS_ENABLED(CONFIG_SMI230_GYRO_INT4))
			data->cfg.data_int_mapping.fields.int4_data = 1;

		/* Map first, so a failed mapping leaves the interrupt disabled. */
		ret = smi230gyro_cfg_write(data,
					   SMI230_GYRO_INT3_INT4_IO_MAP_REG,
					   data->cfg.data_int_mapping.value);
		if (ret)
			return ret;
	}

	ret = smi230gyro_cfg_read(data, SMI230_GYRO_INT_CTRL_REG, &val);
	if (ret)
		return ret;
	int_ctrl.value = val;
	int_ctrl.fields.data_en = enable ? 1 : 0;
	ret = smi230gyro_cfg_write(data, SMI230_GYRO_INT_CTRL_REG,
				   int_ctrl.value);
	if (ret)
		return ret;
	data->cfg.int_ctrl = int_ctrl;

	return 0;
}

static IIO_DEVICE_ATTR_RO(hwfifo_watermark, 0);
static IIO_DEVICE_ATTR_RO(hwfifo_enabled, 0);
static IIO_DEVICE_ATTR_RO(hwfifo_fill_level, 0);

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 2, 0)
static const struct attribute *smi230gyro_fifo_attributes[] = {
	&iio_dev_attr_hwfifo_watermark.dev_attr.attr,
	&iio_dev_attr_hwfifo_enabled.dev_attr.attr,
	&iio_dev_attr_hwfifo_fill_level.dev_attr.attr,
	NULL,
};
#else
static const struct iio_dev_attr *smi230gyro_fifo_attributes[] = {
	&iio_dev_attr_hwfifo_watermark,
	&iio_dev_attr_hwfifo_enabled,
	&iio_dev_attr_hwfifo_fill_level,
	NULL,
};
#endif

static const struct iio_buffer_setup_ops smi230gyro_buffer_ops = {
	.postenable = smi230gyro_buffer_postenable,
	.predisable = smi230gyro_buffer_predisable,
};

static const struct iio_trigger_ops smi230gyro_trigger_ops = {
	.set_trigger_state = &smi230gyro_set_trigger_state,
};

static void smi230gyro_disable_irq(void *arg)
{
	struct smi230gyro_data *data = arg;

	if (data->cfg.irq > 0)
		disable_irq(data->cfg.irq);
	cancel_delayed_work_sync(&data->prod.fifo_work);
}

int smi230gyro_core_probe(struct device *dev, struct regmap *regmap)
{
	int ret, chip_id = 0;
	struct iio_dev *indio_dev;
	struct smi230gyro_data *data;

	BUILD_BUG_ON(offsetof(typeof(data->scan), timestamp) <
		     sizeof(data->scan.chans));

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	dev_set_drvdata(dev, indio_dev);
	data->dev = dev;
	data->regmap = regmap;
	data->indio_dev = indio_dev;
	INIT_DELAYED_WORK(&data->prod.fifo_work, smi230gyro_fifo_work);
	mutex_init(&data->pwr_lock);

	ret = regmap_read(data->regmap, SMI230_GYRO_CHIP_ID_REG, &chip_id);
	if (ret)
		return dev_err_probe(dev, ret, "Read GYRO chip id failed\n");

	if (chip_id != SMI230_GYRO_CHIP_ID)
		dev_info(dev, "Unknown GYRO chip id: 0x%04x\n", chip_id);

	indio_dev->channels = smi230gyro_channels;
	indio_dev->num_channels = ARRAY_SIZE(smi230gyro_channels);
	indio_dev->name = "smi230gyro";
	indio_dev->modes = INDIO_DIRECT_MODE | INDIO_BUFFER_SOFTWARE;
	indio_dev->info = &smi230gyro_info;

	/*
	 * Emit timestamps in the boot-time domain so they match Android's
	 * elapsedRealtimeNano() expected by the sensor HAL, and so the SMI230
	 * accel and gyro (separate IIO devices) share one common clock, which
	 * the HAL relies on to pair samples for gravity/linear-accel fusion.
	 */
	iio_device_set_clock(indio_dev, CLOCK_BOOTTIME);

	data->prod.trig =
		devm_iio_trigger_alloc(dev, "%s-trigger", indio_dev->name);
	if (data->prod.trig == NULL)
		return -ENOMEM;
	data->prod.trig->ops = &smi230gyro_trigger_ops;
	iio_trigger_set_drvdata(data->prod.trig, indio_dev);
	ret = devm_iio_trigger_register(dev, data->prod.trig);
	if (ret) {
		return dev_err_probe(dev, ret, "Failed to register trigger");
	}

	ret = smi230gyro_init(data, indio_dev);
	if (ret)
		return dev_err_probe(dev, ret, "Init IIO GYRO device failed\n");

	smi230_timer_setup(&data->prod);

#if LINUX_VERSION_CODE < KERNEL_VERSION(5, 16, 0)
	ret = devm_iio_triggered_buffer_setup_ext(dev, indio_dev,
						  iio_pollfunc_store_time,
						  smi230gyro_trigger_handler,
						  &smi230gyro_buffer_ops,
						  smi230gyro_fifo_attributes);
#else
	ret = devm_iio_triggered_buffer_setup_ext(
		dev, indio_dev, iio_pollfunc_store_time,
		smi230gyro_trigger_handler, IIO_BUFFER_DIRECTION_IN,
		&smi230gyro_buffer_ops, smi230gyro_fifo_attributes);
#endif

	if (ret)
		return dev_err_probe(dev, ret,
				     "Setup triggered buffer failed\n");
	/* Only a triggered-mode device drops this reference on release. */
	indio_dev->trig = iio_trigger_get(data->prod.trig);

	/* Runs after IIO unregister: nothing can re-arm the timer or the work. */
	ret = devm_add_action_or_reset(dev, smi230_cancel_producers,
				       &data->prod);
	if (ret)
		return ret;

	ret = devm_iio_device_register(dev, indio_dev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Register IIO GYRO device failed\n");

	/* Runs before IIO unregister frees the scan mask the handlers use. */
	if (data->cfg.irq > 0)
		enable_irq(data->cfg.irq);
	ret = devm_add_action_or_reset(dev, smi230gyro_disable_irq, data);
	if (ret)
		return ret;

	return smi230gyro_sync_publish(data);
}

int smi230gyro_core_suspend(struct device *dev)
{
	struct iio_dev *indio_dev = dev_get_drvdata(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);
	bool was_paused = data->prod.pm_paused;
	int ret = 0;

	/* After a failed resume, keep the state saved before that suspend. */
	if (!was_paused)
		data->pm_saved_pwr = data->cfg.pwr_ctrl.fields.pwr;
	smi230_pause_producers(indio_dev, &data->prod, data->cfg.irq);
	/* Deep suspend draws less than suspend; waking would cost 200 ms. */
	if (data->cfg.pwr_ctrl.fields.pwr != SMI230_GYRO_PM_DEEP_SUSPEND)
		ret = smi230gyro_set_power(data, SMI230_GYRO_PM_SUSPEND);
	if (ret && !was_paused)
		smi230_restart_producers(&data->prod, data->cfg.irq);

	return ret;
}

int smi230gyro_core_resume(struct device *dev)
{
	struct iio_dev *indio_dev = dev_get_drvdata(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);
	int ret;

	ret = smi230gyro_set_power(data, data->pm_saved_pwr);

	/* Pre-suspend FIFO frames would be stamped with post-resume times. */
	data->last_timestamp = 0;
	if (!ret && iio_buffer_enabled(indio_dev) &&
	    data->cfg.fifo_config1.value)
		ret = smi230gyro_cfg_write(data, SMI230_GYRO_FIFO_CONFIG_1_ADDR,
					   data->cfg.fifo_config1.value);
	/* Stay quiescent; the next suspend/resume cycle retries. */
	if (ret)
		return ret;

	smi230_restart_producers(&data->prod, data->cfg.irq);

	return 0;
}
