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
#include <linux/bitfield.h>
#include <linux/regmap.h>
#include <linux/string.h>
#include <linux/interrupt.h>
#include <linux/of_irq.h>
#include <linux/version.h>

#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>
#include <linux/iio/events.h>
#include <linux/iio/kfifo_buf.h>
#include <linux/iio/buffer.h>
#include <linux/iio/trigger.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/triggered_buffer.h>

#include "smi230.h"
#include "smi230_config_file.h"

/* In data_sync mode the ODR is configured via data_sync_odr and the
 * sampling_frequency handlers are compiled out, so do not advertise the
 * standard ABI either - otherwise the sysfs file exists but every
 * read/write fails.
 */
#ifdef CONFIG_SMI230_DATA_SYNC
#define SMI230ACC_SAMP_FREQ_INFO_MASK 0
#else
#define SMI230ACC_SAMP_FREQ_INFO_MASK BIT(IIO_CHAN_INFO_SAMP_FREQ)
#endif

#ifdef CONFIG_SMI230_INT_FEATURE_ON
static struct iio_event_spec smi230_events[] = {
	/* Any-Motion */
	{
		.type = IIO_EV_TYPE_ROC,
		.dir = IIO_EV_DIR_RISING,
		.mask_shared_by_all = BIT(IIO_EV_INFO_VALUE) |
				      BIT(IIO_EV_INFO_PERIOD),
		.mask_separate = BIT(IIO_EV_INFO_ENABLE),
	},
	/* No-Motion */
	{
		.type = IIO_EV_TYPE_ROC,
		.dir = IIO_EV_DIR_FALLING,
		.mask_shared_by_all = BIT(IIO_EV_INFO_VALUE) |
				      BIT(IIO_EV_INFO_PERIOD),
		.mask_separate = BIT(IIO_EV_INFO_ENABLE),
	},
	/* High-g; the falling direction reports a negative excursion. */
	{
		.type = IIO_EV_TYPE_THRESH_ADAPTIVE,
		.dir = IIO_EV_DIR_RISING,
		.mask_shared_by_all = BIT(IIO_EV_INFO_VALUE) |
				      BIT(IIO_EV_INFO_PERIOD) |
				      BIT(IIO_EV_INFO_HYSTERESIS),
		.mask_separate = BIT(IIO_EV_INFO_ENABLE),
	},
	{
		.type = IIO_EV_TYPE_THRESH_ADAPTIVE,
		.dir = IIO_EV_DIR_FALLING,
	},
	/* Low-g */
	{
		.type = IIO_EV_TYPE_THRESH,
		.dir = IIO_EV_DIR_FALLING,
		.mask_shared_by_all =
			BIT(IIO_EV_INFO_VALUE) | BIT(IIO_EV_INFO_PERIOD) |
			BIT(IIO_EV_INFO_HYSTERESIS) | BIT(IIO_EV_INFO_ENABLE),
	},
	/*
	 * Orientation: rising = portrait upright, falling = portrait upside
	 * down, either = landscape left, none = landscape right. The none
	 * entry carries the settings: value = theta, period = mode,
	 * timeout = blocking.
	 */
	{
		.type = IIO_EV_TYPE_MAG,
		.dir = IIO_EV_DIR_RISING,
	},
	{
		.type = IIO_EV_TYPE_MAG,
		.dir = IIO_EV_DIR_FALLING,
	},
	{
		.type = IIO_EV_TYPE_MAG,
		.dir = IIO_EV_DIR_EITHER,
	},
	{
		.type = IIO_EV_TYPE_MAG,
		.dir = IIO_EV_DIR_NONE,
		.mask_shared_by_all =
			BIT(IIO_EV_INFO_VALUE) | BIT(IIO_EV_INFO_HYSTERESIS) |
			BIT(IIO_EV_INFO_PERIOD) | BIT(IIO_EV_INFO_TIMEOUT) |
			BIT(IIO_EV_INFO_ENABLE),
	},
	/* Face up (rising) / face down (falling); enable sets ud_en. */
	{
		.type = IIO_EV_TYPE_CHANGE,
		.dir = IIO_EV_DIR_RISING,
		.mask_shared_by_all = BIT(IIO_EV_INFO_ENABLE),
	},
	{
		.type = IIO_EV_TYPE_CHANGE,
		.dir = IIO_EV_DIR_FALLING,
	},
};

#define SMI230ACC_DATA_CHANNEL(_type, _axis, _index)                         \
	{                                                                    \
		.type = _type, .modified = 1, .channel2 = IIO_MOD_##_axis, \
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),              \
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) | \
						BIT(IIO_CHAN_INFO_ENABLE) |  \
						SMI230ACC_SAMP_FREQ_INFO_MASK, \
		.info_mask_shared_by_type_available =                          \
			BIT(IIO_CHAN_INFO_ENABLE) | BIT(IIO_CHAN_INFO_SCALE) | \
			SMI230ACC_SAMP_FREQ_INFO_MASK,                           \
		.scan_index = _index,                                      \
		.scan_type = {                                             \
			.sign = 's',                                       \
			.realbits = 16,                                    \
			.storagebits = 16,                                 \
			.endianness = IIO_LE,                              \
		},                                                         \
		.event_spec = smi230_events,                                   \
		.num_event_specs = ARRAY_SIZE(smi230_events), \
	}
#else
#define SMI230ACC_DATA_CHANNEL(_type, _axis, _index)                           \
	{                                                                      \
		.type = _type, .modified = 1, .channel2 = IIO_MOD_##_axis,     \
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),                  \
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |         \
					    BIT(IIO_CHAN_INFO_ENABLE) |        \
					    SMI230ACC_SAMP_FREQ_INFO_MASK,     \
		.info_mask_shared_by_type_available =                          \
			BIT(IIO_CHAN_INFO_ENABLE) | BIT(IIO_CHAN_INFO_SCALE) | \
			SMI230ACC_SAMP_FREQ_INFO_MASK,                         \
		.scan_index = _index,                                          \
		.scan_type = {                                                 \
			.sign = 's',                                           \
			.realbits = 16,                                        \
			.storagebits = 16,                                     \
			.endianness = IIO_LE,                                  \
		},                                                             \
	}
#endif

/* Synchronized gyro samples; range and power belong to the gyro device. */
#define SMI230ACC_DSYNC_GYRO_CHANNEL(_axis, _index)                   \
	{                                                             \
		.type = IIO_ANGL_VEL, .modified = 1,                  \
		.channel2 = IIO_MOD_##_axis,                          \
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),         \
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE), \
		.scan_index = _index,                                 \
		.scan_type = {                                        \
			.sign = 's',                                  \
			.realbits = 16,                               \
			.storagebits = 16,                            \
			.endianness = IIO_LE,                         \
		},                                                    \
	}

#define SMI230ACC_TEMP_CHANNEL(_index)                           \
	{                                                        \
		.type = IIO_TEMP,                                \
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |   \
				      BIT(IIO_CHAN_INFO_SCALE) | \
				      BIT(IIO_CHAN_INFO_OFFSET), \
		.scan_index = _index,                            \
		.scan_type = {                                   \
			.sign = 's',                             \
			.realbits = 16,                          \
			.storagebits = 16,                       \
			.endianness = IIO_LE,                    \
		},                                               \
	}

static const struct iio_chan_spec smi230acc_channels[] = {
	SMI230ACC_DATA_CHANNEL(IIO_ACCEL, X, SMI230_ACC_X),
	SMI230ACC_DATA_CHANNEL(IIO_ACCEL, Y, SMI230_ACC_Y),
	SMI230ACC_DATA_CHANNEL(IIO_ACCEL, Z, SMI230_ACC_Z),
#ifdef CONFIG_SMI230_DATA_SYNC
	SMI230ACC_DSYNC_GYRO_CHANNEL(X, DSYNC_GYRO_X),
	SMI230ACC_DSYNC_GYRO_CHANNEL(Y, DSYNC_GYRO_Y),
	SMI230ACC_DSYNC_GYRO_CHANNEL(Z, DSYNC_GYRO_Z),
#endif
	SMI230ACC_TEMP_CHANNEL(SMI230_ACC_TEMP),
	IIO_CHAN_SOFT_TIMESTAMP(SMI230_SCAN_TIMESTAMP),
};

static int smi230_acc_write_feature_config(const struct smi230acc_data *data,
					   u8 reg_addr, u8 len,
					   const u16 *reg_data)
{
	int ret = 0;
	u8 bin_pointer[2];

	lockdep_assert_held(&data->feat_lock);

	bin_pointer[1] = SMI230_FEATURE_REG_BASE;
	bin_pointer[0] = reg_addr;

	ret = regmap_bulk_write(data->regmap, SMI230_ACC_RESERVED_5B_REG,
				bin_pointer, 2);
	if (ret)
		return ret;

	ret = regmap_bulk_write(data->regmap, SMI230_ACC_FEATURE_CFG_REG,
				(u8 *)reg_data, len * 2);
	if (ret)
		return ret;

	return ret;
}

#if defined(CONFIG_SMI230_INT_FEATURE_ON) || defined(CONFIG_SMI230_DATA_SYNC)
static int smi230_acc_read_feature_config(const struct smi230acc_data *data,
					  u8 reg_addr, u8 len, u16 *reg_data)
{
	int ret = 0;
	uint8_t bin_pointer[2];

	lockdep_assert_held(&data->feat_lock);

	bin_pointer[1] = SMI230_FEATURE_REG_BASE;
	bin_pointer[0] = reg_addr;

	ret = regmap_bulk_write(data->regmap, SMI230_ACC_RESERVED_5B_REG,
				bin_pointer, 2);
	if (ret)
		return ret;

	ret = regmap_bulk_read(data->regmap, SMI230_ACC_FEATURE_CFG_REG,
			       (u8 *)reg_data, len * 2);
	if (ret)
		return ret;

	return ret;
}

static int smi230_acc_write_config_file(const struct smi230acc_data *data)
{
	int ret = 0;
	int val = 0x00;
	u8 bin_pointer[2];

	int i;

	ret = regmap_write(data->regmap, SMI230_ACC_PWR_CTRL_REG, val);
	if (ret)
		return ret;

	msleep(150);

	ret = regmap_write(data->regmap, SMI230_ACC_PWR_CONF_REG, val);
	if (ret)
		return ret;

	msleep(150);

	ret = regmap_write(data->regmap, SMI230_ACC_INIT_CTRL_REG, val);
	if (ret)
		return ret;

	msleep(150);

	for (i = 0; i < SMI230_CONFIG_STREAM_SIZE; i += 16) {
		bin_pointer[1] = (u8)(i >> 5);
		bin_pointer[0] = (u8)((i >> 1) & 0x0F);
		ret = regmap_bulk_write(data->regmap,
					SMI230_ACC_RESERVED_5B_REG, bin_pointer,
					2);
		if (ret)
			return ret;

		ret = regmap_bulk_write(data->regmap,
					SMI230_ACC_FEATURE_CFG_REG,
					(u8 *)(smi230_config_file + i), 16);
		if (ret)
			return ret;
	}

	val = 0x01;

	ret = regmap_write(data->regmap, SMI230_ACC_INIT_CTRL_REG, val);
	if (ret)
		return ret;

	msleep(150);

	ret = regmap_read(data->regmap, SMI230_ACC_INTERNAL_STAT_REG, &val);
	if (ret)
		return ret;

	if ((val & SMI230_CONFIG_STATUS_MASK) == 0x01)
		ret = 0;
	else {
		ret = -EIO;
	}

	msleep(150);
	return ret;
}

static int smi230_acc_soft_reset(const struct smi230acc_data *data)
{
	int ret, chip_id;

	ret = regmap_write(data->regmap, SMI230_ACC_SOFTRESET_REG,
			   SMI230_ACC_SOFT_RESET_CMD);
	/* On I2C the reset restarts the slave, which may NACK the command. */
	if (ret && !(IS_ENABLED(CONFIG_SMI230_I2C) && smi230_i2c_nack(ret)))
		return ret;

	msleep(200);

	/*
	 * SPI needs a dummy read to re-enter SPI mode after the reset; on I2C
	 * the read shows that the sensor answers again.
	 */
	return regmap_read(data->regmap, SMI230_ACC_CHIP_ID_REG, &chip_id);
}

#endif

#ifdef CONFIG_SMI230_INT_FEATURE_ON

/*
 * The feature settings are raw fields of single feature words, accessed by
 * read-modify-write so the other bits of a word stay.
 */
struct smi230_feat_field {
	u8 adr;
	u16 mask;
	u16 min;
};

static int smi230_set_feat_field(struct smi230_feat_field *f, u8 adr, u16 mask,
				 u16 min)
{
	f->adr = adr;
	f->mask = mask;
	f->min = min;
	return 0;
}

/*
 * Any-motion is ROC rising, no-motion ROC falling. Both have the threshold
 * in their first word and the duration and axes in the second one.
 */
static int smi230_motion_field(const struct iio_chan_spec *chan,
			       enum iio_event_direction dir,
			       enum iio_event_info info,
			       struct smi230_feat_field *f)
{
	u8 adr;

	if (dir == IIO_EV_DIR_RISING)
		adr = SMI230_ANYMOTION_ADR;
	else if (dir == IIO_EV_DIR_FALLING)
		adr = SMI230_NOMOTION_ADR;
	else
		return -EINVAL;

	switch (info) {
	case IIO_EV_INFO_ENABLE:
		switch (chan->channel2) {
		case IIO_MOD_X:
			return smi230_set_feat_field(f, adr + 1,
						     SMI230_MOTION_X_EN, 0);
		case IIO_MOD_Y:
			return smi230_set_feat_field(f, adr + 1,
						     SMI230_MOTION_Y_EN, 0);
		case IIO_MOD_Z:
			return smi230_set_feat_field(f, adr + 1,
						     SMI230_MOTION_Z_EN, 0);
		default:
			return -EINVAL;
		}
	case IIO_EV_INFO_VALUE:
		return smi230_set_feat_field(f, adr, SMI230_MOTION_TH_MASK, 0);
	case IIO_EV_INFO_PERIOD:
		return smi230_set_feat_field(f, adr + 1, SMI230_MOTION_DUR_MASK,
					     0);
	default:
		return -EINVAL;
	}
}

static int smi230_high_g_field(const struct iio_chan_spec *chan,
			       enum iio_event_direction dir,
			       enum iio_event_info info,
			       struct smi230_feat_field *f)
{
	if (dir != IIO_EV_DIR_RISING)
		return -EINVAL;

	switch (info) {
	case IIO_EV_INFO_ENABLE:
		switch (chan->channel2) {
		case IIO_MOD_X:
			return smi230_set_feat_field(f, SMI230_HIGH_G_EN_ADR,
						     SMI230_HIGH_G_X_EN, 0);
		case IIO_MOD_Y:
			return smi230_set_feat_field(f, SMI230_HIGH_G_EN_ADR,
						     SMI230_HIGH_G_Y_EN, 0);
		case IIO_MOD_Z:
			return smi230_set_feat_field(f, SMI230_HIGH_G_EN_ADR,
						     SMI230_HIGH_G_Z_EN, 0);
		default:
			return -EINVAL;
		}
	case IIO_EV_INFO_VALUE:
		return smi230_set_feat_field(f, SMI230_HIGH_G_TH_ADR,
					     SMI230_HIGH_G_TH_MASK, 0);
	case IIO_EV_INFO_HYSTERESIS:
		return smi230_set_feat_field(f, SMI230_HIGH_G_EN_ADR,
					     SMI230_HIGH_G_HYST_MASK, 0);
	case IIO_EV_INFO_PERIOD:
		/* high_dur = 0 is invalid. */
		return smi230_set_feat_field(f, SMI230_HIGH_G_DUR_ADR,
					     SMI230_HIGH_G_DUR_MASK, 1);
	default:
		return -EINVAL;
	}
}

static int smi230_low_g_field(enum iio_event_direction dir,
			      enum iio_event_info info,
			      struct smi230_feat_field *f)
{
	if (dir != IIO_EV_DIR_FALLING)
		return -EINVAL;

	switch (info) {
	case IIO_EV_INFO_ENABLE:
		return smi230_set_feat_field(f, SMI230_LOW_G_EN_ADR,
					     SMI230_LOW_G_EN, 0);
	case IIO_EV_INFO_VALUE:
		return smi230_set_feat_field(f, SMI230_LOW_G_TH_ADR,
					     SMI230_LOW_G_TH_MASK, 0);
	case IIO_EV_INFO_HYSTERESIS:
		return smi230_set_feat_field(f, SMI230_LOW_G_EN_ADR,
					     SMI230_LOW_G_HYST_MASK, 0);
	case IIO_EV_INFO_PERIOD:
		return smi230_set_feat_field(f, SMI230_LOW_G_DUR_ADR,
					     SMI230_LOW_G_DUR_MASK, 0);
	default:
		return -EINVAL;
	}
}

static int smi230_orient_field(enum iio_event_direction dir,
			       enum iio_event_info info,
			       struct smi230_feat_field *f)
{
	if (dir != IIO_EV_DIR_NONE)
		return -EINVAL;

	switch (info) {
	case IIO_EV_INFO_ENABLE:
		return smi230_set_feat_field(f, SMI230_ORIENT_EN_ADR,
					     SMI230_ORIENT_EN, 0);
	case IIO_EV_INFO_VALUE:
		return smi230_set_feat_field(f, SMI230_ORIENT_EN_ADR,
					     SMI230_ORIENT_THETA_MASK, 0);
	case IIO_EV_INFO_HYSTERESIS:
		return smi230_set_feat_field(f, SMI230_ORIENT_HYST_ADR,
					     SMI230_ORIENT_HYST_MASK, 0);
	case IIO_EV_INFO_PERIOD:
		return smi230_set_feat_field(f, SMI230_ORIENT_EN_ADR,
					     SMI230_ORIENT_MODE_MASK, 0);
	case IIO_EV_INFO_TIMEOUT:
		return smi230_set_feat_field(f, SMI230_ORIENT_EN_ADR,
					     SMI230_ORIENT_BLOCKING_MASK, 0);
	default:
		return -EINVAL;
	}
}

static int smi230_feat_field(const struct iio_chan_spec *chan,
			     enum iio_event_type type,
			     enum iio_event_direction dir,
			     enum iio_event_info info,
			     struct smi230_feat_field *f)
{
	if (chan->type != IIO_ACCEL)
		return -EINVAL;

	switch (type) {
	case IIO_EV_TYPE_ROC:
		return smi230_motion_field(chan, dir, info, f);
	case IIO_EV_TYPE_THRESH_ADAPTIVE:
		return smi230_high_g_field(chan, dir, info, f);
	case IIO_EV_TYPE_THRESH:
		return smi230_low_g_field(dir, info, f);
	case IIO_EV_TYPE_MAG:
		return smi230_orient_field(dir, info, f);
	case IIO_EV_TYPE_CHANGE:
		if (dir != IIO_EV_DIR_RISING || info != IIO_EV_INFO_ENABLE)
			return -EINVAL;
		return smi230_set_feat_field(f, SMI230_ORIENT_EN_ADR,
					     SMI230_ORIENT_UD_EN, 0);
	default:
		return -EINVAL;
	}
}

static int smi230_feat_read(struct smi230acc_data *data, u8 adr, u16 *word)
{
	__le16 raw;
	int ret;

	ret = smi230_acc_read_feature_config(data, adr, 1, (u16 *)&raw);
	if (ret)
		return ret;
	*word = le16_to_cpu(raw);
	return 0;
}

static int smi230_feat_update(struct smi230acc_data *data, u8 adr, u16 mask,
			      u16 bits)
{
	__le16 raw;
	u16 word;
	int ret;

	ret = smi230_feat_read(data, adr, &word);
	if (ret)
		return ret;

	word = (word & ~mask) | (bits & mask);
	/* High-g runs while any of its axes is enabled. */
	if (adr == SMI230_HIGH_G_EN_ADR) {
		word &= ~SMI230_HIGH_G_EN;
		if (word & SMI230_HIGH_G_AXES_EN)
			word |= SMI230_HIGH_G_EN;
	}

	raw = cpu_to_le16(word);
	ret = smi230_acc_write_feature_config(data, adr, 1, (u16 *)&raw);
	if (ret)
		return ret;
	if (adr == SMI230_ORIENT_EN_ADR)
		data->orient_ud_en = !!(word & SMI230_ORIENT_UD_EN);

	/*
	 * Any-motion and no-motion run while one of their axes is enabled;
	 * their enable bit is in the word before the axes.
	 */
	if (adr == SMI230_ANYMOTION_ADR + 1 || adr == SMI230_NOMOTION_ADR + 1)
		return smi230_feat_update(
			data, adr - 1, SMI230_MOTION_EN,
			word & SMI230_MOTION_AXES_EN ? SMI230_MOTION_EN : 0);
	return 0;
}

static int smi230_read_event_config(struct iio_dev *indio_dev,
				    const struct iio_chan_spec *chan,
				    enum iio_event_type type,
				    enum iio_event_direction dir)
{
	struct smi230acc_data *data = iio_priv(indio_dev);
	struct smi230_feat_field f;
	u16 word;
	int ret;

	ret = smi230_feat_field(chan, type, dir, IIO_EV_INFO_ENABLE, &f);
	if (ret)
		return ret;

	mutex_lock(&data->feat_lock);
	ret = smi230_feat_read(data, f.adr, &word);
	mutex_unlock(&data->feat_lock);
	if (ret)
		return ret;

	return !!(word & f.mask);
}

static int smi230_write_event_config(struct iio_dev *indio_dev,
				     const struct iio_chan_spec *chan,
				     enum iio_event_type type,
				     enum iio_event_direction dir, int state)
{
	struct smi230acc_data *data = iio_priv(indio_dev);
	struct smi230_feat_field f;
	int ret;

	ret = smi230_feat_field(chan, type, dir, IIO_EV_INFO_ENABLE, &f);
	if (ret)
		return ret;
	if (state && data->cfg.irq <= 0)
		return -EOPNOTSUPP;

	mutex_lock(&data->feat_lock);
	ret = smi230_feat_update(data, f.adr, f.mask, state ? f.mask : 0);
	mutex_unlock(&data->feat_lock);

	return ret;
}

static int smi230_read_event_value(struct iio_dev *indio_dev,
				   const struct iio_chan_spec *chan,
				   enum iio_event_type type,
				   enum iio_event_direction dir,
				   enum iio_event_info info, int *val,
				   int *val2)
{
	struct smi230acc_data *data = iio_priv(indio_dev);
	struct smi230_feat_field f;
	u16 word;
	int ret;

	if (info == IIO_EV_INFO_ENABLE)
		return -EINVAL;
	ret = smi230_feat_field(chan, type, dir, info, &f);
	if (ret)
		return ret;

	mutex_lock(&data->feat_lock);
	ret = smi230_feat_read(data, f.adr, &word);
	mutex_unlock(&data->feat_lock);
	if (ret)
		return ret;

	*val = (word & f.mask) >> __ffs(f.mask);
	return IIO_VAL_INT;
}

static int smi230_write_event_value(struct iio_dev *indio_dev,
				    const struct iio_chan_spec *chan,
				    enum iio_event_type type,
				    enum iio_event_direction dir,
				    enum iio_event_info info, int val, int val2)
{
	struct smi230acc_data *data = iio_priv(indio_dev);
	struct smi230_feat_field f;
	int ret;

	if (info == IIO_EV_INFO_ENABLE)
		return -EINVAL;
	ret = smi230_feat_field(chan, type, dir, info, &f);
	if (ret)
		return ret;
	if (val2 || val < f.min || val > f.mask >> __ffs(f.mask))
		return -EINVAL;

	mutex_lock(&data->feat_lock);
	ret = smi230_feat_update(data, f.adr, f.mask, val << __ffs(f.mask));
	mutex_unlock(&data->feat_lock);

	return ret;
}

#endif

static int smi230_acc_get_data(const struct smi230acc_data *data,
			       struct smi230_sensor_data *accel)
{
	int ret;
	u8 val[6];

	ret = regmap_bulk_read(data->regmap, SMI230_ACC_X_LSB_REG, val, 6);
	if (ret)
		return ret;

	accel->x = (s16)(val[1] << 8) | (val[0]); /* Data in X axis */

	accel->y = (s16)(val[3] << 8) | (val[2]); /* Data in Y axis */

	accel->z = (s16)(val[5] << 8) | (val[4]); /* Data in Z axis */

	return 0;
}

static int smi230_acc_get_sync_data(const struct smi230acc_data *data,
				    struct smi230_sensor_data *accel)
{
	int ret;
	u8 val[4];

	ret = regmap_bulk_read(data->regmap, SMI230_SYNC_X_LSB_REG, val, 4);
	if (ret)
		return ret;

	accel->x = (s16)(val[1] << 8) | (val[0]); /* Data in X axis */

	accel->y = (s16)(val[3] << 8) | (val[2]); /* Data in Y axis */

	ret = regmap_bulk_read(data->regmap, SMI230_SYNC_Z_LSB_REG, val, 2);
	if (ret)
		return ret;

	accel->z = (s16)(val[1] << 8) | (val[0]); /* Data in Z axis */

	return 0;
}

static int smi230_acc_get_temp(const struct smi230acc_data *data, int *val)
{
	s16 temp;
	int ret;
	u8 buf[2];
	u16 msb, lsb;
	u16 msblsb;

	ret = regmap_bulk_read(data->regmap, SMI230_TEMP_MSB_REG, buf, 2);
	if (ret)
		return ret;
	msb = (buf[0] << 3); /* MSB data */
	lsb = (buf[1] >> 5); /* LSB data */
	msblsb = (u16)(msb + lsb);
	if (msblsb > 1023) {
		/* Updating the msblsb */
		temp = (s16)(msblsb - 2048);
	} else {
		temp = (s16)msblsb;
	}

	*val = temp;

	return 0;
}

/*
 * Output data rates in the order of the ACC_CONF.odr values, which count up
 * from SMI230_ACC_ODR_12_5_HZ: the rate in Hz as a fraction and its name in
 * the legacy odr attribute.
 */
static const struct {
	int num;
	int den;
	const char *name;
} smi230acc_odrs[] = {
	{ 25, 2, "12.5Hz" }, { 25, 1, "25Hz" },	    { 50, 1, "50Hz" },
	{ 100, 1, "100Hz" }, { 200, 1, "200Hz" },   { 400, 1, "400Hz" },
	{ 800, 1, "800Hz" }, { 1600, 1, "1600Hz" },
};

/* Index into smi230acc_odrs for an ACC_CONF.odr value, or -EINVAL. */
static int smi230acc_odr_index(unsigned int odr)
{
	if (odr < SMI230_ACC_ODR_12_5_HZ ||
	    odr - SMI230_ACC_ODR_12_5_HZ >= ARRAY_SIZE(smi230acc_odrs))
		return -EINVAL;
	return odr - SMI230_ACC_ODR_12_5_HZ;
}

/*
 * Read a configuration register into its cached copy. The setters and the
 * self test, which restores range and ACC_CONF from the cache, hold feat_lock,
 * so a reader must not update the cache without it.
 */
static int smi230acc_cfg_refresh(struct smi230acc_data *data, unsigned int reg,
				 int *cache)
{
	int ret;

	mutex_lock(&data->feat_lock);
	ret = regmap_read(data->regmap, reg, cache);
	mutex_unlock(&data->feat_lock);

	return ret;
}

static int smi230acc_set_bw(struct smi230acc_data *data, u8 bw)
{
	int ret;
	data->cfg.acc_conf.fields.bw = bw;
	ret = regmap_write(data->regmap, SMI230_ACC_CONF_REG,
			   data->cfg.acc_conf.value);
	if (ret)
		return ret;
	return 0;
}

static int smi230acc_set_odr(struct smi230acc_data *data, u8 odr)
{
	int ret;
	data->cfg.acc_conf.fields.odr = odr;
	ret = regmap_write(data->regmap, SMI230_ACC_CONF_REG,
			   data->cfg.acc_conf.value);
	if (ret)
		return ret;
	msleep(SMI230_ACC_ODR_CHANGE_CONFIG_DELAY);
	return 0;
}

static s64 smi230acc_sync_period_ns(u16 datasync_config)
{
	switch (datasync_config) {
	case SMI230_DATA_SYNC_100HZ:
		return 10 * NSEC_PER_MSEC;
	case SMI230_DATA_SYNC_200HZ:
		return 5 * NSEC_PER_MSEC;
	case SMI230_DATA_SYNC_400HZ:
		return 2500 * NSEC_PER_USEC;
	case SMI230_DATA_SYNC_1000HZ:
		return NSEC_PER_MSEC;
	case SMI230_DATA_SYNC_2000HZ:
		return 500 * NSEC_PER_USEC;
	default:
		return 0;
	}
}

#ifdef CONFIG_SMI230_DATA_SYNC
static int smi230acc_set_power(struct smi230acc_data *data, u8 pwr);

static int smi230acc_set_data_sync(struct smi230acc_data *data, bool active,
				   u8 gyro_odr, u8 acc_bw, u8 acc_odr,
				   u16 datasync_config)
{
	int ret;

	u16 off_config = SMI230_DATA_SYNC_OFF;
	ret = smi230_acc_write_feature_config(data, SMI230_DATA_SYNC_ADR, 1,
					      &off_config);
	if (ret)
		return ret;
	data->sync_period_ns = 0;
	if (active) {
		ret = smi230gyro_sync_cfg_write(SMI230_GYRO_BANDWIDTH_REG,
						gyro_odr);
		if (ret)
			return ret;
		ret = smi230acc_set_bw(data, acc_bw);
		if (ret)
			return ret;

		ret = smi230acc_set_odr(data, acc_odr);
		if (ret)
			return ret;

		ret = smi230_acc_write_feature_config(
			data, SMI230_DATA_SYNC_ADR, 1, &datasync_config);
		if (ret)
			return ret;
		data->sync_period_ns =
			smi230acc_sync_period_ns(datasync_config);
	}

	return 0;
}

/*
 * Force the data-sync feature engine to re-latch by toggling its config
 * OFF then back to the currently programmed rate. This is called every
 * time the buffer/trigger is enabled to recover the engine when it stops
 * emitting the data_sync_out interrupt - previously only a sensor power
 * cycle recovered that stalled state and the blocking read() hung forever.
 */
static int smi230acc_rearm_data_sync(struct smi230acc_data *data)
{
	int ret;
	u16 cfg, off_config = SMI230_DATA_SYNC_OFF;

	lockdep_assert_held(&data->feat_lock);

	ret = smi230_acc_read_feature_config(data, SMI230_DATA_SYNC_ADR, 1,
					     &cfg);
	if (ret)
		return ret;

	/* Nothing to arm if data-sync is off. */
	if (cfg == SMI230_DATA_SYNC_OFF)
		return 0;

	/*
	 * The feature engine only latches the data-sync config while the
	 * accelerometer is running. Force ACC into active power mode before
	 * (re-)arming so the engine reliably starts emitting data_sync_out
	 * instead of silently staying stalled.
	 */
	ret = smi230acc_set_power(data, SMI230_ACC_PM_ACTIVE);
	if (ret)
		return ret;

	ret = smi230_acc_write_feature_config(data, SMI230_DATA_SYNC_ADR, 1,
					      &off_config);
	if (ret)
		return ret;

	msleep(SMI230_ACC_ODR_CHANGE_CONFIG_DELAY);

	ret = smi230_acc_write_feature_config(data, SMI230_DATA_SYNC_ADR, 1,
					      &cfg);
	if (ret)
		return ret;

	msleep(SMI230_ACC_ODR_CHANGE_CONFIG_DELAY);

	return 0;
}

static ssize_t data_sync_odr_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230acc_data *data = iio_priv(indio_dev);
	u16 data_sync_config;

	mutex_lock(&data->feat_lock);
	ret = smi230_acc_read_feature_config(data, SMI230_DATA_SYNC_ADR, 1,
					     &data_sync_config);
	mutex_unlock(&data->feat_lock);
	if (ret)
		return ret;

	if (data_sync_config == SMI230_DATA_SYNC_OFF)
		return sprintf(buf, "0Hz\n");
	else if (data_sync_config == SMI230_DATA_SYNC_100HZ)
		return sprintf(buf, "100Hz\n");
	else if (data_sync_config == SMI230_DATA_SYNC_200HZ)
		return sprintf(buf, "200Hz\n");
	else if (data_sync_config == SMI230_DATA_SYNC_400HZ)
		return sprintf(buf, "400Hz\n");
	else if (data_sync_config == SMI230_DATA_SYNC_1000HZ)
		return sprintf(buf, "1000Hz\n");
	else if (data_sync_config == SMI230_DATA_SYNC_2000HZ)
		return sprintf(buf, "2000Hz\n");
	else
		return sprintf(buf,
			       "ACC in suspend mode? Activate ACC firstly.\n");
	return 0;
}

static ssize_t data_sync_odr_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230acc_data *data = iio_priv(indio_dev);

	if (iio_buffer_enabled(indio_dev))
		return -EBUSY;
	/* The I2C IRQ path filters data-sync IRQs closer than 1.7 ms. */
	if (IS_ENABLED(CONFIG_SMI230_I2C) &&
	    (!strncmp(buf, "1000Hz", 6) || !strncmp(buf, "2000Hz", 6)))
		return -EINVAL;

	mutex_lock(&data->feat_lock);
	if (strncmp(buf, "0Hz", 3) == 0)
		ret = smi230acc_set_data_sync(data, false, 0, 0, 0, 0);
	else if (strncmp(buf, "100Hz", 5) == 0)
		ret = smi230acc_set_data_sync(data, true,
					      SMI230_GYRO_BW_32_ODR_100_HZ,
					      SMI230_ACC_BW_OSR4,
					      SMI230_ACC_ODR_400_HZ,
					      SMI230_DATA_SYNC_100HZ);
	else if (strncmp(buf, "200Hz", 5) == 0)
		ret = smi230acc_set_data_sync(data, true,
					      SMI230_GYRO_BW_64_ODR_200_HZ,
					      SMI230_ACC_BW_OSR4,
					      SMI230_ACC_ODR_800_HZ,
					      SMI230_DATA_SYNC_200HZ);
	else if (strncmp(buf, "400Hz", 5) == 0)
		ret = smi230acc_set_data_sync(data, true,
					      SMI230_GYRO_BW_47_ODR_400_HZ,
					      SMI230_ACC_BW_NORMAL,
					      SMI230_ACC_ODR_400_HZ,
					      SMI230_DATA_SYNC_400HZ);
	else if (strncmp(buf, "1000Hz", 6) == 0)
		ret = smi230acc_set_data_sync(data, true,
					      SMI230_GYRO_BW_116_ODR_1000_HZ,
					      SMI230_ACC_BW_NORMAL,
					      SMI230_ACC_ODR_800_HZ,
					      SMI230_DATA_SYNC_1000HZ);
	else if (strncmp(buf, "2000Hz", 6) == 0)
		ret = smi230acc_set_data_sync(data, true,
					      SMI230_GYRO_BW_230_ODR_2000_HZ,
					      SMI230_ACC_BW_NORMAL,
					      SMI230_ACC_ODR_1600_HZ,
					      SMI230_DATA_SYNC_2000HZ);
	else
		ret = -EINVAL;
	mutex_unlock(&data->feat_lock);

	if (ret)
		return ret;

	return count;
}
#else

static ssize_t bw_show(struct device *dev, struct device_attribute *attr,
		       char *buf)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230acc_data *data = iio_priv(indio_dev);

	ret = smi230acc_cfg_refresh(data, SMI230_ACC_CONF_REG,
				    &data->cfg.acc_conf.value);
	if (ret)
		return ret;

	switch (data->cfg.acc_conf.fields.bw) {
	case SMI230_ACC_BW_NORMAL:
		return sprintf(buf, "normal\n");
	case SMI230_ACC_BW_OSR2:
		return sprintf(buf, "osr2\n");
	case SMI230_ACC_BW_OSR4:
		return sprintf(buf, "osr4\n");
	default:
		return sprintf(buf, "error\n");
	}

	return 0;
}

static ssize_t bw_store(struct device *dev, struct device_attribute *attr,
			const char *buf, size_t count)
{
	int ret;
	u8 bw;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230acc_data *data = iio_priv(indio_dev);

	if (strncmp(buf, "normal", 6) == 0)
		bw = SMI230_ACC_BW_NORMAL;
	else if (strncmp(buf, "osr2", 4) == 0)
		bw = SMI230_ACC_BW_OSR2;
	else if (strncmp(buf, "osr4", 4) == 0)
		bw = SMI230_ACC_BW_OSR4;
	else
		return -EINVAL;

	mutex_lock(&data->feat_lock);
	ret = smi230acc_set_bw(data, bw);
	mutex_unlock(&data->feat_lock);
	if (ret)
		return ret;

	return count;
}

static ssize_t odr_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230acc_data *data = iio_priv(indio_dev);

	ret = smi230acc_cfg_refresh(data, SMI230_ACC_CONF_REG,
				    &data->cfg.acc_conf.value);
	if (ret)
		return ret;

	ret = smi230acc_odr_index(data->cfg.acc_conf.fields.odr);
	if (ret < 0)
		return ret;

	return sprintf(buf, "%s\n", smi230acc_odrs[ret].name);
}

static int smi230acc_get_sampling_frequency(struct smi230acc_data *data,
					    int *val, int *val2)
{
	int ret;

	ret = smi230acc_cfg_refresh(data, SMI230_ACC_CONF_REG,
				    &data->cfg.acc_conf.value);
	if (ret)
		return ret;

	ret = smi230acc_odr_index(data->cfg.acc_conf.fields.odr);
	if (ret < 0)
		return ret;

	*val = smi230acc_odrs[ret].num;
	*val2 = smi230acc_odrs[ret].den;
	return 0;
}

static ssize_t odr_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	int ret, i;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230acc_data *data = iio_priv(indio_dev);

	if (iio_buffer_enabled(indio_dev))
		return -EBUSY;

	for (i = 0; i < ARRAY_SIZE(smi230acc_odrs); i++) {
		const char *name = smi230acc_odrs[i].name;

		if (!strncmp(buf, name, strlen(name)))
			break;
	}
	if (i == ARRAY_SIZE(smi230acc_odrs))
		return -EINVAL;

	mutex_lock(&data->feat_lock);
	ret = smi230acc_set_odr(data, SMI230_ACC_ODR_12_5_HZ + i);
	mutex_unlock(&data->feat_lock);
	if (ret)
		return ret;

	return count;
}

static int smi230acc_set_sampling_frequency(struct smi230acc_data *data,
					    int val, int val2)
{
	int i;

	/* val.val2 in micro Hz against num / den. */
	for (i = 0; i < ARRAY_SIZE(smi230acc_odrs); i++) {
		if (((s64)val * 1000000 + val2) * smi230acc_odrs[i].den ==
		    (s64)smi230acc_odrs[i].num * 1000000)
			return smi230acc_set_odr(data,
						 SMI230_ACC_ODR_12_5_HZ + i);
	}

	dev_info(data->dev, "ACC write_odr: val2=%d out of range\n", val2);
	return -EINVAL;
}
#endif

static ssize_t range_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230acc_data *data = iio_priv(indio_dev);

	ret = smi230acc_cfg_refresh(data, SMI230_ACC_RANGE_REG,
				    &data->cfg.range.value);
	if (ret)
		return ret;

	switch (data->cfg.range.fields.range) {
	case SMI230_ACC_RANGE_2G:
		return sprintf(buf, "2g\n");
	case SMI230_ACC_RANGE_4G:
		return sprintf(buf, "4g\n");
	case SMI230_ACC_RANGE_8G:
		return sprintf(buf, "8g\n");
	case SMI230_ACC_RANGE_16G:
		return sprintf(buf, "16g\n");
	default:
		return -EINVAL;
	}

	return 0;
}

static int smi230acc_set_range(struct smi230acc_data *data, u8 range)
{
	int ret;
	data->cfg.range.fields.range = range;
	ret = regmap_write(data->regmap, SMI230_ACC_RANGE_REG,
			   data->cfg.range.value);
	if (ret)
		return ret;
	return 0;
}

static ssize_t range_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	int ret;
	u8 range;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230acc_data *data = iio_priv(indio_dev);

	if (strncmp(buf, "2g", 2) == 0)
		range = SMI230_ACC_RANGE_2G;
	else if (strncmp(buf, "4g", 2) == 0)
		range = SMI230_ACC_RANGE_4G;
	else if (strncmp(buf, "8g", 2) == 0)
		range = SMI230_ACC_RANGE_8G;
	else if (strncmp(buf, "16g", 3) == 0)
		range = SMI230_ACC_RANGE_16G;
	else
		return -EINVAL;

	mutex_lock(&data->feat_lock);
	ret = smi230acc_set_range(data, range);
	mutex_unlock(&data->feat_lock);
	if (ret)
		return ret;

	return count;
}

static ssize_t pwr_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230acc_data *data = iio_priv(indio_dev);

	ret = smi230acc_cfg_refresh(data, SMI230_ACC_PWR_CONF_REG,
				    &data->cfg.pwr_conf.value);
	if (ret)
		return ret;

	switch (data->cfg.pwr_conf.fields.pwr_conf) {
	case SMI230_ACC_PM_ACTIVE:
		return sprintf(buf, "normal\n");
	case SMI230_ACC_PM_SUSPEND:
		return sprintf(buf, "suspend\n");
	default:
		return sprintf(buf, "error\n");
	}
	return 0;
}

static int smi230acc_get_enable(struct smi230acc_data *data, int *val)
{
	int ret;

	ret = smi230acc_cfg_refresh(data, SMI230_ACC_PWR_CONF_REG,
				    &data->cfg.pwr_conf.value);
	if (ret)
		return ret;

	switch (data->cfg.pwr_conf.fields.pwr_conf) {
	case SMI230_ACC_PM_ACTIVE:
		*val = 1;
		break;
	case SMI230_ACC_PM_SUSPEND:
		*val = 0;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int smi230acc_set_power(struct smi230acc_data *data, u8 pwr)
{
	u8 ctrl;
	int ret;

	if (pwr == SMI230_ACC_PM_ACTIVE)
		ctrl = SMI230_ACC_POWER_ENABLE;
	else if (pwr == SMI230_ACC_PM_SUSPEND)
		ctrl = SMI230_ACC_POWER_DISABLE;
	else
		return -EINVAL;

	ret = regmap_write(data->regmap, SMI230_ACC_PWR_CONF_REG, pwr);
	if (ret)
		return ret;

	msleep(SMI230_ACC_POWER_MODE_CONFIG_DELAY);

	ret = regmap_write(data->regmap, SMI230_ACC_PWR_CTRL_REG, ctrl);
	if (ret)
		return ret;

	/* Cache only complete transitions; a retry rewrites both registers. */
	data->cfg.pwr_conf.value = pwr;
	data->cfg.pwr_ctrl.value = ctrl;

	msleep(SMI230_ACC_POWER_MODE_CONFIG_DELAY);

	return 0;
}

static ssize_t pwr_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	int ret;
	u8 pwr;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230acc_data *data = iio_priv(indio_dev);

	if (strncmp(buf, "normal", 6) == 0)
		pwr = SMI230_ACC_PM_ACTIVE;
	else if (strncmp(buf, "suspend", 7) == 0)
		pwr = SMI230_ACC_PM_SUSPEND;
	else
		return -EINVAL;

	mutex_lock(&data->feat_lock);
	ret = smi230acc_set_power(data, pwr);
	mutex_unlock(&data->feat_lock);
	if (ret)
		return ret;

	return count;
}

static int smi230acc_set_enable(struct smi230acc_data *data, int enable_val)
{
	switch (enable_val) {
	case 0:
		return smi230acc_set_power(data, SMI230_ACC_PM_SUSPEND);
	case 1:
		return smi230acc_set_power(data, SMI230_ACC_PM_ACTIVE);
	default:
		return -EINVAL;
	}
}

static ssize_t fifo_wm_frame_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	int ret;
	u8 val[2];
	u16 fifo_wm_in_bytes;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230acc_data *data = iio_priv(indio_dev);

	ret = regmap_bulk_read(data->regmap, SMI230_ACC_FIFO_WTM_0_ADDR, val,
			       2);
	if (ret)
		return ret;

	fifo_wm_in_bytes = (val[1] << 8) | (val[0]);

	data->cfg.fifo_wm_in_frame =
		fifo_wm_in_bytes / SMI230_ACC_FIFO_FRAME_LENGTH;

	return sprintf(buf, "%d frames\n", data->cfg.fifo_wm_in_frame);

	return 0;
}

static int smi230acc_set_fifo_wm(struct smi230acc_data *data, u16 fifo_wm)
{
	int ret;
	u16 fifo_wm_in_bytes;
	u8 val[2] = { 0 };

	fifo_wm_in_bytes = fifo_wm * SMI230_ACC_FIFO_FRAME_LENGTH;

	val[0] = (u8)(fifo_wm_in_bytes & 0x00FF);
	val[1] = (u8)((fifo_wm_in_bytes & 0xFF00) >> 8);

	ret = regmap_bulk_write(data->regmap, SMI230_ACC_FIFO_WTM_0_ADDR, val,
				2);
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
	struct smi230acc_data *data = iio_priv(indio_dev);
	u16 fifo_wm;

	ret = kstrtou16(buf, 10, &fifo_wm);
	if (ret)
		return -EINVAL;

	if (!fifo_wm || fifo_wm > SMI230_ACC_MAX_FIFO_FRAME)
		return -EINVAL;

	ret = smi230acc_set_fifo_wm(data, fifo_wm);
	if (ret)
		return ret;

	return count;
}

static int smi230acc_hwfifo_set_watermark(struct iio_dev *indio_dev,
					  unsigned int val)
{
	struct smi230acc_data *data = iio_priv(indio_dev);

	// to avoid CTS timeout
	while (val > SMI230_ACC_MAX_FIFO_FRAME)
		val = (val + 1) / 2;

	if (val <= 0)
		val = 1;

	return smi230acc_set_fifo_wm(data, val);
}

static ssize_t reg_dump_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	int ret, val = 0;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230acc_data *data = iio_priv(indio_dev);

	int i;

	for (i = 0; i <= 0x7e; i++) {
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
 * TCD 7.16.1. The self-test signal deflects the sensing element, so it would
 * raise feature interrupts: they are unmapped from before the test until the
 * sensor has settled 50 ms after it, and the flags it latched are discarded.
 * Returns 0 if passed, SMI230_SELF_TEST_FAIL if failed, or a negative error.
 */
static int smi230acc_self_test(struct smi230acc_data *data)
{
	int ret, err;
	unsigned int int1_map, int2_map;
	union smi230acc_acc_conf acc_conf;
	u8 status[2];

	struct smi230_sensor_data acc_val_positive = { 0 };
	struct smi230_sensor_data acc_val_negative = { 0 };

	lockdep_assert_held(&data->feat_lock);

	ret = regmap_read(data->regmap, SMI230_ACC_INT1_MAP_REG, &int1_map);
	if (ret)
		return ret;
	ret = regmap_read(data->regmap, SMI230_ACC_INT2_MAP_REG, &int2_map);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, SMI230_ACC_INT1_MAP_REG, 0);
	if (!ret)
		ret = regmap_write(data->regmap, SMI230_ACC_INT2_MAP_REG, 0);
	if (ret)
		goto restore_map;

	ret = regmap_write(data->regmap, SMI230_ACC_RANGE_REG,
			   SMI230_ACC_RANGE_16G);
	if (ret)
		goto restore_conf;

	acc_conf.fields.reserved = 1;
	acc_conf.fields.odr = SMI230_ACC_ODR_1600_HZ;
	acc_conf.fields.bw = SMI230_ACC_BW_NORMAL;
	ret = regmap_write(data->regmap, SMI230_ACC_CONF_REG, acc_conf.value);
	if (ret)
		goto restore_conf;

	msleep(3);

	ret = regmap_write(data->regmap, SMI230_ACC_SELF_TEST_REG,
			   SMI230_ACC_POSITIVE_SELF_TEST);
	if (ret)
		goto self_test_off;
	msleep(60);
	ret = smi230_acc_get_data(data, &acc_val_positive);
	if (ret)
		goto self_test_off;

	ret = regmap_write(data->regmap, SMI230_ACC_SELF_TEST_REG,
			   SMI230_ACC_NEGATIVE_SELF_TEST);
	if (ret)
		goto self_test_off;
	msleep(60);
	ret = smi230_acc_get_data(data, &acc_val_negative);

self_test_off:
	err = regmap_write(data->regmap, SMI230_ACC_SELF_TEST_REG,
			   SMI230_ACC_SWITCH_OFF_SELF_TEST);
	if (!ret)
		ret = err;

restore_conf:
	/* The cache is current: feat_lock keeps other writers out. */
	err = regmap_write(data->regmap, SMI230_ACC_RANGE_REG,
			   data->cfg.range.value);
	if (!ret)
		ret = err;
	err = regmap_write(data->regmap, SMI230_ACC_CONF_REG,
			   data->cfg.acc_conf.value);
	if (!ret)
		ret = err;

	/* Let the sensor settle, then drop the flags the test raised. */
	msleep(60);
	err = regmap_bulk_read(data->regmap, SMI230_ACC_INT_STAT_0_REG, status,
			       sizeof(status));
	if (!ret)
		ret = err;

restore_map:
	err = regmap_write(data->regmap, SMI230_ACC_INT1_MAP_REG, int1_map);
	if (!ret)
		ret = err;
	err = regmap_write(data->regmap, SMI230_ACC_INT2_MAP_REG, int2_map);
	if (!ret)
		ret = err;
	if (ret)
		return ret;

	if ((acc_val_positive.x - acc_val_negative.x) < 2048 ||
	    (acc_val_positive.y - acc_val_negative.y) < 2048 ||
	    (acc_val_positive.z - acc_val_negative.z) < 1024)
		return SMI230_SELF_TEST_FAIL;

	return 0;
}

static ssize_t self_test_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct smi230acc_data *data = iio_priv(dev_to_iio_dev(dev));

	return smi230_self_test_show(READ_ONCE(data->self_test), buf);
}

/*
 * The test changes range and ODR and adds the self-test signal to the data,
 * so it runs only while the buffer is disabled and the sensor is active.
 */
static ssize_t self_test_store(struct device *dev,
			       struct device_attribute *attr, const char *buf,
			       size_t count)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230acc_data *data = iio_priv(indio_dev);
	int ret;

	if (!sysfs_streq(buf, "1"))
		return -EINVAL;
	if (!iio_device_claim_direct(indio_dev))
		return -EBUSY;

	mutex_lock(&data->feat_lock);
	if (data->cfg.pwr_conf.value != SMI230_ACC_PM_ACTIVE)
		ret = -EBUSY;
	else
		ret = smi230acc_self_test(data);
	smi230_self_test_record(&data->self_test, ret);
	mutex_unlock(&data->feat_lock);
	iio_device_release_direct(indio_dev);

	return ret < 0 ? ret : count;
}

static ssize_t timer_enable_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct smi230acc_data *data = iio_priv(dev_to_iio_dev(dev));

	return smi230_timer_enable_show(&data->prod, buf);
}

static ssize_t timer_enable_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t len)
{
	struct smi230acc_data *data = iio_priv(dev_to_iio_dev(dev));

	/* The timer polls the plain data registers, not synced scans. */
	return smi230_timer_enable_store(&data->prod, buf, len,
					 !IS_ENABLED(CONFIG_SMI230_DATA_SYNC));
}

static ssize_t timer_period_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct smi230acc_data *data = iio_priv(dev_to_iio_dev(dev));

	return smi230_timer_period_show(&data->prod, buf);
}

static ssize_t timer_period_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t len)
{
	struct smi230acc_data *data = iio_priv(dev_to_iio_dev(dev));

	return smi230_timer_period_store(&data->prod, buf, len);
}

/*
 * in_accel scale in m/s^2 per LSB (nano): (range_in_g * 9.80665) / 2^15, as
 * IIO_VAL_INT_PLUS_NANO pairs for 2, 4, 8 and 16 g, the order of the RANGE
 * register values.
 */
static int scale_val[] = { 0, 598550, 0, 1197101, 0, 2394202, 0, 4788403 };

static int smi230acc_read_raw(struct iio_dev *indio_dev,
			      struct iio_chan_spec const *chan, int *val,
			      int *val2, long mask)
{
	int ret, temp;

	struct smi230acc_data *data = iio_priv(indio_dev);
	struct smi230_sensor_data acc_val;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		if (chan->type == IIO_ACCEL) {
#ifdef CONFIG_SMI230_DATA_SYNC
			ret = smi230_acc_get_sync_data(data, &acc_val);
#else
			ret = smi230_acc_get_data(data, &acc_val);
#endif
			if (ret)
				return ret;
			switch (chan->channel2) {
			case IIO_MOD_X:
				*val = acc_val.x;
				break;
			case IIO_MOD_Y:
				*val = acc_val.y;
				break;
			case IIO_MOD_Z:
				*val = acc_val.z;
				break;
			}
		}
#ifdef CONFIG_SMI230_DATA_SYNC
		else if (chan->type == IIO_ANGL_VEL) {
			struct smi230_sensor_data gyro_val;

			ret = smi230gyro_sync_get_data(&gyro_val);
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
		}
#endif
		else if (chan->type == IIO_TEMP) {
			ret = smi230_acc_get_temp(data, &temp);
			if (ret)
				return ret;
			if (temp <= SMI230_TEMP_INVALID_MAX)
				return -ENODATA;
			*val = temp;
		}
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		if (chan->type == IIO_TEMP) {
			*val = 125;
			*val2 = 0;
			return IIO_VAL_INT_PLUS_MICRO;
		}
#ifdef CONFIG_SMI230_DATA_SYNC
		if (chan->type == IIO_ANGL_VEL) {
			unsigned int range;

			ret = smi230gyro_sync_cfg_read(SMI230_GYRO_RANGE_REG,
						       &range);
			if (ret)
				return ret;
			ret = smi230_gyro_scale_nano(range &
						     SMI230_GYRO_RANGE_MASK);
			if (ret < 0)
				return ret;
			*val = 0;
			*val2 = ret;
			return IIO_VAL_INT_PLUS_NANO;
		}
#endif
		ret = smi230acc_cfg_refresh(data, SMI230_ACC_RANGE_REG,
					    &data->cfg.range.value);
		if (ret)
			return ret;
		/* IIO ABI requires in_accel_* scale in m/s^2 per LSB. */
		*val = 0;
		*val2 = scale_val[2 * data->cfg.range.fields.range + 1];
		return IIO_VAL_INT_PLUS_NANO;
	case IIO_CHAN_INFO_OFFSET:
		if (chan->type == IIO_TEMP) {
			*val = 184;
			return IIO_VAL_INT;
		}
		break;
	case IIO_CHAN_INFO_ENABLE:
		ret = smi230acc_get_enable(data, val);
		if (ret)
			return ret;
		return IIO_VAL_INT;
#ifndef CONFIG_SMI230_DATA_SYNC
	case IIO_CHAN_INFO_SAMP_FREQ:
		ret = smi230acc_get_sampling_frequency(data, val, val2);
		if (ret)
			return ret;
		return IIO_VAL_FRACTIONAL;
#endif
	default:
		break;
	}
	return -EINVAL;
}

static int smi230acc_write_raw_locked(struct iio_dev *indio_dev,
				      struct iio_chan_spec const *chan, int val,
				      int val2, long mask)
{
	int ret;
	u8 range;
	struct smi230acc_data *data = iio_priv(indio_dev);

	switch (mask) {
	case IIO_CHAN_INFO_ENABLE:
		return smi230acc_set_enable(data, val);
#ifndef CONFIG_SMI230_DATA_SYNC
	case IIO_CHAN_INFO_SAMP_FREQ:
		if (iio_buffer_enabled(indio_dev))
			return -EBUSY;
		return smi230acc_set_sampling_frequency(data, val, val2);
#endif
	case IIO_CHAN_INFO_SCALE:
		if (chan->type != IIO_ACCEL)
			return -EINVAL;
		/* Match on m/s^2 scale (micro), i.e. g-scale * 9.80665. */
		if (val == 0 && val2 > 0) {
			if (val2 >= 593 && val2 <= 603)
				range = SMI230_ACC_RANGE_2G;
			else if (val2 >= 1192 && val2 <= 1202)
				range = SMI230_ACC_RANGE_4G;
			else if (val2 >= 2389 && val2 <= 2399)
				range = SMI230_ACC_RANGE_8G;
			else if (val2 >= 4783 && val2 <= 4793)
				range = SMI230_ACC_RANGE_16G;
			else {
				dev_info(
					data->dev,
					"ACC write_scale: val2=%d out of range\n",
					val2);
				return -EINVAL;
			}
		} else {
			dev_info(data->dev,
				 "ACC write_scale: invalid val=%d or val2=%d\n",
				 val, val2);
			return -EINVAL;
		}
		ret = smi230acc_set_range(data, range);
		if (ret)
			return ret;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

/* Serialized with the self test, which restores range and ACC_CONF. */
static int smi230acc_write_raw(struct iio_dev *indio_dev,
			       struct iio_chan_spec const *chan, int val,
			       int val2, long mask)
{
	struct smi230acc_data *data = iio_priv(indio_dev);
	int ret;

	mutex_lock(&data->feat_lock);
	ret = smi230acc_write_raw_locked(indio_dev, chan, val, val2, mask);
	mutex_unlock(&data->feat_lock);

	return ret;
}

static int en_val[] = { 0, 1 };
static int freq_val[2 * ARRAY_SIZE(smi230acc_odrs)];
static int smi230acc_read_avail(struct iio_dev *indio_dev,
				struct iio_chan_spec const *chan,
				const int **vals, int *type, int *length,
				long mask)
{
	int i;

	switch (mask) {
	case IIO_CHAN_INFO_ENABLE:
		*vals = en_val;
		*length = 2;
		*type = IIO_VAL_INT;
		return IIO_AVAIL_LIST;
	case IIO_CHAN_INFO_SCALE:
		*vals = scale_val;
		*length = 8;
		*type = IIO_VAL_INT_PLUS_NANO;
		return IIO_AVAIL_LIST;
	case IIO_CHAN_INFO_SAMP_FREQ:
		for (i = 0; i < ARRAY_SIZE(smi230acc_odrs); i++) {
			freq_val[2 * i] = smi230acc_odrs[i].num;
			freq_val[2 * i + 1] = smi230acc_odrs[i].den;
		}
		*vals = freq_val;
		*length = ARRAY_SIZE(freq_val);
		*type = IIO_VAL_FRACTIONAL;
		return IIO_AVAIL_LIST;
	default:
		return -EINVAL;
	}
}

//Legeacy Interface, keep it for convenience
static IIO_DEVICE_ATTR_RW(pwr, 0);
#ifdef CONFIG_SMI230_DATA_SYNC
static IIO_DEVICE_ATTR_RW(data_sync_odr, 0);
#else
static IIO_DEVICE_ATTR_RW(bw, 0);
//Legeacy Interface, keep it for convenience
static IIO_DEVICE_ATTR_RW(odr, 0);
#endif
//Legeacy Interface, keep it for convenience
static IIO_DEVICE_ATTR_RW(range, 0);
static IIO_DEVICE_ATTR_RW(fifo_wm_frame, 0);
static IIO_DEVICE_ATTR_RO(reg_dump, 0);
static IIO_DEVICE_ATTR_RW(self_test, 0);
static IIO_DEVICE_ATTR_RW(timer_enable, 0);
static IIO_DEVICE_ATTR_RW(timer_period, 0);

static struct attribute *smi230acc_basic_attrs[] = {
	&iio_dev_attr_pwr.dev_attr.attr,
#ifdef CONFIG_SMI230_DATA_SYNC
	&iio_dev_attr_data_sync_odr.dev_attr.attr,
#else
	&iio_dev_attr_bw.dev_attr.attr,
	&iio_dev_attr_odr.dev_attr.attr,
#endif
	&iio_dev_attr_range.dev_attr.attr,
	&iio_dev_attr_fifo_wm_frame.dev_attr.attr,
	&iio_dev_attr_reg_dump.dev_attr.attr,
	&iio_dev_attr_self_test.dev_attr.attr,
	&iio_dev_attr_timer_enable.dev_attr.attr,
	&iio_dev_attr_timer_period.dev_attr.attr,
	NULL,
};

static const struct attribute_group smi230acc_basic_attrs_group = {
	.name = "smi230acc_basic",
	.attrs = smi230acc_basic_attrs,
};

/* Raw register access for debugging and tests; bypasses the driver state. */
static int smi230acc_debugfs_reg_access(struct iio_dev *indio_dev,
					unsigned int reg, unsigned int writeval,
					unsigned int *readval)
{
	struct smi230acc_data *data = iio_priv(indio_dev);

	if (reg > SMI230_ACC_SOFTRESET_REG)
		return -EINVAL;
	if (readval)
		return regmap_read(data->regmap, reg, readval);
	return regmap_write(data->regmap, reg, writeval);
}

static int smi230acc_hwfifo_flush_to_buffer(struct iio_dev *indio_dev,
					    unsigned int count);

static const struct iio_info smi230acc_info = {
#ifdef CONFIG_SMI230_INT_FEATURE_ON
	.read_event_config = smi230_read_event_config,
	.write_event_config = smi230_write_event_config,
	.read_event_value = smi230_read_event_value,
	.write_event_value = smi230_write_event_value,
#endif
	.read_raw = smi230acc_read_raw,
	.write_raw = smi230acc_write_raw,
	.read_avail = smi230acc_read_avail,
	.hwfifo_set_watermark = smi230acc_hwfifo_set_watermark,
	.hwfifo_flush_to_buffer = smi230acc_hwfifo_flush_to_buffer,
	.debugfs_reg_access = smi230acc_debugfs_reg_access,
	.attrs = &smi230acc_basic_attrs_group,
};

static int smi230acc_data_ready_handler(struct smi230acc_data *data,
					struct iio_dev *indio_dev)
{
	int ret, chan;
	int i = 0, temp;
	s16 sample;
	s64 timestamp;
	struct smi230_sensor_data acc_val;
	if (indio_dev->active_scan_mask == NULL)
		return 0;

	timestamp = iio_get_time_ns(indio_dev);
	ret = smi230_acc_get_data(data, &acc_val);
	if (ret) {
		return ret;
	}

	ret = smi230_acc_get_temp(data, &temp);
	if (ret)
		return ret;

	memset(&data->scan, 0, sizeof(data->scan));
	for_each_set_bit(chan, indio_dev->active_scan_mask,
			 indio_dev->masklength) {
		switch (chan) {
		case SMI230_ACC_X:
			sample = acc_val.x;
			break;
		case SMI230_ACC_Y:
			sample = acc_val.y;
			break;
		case SMI230_ACC_Z:
			sample = acc_val.z;
			break;
		case SMI230_ACC_TEMP:
			sample = (s16)temp;
			break;
		default:
			return -EINVAL;
		}
		data->scan.chans[i++] = sample;
	}

	iio_push_to_buffers_with_timestamp(indio_dev, &data->scan, timestamp);

	return 0;
}

static int smi230acc_data_sync_handler(struct smi230acc_data *data,
				       struct iio_dev *indio_dev)
{
	int ret, chan;
	int i = 0, temp;
	s16 sample;
	s64 timestamp;
	struct smi230_sensor_data acc_val;
	struct smi230_sensor_data gyro_val;

	if (indio_dev->active_scan_mask == NULL)
		return 0;

	timestamp = data->last_data_sync_timestamp;
	ret = smi230_acc_get_sync_data(data, &acc_val);
	if (ret) {
		return ret;
	}

	ret = smi230gyro_sync_get_data(&gyro_val);
	if (ret) {
		return ret;
	}

	/* Drop the whole scan rather than mix in settling gyro samples. */
	if (smi230gyro_sync_settling())
		return 0;

	ret = smi230_acc_get_temp(data, &temp);
	if (ret) {
		return ret;
	}

	ret = iio_device_claim_buffer_mode(indio_dev);
	if (ret) {
		return ret;
	}
	if (indio_dev->active_scan_mask != NULL) {
		memset(&data->scan, 0, sizeof(data->scan));
		for_each_set_bit(chan, indio_dev->active_scan_mask,
				 indio_dev->masklength) {
			switch (chan) {
			case SMI230_ACC_X:
				sample = acc_val.x;
				break;
			case SMI230_ACC_Y:
				sample = acc_val.y;
				break;
			case SMI230_ACC_Z:
				sample = acc_val.z;
				break;
#ifdef CONFIG_SMI230_DATA_SYNC
			case DSYNC_GYRO_X:
				sample = gyro_val.x;
				break;
			case DSYNC_GYRO_Y:
				sample = gyro_val.y;
				break;
			case DSYNC_GYRO_Z:
				sample = gyro_val.z;
				break;
#endif
			case SMI230_ACC_TEMP:
				sample = (s16)temp;
				break;
			default:
				iio_device_release_buffer_mode(indio_dev);
				return -EINVAL;
			}
			data->scan.chans[i++] = sample;
		}

		iio_push_to_buffers_with_timestamp(indio_dev, &data->scan,
						   timestamp);
	}
	iio_device_release_buffer_mode(indio_dev);

	return 0;
}

static int smi230acc_get_fifo_length_in_bytes(struct smi230acc_data *data,
					      u16 *fifo_length_in_bytes)
{
	int ret;
	u8 val[2] = { 0 };

	ret = regmap_bulk_read(data->regmap, SMI230_ACC_FIFO_LENGTH_0_ADDR, val,
			       2);
	if (ret)
		return ret;

	*fifo_length_in_bytes = ((u16)(val[1] << 8) | (val[0])) &
				SMI230_ACC_FIFO_LENGTH_MASK;
	if (*fifo_length_in_bytes > SMI230_ACC_MAX_FIFO_BYTES) {
		dev_warn_ratelimited(data->dev, "invalid FIFO length %u\n",
				     *fifo_length_in_bytes);
		return -EIO;
	}

	return 0;
}

/*
 * Decode the complete frames in fifo_buf into at most capacity samples and
 * report skip frames and unknown headers through *flags. A trailing partial
 * frame is dropped: the sensor repeats it in full on the next FIFO read.
 */
static int smi230acc_extract_sample(u8 *fifo_buf,
				    struct smi230_sensor_data *fifo_sample_buf,
				    u16 fifo_length_in_bytes, int capacity,
				    unsigned int *flags)
{
	int i = 0, j = 0, frame_len;
	u8 header = 0;

	for (i = 0; i < fifo_length_in_bytes; i += frame_len) {
		header = fifo_buf[i] & SMI230_ACC_FIFO_HEADER_MASK;
		switch (header) {
		case SMI230_ACC_FIFO_DATA_FRAME_HEADER:
			frame_len = SMI230_ACC_FIFO_FRAME_LENGTH;
			break;
		case SMI230_ACC_FIFO_HEADER_SENS_TIME_FRM:
			frame_len = 4;
			break;
		case SMI230_ACC_FIFO_HEADER_SKIP_FRM:
			*flags |= SMI230_FIFO_OVERFLOW;
			frame_len = 2;
			break;
		case SMI230_ACC_FIFO_HEADER_INPUT_CFG_FRM:
		case SMI230_ACC_FIFO_SAMPLE_DROP_FRM:
			frame_len = 2;
			break;
		case SMI230_ACC_FIFO_HEADER_OVER_READ:
			return j;
		default:
			*flags |= SMI230_FIFO_MALFORMED;
			return j;
		}

		if (i + frame_len > fifo_length_in_bytes)
			break;
		if (header != SMI230_ACC_FIFO_DATA_FRAME_HEADER)
			continue;
		if (WARN_ON_ONCE(j >= capacity))
			break;

		fifo_sample_buf[j].x = (s16)(fifo_buf[i + 2] << 8) |
				       (fifo_buf[i + 1]);
		fifo_sample_buf[j].y = (s16)(fifo_buf[i + 4] << 8) |
				       (fifo_buf[i + 3]);
		fifo_sample_buf[j].z = (s16)(fifo_buf[i + 6] << 8) |
				       (fifo_buf[i + 5]);
		j++;
	}

	return j;
}

/* Nominal sample period in ns for the configured ODR, 0 if unknown. */
static s64 smi230acc_period_ns(struct smi230acc_data *data)
{
	int i = smi230acc_odr_index(data->cfg.acc_conf.fields.odr);

	if (i < 0)
		return 0;
	return div_s64((s64)NSEC_PER_SEC * smi230acc_odrs[i].den,
		       smi230acc_odrs[i].num);
}

/*
 * Move the samples of the batch to the IIO buffer, oldest first, until it is
 * full. Returns the number of samples moved; the others stay held.
 */
static int smi230acc_fifo_push(struct smi230acc_data *data,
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
			case SMI230_ACC_X:
				sample = data->fifo_sample_buf[batch->pos].x;
				break;
			case SMI230_ACC_Y:
				sample = data->fifo_sample_buf[batch->pos].y;
				break;
			case SMI230_ACC_Z:
				sample = data->fifo_sample_buf[batch->pos].z;
				break;
			case SMI230_ACC_TEMP:
				sample = (s16)data->fifo_temp;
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
 * Read a FIFO level snapshot of len bytes, read between t0 and snapshot ns,
 * into the batch, which holds no sample. An error may still leave samples in it: those
 * before malformed data.
 */
static int smi230acc_fifo_read(struct smi230acc_data *data, u16 len, s64 t0,
			       s64 snapshot)
{
	struct smi230_fifo_batch *batch = &data->prod.fifo_batch;
	unsigned int flags = 0;
	int ret, temp, count;
	s64 first, step, period;

	/* Before the FIFO read, so that a failure here loses no samples */
	ret = smi230_acc_get_temp(data, &temp);
	if (ret)
		return ret;

	ret = regmap_bulk_read(data->regmap, SMI230_ACC_FIFO_DATA_ADDR,
			       data->fifo_buf, len);
	/*
	 * Samples may be lost on a failure. last_timestamp stays: the next
	 * snapshot is timed by itself, and smi230_fifo_timeline() never places
	 * it before the last sample read.
	 */
	if (ret)
		return ret;

	count = smi230acc_extract_sample(data->fifo_buf, data->fifo_sample_buf,
					 len, ARRAY_SIZE(data->fifo_sample_buf),
					 &flags);
	if (count) {
		period = smi230acc_period_ns(data);
		if (period != data->fifo_period) {
			data->fifo_period = period;
			data->last_timestamp = 0;
		}
		first = smi230_fifo_timeline(&data->last_timestamp, count, t0,
					     snapshot, period,
					     flags & SMI230_FIFO_OVERFLOW,
					     &step);
		batch->pos = 0;
		batch->count = count;
		batch->first = first;
		batch->step = step;
		data->fifo_temp = temp;
	}

	if (flags & SMI230_FIFO_MALFORMED) {
		dev_warn_ratelimited(data->dev,
				     "malformed FIFO data, flushed\n");
		ret = regmap_write(data->regmap, SMI230_ACC_SOFTRESET_REG,
				   SMI230_ACC_FIFO_FLUSH_CMD);
		return ret ?: -EIO;
	}

	return 0;
}

/* Map the FIFO watermark interrupt to the interrupt pin, or unmap it. */
static int smi230acc_fifo_irq_map(void *arg, bool on)
{
	struct smi230acc_data *data = arg;
	union smi230acc_data_int_mapping map = data->cfg.data_int_mapping;
	int ret;

	/* As in smi230acc_enable_fifo(): a data-sync build maps no FIFO IRQ */
	if (IS_ENABLED(CONFIG_SMI230_ACC_INT1))
		map.fields.int1_fwm = on;
	else if (IS_ENABLED(CONFIG_SMI230_ACC_INT2))
		map.fields.int2_fwm = on;
	else
		return 0;

	ret = regmap_write(data->regmap, SMI230_ACC_INT1_INT2_MAP_DATA_REG,
			   map.value);
	if (!ret)
		data->cfg.data_int_mapping = map;
	return ret;
}

/* FIFO watermark in bytes, at least one data frame. */
static u16 smi230acc_fifo_wm_bytes(struct smi230acc_data *data)
{
	return max_t(u16, data->cfg.fifo_wm_in_frame, 1) *
	       SMI230_ACC_FIFO_FRAME_LENGTH;
}

/* True if the FIFO is at the watermark, or its level cannot be read. */
static bool smi230acc_fifo_at_wm(void *arg)
{
	struct smi230acc_data *data = arg;
	u16 len;

	return smi230acc_get_fifo_length_in_bytes(data, &len) ||
	       len >= smi230acc_fifo_wm_bytes(data);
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
static int smi230acc_fifo_drain(struct smi230acc_data *data,
				struct iio_dev *indio_dev)
{
	struct smi230_fifo_batch *batch = &data->prod.fifo_batch;
	int ret, pass;
	s64 t0;
	u16 len;

	ret = iio_device_claim_buffer_mode(indio_dev);
	if (ret)
		return ret;
	/* Queued work may outlive the FIFO stream it was scheduled for. */
	if (iio_device_get_current_mode(indio_dev) != INDIO_BUFFER_SOFTWARE)
		goto release;

	smi230acc_fifo_push(data, indio_dev);
	for (pass = 0; pass < SMI230_FIFO_DRAIN_PASSES; pass++) {
		if (smi230_fifo_batch_held(batch))
			goto out;
		t0 = iio_get_time_ns(indio_dev);
		ret = smi230acc_get_fifo_length_in_bytes(data, &len);
		if (ret || !len)
			goto out;
		ret = smi230acc_fifo_read(data, len, t0,
					  iio_get_time_ns(indio_dev));
		smi230acc_fifo_push(data, indio_dev);
		if (ret)
			goto out;
	}

	if (smi230_fifo_batch_held(batch))
		goto out;
	ret = smi230acc_get_fifo_length_in_bytes(data, &len);
	if (!ret && len >= smi230acc_fifo_wm_bytes(data))
		schedule_delayed_work(&data->prod.fifo_work, 0);
out:
	smi230_fifo_irq_update(&data->prod, data, smi230acc_fifo_irq_map,
			       smi230acc_fifo_at_wm);
release:
	iio_device_release_buffer_mode(indio_dev);

	return ret;
}

static void smi230acc_fifo_work(struct work_struct *work)
{
	struct smi230acc_data *data =
		container_of(work, struct smi230acc_data, prod.fifo_work.work);

	smi230acc_fifo_drain(data, data->indio_dev);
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
static int smi230acc_hwfifo_flush_to_buffer(struct iio_dev *indio_dev,
					    unsigned int count)
{
	struct smi230acc_data *data = iio_priv(indio_dev);
	int ret = 0, moved;
	s64 t0;
	u16 len;

	if (!count || iio_device_claim_buffer_mode(indio_dev))
		return 0;
	if (iio_device_get_current_mode(indio_dev) != INDIO_BUFFER_SOFTWARE)
		goto release;

	moved = smi230acc_fifo_push(data, indio_dev);
	if (!smi230_fifo_batch_held(&data->prod.fifo_batch)) {
		t0 = iio_get_time_ns(indio_dev);
		ret = smi230acc_get_fifo_length_in_bytes(data, &len);
		if (!ret && len) {
			ret = smi230acc_fifo_read(data, len, t0,
						  iio_get_time_ns(indio_dev));
			moved += smi230acc_fifo_push(data, indio_dev);
		}
	}
	smi230_fifo_irq_update(&data->prod, data, smi230acc_fifo_irq_map,
			       smi230acc_fifo_at_wm);
	/* An error only counts if nothing was flushed */
	if (moved)
		ret = moved;
release:
	iio_device_release_buffer_mode(indio_dev);

	return ret;
}

static irqreturn_t smi230acc_trigger_handler(int irq, void *p)
{
	struct iio_poll_func *pf = p;
	struct iio_dev *indio_dev = pf->indio_dev;
	struct smi230acc_data *data = iio_priv(indio_dev);
	smi230acc_data_ready_handler(data, indio_dev);
	iio_trigger_notify_done(indio_dev->trig);
	return IRQ_HANDLED;
}

static irqreturn_t smi230acc_irq_handler(int irq, void *p)
{
	struct smi230acc_data *data = iio_priv(p);

	atomic64_set(&data->irq_ns, ktime_get_ns());
	return IRQ_WAKE_THREAD;
}

static int smi230acc_toggle_int_pin(struct smi230acc_data *data, bool enable)
{
	int ret;
	union smi230acc_int1_conf int1_conf;
	union smi230acc_int2_conf int2_conf;
	int val = 0;

	if (IS_ENABLED(CONFIG_SMI230_ACC_INT1)) {
		ret = regmap_read(data->regmap, SMI230_ACC_INT1_IO_CONF_REG,
				  &val);
		if (ret)
			return ret;

		int1_conf.value = val;
		int1_conf.fields.int1_out = enable ? 1 : 0;
		ret = regmap_write(data->regmap, SMI230_ACC_INT1_IO_CONF_REG,
				   int1_conf.value);
		if (ret)
			return ret;
	} else if (IS_ENABLED(CONFIG_SMI230_ACC_INT2)) {
		ret = regmap_read(data->regmap, SMI230_ACC_INT2_IO_CONF_REG,
				  &val);
		if (ret)
			return ret;
		int2_conf.value = val;
		int2_conf.fields.int2_out = enable ? 1 : 0;
		ret = regmap_write(data->regmap, SMI230_ACC_INT2_IO_CONF_REG,
				   int2_conf.value);
		if (ret)
			return ret;
	}

	return 0;
}

/* High-g axes/sign and the orientation share one register; read it once. */
static void smi230acc_push_high_g_orient(struct smi230acc_data *data,
					 struct iio_dev *indio_dev, s64 now)
{
	static const int high_g_mod[] = {
		[1] = IIO_MOD_X,
		[2] = IIO_MOD_Y,
		[3] = IIO_MOD_X_AND_Y,
		[4] = IIO_MOD_Z,
		[5] = IIO_MOD_X_AND_Z,
		[6] = IIO_MOD_Y_AND_Z,
		[7] = IIO_MOD_X_AND_Y_AND_Z,
	};
	static const enum iio_event_direction orient_dir[] = {
		[0] = IIO_EV_DIR_RISING, /* portrait upright */
		[1] = IIO_EV_DIR_EITHER, /* landscape left */
		[2] = IIO_EV_DIR_FALLING, /* portrait upside down */
		[3] = IIO_EV_DIR_NONE, /* landscape right */
	};
	enum iio_event_direction dir;
	unsigned int out, axes;
	bool ud_en;
	int ret;

	/* orient_fud is only valid if ud_en was on when it was read. */
	mutex_lock(&data->feat_lock);
	ret = regmap_read(data->regmap, SMI230_REG_ORIENT_HIGHG_OUT_REG, &out);
	ud_en = data->orient_ud_en;
	mutex_unlock(&data->feat_lock);
	if (ret) {
		dev_err_ratelimited(data->dev,
				    "Failed to read feature output: %d\n", ret);
		return;
	}

	axes = FIELD_GET(SMI230_HIGH_G_AXES_MASK, out);
	if (data->int_status0.fields.high_g_out && axes) {
		dir = IIO_EV_DIR_RISING;
		if (out & SMI230_HIGH_G_NEGATIVE)
			dir = IIO_EV_DIR_FALLING;
		iio_push_event(
			indio_dev,
			IIO_MOD_EVENT_CODE(IIO_ACCEL, 0, high_g_mod[axes],
					   IIO_EV_TYPE_THRESH_ADAPTIVE, dir),
			now);
	}

	if (!data->int_status0.fields.orient_out)
		return;

	if (ud_en) {
		dir = IIO_EV_DIR_RISING;
		if (out & SMI230_ORIENT_FACE_DOWN)
			dir = IIO_EV_DIR_FALLING;
		iio_push_event(indio_dev,
			       IIO_UNMOD_EVENT_CODE(IIO_ACCEL, 0,
						    IIO_EV_TYPE_CHANGE, dir),
			       now);
	}

	dir = orient_dir[FIELD_GET(SMI230_ORIENT_PL_MASK, out)];
	iio_push_event(indio_dev,
		       IIO_UNMOD_EVENT_CODE(IIO_ACCEL, 0, IIO_EV_TYPE_MAG, dir),
		       now);
}

/* True while the data-ready interrupt is mapped to the host interrupt pin. */
static bool smi230acc_drdy_routed(const struct smi230acc_data *data)
{
	if (IS_ENABLED(CONFIG_SMI230_ACC_INT1))
		return data->cfg.data_int_mapping.fields.int1_drdy;
	return data->cfg.data_int_mapping.fields.int2_drdy;
}

#ifdef CONFIG_SMI230_DATA_SYNC
/*
 * The data-sync interrupt arrives as a burst: six or seven pulses of a few
 * microseconds, about 50 us apart, and then the interrupt itself, which stays
 * active until the status is read. Its flag, data_sync_out, is set with it,
 * about 0.3 ms after the first pulse, and that first pulse wakes this thread.
 * A status read before the flag is set is empty, and one within a few
 * microseconds after clears the interrupt without showing the flag; the
 * sample is lost in both cases unless a later pulse runs the thread again.
 * When a synchronized sample is due, read the status only after the pulses
 * have ended.
 */
static bool smi230acc_sync_due(const struct smi230acc_data *data, s64 irq_ns)
{
	/* Only measured up to 400 Hz; faster rates are read as before. */
	return data->cfg.feature_int2_mapping.fields.data_sync_out &&
	       data->sync_period_ns >=
		       4 * SMI230_DATA_SYNC_BURST_US * NSEC_PER_USEC &&
	       smi230_drdy_due(irq_ns, data->sync_irq_ns, data->sync_period_ns);
}

static void smi230acc_wait_sync_burst(struct smi230acc_data *data)
{
	s64 deadline =
		ktime_get_ns() + SMI230_DATA_SYNC_BURST_US * NSEC_PER_USEC;
	s64 quiet;

	for (;;) {
		/* Every pulse moves irq_ns, also while this is evaluated. */
		quiet = ktime_get_ns() - atomic64_read(&data->irq_ns);
		if (quiet >= SMI230_DATA_SYNC_QUIET_US * NSEC_PER_USEC ||
		    (s64)ktime_get_ns() >= deadline)
			break;
		usleep_range(50, 100);
	}
}
#endif

static irqreturn_t smi230acc_irq_thread_handler(int irq, void *private)
{
	int ret = 0;
	u8 int_status[2];
	s64 now = 0, min_distance = 0;
	struct iio_dev *indio_dev = private;
	struct smi230acc_data *data = iio_priv(indio_dev);
	s64 irq_ns = atomic64_read(&data->irq_ns);
	bool drdy;

#ifdef CONFIG_SMI230_DATA_SYNC
	if (smi230acc_sync_due(data, irq_ns))
		smi230acc_wait_sync_burst(data);
#endif
	ret = regmap_bulk_read(data->regmap, SMI230_ACC_INT_STAT_0_REG,
			       int_status, 2);
	if (ret)
		return IRQ_NONE;
	data->int_status0.value = int_status[0];
	data->int_status1.value = int_status[1];
	drdy = data->int_status1.fields.drdy;

	if (!int_status[0] && !int_status[1]) {
		/*
		 * The data-ready flag only lasts as long as the interrupt
		 * pulse, about 0.3 ms as measured, so a status read delayed by
		 * bus traffic or scheduling finds it gone. Nothing else is
		 * pending, so an interrupt on a pin that carries data ready is
		 * a sample, provided that one is due.
		 */
		if (!smi230acc_drdy_routed(data) ||
		    !smi230_drdy_due(irq_ns, data->drdy_irq_ns,
				     smi230acc_period_ns(data)))
			return IRQ_HANDLED;
		drdy = true;
	}

	if (data->int_status1.fields.fwm_int ||
	    data->int_status1.fields.fful_int)
		smi230acc_toggle_int_pin(data, 0);

#ifdef CONFIG_SMI230_SPI
	min_distance = 400000;
#else
	min_distance = 1700000;
#endif

	now = iio_get_time_ns(indio_dev);
	if (data->int_status0.fields.data_sync_out) {
		/*
		 * Not in the IIO clock: user space can select another one or
		 * set the wall clock back, and every sample would be dropped
		 * until that clock passes the old time stamp.
		 */
		s64 read_ns = ktime_get_ns();

		if (read_ns - data->sync_read_ns > min_distance) {
			data->sync_read_ns = read_ns;
			data->last_data_sync_timestamp = now;
			data->sync_irq_ns = atomic64_read(&data->irq_ns);
			smi230acc_data_sync_handler(data, indio_dev);
		}
	}

	if (data->int_status0.fields.any_mot_out) {
		iio_push_event(
			indio_dev,
			IIO_MOD_EVENT_CODE(IIO_ACCEL, 0, IIO_MOD_X_OR_Y_OR_Z,
					   IIO_EV_TYPE_ROC, IIO_EV_DIR_RISING),
			now);
	}

	if (data->int_status0.fields.no_mot_out) {
		iio_push_event(
			indio_dev,
			IIO_MOD_EVENT_CODE(IIO_ACCEL, 0, IIO_MOD_X_AND_Y_AND_Z,
					   IIO_EV_TYPE_ROC, IIO_EV_DIR_FALLING),
			now);
	}

	if (data->int_status0.fields.low_g_out) {
		iio_push_event(indio_dev,
			       IIO_MOD_EVENT_CODE(
				       IIO_ACCEL, 0, IIO_MOD_SUM_SQUARED_X_Y_Z,
				       IIO_EV_TYPE_THRESH, IIO_EV_DIR_FALLING),
			       now);
	}

	if (data->int_status0.fields.high_g_out ||
	    data->int_status0.fields.orient_out)
		smi230acc_push_high_g_orient(data, indio_dev, now);

	if (data->int_status1.fields.fwm_int ||
	    data->int_status1.fields.fful_int) {
		smi230acc_fifo_drain(data, indio_dev);
	} else if (drdy) {
		data->drdy_irq_ns = irq_ns;
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 4, 0)
		iio_trigger_poll_chained(data->prod.trig);
#else
		iio_trigger_poll_nested(data->prod.trig);
#endif
	}

	if (data->int_status1.fields.fwm_int ||
	    data->int_status1.fields.fful_int)
		smi230acc_toggle_int_pin(data, 1);

	return IRQ_HANDLED;
}

static int smi230acc_config_interrupt_pin(struct smi230acc_data *data,
					  struct iio_dev *indio_dev)
{
	int ret;

	if (IS_ENABLED(CONFIG_SMI230_DATA_SYNC)) {
		data->cfg.int1_conf.fields.int1_od = SMI230_INT_MODE_PUSH_PULL;
		data->cfg.int1_conf.fields.int1_lvl = data->cfg.irq_lvl;
		data->cfg.int1_conf.fields.int1_in = 1;
		ret = regmap_write(data->regmap, SMI230_ACC_INT1_IO_CONF_REG,
				   data->cfg.int1_conf.value);
		if (ret)
			return ret;
		data->cfg.int2_conf.fields.int2_od = SMI230_INT_MODE_PUSH_PULL;
		data->cfg.int2_conf.fields.int2_lvl = data->cfg.irq_lvl;
		ret = regmap_write(data->regmap, SMI230_ACC_INT2_IO_CONF_REG,
				   data->cfg.int2_conf.value);
		if (ret)
			return ret;
		data->cfg.int2_conf.fields.int2_out = 1;

		ret = regmap_write(data->regmap, SMI230_ACC_INT2_IO_CONF_REG,
				   data->cfg.int2_conf.value);
		if (ret)
			return ret;

	} else {
		if (IS_ENABLED(CONFIG_SMI230_ACC_INT1)) {
			data->cfg.int1_conf.fields.int1_od =
				SMI230_INT_MODE_PUSH_PULL;
			data->cfg.int1_conf.fields.int1_lvl = data->cfg.irq_lvl;
			data->cfg.int1_conf.fields.int1_out = 1;
			ret = regmap_write(data->regmap,
					   SMI230_ACC_INT1_IO_CONF_REG,
					   data->cfg.int1_conf.value);
			if (ret)
				return ret;

		} else if (IS_ENABLED(CONFIG_SMI230_ACC_INT2)) {
			data->cfg.int2_conf.fields.int2_od =
				SMI230_INT_MODE_PUSH_PULL;
			data->cfg.int2_conf.fields.int2_lvl = data->cfg.irq_lvl;
			data->cfg.int2_conf.fields.int2_out = 1;
			ret = regmap_write(data->regmap,
					   SMI230_ACC_INT2_IO_CONF_REG,
					   data->cfg.int2_conf.value);
			if (ret)
				return ret;
		}
	}

	if (IS_ENABLED(CONFIG_SMI230_INT_FEATURE_ON)) {
		/* Data-sync builds always use INT2. */
		unsigned int map1 = 0, map2 = SMI230_ACC_FEATURE_INT_MAP;

		if (IS_ENABLED(CONFIG_SMI230_ACC_INT1))
			swap(map1, map2);
		ret = regmap_write(data->regmap, SMI230_ACC_INT1_MAP_REG, map1);
		if (ret)
			return ret;
		ret = regmap_write(data->regmap, SMI230_ACC_INT2_MAP_REG, map2);
		if (ret)
			return ret;
	}

	return 0;
}

static int smi230acc_request_irq(struct smi230acc_data *data,
				 struct iio_dev *indio_dev)
{
	int ret, irq, irq_type, lvl;
	struct irq_data *desc;

	irq = smi230_get_irq(data->dev->of_node, "ACC_INT");
	if (irq < 0)
		return dev_err_probe(data->dev, irq, "ACC Failed to get IRQ\n");
	if (!irq) {
		if (IS_ENABLED(CONFIG_SMI230_DATA_SYNC))
			dev_info(data->dev,
				 "no ACC_INT, data sync cannot buffer\n");
		else
			dev_info(data->dev,
				 "no ACC_INT, buffering needs the timer\n");
		return 0;
	}

	desc = irq_get_irq_data(irq);
	if (!desc)
		return dev_err_probe(data->dev, -EINVAL,
				     "ACC Could not find IRQ %d\n", irq);

	irq_type = irqd_get_trigger_type(desc);
	lvl = smi230_irq_active_level(irq_type);
	if (lvl < 0)
		return dev_err_probe(data->dev, lvl,
				     "ACC unsupported IRQ trigger type %d\n",
				     irq_type);
	data->cfg.irq_lvl = lvl;

	ret = devm_request_threaded_irq(data->dev, irq, smi230acc_irq_handler,
					smi230acc_irq_thread_handler,
					irq_type | IRQF_ONESHOT |
						IRQF_NO_AUTOEN,
					indio_dev->name, indio_dev);
	if (ret)
		return dev_err_probe(data->dev, ret,
				     "ACC Failed to request IRQ\n");
	data->cfg.irq = irq;

	ret = smi230acc_config_interrupt_pin(data, indio_dev);
	if (ret)
		return dev_err_probe(data->dev, ret,
				     "ACC Failed to config interrupt pin\n");

	return 0;
}

static int smi230acc_enable_fifo(struct smi230acc_data *data, bool enable)
{
	int ret, val;

	ret = regmap_read(data->regmap, SMI230_ACC_INT1_INT2_MAP_DATA_REG,
			  &val);
	if (ret)
		return ret;
	data->cfg.data_int_mapping.value = val;

	if (IS_ENABLED(CONFIG_SMI230_ACC_INT1)) {
		data->cfg.data_int_mapping.fields.int1_fwm = enable ? 1 : 0;
	} else if (IS_ENABLED(CONFIG_SMI230_ACC_INT2)) {
		data->cfg.data_int_mapping.fields.int2_fwm = enable ? 1 : 0;
	}

	ret = regmap_write(data->regmap, SMI230_ACC_INT1_INT2_MAP_DATA_REG,
			   data->cfg.data_int_mapping.value);
	if (ret)
		return ret;

	/* The mapping written above is not one of held samples */
	data->prod.fifo_irq_off = false;
	if (enable) {
		/* A new stream: nothing is carried over from the last one */
		data->last_timestamp = 0;
		data->prod.fifo_batch.count = 0;
		ret = regmap_write(data->regmap, SMI230_ACC_SOFTRESET_REG,
				   SMI230_ACC_FIFO_FLUSH_CMD);
		if (ret)
			return ret;
	}

	// enable fifo
	data->cfg.fifo_config1.fields.acc_en = enable ? 1 : 0;
	return regmap_write(data->regmap, SMI230_ACC_FIFO_CONFIG_1_ADDR,
			    data->cfg.fifo_config1.value);
}

static int smi230acc_config_fifo(struct smi230acc_data *data)
{
	int ret;

	data->cfg.fifo_config0.fields.be1 = 1;
	data->cfg.fifo_config1.fields.be1 = 1;

	data->cfg.fifo_config0.fields.mode = SMI230_ACC_FIFO_MODE;
	ret = regmap_write(data->regmap, SMI230_ACC_FIFO_CONFIG_0_ADDR,
			   data->cfg.fifo_config0.value);
	if (ret)
		return ret;

	return 0;
}

static int smi230acc_load_default_config(struct smi230acc_data *data)
{
	int ret;

	ret = regmap_read(data->regmap, SMI230_ACC_CONF_REG,
			  &(data->cfg.acc_conf.value));
	if (ret)
		return ret;
	ret = regmap_read(data->regmap, SMI230_ACC_RANGE_REG,
			  &(data->cfg.range.value));
	if (ret)
		return ret;

	return 0;
}

static int smi230acc_init(struct smi230acc_data *data,
			  struct iio_dev *indio_dev)
{
	int ret = 0;
	u16 datasync_config = 0;

#if defined(CONFIG_SMI230_INT_FEATURE_ON) || defined(CONFIG_SMI230_DATA_SYNC)
	ret = smi230_acc_soft_reset(data);
	if (ret)
		return ret;
	msleep(100);
#endif

	//1. enable power for acc configuration
	ret = regmap_write(data->regmap, SMI230_ACC_PWR_CONF_REG, 0x0);
	if (ret)
		return ret;

	msleep(SMI230_ACC_POWER_MODE_CONFIG_DELAY);

	//2. disable sampling for acc configuration
	ret = regmap_write(data->regmap, SMI230_ACC_PWR_CTRL_REG, 0x0);
	if (ret)
		return ret;

#if defined(CONFIG_SMI230_INT_FEATURE_ON) || defined(CONFIG_SMI230_DATA_SYNC)

	ret = smi230_acc_write_config_file(data);
	if (ret)
		return ret;

	dev_info(data->dev, "Write config file OK");
#endif

	ret = smi230acc_load_default_config(data);
	if (ret)
		return ret;

	ret = smi230acc_request_irq(data, indio_dev);
	if (ret)
		return ret;

	if (IS_ENABLED(CONFIG_SMI230_DATA_SYNC)) {
		ret = smi230acc_set_bw(data, SMI230_ACC_BW_OSR4);
		if (ret)
			return ret;

		ret = smi230acc_set_odr(data, SMI230_ACC_ODR_400_HZ);
		if (ret)
			return ret;

		datasync_config = SMI230_DATA_SYNC_100HZ;
		mutex_lock(&data->feat_lock);
		ret = smi230_acc_write_feature_config(
			data, SMI230_DATA_SYNC_ADR, 1, &datasync_config);
		mutex_unlock(&data->feat_lock);
		if (ret)
			return ret;
		data->sync_period_ns =
			smi230acc_sync_period_ns(datasync_config);

	} else {
		ret = smi230acc_set_bw(data, SMI230_ACC_BW_NORMAL);
		if (ret)
			return ret;

		ret = smi230acc_set_odr(data, SMI230_ACC_ODR_100_HZ);
		if (ret)
			return ret;
	}

	ret = smi230acc_config_fifo(data);
	if (ret)
		return ret;

	ret = smi230acc_set_fifo_wm(data, 10);
	if (ret)
		return ret;

#ifdef CONFIG_SMI230_INT_FEATURE_ON
	/* The reset values select all axes of a feature; start with all off. */
	mutex_lock(&data->feat_lock);
	ret = smi230_feat_update(data, SMI230_ANYMOTION_ADR + 1,
				 SMI230_MOTION_AXES_EN, 0);
	if (!ret)
		ret = smi230_feat_update(data, SMI230_NOMOTION_ADR + 1,
					 SMI230_MOTION_AXES_EN, 0);
	if (!ret)
		ret = smi230_feat_update(data, SMI230_HIGH_G_EN_ADR,
					 SMI230_HIGH_G_AXES_EN, 0);
	if (!ret)
		ret = smi230_feat_update(data, SMI230_LOW_G_EN_ADR,
					 SMI230_LOW_G_EN, 0);
	if (!ret)
		ret = smi230_feat_update(data, SMI230_ORIENT_EN_ADR,
					 SMI230_ORIENT_EN | SMI230_ORIENT_UD_EN,
					 0);
	mutex_unlock(&data->feat_lock);
	if (ret)
		return ret;
#endif

	ret = smi230acc_set_power(data, SMI230_ACC_PM_SUSPEND);
	if (ret)
		return ret;

	return 0;
}

static int smi230acc_buffer_preenable(struct iio_dev *indio_dev)
{
	struct smi230acc_data *data = iio_priv(indio_dev);

	/* Synchronized scans are only delivered from the data-sync IRQ. */
	if (IS_ENABLED(CONFIG_SMI230_DATA_SYNC) && data->cfg.irq <= 0)
		return -EOPNOTSUPP;

	return 0;
}

static int smi230acc_buffer_postenable(struct iio_dev *indio_dev)
{
	struct smi230acc_data *data = iio_priv(indio_dev);

	if (iio_device_get_current_mode(indio_dev) == INDIO_BUFFER_TRIGGERED)
		return 0;
	/* The hardware FIFO is drained from the IRQ only. */
	if (data->cfg.irq <= 0)
		return -EOPNOTSUPP;
	dev_info(data->dev, "enable hw fifo\n");
	return smi230acc_enable_fifo(data, true);
}

static int smi230acc_buffer_predisable(struct iio_dev *indio_dev)
{
	struct smi230acc_data *data = iio_priv(indio_dev);

	if (iio_device_get_current_mode(indio_dev) == INDIO_BUFFER_TRIGGERED)
		return 0;
	dev_info(data->dev, "disable hw fifo\n");
	return smi230acc_enable_fifo(data, false);
}

static ssize_t hwfifo_watermark_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230acc_data *data = iio_priv(indio_dev);

	return snprintf(buf, PAGE_SIZE, "%d\n", data->cfg.fifo_wm_in_frame);
}

static ssize_t hwfifo_fill_level_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	int ret, fill_level;
	u16 fifo_length_in_bytes;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230acc_data *data = iio_priv(indio_dev);
	ret = smi230acc_get_fifo_length_in_bytes(data, &fifo_length_in_bytes);
	if (ret)
		return ret;
	fill_level = fifo_length_in_bytes / SMI230_ACC_FIFO_FRAME_LENGTH;

	return snprintf(buf, PAGE_SIZE, "%d\n", fill_level);
}

static ssize_t hwfifo_enabled_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230acc_data *data = iio_priv(indio_dev);

	if (data->cfg.fifo_config1.fields.acc_en)
		return sprintf(buf, "1\n");
	else
		return sprintf(buf, "0\n");
}

static int smi230acc_set_trigger_state(struct iio_trigger *trig, bool enable)
{
	int ret, val;

	struct iio_dev *indio_dev = iio_trigger_get_drvdata(trig);
	struct smi230acc_data *data = iio_priv(indio_dev);

	if (data->prod.timer_enable) {
		return 0;
	}

#ifdef CONFIG_SMI230_DATA_SYNC
	if (enable) {
		mutex_lock(&data->feat_lock);
		ret = smi230acc_rearm_data_sync(data);
		mutex_unlock(&data->feat_lock);
		if (ret)
			return ret;
	}

	ret = regmap_read(data->regmap, SMI230_ACC_INT2_MAP_REG, &val);
	if (ret)
		return ret;
	data->cfg.feature_int2_mapping.value = val;
	data->cfg.feature_int2_mapping.fields.data_sync_out = enable ? 1 : 0;

	return regmap_write(data->regmap, SMI230_ACC_INT2_MAP_REG,
			    data->cfg.feature_int2_mapping.value);
#else
	ret = regmap_read(data->regmap, SMI230_ACC_INT1_INT2_MAP_DATA_REG,
			  &val);
	if (ret)
		return ret;
	data->cfg.data_int_mapping.value = val;

	if (IS_ENABLED(CONFIG_SMI230_ACC_INT1))
		data->cfg.data_int_mapping.fields.int1_drdy = enable ? 1 : 0;
	else if (IS_ENABLED(CONFIG_SMI230_ACC_INT2))
		data->cfg.data_int_mapping.fields.int2_drdy = enable ? 1 : 0;

	return regmap_write(data->regmap, SMI230_ACC_INT1_INT2_MAP_DATA_REG,
			    data->cfg.data_int_mapping.value);
#endif
}

static IIO_DEVICE_ATTR_RO(hwfifo_watermark, 0);
static IIO_DEVICE_ATTR_RO(hwfifo_enabled, 0);
static IIO_DEVICE_ATTR_RO(hwfifo_fill_level, 0);

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 2, 0)
static const struct attribute *smi230acc_fifo_attributes[] = {
	&iio_dev_attr_hwfifo_watermark.dev_attr.attr,
	&iio_dev_attr_hwfifo_enabled.dev_attr.attr,
	&iio_dev_attr_hwfifo_fill_level.dev_attr.attr,
	NULL,
};
#else
static const struct iio_dev_attr *smi230acc_fifo_attributes[] = {
	&iio_dev_attr_hwfifo_watermark,
	&iio_dev_attr_hwfifo_enabled,
	&iio_dev_attr_hwfifo_fill_level,
	NULL,
};
#endif

static const struct iio_buffer_setup_ops smi230acc_buffer_ops = {
	.preenable = smi230acc_buffer_preenable,
	.postenable = smi230acc_buffer_postenable,
	.predisable = smi230acc_buffer_predisable,
};

static const struct iio_trigger_ops smi230acc_trigger_ops = {
	.set_trigger_state = &smi230acc_set_trigger_state,
};

static void smi230acc_disable_irq(void *arg)
{
	struct smi230acc_data *data = arg;

	if (data->cfg.irq > 0)
		disable_irq(data->cfg.irq);
	cancel_delayed_work_sync(&data->prod.fifo_work);
}

int smi230acc_core_probe(struct device *dev, struct regmap *regmap)
{
	int ret, i = 0, chip_id = 0;
	struct iio_dev *indio_dev;
	struct smi230acc_data *data;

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
	mutex_init(&data->feat_lock);
	INIT_DELAYED_WORK(&data->prod.fifo_work, smi230acc_fifo_work);

	for (i = 0; i < 5; i++) {
		ret = regmap_read(data->regmap, SMI230_ACC_CHIP_ID_REG,
				  &chip_id);
		if (ret == 0)
			break;
		msleep(2);
	}

	if (ret)
		return dev_err_probe(dev, ret, "Read ACC chip id failed\n");

	if (chip_id != SMI230_ACC_CHIP_ID)
		dev_info(dev, "Unknown ACC chip id: 0x%04x\n", chip_id);

	indio_dev->channels = smi230acc_channels;
	indio_dev->num_channels = ARRAY_SIZE(smi230acc_channels);
	indio_dev->name = "smi230acc";
	indio_dev->modes = INDIO_DIRECT_MODE | INDIO_BUFFER_SOFTWARE;
	indio_dev->info = &smi230acc_info;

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
	data->prod.trig->ops = &smi230acc_trigger_ops;
	iio_trigger_set_drvdata(data->prod.trig, indio_dev);
	ret = devm_iio_trigger_register(dev, data->prod.trig);
	if (ret) {
		return dev_err_probe(dev, ret, "Failed to register trigger");
	}

	ret = smi230acc_init(data, indio_dev);
	if (ret)
		return dev_err_probe(dev, ret, "Init ACC device failed\n");

	smi230_timer_setup(&data->prod);

#if LINUX_VERSION_CODE < KERNEL_VERSION(5, 16, 0)
	ret = devm_iio_triggered_buffer_setup_ext(dev, indio_dev,
						  iio_pollfunc_store_time,
						  smi230acc_trigger_handler,
						  &smi230acc_buffer_ops,
						  smi230acc_fifo_attributes);
#else
	ret = devm_iio_triggered_buffer_setup_ext(
		dev, indio_dev, iio_pollfunc_store_time,
		smi230acc_trigger_handler, IIO_BUFFER_DIRECTION_IN,
		&smi230acc_buffer_ops, smi230acc_fifo_attributes);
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
				     "Register IIO ACC device failed\n");

	/* Runs before IIO unregister frees the scan mask the handlers use. */
	if (data->cfg.irq > 0)
		enable_irq(data->cfg.irq);
	return devm_add_action_or_reset(dev, smi230acc_disable_irq, data);
}

int smi230acc_core_suspend(struct device *dev)
{
	struct iio_dev *indio_dev = dev_get_drvdata(dev);
	struct smi230acc_data *data = iio_priv(indio_dev);
	bool was_paused = data->prod.pm_paused;
	int ret;

	/* After a failed resume, keep the state saved before that suspend. */
	if (!was_paused)
		data->pm_saved_pwr = data->cfg.pwr_conf.value;
	smi230_pause_producers(indio_dev, &data->prod, data->cfg.irq);
	ret = smi230acc_set_power(data, SMI230_ACC_PM_SUSPEND);
	if (ret && !was_paused)
		smi230_restart_producers(&data->prod, data->cfg.irq);

	return ret;
}

int smi230acc_core_resume(struct device *dev)
{
	struct iio_dev *indio_dev = dev_get_drvdata(dev);
	struct smi230acc_data *data = iio_priv(indio_dev);
	int ret;

	ret = smi230acc_set_power(data, data->pm_saved_pwr);

	/* Pre-suspend FIFO frames would be stamped with post-resume times. */
	data->last_timestamp = 0;
	if (!ret && iio_buffer_enabled(indio_dev) &&
	    data->cfg.fifo_config1.fields.acc_en)
		ret = regmap_write(data->regmap, SMI230_ACC_SOFTRESET_REG,
				   SMI230_ACC_FIFO_FLUSH_CMD);
	/* Stay quiescent; the next suspend/resume cycle retries. */
	if (ret)
		return ret;

	smi230_restart_producers(&data->prod, data->cfg.irq);

	return 0;
}

MODULE_AUTHOR("Jianping Shen <Jianping.Shen@de.bosch.com>");
MODULE_DESCRIPTION("Bosch SMI230 IIO driver");
MODULE_LICENSE("Dual BSD/GPL");
