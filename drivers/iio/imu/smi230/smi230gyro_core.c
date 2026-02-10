/* SPDX-License-Identifier: BSD-3-Clause OR GPL-2.0 */
/**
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
 * Copyright (c) 2023 Robert Bosch GmbH. All rights reserved.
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

#if LINUX_VERSION_CODE < KERNEL_VERSION(5, 19, 0)
#define iio_device_get_current_mode(indio_dev) (indio_dev)->currentmode
#endif

#define SMI230GYRO_DATA_CHANNEL(_type, _axis, _index)                          \
	{                                                                      \
		.type = _type, .modified = 1, .channel2 = IIO_MOD_##_axis,     \
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),                  \
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |         \
					    BIT(IIO_CHAN_INFO_ENABLE) |        \
					    BIT(IIO_CHAN_INFO_SAMP_FREQ),      \
		.info_mask_shared_by_type_available =                          \
			BIT(IIO_CHAN_INFO_ENABLE) | BIT(IIO_CHAN_INFO_SCALE) | \
			BIT(IIO_CHAN_INFO_SAMP_FREQ),                          \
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

static struct smi230gyro_data *drv_data;

int smi230gyro_read_registers(unsigned int reg, void *val, size_t val_count)
{
	int ret;

	ret = regmap_bulk_read(drv_data->regmap, reg, val, val_count);
	if (ret)
		return ret;
	return 0;
}

int smi230gyro_write_registers(unsigned int reg, const void *val,
			       size_t val_count)
{
	int ret;
	ret = regmap_bulk_write(drv_data->regmap, reg, val, val_count);
	if (ret)
		return ret;
	return 0;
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
	ret = regmap_write(data->regmap, SMI230_GYRO_BANDWIDTH_REG,
			   data->cfg.bw_odr.value);
	if (ret)
		return ret;

	msleep(SMI230_GYRO_ODR_CHANGE_CONFIG_DELAY);
	return 0;
}

#ifndef CONFIG_SMI230_DATA_SYNC
static ssize_t bw_odr_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);

	ret = regmap_read(data->regmap, SMI230_GYRO_BANDWIDTH_REG,
			  &(data->cfg.bw_odr.value));
	if (ret)
		return ret;

	switch (data->cfg.bw_odr.fields.bw) {
	case SMI230_GYRO_BW_523_ODR_2000_HZ:
		return sprintf(buf, "bw523_odr2000\n");
	case SMI230_GYRO_BW_230_ODR_2000_HZ:
		return sprintf(buf, "bw230_odr2000\n");
	case SMI230_GYRO_BW_116_ODR_1000_HZ:
		return sprintf(buf, "bw116_odr1000\n");
	case SMI230_GYRO_BW_47_ODR_400_HZ:
		return sprintf(buf, "bw47_odr400\n");
	case SMI230_GYRO_BW_23_ODR_200_HZ:
		return sprintf(buf, "bw23_odr200\n");
	case SMI230_GYRO_BW_12_ODR_100_HZ:
		return sprintf(buf, "bw12_odr100\n");
	case SMI230_GYRO_BW_64_ODR_200_HZ:
		return sprintf(buf, "bw64_odr200\n");
	case SMI230_GYRO_BW_32_ODR_100_HZ:
		return sprintf(buf, "bw32_odr100\n");
	default:
		return sprintf(buf, "error\n");
	}

	return 0;
}

static ssize_t smi230gyro_get_sampling_frequency(struct smi230gyro_data *data,
						 int *val, int *val2)
{
	int ret;
	ret = regmap_read(data->regmap, SMI230_GYRO_BANDWIDTH_REG,
			  &(data->cfg.bw_odr.value));
	if (ret)
		return ret;

	switch (data->cfg.bw_odr.fields.bw) {
	case SMI230_GYRO_BW_523_ODR_2000_HZ:
		*val = 2001;
		break;
	case SMI230_GYRO_BW_230_ODR_2000_HZ:
		*val = 2000;
		break;
	case SMI230_GYRO_BW_116_ODR_1000_HZ:
		*val = 1000;
		break;
	case SMI230_GYRO_BW_47_ODR_400_HZ:
		*val = 400;
		break;
	case SMI230_GYRO_BW_23_ODR_200_HZ:
		*val = 200;
		break;
	case SMI230_GYRO_BW_12_ODR_100_HZ:
		*val = 100;
		break;
	case SMI230_GYRO_BW_64_ODR_200_HZ:
		*val = 201;
		break;
	case SMI230_GYRO_BW_32_ODR_100_HZ:
		*val = 101;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static ssize_t bw_odr_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);

	if (iio_buffer_enabled(indio_dev))
		return -1;

	if (strncmp(buf, "bw523_odr2000", 13) == 0)
		data->cfg.bw_odr.fields.bw = SMI230_GYRO_BW_523_ODR_2000_HZ;
	else if (strncmp(buf, "bw230_odr2000", 13) == 0)
		data->cfg.bw_odr.fields.bw = SMI230_GYRO_BW_230_ODR_2000_HZ;
	else if (strncmp(buf, "bw116_odr1000", 13) == 0)
		data->cfg.bw_odr.fields.bw = SMI230_GYRO_BW_116_ODR_1000_HZ;
	else if (strncmp(buf, "bw47_odr400", 11) == 0)
		data->cfg.bw_odr.fields.bw = SMI230_GYRO_BW_47_ODR_400_HZ;
	else if (strncmp(buf, "bw23_odr200", 11) == 0)
		data->cfg.bw_odr.fields.bw = SMI230_GYRO_BW_23_ODR_200_HZ;
	else if (strncmp(buf, "bw12_odr100", 11) == 0)
		data->cfg.bw_odr.fields.bw = SMI230_GYRO_BW_12_ODR_100_HZ;
	else if (strncmp(buf, "bw64_odr200", 11) == 0)
		data->cfg.bw_odr.fields.bw = SMI230_GYRO_BW_64_ODR_200_HZ;
	else if (strncmp(buf, "bw32_odr100", 11) == 0)
		data->cfg.bw_odr.fields.bw = SMI230_GYRO_BW_32_ODR_100_HZ;
	else
		return -EINVAL;

	ret = smi230gyro_set_bw(data, data->cfg.bw_odr.fields.bw);
	if (ret)
		return ret;

	return count;
}

static ssize_t smi230gyro_set_sampling_frequency(struct smi230gyro_data *data,
						 int val, int val2)
{
	int ret;

	if (val == 100)
		data->cfg.bw_odr.fields.bw = SMI230_GYRO_BW_12_ODR_100_HZ;
	else if (val == 200)
		data->cfg.bw_odr.fields.bw = SMI230_GYRO_BW_23_ODR_200_HZ;
	else if (val == 400)
		data->cfg.bw_odr.fields.bw = SMI230_GYRO_BW_47_ODR_400_HZ;
	else if (val == 1000)
		data->cfg.bw_odr.fields.bw = SMI230_GYRO_BW_116_ODR_1000_HZ;
	else if (val == 2000)
		data->cfg.bw_odr.fields.bw = SMI230_GYRO_BW_230_ODR_2000_HZ;
	else if (val == 2001)
		data->cfg.bw_odr.fields.bw = SMI230_GYRO_BW_523_ODR_2000_HZ;
	else if (val == 101)
		data->cfg.bw_odr.fields.bw = SMI230_GYRO_BW_32_ODR_100_HZ;
	else if (val == 201)
		data->cfg.bw_odr.fields.bw = SMI230_GYRO_BW_64_ODR_200_HZ;
	else {
		dev_info(data->dev, "GYRO write_odr: val2=%d out of range\n",
			 val2);
		return -EINVAL;
	}
	ret = smi230gyro_set_bw(data, data->cfg.bw_odr.fields.bw);
	if (ret)
		return ret;
	return 0;
}

#endif

static ssize_t pwr_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);

	ret = regmap_read(data->regmap, SMI230_GYRO_LPM1_REG,
			  &(data->cfg.pwr_ctrl.value));
	if (ret)
		return ret;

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
	int ret;

	ret = regmap_read(data->regmap, SMI230_GYRO_LPM1_REG,
			  &(data->cfg.pwr_ctrl.value));
	if (ret)
		return ret;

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

static int smi230gyro_set_power(struct smi230gyro_data *data, u8 pwr)
{
	int ret;
	data->cfg.pwr_ctrl.fields.pwr = pwr;
	ret = regmap_write(data->regmap, SMI230_GYRO_LPM1_REG,
			   data->cfg.pwr_ctrl.value);
	if (ret)
		return ret;

	return 0;
}

static ssize_t pwr_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);

	if (strncmp(buf, "normal", 6) == 0)
		data->cfg.pwr_ctrl.fields.pwr = SMI230_GYRO_PM_NORMAL;
	else if (strncmp(buf, "suspend", 7) == 0)
		data->cfg.pwr_ctrl.fields.pwr = SMI230_GYRO_PM_SUSPEND;
	else if (strncmp(buf, "deep_suspend", 12) == 0)
		data->cfg.pwr_ctrl.fields.pwr = SMI230_GYRO_PM_DEEP_SUSPEND;
	else
		return -EINVAL;

	ret = smi230gyro_set_power(data, data->cfg.pwr_ctrl.fields.pwr);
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

	ret = regmap_read(data->regmap, SMI230_GYRO_RANGE_REG,
			  &(data->cfg.range.value));
	if (ret)
		return 0;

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
	ret = regmap_write(data->regmap, SMI230_GYRO_RANGE_REG,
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

	ret = regmap_read(data->regmap, SMI230_GYRO_FIFO_CONFIG_0_ADDR,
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
	ret = regmap_write(data->regmap, SMI230_GYRO_FIFO_CONFIG_0_ADDR,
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

	if (fifo_wm > SMI230_GYRO_MAX_FIFO_FRAME)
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

static ssize_t self_test_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	int ret = 0, val;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);

	ret = regmap_read(data->regmap, SMI230_GYRO_LPM1_REG,
			  &(data->cfg.pwr_ctrl.value));
	if (ret)
		return ret;

	if (data->cfg.pwr_ctrl.value != SMI230_GYRO_PM_NORMAL)
		return snprintf(buf, PAGE_SIZE,
				"gyro disabled, enable it firstly\n");

	ret = regmap_write(data->regmap, SMI230_GYRO_SELF_TEST_REG, 0x01);
	if (ret)
		return ret;

	msleep(80);

	/* Read self-test register */
	ret = regmap_read(data->regmap, SMI230_GYRO_SELF_TEST_REG, &val);

	if ((val & 0x06) != SMI230_GYRO_SELF_TEST_SUCCESS)
		return snprintf(buf, PAGE_SIZE, "gyro self test failed\n");
	else
		return snprintf(buf, PAGE_SIZE, "gyro self test success\n");
}

static ssize_t timer_enable_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);
	return sprintf(buf, "%u\n", data->timer_enable ? 1 : 0);
}

static ssize_t timer_enable_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t len)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);
	unsigned long val;

	if (kstrtoul(buf, 10, &val))
		return -EINVAL;

	if (val == 1) {
		/* START TIMER */
		data->timer_enable = true;
		hrtimer_start(&data->timer, data->timer_period,
			      HRTIMER_MODE_REL);
	} else if (val == 0) {
		/* STOP TIMER */
		data->timer_enable = false;
		hrtimer_cancel(&data->timer);
	} else {
		return -EINVAL;
	}

	return len;
}

static ssize_t timer_period_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);

	return sprintf(buf, "%lld ns\n", data->timer_period);
}

static ssize_t timer_period_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t len)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);

	unsigned long long ns;

	if (kstrtoull(buf, 10, &ns))
		return -EINVAL;

	if (ns == 0)
		return -EINVAL;

	data->timer_period = ktime_set(0, ns);

	/* If running, restart timer with new period */
	if (data->timer_enable) {
		hrtimer_cancel(&data->timer);
		hrtimer_start(&data->timer, data->timer_period,
			      HRTIMER_MODE_REL);
	}

	return len;
}

static enum hrtimer_restart smi230gyro_timer_callback(struct hrtimer *t)
{
	struct smi230gyro_data *data =
		container_of(t, struct smi230gyro_data, timer);

	// u64 timestamp = ktime_get_ns();
	// pr_info("timer_callback: %lld\n", timestamp);

	iio_trigger_poll(data->trig);

	/* Restart timer */
	hrtimer_forward_now(t, data->timer_period);
	return HRTIMER_RESTART;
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
		ret = regmap_read(data->regmap, SMI230_GYRO_RANGE_REG,
				  &(data->cfg.range.value));
		if (ret)
			return ret;
		switch (data->cfg.range.fields.range) {
		case SMI230_GYRO_RANGE_125_DPS:
			*val = 0;
			*val2 = 3814697;
			break;
		case SMI230_GYRO_RANGE_250_DPS:
			*val = 0;
			*val2 = 7629395;
			break;
		case SMI230_GYRO_RANGE_500_DPS:
			*val = 0;
			*val2 = 15258789;
			break;
		case SMI230_GYRO_RANGE_1000_DPS:
			*val = 0;
			*val2 = 30517578;
			break;
		case SMI230_GYRO_RANGE_2000_DPS:
			*val = 0;
			*val2 = 61035156;
			break;
		default:
			return -EINVAL;
		}
		return IIO_VAL_INT_PLUS_NANO;
	}

	return 0;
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
			return -1;
		return smi230gyro_set_sampling_frequency(data, val, val2);
#endif
	case IIO_CHAN_INFO_SCALE:
		if (val == 0 && val2 > 0) {
			if (val2 >= 3804 && val2 <= 3824)
				data->cfg.range.fields.range =
					SMI230_GYRO_RANGE_125_DPS;
			else if (val2 >= 7619 && val2 <= 7639)
				data->cfg.range.fields.range =
					SMI230_GYRO_RANGE_250_DPS;
			else if (val2 >= 15158 && val2 <= 15358)
				data->cfg.range.fields.range =
					SMI230_GYRO_RANGE_500_DPS;
			else if (val2 >= 30417 && val2 <= 30617)
				data->cfg.range.fields.range =
					SMI230_GYRO_RANGE_1000_DPS;
			else if (val2 >= 60935 && val2 <= 61135)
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
static int scale_val[] = { 0,	     3814697, 0,	7629395, 0,
			   15258789, 0,	      30517578, 0,	 61035156 };
static int freq_val[] = { 100, 200, 400, 1000, 2000, 2001, 101, 201 };

static int smi230gyro_read_avail(struct iio_dev *indio_dev,
				 struct iio_chan_spec const *chan,
				 const int **vals, int *type, int *length,
				 long mask)
{
	switch (mask) {
	case IIO_CHAN_INFO_ENABLE:
		*vals = en_val;
		*length = 3;
		*type = IIO_VAL_INT;
		return IIO_AVAIL_LIST;
	case IIO_CHAN_INFO_SCALE:
		*vals = scale_val;
		*length = 10;
		*type = IIO_VAL_INT_PLUS_NANO;
		return IIO_AVAIL_LIST;
	case IIO_CHAN_INFO_SAMP_FREQ:
		*vals = freq_val;
		*length = 8;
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
static IIO_DEVICE_ATTR_RO(self_test, 0);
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

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 2, 0)
static int iio_device_claim_buffer_mode(struct iio_dev *indio_dev)
{
	mutex_lock(&indio_dev->mlock);

	if (iio_buffer_enabled(indio_dev))
		return 0;

	mutex_unlock(&indio_dev->mlock);
	return -EBUSY;
}

static void iio_device_release_buffer_mode(struct iio_dev *indio_dev)
{
	mutex_unlock(&indio_dev->mlock);
}
#endif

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
			data->buf[i++] = sample;
		}

		iio_push_to_buffers_with_timestamp(indio_dev, data->buf,
						   timestamp);
	}

	return 0;
}

static int smi230gyro_extract_sample(u8 *fifo_buf,
				     struct smi230_sensor_data *fifo_sample_buf,
				     u16 fifo_length_in_bytes)
{
	int i = 0, j = 0, sample_count;

	for (i = 0; i < fifo_length_in_bytes;) {
		fifo_sample_buf[j].x = (s16)(fifo_buf[i + 1] << 8) |
				       (fifo_buf[i]);
		fifo_sample_buf[j].y = (s16)(fifo_buf[i + 3] << 8) |
				       (fifo_buf[i + 2]);
		fifo_sample_buf[j].z = (s16)(fifo_buf[i + 5] << 8) |
				       (fifo_buf[i + 4]);
		j += 1;
		i += 6;
	}
	sample_count = j;
	return sample_count;
}

static int smi230gyro_get_fifo_length_in_frames(struct smi230gyro_data *data,
						u16 *fifo_length_in_frames)
{
	int ret, fifo_length;

	ret = regmap_read(data->regmap, SMI230_GYRO_FIFO_STATUS_ADDR,
			  &fifo_length);
	if (ret)
		return ret;

	*fifo_length_in_frames = (u16)(fifo_length & 0x7F);

	return 0;
}

static s64 smi230gyro_calc_sample_time_interval(struct smi230gyro_data *data,
						int sample_count)
{
	s64 interval = 0, peroid;
	if (data->last_timestamp != 0) {
		peroid = data->current_timestamp - data->last_timestamp;
		interval = div_s64(peroid, sample_count);
	} else {
		switch (data->cfg.bw_odr.fields.bw) {
		case SMI230_GYRO_BW_32_ODR_100_HZ:
			peroid = 10000000;
			break;
		case SMI230_GYRO_BW_12_ODR_100_HZ:
			peroid = 10000000;
			break;
		case SMI230_GYRO_BW_64_ODR_200_HZ:
			peroid = 5000000;
			break;
		case SMI230_GYRO_BW_23_ODR_200_HZ:
			peroid = 5000000;
			break;
		case SMI230_GYRO_BW_47_ODR_400_HZ:
			peroid = 2500000;
			break;
		case SMI230_GYRO_BW_116_ODR_1000_HZ:
			peroid = 1000000;
			break;
		case SMI230_GYRO_BW_230_ODR_2000_HZ:
			peroid = 500000;
			break;
		case SMI230_GYRO_BW_523_ODR_2000_HZ:
			peroid = 500000;
			break;
		default:
			peroid = 0;
		}
		interval = peroid;
	}

	return interval;
}

static int __attribute__((unused))
smi230gyro_fifo_full_handler(struct smi230gyro_data *data,
			     struct iio_dev *indio_dev)
{
	int ret, i, sample_count;
	u16 fifo_length_in_frames, fifo_length_in_bytes;
	s64 interval, timestamp;
	s16 sample;

	if (indio_dev->active_scan_mask == NULL)
		return 0;

	ret = smi230gyro_get_fifo_length_in_frames(data,
						   &fifo_length_in_frames);
	if (ret) {
		return ret;
	}

	fifo_length_in_bytes =
		fifo_length_in_frames * SMI230_GYRO_FIFO_FRAME_LENGTH;

	ret = regmap_bulk_read(data->regmap, SMI230_GYRO_FIFO_DATA_ADDR,
			       data->fifo_buf, fifo_length_in_bytes);
	if (ret) {
		return ret;
	}

	data->current_timestamp = iio_get_time_ns(indio_dev);

	sample_count = smi230gyro_extract_sample(
		data->fifo_buf, data->fifo_sample_buf, fifo_length_in_bytes);

	interval = smi230gyro_calc_sample_time_interval(data, sample_count);

	ret = iio_device_claim_buffer_mode(indio_dev);
	if (ret) {
		return ret;
	}
	if (indio_dev->active_scan_mask != NULL) {
		for (i = 0; i < sample_count; i++) {
			int j = 0;
			int chan = 0;

			for_each_set_bit(chan, indio_dev->active_scan_mask,
					 indio_dev->masklength) {
				switch (chan) {
				case SMI230_GYRO_X:
					sample = data->fifo_sample_buf[i].x;
					break;
				case SMI230_GYRO_Y:
					sample = data->fifo_sample_buf[i].y;
					break;
				case SMI230_GYRO_Z:
					sample = data->fifo_sample_buf[i].z;
					break;
				default:
					iio_device_release_buffer_mode(
						indio_dev);
					return -EINVAL;
				}
				data->buf[j++] = sample;
			}

			timestamp = data->current_timestamp -
				    (interval * (sample_count - i - 1));

			iio_push_to_buffers_with_timestamp(indio_dev, data->buf,
							   timestamp);
		}
	}
	iio_device_release_buffer_mode(indio_dev);

	data->last_timestamp = data->current_timestamp;

	return 0;
}

static int smi230gyro_fifo_wm_handler(struct smi230gyro_data *data,
				      struct iio_dev *indio_dev)
{
	int ret, i, sample_count;
	u16 fifo_length_in_frames, fifo_length_in_bytes;
	s64 interval, timestamp;
	s16 sample;
	bool repeat = false;

	if (indio_dev->active_scan_mask == NULL)
		return 0;

	ret = smi230gyro_get_fifo_length_in_frames(data,
						   &fifo_length_in_frames);
	if (ret) {
		return ret;
	}

	while (fifo_length_in_frames * 2 >= data->cfg.fifo_wm_in_frame) {
		fifo_length_in_bytes = data->cfg.fifo_wm_in_frame *
				       SMI230_GYRO_FIFO_FRAME_LENGTH;

		ret = regmap_bulk_read(data->regmap, SMI230_GYRO_FIFO_DATA_ADDR,
				       data->fifo_buf, fifo_length_in_bytes);
		if (ret) {
			return ret;
		}

		data->current_timestamp = iio_get_time_ns(indio_dev);

		sample_count = smi230gyro_extract_sample(data->fifo_buf,
							 data->fifo_sample_buf,
							 fifo_length_in_bytes);

		interval = smi230gyro_calc_sample_time_interval(data,
								sample_count);

		//protect buffer not to be disabled by user space
		ret = iio_device_claim_buffer_mode(indio_dev);
		if (ret) {
			return ret;
		}
		//ignore first irq
		//ignore fifo data from next irq
		if ((!repeat) && (sample_count >= data->cfg.fifo_wm_in_frame) &&
		    (indio_dev->active_scan_mask != NULL)) {
			for (i = 0; i < sample_count; i++) {
				int j = 0;
				int chan = 0;

				for_each_set_bit(chan,
						 indio_dev->active_scan_mask,
						 indio_dev->masklength) {
					switch (chan) {
					case SMI230_GYRO_X:
						sample =
							data->fifo_sample_buf[i]
								.x;
						break;
					case SMI230_GYRO_Y:
						sample =
							data->fifo_sample_buf[i]
								.y;
						break;
					case SMI230_GYRO_Z:
						sample =
							data->fifo_sample_buf[i]
								.z;
						break;
					default:
						iio_device_release_buffer_mode(
							indio_dev);
						return -EINVAL;
					}
					data->buf[j++] = sample;
				}

				timestamp = data->current_timestamp -
					    (interval * (sample_count - i - 1));

				iio_push_to_buffers_with_timestamp(
					indio_dev, data->buf, timestamp);
			}
		}
		iio_device_release_buffer_mode(indio_dev);

		repeat = true;
		data->last_timestamp = data->current_timestamp;
		ret = smi230gyro_get_fifo_length_in_frames(
			data, &fifo_length_in_frames);
		if (ret) {
			return ret;
		}
	}

	return 0;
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
	return IRQ_WAKE_THREAD;
}

static irqreturn_t smi230gyro_irq_thread_handler(int irq, void *private)
{
	int ret, int_status1;
	struct iio_dev *indio_dev = private;
	struct smi230gyro_data *data = iio_priv(indio_dev);
	ret = regmap_read(data->regmap, SMI230_GYRO_INT_STAT_1_REG,
			  &int_status1);
	if (ret)
		return -EIO;
	data->int_status1.value = int_status1;

	if (data->int_status1.fields.fifo_int)
		smi230gyro_fifo_wm_handler(data, indio_dev);
	else if (data->int_status1.fields.data_int) {
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 4, 0)
		iio_trigger_poll_chained(data->trig);
#else
		iio_trigger_poll_nested(data->trig);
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
		data->cfg.int_conf.fields.int3_lvl = data->cfg.irq_type;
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
		if (ret) {
			return -EIO;
		}
	} else {
		if (IS_ENABLED(CONFIG_SMI230_GYRO_INT3)) {
			data->cfg.int_conf.fields.int3_od =
				SMI230_INT_MODE_PUSH_PULL;
			data->cfg.int_conf.fields.int3_lvl = data->cfg.irq_type;
			ret = regmap_write(data->regmap,
					   SMI230_GYRO_INT3_INT4_IO_CONF_REG,
					   data->cfg.int_conf.value);
			if (ret)
				return ret;

		} else if (IS_ENABLED(CONFIG_SMI230_GYRO_INT4)) {
			data->cfg.int_conf.fields.int4_od =
				SMI230_INT_MODE_PUSH_PULL;
			data->cfg.int_conf.fields.int4_lvl = data->cfg.irq_type;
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
	struct device_node *dvnode;
	int ret, irq, irq_type;
	struct irq_data *desc;

	dvnode = data->dev->of_node;

	if (!dvnode)
		return -ENODEV;

	irq = of_irq_get_byname(dvnode, "GYRO_INT");

	if (irq >= 0) {
		desc = irq_get_irq_data(irq);

		if (!desc) {
			dev_err(data->dev, "GYRO Could not find IRQ %d\n", irq);
			return -EINVAL;
		}

		irq_type = irqd_get_trigger_type(desc);
		data->cfg.irq = irq;
		data->cfg.irq_type = irq_type;

		ret = devm_request_threaded_irq(data->dev, irq,
						smi230gyro_irq_handler,
						smi230gyro_irq_thread_handler,
						irq_type | IRQF_ONESHOT,
						indio_dev->name, indio_dev);

		if (ret) {
			dev_err(data->dev, "GYRO Failed to request IRQ\n");
			return ret;
		}

		ret = smi230gyro_config_interrupt_pin(data, indio_dev);
		if (ret) {
			dev_err(data->dev,
				"GYRO Failed to config interrupt pin\n");
			return ret;
		}

		return 0;

	} else {
		if (IS_ENABLED(CONFIG_SMI230_DATA_SYNC)) {
			data->cfg.irq_type = IRQ_TYPE_EDGE_RISING;
			ret = smi230gyro_config_interrupt_pin(data, indio_dev);
			if (ret) {
				dev_err(data->dev,
					"GYRO Failed to config interrupt pin\n");
				return ret;
			}

			return 0;
		} else {
			return irq;
		}
	}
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

	ret = regmap_write(data->regmap, SMI230_GYRO_INT3_INT4_IO_MAP_REG,
			   data->cfg.data_int_mapping.value);
	if (ret)
		return ret;

	if (enable)
		data->last_timestamp = 0;

	// set FIFO mode and clear the FIFO
	data->cfg.fifo_config1.value = enable ? SMI230_GYRO_FIFO_MODE : 0;

	ret = regmap_write(data->regmap, SMI230_GYRO_FIFO_CONFIG_1_ADDR,
			   data->cfg.fifo_config1.value);
	if (ret)
		return ret;

	//enable fifo
	ret = regmap_read(data->regmap, SMI230_GYRO_INT_CTRL_REG, &val);
	if (ret) {
		return -EIO;
	}
	data->cfg.int_ctrl.value = val;

	data->cfg.int_ctrl.fields.fifo_en = enable ? 1 : 0;
	return regmap_write(data->regmap, SMI230_GYRO_INT_CTRL_REG,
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

static int smi230gyro_init(struct smi230gyro_data *data,
			   struct iio_dev *indio_dev)
{
	int ret;

	ret = smi230gyro_load_default_config(data);
	if (ret)
		return ret;
	ret = smi230gyro_set_bw(data, SMI230_GYRO_BW_12_ODR_100_HZ);
	if (ret)
		return ret;

	ret = smi230gyro_request_irq(data, indio_dev);
	if (ret)
		dev_info(data->dev, "request_irq was not success");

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

	if (iio_device_get_current_mode(indio_dev) == INDIO_BUFFER_TRIGGERED) {
		iio_triggered_buffer_postenable(indio_dev);
		return 0;
	}

	dev_info(data->dev, "enable hw fifo\n");
	return smi230gyro_enable_fifo(data, true);
}

static int smi230gyro_buffer_predisable(struct iio_dev *indio_dev)
{
	struct smi230gyro_data *data = iio_priv(indio_dev);

	if (iio_device_get_current_mode(indio_dev) == INDIO_BUFFER_TRIGGERED) {
		iio_triggered_buffer_predisable(indio_dev);
		return 0;
	}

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
	ret = smi230gyro_get_fifo_length_in_frames(data,
						   &fifo_length_in_frames);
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

	struct iio_dev *indio_dev = iio_trigger_get_drvdata(trig);
	struct smi230gyro_data *data = iio_priv(indio_dev);

	if (IS_ENABLED(CONFIG_SMI230_DATA_SYNC))
		return 0;

	if (data->timer_enable) {
		return 0;
	}

	ret = regmap_read(data->regmap, SMI230_GYRO_INT_CTRL_REG, &val);
	if (ret) {
		return -EIO;
	}
	data->cfg.int_ctrl.value = val;

	data->cfg.int_ctrl.fields.data_en = enable ? 1 : 0;
	ret = regmap_write(data->regmap, SMI230_GYRO_INT_CTRL_REG,
			   data->cfg.int_ctrl.value);
	if (ret) {
		return -EIO;
	}

	if (IS_ENABLED(CONFIG_SMI230_GYRO_INT3)) {
		data->cfg.data_int_mapping.fields.int3_data = 1;

	} else if (IS_ENABLED(CONFIG_SMI230_GYRO_INT4)) {
		data->cfg.data_int_mapping.fields.int4_data = 1;
	}

	ret = regmap_write(data->regmap, SMI230_GYRO_INT3_INT4_IO_MAP_REG,
			   data->cfg.data_int_mapping.value);
	return 0;
}

static IIO_DEVICE_ATTR_RO(hwfifo_watermark, 0);
static IIO_DEVICE_ATTR_RO(hwfifo_enabled, 0);
static IIO_DEVICE_ATTR_RO(hwfifo_fill_level, 0);

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 2, 0)
static struct attribute *smi230gyro_fifo_attributes[] = {
	&iio_dev_attr_hwfifo_watermark.dev_attr.attr,
	&iio_dev_attr_hwfifo_enabled.dev_attr.attr,
	&iio_dev_attr_hwfifo_fill_level.dev_attr.attr,
	NULL,
};

static const struct attribute_group smi230_gyro_fifo_attr_group = {
	.name = "smi230acc_fifo",
	.attrs = smi230gyro_fifo_attributes,
};
#else
static const struct iio_dev_attr *smi230gyro_fifo_attributes[] = {
	&iio_dev_attr_hwfifo_watermark,
	&iio_dev_attr_hwfifo_enabled,
	&iio_dev_attr_hwfifo_fill_level,
	NULL,
};
#endif

static const struct iio_info smi230gyro_info = {
	.read_raw = smi230gyro_read_raw,
	.write_raw = smi230gyro_write_raw,
	.read_avail = smi230gyro_read_avail,
	.hwfifo_set_watermark = smi230gyro_hwfifo_set_watermark,
	.attrs = &smi230gyro_basic_attrs_group,
#if LINUX_VERSION_CODE < KERNEL_VERSION(5, 16, 0)
	.attrs = &smi230_gyro_fifo_attr_group,
#endif
};

static const struct iio_buffer_setup_ops smi230gyro_buffer_ops = {
	.postenable = smi230gyro_buffer_postenable,
	.predisable = smi230gyro_buffer_predisable,
};

static const struct iio_trigger_ops smi230gyro_trigger_ops = {
	.set_trigger_state = &smi230gyro_set_trigger_state,
};

int smi230gyro_core_probe(struct device *dev, struct regmap *regmap)
{
	int ret, chip_id = 0;
	struct iio_dev *indio_dev;
	struct smi230gyro_data *data;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	dev_set_drvdata(dev, indio_dev);
	drv_data = data;
	data->dev = dev;
	data->regmap = regmap;

	ret = regmap_read(data->regmap, SMI230_GYRO_CHIP_ID_REG, &chip_id);
	if (ret) {
		dev_err(dev, "Read GYRO chip id failed\n");
		return ret;
	}

	if (chip_id != SMI230_GYRO_CHIP_ID)
		dev_info(dev, "Unknown GYRO chip id: 0x%04x\n", chip_id);

	indio_dev->channels = smi230gyro_channels;
	indio_dev->num_channels = ARRAY_SIZE(smi230gyro_channels);
	indio_dev->name = "smi230gyro";
	indio_dev->modes = INDIO_DIRECT_MODE | INDIO_BUFFER_SOFTWARE;
	indio_dev->info = &smi230gyro_info;

	data->trig = devm_iio_trigger_alloc(dev, "%s-trigger", indio_dev->name);
	if (data->trig == NULL)
		return -ENOMEM;
	data->trig->ops = &smi230gyro_trigger_ops;
	iio_trigger_set_drvdata(data->trig, indio_dev);
	ret = devm_iio_trigger_register(dev, data->trig);
	if (ret) {
		dev_err(dev, "Failed to register trigger");
		return ret;
	}
	indio_dev->trig = iio_trigger_get(data->trig);

	ret = smi230gyro_init(data, indio_dev);
	if (ret) {
		dev_err(dev, "Init IIO GYRO device failed\n");
		return ret;
	}

	//timer_period == 10ms
	data->timer_period = 10000000;
	data->timer_enable = false;
	hrtimer_init(&data->timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	data->timer.function = smi230gyro_timer_callback;

#if LINUX_VERSION_CODE < KERNEL_VERSION(5, 16, 0)
	ret = devm_iio_triggered_buffer_setup(dev, indio_dev,
					      iio_pollfunc_store_time,
					      smi230gyro_trigger_handler,
					      &smi230gyro_buffer_ops);
#else
	ret = devm_iio_triggered_buffer_setup_ext(
		dev, indio_dev, iio_pollfunc_store_time,
		smi230gyro_trigger_handler, IIO_BUFFER_DIRECTION_IN,
		&smi230gyro_buffer_ops, smi230gyro_fifo_attributes);
#endif

	if (ret) {
		dev_err(dev, "Setup triggered buffer failed\n");
		return ret;
	}

	ret = devm_iio_device_register(dev, indio_dev);
	if (ret) {
		dev_err(dev, "Register IIO GYRO device failed\n");
		return ret;
	}
	return 0;
}

int smi230gyro_core_remove(struct iio_dev *indio_dev)
{
	struct smi230gyro_data *data = iio_priv(indio_dev);
	hrtimer_cancel(&(data->timer));
	return 0;
}

int smi230gyro_core_suspend(struct device *dev)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);

	data->cfg.pwr_ctrl.fields.pwr = SMI230_GYRO_PM_SUSPEND;
	return smi230gyro_set_power(data, data->cfg.pwr_ctrl.fields.pwr);
}

int smi230gyro_core_resume(struct device *dev)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi230gyro_data *data = iio_priv(indio_dev);

	data->cfg.pwr_ctrl.fields.pwr = SMI230_GYRO_PM_NORMAL;
	return smi230gyro_set_power(data, data->cfg.pwr_ctrl.fields.pwr);
}
