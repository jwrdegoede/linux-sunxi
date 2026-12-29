// SPDX-License-Identifier: GPL-2.0
/*
 * v4l2 sensor driver helpers
 *
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <linux/device.h>
#include <linux/module.h>
#include <media/v4l2-sensor.h>

struct v4l2_sensor_data *
devm_v4l2_sensor_alloc(struct device *dev, size_t driver_data_size)
{
	return devm_kzalloc(dev,
			    sizeof(struct v4l2_sensor_data) + driver_data_size,
			    GFP_KERNEL);
}
EXPORT_SYMBOL_GPL(devm_v4l2_sensor_alloc);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Hans de Goede <hansg@kernel.org>");
MODULE_DESCRIPTION("V4L2 sensor driver helpers");
