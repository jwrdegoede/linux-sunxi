/* SPDX-License-Identifier: GPL-2.0 */
/*
 * v4l2 sensor driver helpers
 *
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef V4L2_SENSOR_H_
#define V4L2_SENSOR_H_

#include <linux/types.h>
#include <media/v4l2-subdev.h>

struct device;

/**
 * struct v4l2_sensor_data - data for v4l2 sensor helpers
 *
 * @sd:			The subdev for the sensor
 *
 * This struct contains data used by the various v4l2 sensor helpers.
 * This struct includes the subdev for the sensor, this is done so that
 * some of the helpers can directly be used as subdev-ops, getting the
 * data with a container_of() on the subdev pointer passed to the ops.
 */
struct v4l2_sensor_data {
	struct v4l2_subdev sd;
};

static inline struct v4l2_sensor_data *
v4l2_sensor_from_sd(struct v4l2_subdev *subdev)
{
	return container_of(subdev, struct v4l2_sensor_data, sd);
}

static inline void *v4l2_sensor_driver_data(struct v4l2_sensor_data *sens)
{
	return (void *)sens + sizeof(*sens);
}

static inline void *
v4l2_sensor_driver_data_from_sd(struct v4l2_subdev *subdev)
{
	struct v4l2_sensor_data *sens = v4l2_sensor_from_sd(subdev);

	return v4l2_sensor_driver_data(sens);
}

/**
 * devm_v4l2_sensor_alloc - Allocate sensor driver data
 *
 * @dev:		Device pointer for the sensor device
 * @driver_data_size:	Size of sensor driver private data to allocate
 *
 * Allocate a struct v4l2_sensor_data + extra space for the driver's private
 * data. The allocated memory will be devm-managed. This function returns
 * zeroed memory.
 *
 * @return: Allocated v4l2_sensor_data or NULL on failure.
 */
struct v4l2_sensor_data *
devm_v4l2_sensor_alloc(struct device *dev, size_t driver_data_size);

#endif /* V4L2_SENSOR_H_ */
