/* SPDX-License-Identifier: GPL-2.0 */
/*
 * v4l2 sensor driver helpers
 *
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef V4L2_SENSOR_H_
#define V4L2_SENSOR_H_

#include <linux/types.h>
#include <media/media-entity.h>
#include <media/v4l2-subdev.h>

struct clk;
struct device;
struct regmap;
struct v4l2_sensor_data;

/**
 * struct v4l2_sensor_ops - ops for v4l2 sensor helpers
 *
 * @detect:		Detect op, optional, called with device powered up
 * @power_up:		Op to turn the sensor on
 * @power_down:		Op to turn the sensor off
 * @enable_streams:	Enable streaming op, called with device powered up
 * @disable_streams:	Disable streaming op
 */
struct v4l2_sensor_ops {
	int (*detect)(struct v4l2_sensor_data *sens);
	int (*power_up)(struct device *dev);
	int (*power_down)(struct device *dev);
	int (*enable_streams)(struct v4l2_sensor_data *sens,
			      struct v4l2_subdev_state *state);
	void (*disable_streams)(struct v4l2_sensor_data *sens,
				struct v4l2_subdev_state *state);
};

/**
 * enum v4l2_sensor_flags - flags for v4l2 sensor helpers
 *
 * @V4L2_SENSOR_FL_NO_AUTOSUSPEND:	Disable autosuspend init in
 *					devm_v4l2_sensor_register()
 * @V4L2_SENSOR_FL_LEGACY_CLK:		Make v4l2_sensor_check_hwcfg() use
 *					devm_v4l2_sensor_clk_get_legacy() with
 *					fixed_rate=false
 * @V4L2_SENSOR_FL_FIXED_LEGACY_CLK:	Make v4l2_sensor_check_hwcfg() use
 *					devm_v4l2_sensor_clk_get_legacy() with
 *					fixed_rate=true
 *
 * This enum is used for the flags member of struct v4l2_sensor_data.
 */
enum v4l2_sensor_flags {
	V4L2_SENSOR_FL_NO_AUTOSUSPEND		= BIT(0),
	V4L2_SENSOR_FL_LEGACY_CLK		= BIT(1),
	V4L2_SENSOR_FL_FIXED_LEGACY_CLK		= BIT(2),
};

/**
 * struct v4l2_sensor_data - data for v4l2 sensor helpers
 *
 * @sd:			The subdev for the sensor
 * @pad:		The pad for the sensor
 * @ops:		v4l2_sensor_ops struct for the sensor
 * @regmap:		Regmap for the sensor or NULL
 * @extclk:		Sensor external clock
 * @flags:		Flags from v4l2_sensor_flags enum
 * @csi_link_freq_mask:	Valid CSI link frequencies mask
 * @csi_data_lanes:	CSI data lanes count
 * @extclk_rate_index:	v4l2_sensor_csi_caps.extclk_rates index
 * @detected:		True after a successful detect op call
 *
 * This struct contains data used by the various v4l2 sensor helpers.
 * This struct includes the subdev for the sensor, this is done so that
 * some of the helpers can directly be used as subdev-ops, getting the
 * data with a container_of() on the subdev pointer passed to the ops.
 */
struct v4l2_sensor_data {
	struct v4l2_subdev sd;
	struct media_pad pad;
	const struct v4l2_sensor_ops *ops;
	struct regmap *regmap;
	struct clk *extclk;
	unsigned long flags;
	unsigned long csi_link_freq_mask;
	int csi_data_lanes;
	int extclk_rate_index;
	bool detected;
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

/**
 * devm_v4l2_sensor_register - Init subdev / mc structs and register sensor
 *
 * @sens:		v4l2_sensor_data struct for the sensor
 *
 * This function sets up runtime suspend, initializes the subdev and mc structs
 * and registers the sensor with the v4l2-async framework. Also power up the
 * sensor and call detect(), or postpone this to the first enable_streams().
 *
 * The devm managed framework is used to automatically undo all this and powers
 * down the sensor at driver unbind time.
 *
 * Sensor drivers using devm_v4l2_sensor_register() must not manually free any
 * resources from their remove() driver op since these resources would then be
 * freed before the subdev is unregistered. Special care needs to be taken of
 * the ctrl_handler (e.g. use devm_v4l2_ctrl_handler_init()).
 *
 * @return: 0 on success or a negative errno on failure.
 */
int devm_v4l2_sensor_register(struct v4l2_sensor_data *sens);

/**
 * devm_v4l2_sensor_register_i2c - devm_v4l2_sensor_register() for I2C sensors
 *
 * @sens:		v4l2_sensor_data struct for the sensor
 * @client:		I2C client for the sensor
 * @ops:		v4l2_subdev_ops struct for the sensor
 * @cci_address_bits:	CCI register-address width to use (8 or 16)
 *
 * Wrapper around devm_v4l2_sensor_register() for I2C sensors, this sets
 * the regmap using devm_cci_regmap_init_i2c() and calls v4l2_i2c_subdev_init()
 * before calling devm_v4l2_sensor_register(). See devm_v4l2_sensor_register()
 * for more details.
 *
 * @return: 0 on success or a negative errno on failure.
 */
int devm_v4l2_sensor_register_i2c(struct v4l2_sensor_data *sens,
				  struct i2c_client *client,
				  const struct v4l2_subdev_ops *ops,
				  int cci_address_bits);

/**
 * v4l2_sensor_enable_streams - v4l2_subdev_pad_ops.enable_streams helper
 *
 * @sd:			Sensor subdev
 * @sd_state:		Subdev active state
 * @pad:		Pad on which to enable streams
 * @streams_mask:	Bitmask of which streams to enable
 *
 * V4L2 sensor helper for implementing v4l2_subdev_pad_ops.enable_streams.
 * This helper takes care of runtime-pm and calls v4l2_sensor_ops.detect
 * on the first stream on.
 *
 * @return: 0 on success or a negative errno on failure.
 */
int v4l2_sensor_enable_streams(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *sd_state,
			       u32 pad, u64 streams_mask);

/**
 * v4l2_sensor_disable_streams - v4l2_subdev_pad_ops.disable_streams helper
 *
 * @sd:			Sensor subdev
 * @sd_state:		Subdev active state
 * @pad:		Pad on which to disable streams
 * @streams_mask:	Bitmask of which streams to disable
 *
 * V4L2 sensor helper for implementing v4l2_subdev_pad_ops.disable_streams.
 * This helper takes care of runtime-pm.
 *
 * @return: 0 on success or a negative errno on failure.
 */
int v4l2_sensor_disable_streams(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *sd_state,
				u32 pad, u64 streams_mask);

/*
 * struct v4l2_sensor_csi_caps - structure describing sensor csi caps
 *
 * @link_frequencies:		Array of supported CSI link frequencies in Hz
 * @link_freq_lanes_mask:	Array holding one bitmask per supported freq
 *				with the mask describing which CSI data lane
 *				counts are supported for that CSI link frequency
 * @link_freq_clk_rates_mask:	Array holding one bitmask per supported freq
 *				with the mask describing which extclk rates
 *				are supported for that CSI link frequency
 * @extclk_rates:		Array of supported external clk source (extclk)
 *				rates.
 * @extclk_id:			External clock consumer ID or NULL
 * @extclk_rate:		Default or fixed external clock rate if legacy
 *				clock handling is selected through the flags
 * @data_lanes_mask:		Bitmask holding supported CSI data lane counts
 *				E.g. BIT(1) | BIT(2) for sensors supporting
 *				1 or 2 data lanes operation
 * @link_freq_count:		Supported link-freq (and masks) count
 * @extclk_rates_count:		Supported extclk rates count
 *
 * This structure describes the sensor's csi link and external clock
 * capabilities. This is used by the v4l2_sensor_check_hwcfg() helper to check
 * that the CSI link config and external clock provided by the firmware are
 * supported by the sensor.
 */
struct v4l2_sensor_csi_caps {
	const s64 *link_frequencies;
	const int *link_freq_lanes_mask;
	const int *link_freq_clk_rates_mask;
	const unsigned long *extclk_rates;
	const char *extclk_id;
	unsigned long extclk_rate;
	int data_lanes_mask;
	int link_freq_count;
	int extclk_rates_count;
};

/**
 * v4l2_sensor_check_hwcfg - Check hw config is compatible with sensor
 *
 * @sens:		v4l2_sensor_data struct for the sensor
 * @csi_caps:		structure describing sensor csi caps
 *
 * This function checks that the CSI link config and external clock provided by
 * the firmware are supported by the sensor. This also takes care of getting
 * the external clock as that is necessary to validate the external clock rate.
 * On success this sets the extclk, extclk_rate_index, csi_link_freq_mask and
 * csi_data_lanes members of @sens.
 *
 * @return: 0 on success or a negative errno on failure.
 */
int v4l2_sensor_check_hwcfg(struct v4l2_sensor_data *sens,
			    const struct v4l2_sensor_csi_caps *csi_caps);

#endif /* V4L2_SENSOR_H_ */
