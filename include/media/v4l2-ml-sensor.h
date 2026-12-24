/* SPDX-License-Identifier: GPL-2.0 */
/*
 * v4l2 mode-list based sensor drivers helper
 *
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef V4L2ML_SENSOR_H_
#define V4L2ML_SENSOR_H_

#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/types.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-subdev.h>

struct clk;
struct dev_pm_ops;
struct gpio_desc;
struct i2c_client;
struct v4l2_ml_sensor_data;

struct v4l2_ml_sensor_reg_seq {
	const struct reg_sequence *regs;
	const int len;
};

/* This entire structure should always be declared const */
struct v4l2_ml_sensor_mode {
	/* Lane count and link frequency specific register-sequence */
	struct v4l2_ml_sensor_reg_seq lane_link_freq_regs;

	/* Mode / resolution register-sequence */
	struct v4l2_ml_sensor_reg_seq mode_regs;

	/* Crop for this mode, leave empty for automatic centered wxh crop */
	struct v4l2_rect crop;

	/* Frame width in pixels */
	u32 width;

	/* Frame height in pixels */
	u32 height;

	/* Horizontal timining size */
	u32 hts;

	/* Default vertical timing size */
	u32 vts_def;

	/* Min vertical timining size */
	u32 vts_min;

	/* Max vertical timining size */
	u32 vts_max;

	/* CSI lane counts supported for this mode (bitmaks) */
	int lanes_mask;

	/* CSI link frequency supported by this mode */
	int link_freq_index;

	/* CSI link bpp / depth for this mode */
	int bpp;
};

#define V4L2_ML_SENSOR_MAX_SUPPLIES				3

/* Use devm_v4l2_sensor_clk_get_legacy() instead of regular get() */
#define V4L2_ML_SENSOR_FL_LEGACY_CLK				BIT(0)
/* Use devm_v4l2_sensor_clk_get_legacy() with a fixed clk-rate */
#define V4L2_ML_SENSOR_FL_FIXED_LEGACY_CLK			BIT(1)
/* During power-up set powerdown GPIO to 0 after the reset GPIO */
#define V4L2_ML_SENSOR_FL_SET_POWERDOWN_AFTER_RESET		BIT(2)
/* Sensor supports hflip/mirroring */
#define V4L2_ML_SENSOR_FL_HFLIP					BIT(3)
/* Sensor supports vflip */
#define V4L2_ML_SENSOR_FL_VFLIP					BIT(4)
/* Flipping changes the Bayer pattern layout */
#define V4L2_ML_SENSOR_FL_FLIP_MODIFY_LAYOUT			BIT(5)
/* Grab (disable) flip controls during streaming */
#define V4L2_ML_SENSOR_FL_GRAB_FLIP				BIT(6)

/* This entire structure should always be declared const */
struct v4l2_ml_sensor_desc {
	/* Sensor native size for get_sel() pad-op V4L2_SEL_TGT_NATIVE_SIZE */
	struct v4l2_rect native_size;
	/* Crop-bounds for get_sel() pad-op V4L2_SEL_TGT_CROP_BOUNDS */
	struct v4l2_rect crop_bounds;
	/* Supported modes */
	const struct v4l2_ml_sensor_mode *supported_modes;
	/* Supported mbus pixelcodes (from enum v4l2_mbus_pixelcode) */
	const int *mbus_pixelcodes;
	/* Supported link-freq frequencies in Hz */
	const s64 *link_freq_menu_items;
	/* Array with a supported lane-count mask for each link-freq */
	const int *link_freq_lanes_mask;
	/* Test pattern control menu items; or NULL if not supported */
	const char * const *test_pattern_menu_items;
	/* Supply (regulator) names */
	const char * const *supply_names;
	/* Valid clock rates */
	const unsigned long *valid_clk_rates;
	/* Clock consumer ID or NULL */
	const char *clk_id;
	/* Default (or fixed) clock rate */
	unsigned long def_clk_rate;
	/* From V4L2_ML_SENSOR_FL_* defines above */
	unsigned long flags;
	/* Bitmask with supported binning factors, for auto-centered crop */
	unsigned long binning_factors;
	/* Supported modes count */
	int supported_modes_count;
	/* Supported mbus pixelcodes count */
	int mbus_pixelcodes_count;
	/* Supported link-freq and link-freq lane-count masks count */
	int link_freq_count;
	/* Test pattern control menu item count */
	int test_pattern_menu_count;
	/* Supply (regulator) names count */
	int supply_names_count;
	/* Valid clock rates count */
	int valid_clk_rates_count;
	/*
	 * Power-up sequence delay between enabling regulators and de-asserting
	 * powerdown/reset. Also useful to guarantee a minimum powerdown/reset
	 * assert time between power cycles.
	 */
	int pre_poweron_delay_us;
	/* Power-up sequence delay between deasserting powerdown and reset */
	int powerdown_reset_delay_us;
	/* Final power-up sequence delay before the sensor is ready for use */
	int poweron_delay_us;
	/* Supported CCI data lanes configs (bitmask) */
	int cci_lanes_mask;
	/* CCI register-address width to use (8 or 16) */
	int cci_address_bits;
	/* Analogue gain min value */
	int again_min;
	/* Analogue gain max value */
	int again_max;
	/* Digital gain min value */
	int dgain_min;
	/* Digital gain max value; or 0 if not supported */
	int dgain_max;
	/* Exposure min value */
	int exposure_min;
	/* Exposure margin; exposure-max is vts - exposure_margin */
	int exposure_margin;
	/* Detect callback (optional), called with device runtime-resumed */
	int (*detect)(struct v4l2_ml_sensor_data *mls);
	/* Enable streaming callback, called with device runtime-resumed */
	int (*enable_streams)(struct v4l2_ml_sensor_data *mls,
			      struct v4l2_subdev_state *state);
	/* Disable streaming callback */
	void (*disable_streams)(struct v4l2_ml_sensor_data *mls,
				struct v4l2_subdev_state *state);
	/*
	 * Set control callback. The v4l2-ml-sensor helper takes care of
	 * updating the exposure range when the vblank control (vts) is
	 * changed and also takes care of runtime-pm, including skipping
	 * the set_ctrl() callback when the sensor is off.
	 */
	int (*set_ctrl)(struct v4l2_ml_sensor_data *mls,
			struct v4l2_ctrl *ctrl);
};

struct v4l2_ml_sensor_data {
	const struct v4l2_ml_sensor_desc *desc;
	struct regmap *regmap;
	struct v4l2_subdev sd;
	struct media_pad pad;
	/* Current mode */
	const struct v4l2_ml_sensor_mode *cur_mode;
	/* V4L2 Controls */
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
	/* Power resources (clocks, GPIOs, regulators) */
	struct clk *clk;
	struct gpio_desc *reset;
	struct gpio_desc *powerdown;
	struct regulator_bulk_data supplies[V4L2_ML_SENSOR_MAX_SUPPLIES];
	/* CCI link info */
	unsigned long link_freq_mask;
	int lanes;
	/* Detect callback has been called? */
	bool detected;
};

extern const struct dev_pm_ops v4l2_ml_sensor_pm_ops;

static inline struct v4l2_ml_sensor_data *
v4l2_ml_sensor_from_sd(struct v4l2_subdev *subdev)
{
	return container_of(subdev, struct v4l2_ml_sensor_data, sd);
}

static inline void *v4l2_ml_sensor_driver_data(struct v4l2_ml_sensor_data *mls)
{
	return (void *)mls + sizeof(*mls);
}

struct v4l2_ml_sensor_data *
v4l2_ml_sensor_probe_i2c(struct i2c_client *client,
			 const struct v4l2_ml_sensor_desc *desc,
			 size_t driver_data_size);
void v4l2_ml_sensor_remove_i2c(struct i2c_client *client);

#endif /* V4L2ML_SENSOR_H_ */
