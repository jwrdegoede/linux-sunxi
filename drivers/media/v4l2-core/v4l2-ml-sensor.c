// SPDX-License-Identifier: GPL-2.0
/*
 * v4l2 mode-list based sensor drivers helper
 *
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <linux/acpi.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/regulator/consumer.h>
#include <linux/bitmap.h>
#include <linux/dev_printk.h>
#include <linux/device.h>
#include <linux/fwnode.h>
#include <linux/i2c.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ml-sensor.h>
#include <media/v4l2-subdev.h>

struct v4l2_ml_sensor_fmt_info {
	u32 code;
	bool line0_blue;
	bool pixel0_green;
	int bpp;
	bool mono;
};

static bool filter_mode_by_mipi_cfg(const void *array, size_t index,
				    const void *context)
{
	const struct v4l2_ml_sensor_mode *mode = array;
	const struct v4l2_ml_sensor_data *mls = context;

	return (mode->lanes_mask & BIT(mls->lanes)) &&
	       (mls->link_freq_mask & BIT(mode->link_freq_index));
}

static const struct v4l2_ml_sensor_mode *
v4l2_ml_sensor_first_supported_mode(struct v4l2_ml_sensor_data *mls)
{
	for (int i = 0; i < mls->desc->supported_modes_count; i++)
		if (filter_mode_by_mipi_cfg(&mls->desc->supported_modes[i], i,
					    mls))
			return &mls->desc->supported_modes[i];

	return NULL;
}

static const struct v4l2_ml_sensor_fmt_info v4l2_ml_sensor_fmt_info[] = {
	/* code,                      line0_blue, pixel0_green, bpp, mono */
	{ MEDIA_BUS_FMT_SRGGB8_1X8,   false,      false,        8,   false },
	{ MEDIA_BUS_FMT_SGRBG8_1X8,   false,      true,         8,   false },
	{ MEDIA_BUS_FMT_SBGGR8_1X8,   true,       false,        8,   false },
	{ MEDIA_BUS_FMT_SGBRG8_1X8,   true,       true,         8,   false },
	{ MEDIA_BUS_FMT_SRGGB10_1X10, false,      false,       10,   false },
	{ MEDIA_BUS_FMT_SGRBG10_1X10, false,      true,        10,   false },
	{ MEDIA_BUS_FMT_SBGGR10_1X10, true,       false,       10,   false },
	{ MEDIA_BUS_FMT_SGBRG10_1X10, true,       true,        10,   false },
	{ MEDIA_BUS_FMT_Y8_1X8,       false,      false,        8,   true  },
	{ MEDIA_BUS_FMT_Y10_1X10,     false,      false,       10,   true  },
};

static const struct v4l2_ml_sensor_fmt_info *
__v4l2_ml_sensor_get_fmt_info(u32 code, bool no_fail)
{
	for (int i = 0; i < ARRAY_SIZE(v4l2_ml_sensor_fmt_info); i++) {
		if (v4l2_ml_sensor_fmt_info[i].code == code)
			return &v4l2_ml_sensor_fmt_info[i];
	}

	if (WARN_ON(no_fail))
		return &v4l2_ml_sensor_fmt_info[0];

	return NULL;
}

static const struct v4l2_ml_sensor_fmt_info *
v4l2_ml_sensor_get_fmt_info(u32 code)
{
	return __v4l2_ml_sensor_get_fmt_info(code, false);
}

static const struct v4l2_ml_sensor_fmt_info *
v4l2_ml_sensor_get_fmt_info_no_fail(u32 code)
{
	return __v4l2_ml_sensor_get_fmt_info(code, true);
}

/* Must only be called with supported bpp values */
static const struct v4l2_ml_sensor_fmt_info *
v4l2_ml_sensor_get_fmt_info_by_layout(bool line0_blue, bool pixel0_green,
				      int bpp)
{
	for (int i = 0; i < ARRAY_SIZE(v4l2_ml_sensor_fmt_info); i++) {
		if (v4l2_ml_sensor_fmt_info[i].line0_blue == line0_blue &&
		    v4l2_ml_sensor_fmt_info[i].pixel0_green == pixel0_green &&
		    v4l2_ml_sensor_fmt_info[i].bpp == bpp &&
		    !v4l2_ml_sensor_fmt_info[i].mono)
			return &v4l2_ml_sensor_fmt_info[i];
	}

	WARN_ON(1);
	return &v4l2_ml_sensor_fmt_info[0];
}

/* Must be called with a supported v4l2_mbus_pixelcode */
static u32 v4l2_ml_sensor_adjust_code_for_flip(struct v4l2_ml_sensor_data *mls,
					       u32 code)
{
	const struct v4l2_ml_sensor_fmt_info *info;
	bool line0_blue;
	bool pixel0_green;

	if (!(mls->desc->flags & V4L2_ML_SENSOR_FL_FLIP_MODIFY_LAYOUT))
		return code;

	info = v4l2_ml_sensor_get_fmt_info_no_fail(code);
	/* Mono sensors must not use V4L2_ML_SENSOR_FL_FLIP_MODIFY_LAYOUT */
	if (WARN_ON(info->mono))
		return code;

	line0_blue = info->line0_blue;
	pixel0_green = info->pixel0_green;

	if (mls->vflip && mls->vflip->val)
		line0_blue = !line0_blue;

	if (mls->hflip && mls->hflip->val)
		pixel0_green = !pixel0_green;

	return v4l2_ml_sensor_get_fmt_info_by_layout(line0_blue, pixel0_green,
						     info->bpp)->code;
}

static u32 __v4l2_ml_sensor_get_code(struct v4l2_ml_sensor_data *mls,
				     u32 req, bool *valid)
{
	const struct v4l2_ml_sensor_fmt_info *req_info, *supported_info;
	const struct v4l2_ml_sensor_desc *desc = mls->desc;
	u32 code;
	int i;

	for (i = 0; i < desc->mbus_pixelcodes_count; i++) {
		if (desc->mbus_pixelcodes[i] == req) {
			*valid = true;
			return desc->mbus_pixelcodes[i];
		}
	}

	if (!(desc->flags & V4L2_ML_SENSOR_FL_FLIP_MODIFY_LAYOUT))
		goto invalid;

	/*
	 * For sensors where flip controls modify the bayer layout, try to find
	 * a bayer mbus pixelcode with the same bpp.
	 */
	req_info = v4l2_ml_sensor_get_fmt_info(req);
	if (!req_info || req_info->mono)
		goto invalid;

	for (i = 0; i < desc->mbus_pixelcodes_count; i++) {
		code = desc->mbus_pixelcodes[i];
		supported_info = v4l2_ml_sensor_get_fmt_info_no_fail(code);

		if (supported_info->bpp == req_info->bpp) {
			*valid = true;
			return desc->mbus_pixelcodes[i];
		}
	}

invalid:
	*valid = false;
	return desc->mbus_pixelcodes[0];
}

/*
 * Return a supported v4l2_mbus_pixelcode, prefering "req" code. The returned
 * code is *not* yet adjusted for layout changes due to flipping.
 */
static u32 v4l2_ml_sensor_get_code(struct v4l2_ml_sensor_data *mls, u32 req)
{
	bool dummy;

	return __v4l2_ml_sensor_get_code(mls, req, &dummy);
}

/* Validate that "code" is a supported v4l2_mbus_pixelcode */
static u32 v4l2_ml_sensor_valid_code(struct v4l2_ml_sensor_data *mls, u32 code)
{
	bool valid;

	__v4l2_ml_sensor_get_code(mls, code, &valid);
	return valid;
}

/* Must be called with a supported v4l2_mbus_pixelcode */
static u64 v4l2_ml_sensor_pixel_rate(struct v4l2_ml_sensor_data *mls, u32 code)
{
	const struct v4l2_ml_sensor_fmt_info *info;
	u64 pixel_rate =
		mls->desc->link_freq_menu_items[mls->cur_mode->link_freq_index];

	/* Multiply by 2 for double-data-rate and by lane-count */
	pixel_rate *= 2 * mls->lanes;
	do_div(pixel_rate, mls->cur_mode->bpp);

	info = v4l2_ml_sensor_get_fmt_info_no_fail(code);
	do_div(pixel_rate, info->bpp);

	return pixel_rate;
}

static void v4l2_ml_sensor_set_crop(struct v4l2_ml_sensor_data *mls,
				    const struct v4l2_ml_sensor_mode *mode,
				    struct v4l2_subdev_state *sd_state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(sd_state, 0);
	const struct v4l2_ml_sensor_desc *desc = mls->desc;
	unsigned int i, bin_fact = 1;

	/* Prefer driver specified crop */
	if (mode->crop.width) {
		*crop = mode->crop;
		return;
	}

	/* Generate centered crop, with the biggest fitting binning factor */
	for_each_set_bit(i, &desc->binning_factors, sizeof(unsigned long)) {
		if (mode->width * i <= desc->native_size.width &&
		    mode->height * i <= desc->native_size.height)
			bin_fact = i;
	}

	u32 width = bin_fact * mode->width;
	u32 height = bin_fact * mode->height;

	/* Round-down left/top to leave bayer pattern unchanged */
	crop->left = ((desc->native_size.width - width) / 2) & ~1;
	crop->top = ((desc->native_size.height - height) / 2) & ~1;
	crop->width = width;
	crop->width = height;
}

static int v4l2_ml_sensor_set_fmt(struct v4l2_subdev *sd,
				  const struct v4l2_subdev_client_info *ci,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_format *fmt)
{
	struct v4l2_ml_sensor_data *mls = v4l2_ml_sensor_from_sd(sd);
	const struct v4l2_ml_sensor_desc *desc = mls->desc;
	const struct v4l2_ml_sensor_mode *mode;
	struct v4l2_mbus_framefmt *format;
	s32 vblank_def, h_blank;
	u64 pixel_rate;
	u32 code;

	format = v4l2_subdev_state_get_format(sd_state, fmt->pad);

	code = v4l2_ml_sensor_get_code(mls, fmt->format.code);
	format->code = v4l2_ml_sensor_adjust_code_for_flip(mls, code);

	mode = v4l2_find_nearest_size_conditional(desc->supported_modes,
						  desc->supported_modes_count,
						  width, height,
						  format->width, format->height,
						  filter_mode_by_mipi_cfg, mls);
	format->width = mode->width;
	format->height = mode->height;

	v4l2_ml_sensor_set_crop(mls, mode, sd_state);

	fmt->format = *format;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		return 0;

	mls->cur_mode = mode;

	/* Update pixel-rate for link-freq and/or mbus-code bpp changes */
	pixel_rate = v4l2_ml_sensor_pixel_rate(mls, code);
	__v4l2_ctrl_modify_range(mls->pixel_rate, 0, pixel_rate, 1, pixel_rate);
	__v4l2_ctrl_s_ctrl_int64(mls->pixel_rate, pixel_rate);

	/* Update limits and set FPS to default */
	vblank_def = mode->vts_def - mode->height;
	__v4l2_ctrl_modify_range(mls->vblank,
				 mode->vts_min - mode->height,
				 mode->vts_max - mode->height, 1, vblank_def);
	__v4l2_ctrl_s_ctrl(mls->vblank, vblank_def);
	h_blank = mode->hts - mode->width;
	__v4l2_ctrl_modify_range(mls->hblank, h_blank, h_blank, 1, h_blank);

	return 0;
}

static int
v4l2_ml_sensor_enum_mbus_code(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *sd_state,
			      struct v4l2_subdev_mbus_code_enum *code)
{
	struct v4l2_ml_sensor_data *mls = v4l2_ml_sensor_from_sd(sd);
	u32 mbus_pixelcode;

	if (code->index >= mls->desc->mbus_pixelcodes_count)
		return -EINVAL;

	mbus_pixelcode = mls->desc->mbus_pixelcodes[code->index];
	code->code = v4l2_ml_sensor_adjust_code_for_flip(mls, mbus_pixelcode);

	return 0;
}

static int
v4l2_ml_sensor_enum_frame_size(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *sd_state,
			       struct v4l2_subdev_frame_size_enum *fse)
{
	struct v4l2_ml_sensor_data *mls = v4l2_ml_sensor_from_sd(sd);
	const struct v4l2_ml_sensor_mode *supported_modes =
		mls->desc->supported_modes;
	int index = 0;

	if (!v4l2_ml_sensor_valid_code(mls, fse->code))
		return -EINVAL;

	for (int i = 0; i < mls->desc->supported_modes_count; i++) {
		if (!filter_mode_by_mipi_cfg(&supported_modes[i], i, mls))
			continue;

		if (fse->index != index++)
			continue;

		fse->min_width = supported_modes[fse->index].width;
		fse->max_width = fse->min_width;
		fse->min_height = supported_modes[fse->index].height;
		fse->max_height = fse->min_height;

		return 0;
	}

	return -EINVAL;
}

static int v4l2_ml_sensor_enable_streams(struct v4l2_subdev *sd,
					 struct v4l2_subdev_state *sd_state,
					 u32 pad, u64 streams_mask)
{
	struct v4l2_ml_sensor_data *mls = v4l2_ml_sensor_from_sd(sd);
	int ret;

	if (!(streams_mask & BIT_ULL(0)))
		return 0;

	ret = pm_runtime_resume_and_get(sd->dev);
	if (ret)
		return ret;

	if (!mls->detected && mls->desc->detect) {
		ret = mls->desc->detect(mls);
		if (ret)
			goto err_pm_runtime_put;

		mls->detected = true;
	}

	ret = mls->desc->enable_streams(mls, sd_state);
	if (ret)
		goto err_pm_runtime_put;

	if ((mls->desc->flags & V4L2_ML_SENSOR_FL_GRAB_FLIP) && mls->hflip)
		__v4l2_ctrl_grab(mls->hflip, true);

	if ((mls->desc->flags & V4L2_ML_SENSOR_FL_GRAB_FLIP) && mls->vflip)
		__v4l2_ctrl_grab(mls->vflip, true);

	return 0;

err_pm_runtime_put:
	pm_runtime_put(sd->dev);
	return ret;
}

static int v4l2_ml_sensor_disable_streams(struct v4l2_subdev *sd,
					  struct v4l2_subdev_state *sd_state,
					  u32 pad, u64 streams_mask)
{
	struct v4l2_ml_sensor_data *mls = v4l2_ml_sensor_from_sd(sd);

	if (!(streams_mask & BIT_ULL(0)))
		return 0;

	if ((mls->desc->flags & V4L2_ML_SENSOR_FL_GRAB_FLIP) && mls->hflip)
		__v4l2_ctrl_grab(mls->hflip, false);

	if ((mls->desc->flags & V4L2_ML_SENSOR_FL_GRAB_FLIP) && mls->vflip)
		__v4l2_ctrl_grab(mls->vflip, false);

	mls->desc->disable_streams(mls, sd_state);
	pm_runtime_put_autosuspend(sd->dev);

	return 0;
}

static int
v4l2_ml_sensor_get_selection(struct v4l2_subdev *sd,
			     const struct v4l2_subdev_client_info *ci,
			     struct v4l2_subdev_state *state,
			     struct v4l2_subdev_selection *sel)
{
	struct v4l2_ml_sensor_data *mls = v4l2_ml_sensor_from_sd(sd);

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r = mls->desc->native_size;
		return 0;
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r = mls->desc->crop_bounds;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops v4l2_ml_sensor_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops v4l2_ml_sensor_pad_ops = {
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = v4l2_ml_sensor_set_fmt,
	.enum_mbus_code = v4l2_ml_sensor_enum_mbus_code,
	.enum_frame_size = v4l2_ml_sensor_enum_frame_size,
	.enable_streams = v4l2_ml_sensor_enable_streams,
	.disable_streams = v4l2_ml_sensor_disable_streams,
	.get_selection = v4l2_ml_sensor_get_selection,
	.set_selection = v4l2_ml_sensor_get_selection,
};

static const struct v4l2_subdev_ops v4l2_ml_sensor_subdev_ops = {
	.video = &v4l2_ml_sensor_video_ops,
	.pad = &v4l2_ml_sensor_pad_ops,
};

static const struct media_entity_operations v4l2_ml_sensor_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int v4l2_ml_sensor_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct v4l2_ml_sensor_data *mls =
		container_of(ctrl->handler, struct v4l2_ml_sensor_data,
			     ctrl_handler);
	struct device *dev = regmap_get_device(mls->regmap);
	s64 exposure_max;
	int ret = 0;

	/* Propagate change of current control to all related controls */
	if (ctrl->id == V4L2_CID_VBLANK) {
		/* Update max exposure while meeting expected vblanking */
		exposure_max = mls->cur_mode->height + ctrl->val -
			       mls->desc->exposure_margin;
		__v4l2_ctrl_modify_range(mls->exposure,
					 mls->exposure->minimum,
					 exposure_max, mls->exposure->step,
					 exposure_max);
	}

	/* V4L2 controls values will be applied only when power is already up */
	if (!pm_runtime_get_if_active(dev))
		return 0;

	ret = mls->desc->set_ctrl(mls, ctrl);

	/* Regular put(), control accesses should not keep the device awake */
	pm_runtime_put(dev);

	return ret;
}

static const struct v4l2_ctrl_ops v4l2_ml_sensor_ctrl_ops = {
	.s_ctrl = v4l2_ml_sensor_set_ctrl,
};

static int v4l2_ml_sensor_init_controls(struct v4l2_ml_sensor_data *mls)
{
	struct device *dev = regmap_get_device(mls->regmap);
	const struct v4l2_ml_sensor_desc *desc = mls->desc;
	struct v4l2_fwnode_device_properties props;
	u32 vblank_min, vblank_max, vblank_default;
	s64 exposure_max, h_blank, pixel_rate;
	struct v4l2_ctrl_handler *ctrl_hdlr;
	int ret;

	ctrl_hdlr = &mls->ctrl_handler;
	/*
	 * link-freq + pixel-rate + [v|h]blank + 2x gain + exposure +
	 * test-pattern + 2x flip + 2 controls from fwnode-props.
	 */
	ret = v4l2_ctrl_handler_init(ctrl_hdlr, 12);
	if (ret)
		return ret;

	mls->link_freq = v4l2_ctrl_new_int_menu(ctrl_hdlr, NULL,
						V4L2_CID_LINK_FREQ,
						desc->link_freq_count - 1,
						mls->cur_mode->link_freq_index,
						desc->link_freq_menu_items);
	if (mls->link_freq)
		mls->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	pixel_rate = v4l2_ml_sensor_pixel_rate(mls, desc->mbus_pixelcodes[0]);
	mls->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, NULL,
					    V4L2_CID_PIXEL_RATE, 0, pixel_rate,
					    1, pixel_rate);
	/* PIXEL_RATE is read only by default */

	vblank_min = mls->cur_mode->vts_min - mls->cur_mode->height;
	vblank_max = mls->cur_mode->vts_max - mls->cur_mode->height;
	vblank_default = mls->cur_mode->vts_def - mls->cur_mode->height;
	mls->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &v4l2_ml_sensor_ctrl_ops,
					V4L2_CID_VBLANK, vblank_min,
					vblank_max, 1, vblank_default);

	h_blank = mls->cur_mode->hts - mls->cur_mode->width;
	mls->hblank = v4l2_ctrl_new_std(ctrl_hdlr, NULL, V4L2_CID_HBLANK,
					h_blank, h_blank, 1, h_blank);
	if (mls->hblank)
		mls->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(ctrl_hdlr, &v4l2_ml_sensor_ctrl_ops,
			  V4L2_CID_ANALOGUE_GAIN,
			  desc->again_min, desc->again_max,
			  1, desc->again_min);

	if (desc->dgain_max)
		v4l2_ctrl_new_std(ctrl_hdlr, &v4l2_ml_sensor_ctrl_ops,
				  V4L2_CID_DIGITAL_GAIN,
				  desc->dgain_min, desc->dgain_max,
				  1, desc->dgain_min);

	exposure_max = mls->cur_mode->vts_def - desc->exposure_margin;
	mls->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &v4l2_ml_sensor_ctrl_ops,
					  V4L2_CID_EXPOSURE,
					  desc->exposure_min, exposure_max,
					  1, exposure_max);

	if (desc->test_pattern_menu_items)
		v4l2_ctrl_new_std_menu_items(ctrl_hdlr,
					     &v4l2_ml_sensor_ctrl_ops,
					     V4L2_CID_TEST_PATTERN,
					     desc->test_pattern_menu_count - 1,
					     0, 0,
					     desc->test_pattern_menu_items);

	if (desc->flags & V4L2_ML_SENSOR_FL_HFLIP)
		mls->hflip = v4l2_ctrl_new_std(ctrl_hdlr,
					       &v4l2_ml_sensor_ctrl_ops,
					       V4L2_CID_HFLIP, 0, 1, 1, 0);

	if (desc->flags & V4L2_ML_SENSOR_FL_VFLIP)
		mls->vflip = v4l2_ctrl_new_std(ctrl_hdlr,
					       &v4l2_ml_sensor_ctrl_ops,
					       V4L2_CID_VFLIP, 0, 1, 1, 0);

	ret = v4l2_fwnode_device_parse(dev, &props);
	if (ret) {
		v4l2_ctrl_handler_free(ctrl_hdlr);
		return ret;
	}

	v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, NULL, &props);

	if (ctrl_hdlr->error) {
		v4l2_ctrl_handler_free(ctrl_hdlr);
		return ctrl_hdlr->error;
	}

	return 0;
}

static int v4l2_ml_sensor_init_state(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *sd_state)
{
	struct v4l2_ml_sensor_data *mls = v4l2_ml_sensor_from_sd(sd);
	const struct v4l2_ml_sensor_mode *mode;
	struct v4l2_mbus_framefmt *format;
	u32 code;

	/* mode != NULL has already been validated by check_desc() */
	mode = v4l2_ml_sensor_first_supported_mode(mls);
	code = mls->desc->mbus_pixelcodes[0];

	format = v4l2_subdev_state_get_format(sd_state, 0);

	format->width = mode->width;
	format->height = mode->height;
	format->code = v4l2_ml_sensor_adjust_code_for_flip(mls, code);
	format->field = V4L2_FIELD_NONE;
	format->colorspace = V4L2_COLORSPACE_SRGB;

	v4l2_ml_sensor_set_crop(mls, mode, sd_state);

	return 0;
}

static const struct v4l2_subdev_internal_ops v4l2_ml_sensor_internal_ops = {
	.init_state = v4l2_ml_sensor_init_state,
};

static int v4l2_ml_sensor_check_hwcfg(struct v4l2_ml_sensor_data *mls)
{
	struct device *dev = regmap_get_device(mls->regmap);
	struct fwnode_handle *ep, *fwnode = dev_fwnode(dev);
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY
	};
	int i, lanes, ret;

	/*
	 * Sometimes the fwnode graph is initialized by the bridge driver,
	 * wait for this.
	 */
	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "waiting for fwnode graph endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(dev, ret, "parsing endpoint\n");

	lanes = bus_cfg.bus.mipi_csi2.num_data_lanes;
	if (!(mls->desc->cci_lanes_mask & BIT(lanes))) {
		ret = dev_err_probe(dev, -EINVAL,
				    "CSI2 lane-count %d is not supported\n",
				    lanes);
		goto check_hwcfg_error;
	}

	mls->lanes = lanes;

	ret = v4l2_link_freq_to_bitmap(dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       mls->desc->link_freq_menu_items,
				       mls->desc->link_freq_count,
				       &mls->link_freq_mask);
	if (ret)
		goto check_hwcfg_error;

	/* Filter out link-freq-mask entries by CSI data lane count */
	for_each_set_bit(i, &mls->link_freq_mask, mls->desc->link_freq_count) {
		if (!(mls->desc->link_freq_lanes_mask[i] & BIT(lanes)))
			mls->link_freq_mask &= ~BIT(i);
	}

	if (!mls->link_freq_mask) {
		ret = dev_err_probe(dev, -EINVAL,
				    "no supported link-freq lane-count combo found\n");
		goto check_hwcfg_error;
	}

check_hwcfg_error:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int v4l2_ml_sensor_check_desc(struct v4l2_ml_sensor_data *mls)
{
	struct device *dev = regmap_get_device(mls->regmap);
	const struct v4l2_ml_sensor_desc *desc = mls->desc;

	if (!desc->enable_streams || !desc->disable_streams || !desc->set_ctrl)
		return dev_err_probe(dev, -EINVAL,
				     "mandatory callbacks are missing\n");

	if (!dev->driver->pm || !dev->driver->pm->runtime_resume ||
	    !dev->driver->pm->runtime_suspend)
		return dev_err_probe(dev, -EINVAL,
				     "mandatory pm callbacks are missing\n");

	if (desc->supply_names_count > V4L2_ML_SENSOR_MAX_SUPPLIES)
		return dev_err_probe(dev, -EINVAL,
				     "maximum supply names exceeded %d > %d\n",
				     desc->supply_names_count,
				     V4L2_ML_SENSOR_MAX_SUPPLIES);

	if (!v4l2_ml_sensor_first_supported_mode(mls))
		return dev_err_probe(dev, -EINVAL,
				     "missing mode for current CSI lanes/link-freq combo\n");

	for (int i = 0; i < desc->mbus_pixelcodes_count; i++) {
		if (!v4l2_ml_sensor_get_fmt_info(desc->mbus_pixelcodes[i]))
			return dev_err_probe(dev, -EINVAL,
					     "no format info for mbus pixelcode 0x%x\n",
					     desc->mbus_pixelcodes[i]);
	}

	for (int i = 0; i < desc->supported_modes_count; i++) {
		if (desc->supported_modes[i].width > desc->native_size.width ||
		    desc->supported_modes[i].height > desc->native_size.height)
			return dev_err_probe(dev, -EINVAL,
					     "invalid mode %dx%d > %dx%d\n",
					     desc->supported_modes[i].width,
					     desc->supported_modes[i].height,
					     desc->native_size.width,
					     desc->native_size.height);
	}

	return 0;
}

static int v4l2_ml_sensor_get_pm_resources(struct v4l2_ml_sensor_data *mls)
{
	struct device *dev = regmap_get_device(mls->regmap);
	const struct v4l2_ml_sensor_desc *desc = mls->desc;
	unsigned long rate;
	int i;

	if (desc->flags & V4L2_ML_SENSOR_FL_LEGACY_CLK)
		mls->clk = devm_v4l2_sensor_clk_get_legacy(dev, desc->clk_id,
							   false,
							   desc->def_clk_rate);
	else if (desc->flags & V4L2_ML_SENSOR_FL_FIXED_LEGACY_CLK)
		mls->clk = devm_v4l2_sensor_clk_get_legacy(dev, desc->clk_id,
							   true,
							   desc->def_clk_rate);
	else
		mls->clk = devm_v4l2_sensor_clk_get(dev, desc->clk_id);

	if (IS_ERR(mls->clk))
		return dev_err_probe(dev, PTR_ERR(mls->clk), "getting clock\n");

	rate = clk_get_rate(mls->clk);
	for (i = 0; i < desc->valid_clk_rates_count; i++) {
		if (desc->valid_clk_rates[i] == rate)
			break;
	}
	if (i == desc->valid_clk_rates_count)
		return dev_err_probe(dev, -EINVAL,
				     "external clock %lu is not supported\n",
				     rate);

	mls->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(mls->reset))
		return dev_err_probe(dev, PTR_ERR(mls->reset),
				     "getting reset GPIO\n");

	mls->powerdown = devm_gpiod_get_optional(dev, "powerdown",
						 GPIOD_OUT_HIGH);
	if (IS_ERR(mls->powerdown))
		return dev_err_probe(dev, PTR_ERR(mls->powerdown),
				     "getting powerdown GPIO\n");

	for (i = 0; i < desc->supply_names_count; i++)
		mls->supplies[i].supply = desc->supply_names[i];

	return devm_regulator_bulk_get(dev, desc->supply_names_count,
				       mls->supplies);
}

static int v4l2_ml_sensor_power_up(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct v4l2_ml_sensor_data *mls = v4l2_ml_sensor_from_sd(sd);
	const struct v4l2_ml_sensor_desc *desc = mls->desc;
	int ret;

	ret = clk_prepare_enable(mls->clk);
	if (ret < 0) {
		dev_err(dev, "error enabling clock: %d\n", ret);
		return ret;
	}

	ret = regulator_bulk_enable(desc->supply_names_count, mls->supplies);
	if (ret < 0) {
		dev_err(dev, "failed to enable regulators: %d", ret);
		clk_disable_unprepare(mls->clk);
		return ret;
	}

	fsleep(desc->pre_poweron_delay_us);

	if (!(desc->flags & V4L2_ML_SENSOR_FL_SET_POWERDOWN_AFTER_RESET)) {
		gpiod_set_value_cansleep(mls->powerdown, 0);
		fsleep(desc->powerdown_reset_delay_us);
	}

	gpiod_set_value_cansleep(mls->reset, 0);

	if (desc->flags & V4L2_ML_SENSOR_FL_SET_POWERDOWN_AFTER_RESET) {
		fsleep(desc->powerdown_reset_delay_us);
		gpiod_set_value_cansleep(mls->powerdown, 0);
	}

	fsleep(desc->poweron_delay_us);

	return 0;
}

static int v4l2_ml_sensor_power_down(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct v4l2_ml_sensor_data *mls = v4l2_ml_sensor_from_sd(sd);

	gpiod_set_value_cansleep(mls->reset, 1);
	gpiod_set_value_cansleep(mls->powerdown, 1);
	regulator_bulk_disable(mls->desc->supply_names_count, mls->supplies);
	clk_disable_unprepare(mls->clk);

	return 0;
}

#if IS_ENABLED(CONFIG_PM)
DEFINE_RUNTIME_DEV_PM_OPS(v4l2_ml_sensor_pm_ops,
			  v4l2_ml_sensor_power_down,
			  v4l2_ml_sensor_power_up,
			  NULL);
EXPORT_SYMBOL_GPL(v4l2_ml_sensor_pm_ops);
#endif

static struct v4l2_ml_sensor_data
*v4l2_ml_sensor_probe(struct v4l2_ml_sensor_data *mls)
{
	struct device *dev = regmap_get_device(mls->regmap);
	bool full_power;
	int ret;

	ret = v4l2_ml_sensor_check_hwcfg(mls);
	if (ret)
		return ERR_PTR(ret);

	ret = v4l2_ml_sensor_check_desc(mls);
	if (ret)
		return ERR_PTR(ret);

	ret = v4l2_ml_sensor_get_pm_resources(mls);
	if (ret)
		return ERR_PTR(ret);

	/* acpi_dev_state_d0() always returns true for non ACPI devices */
	full_power = acpi_dev_state_d0(dev);
	if (full_power) {
		/*
		 * Use dev->driver->pm->runtime_resume to allow sensor drivers
		 * to override the default v4l2_ml_sensor_power_up() behavior.
		 */
		ret = dev->driver->pm->runtime_resume(dev);
		if (ret) {
			dev_err_probe(dev, ret, "powering up sensor\n");
			return ERR_PTR(ret);
		}

		if (mls->desc->detect) {
			ret = mls->desc->detect(mls);
			if (ret)
				goto probe_error_power_off;

			mls->detected = true;
		}

		/* Set the device's state to active if it's in D0 state. */
		pm_runtime_set_active(dev);
	}

	pm_runtime_enable(dev);

	mls->cur_mode = v4l2_ml_sensor_first_supported_mode(mls);

	ret = v4l2_ml_sensor_init_controls(mls);
	if (ret) {
		dev_err_probe(dev, ret, "initializing controls\n");
		goto probe_error_pm_runtime_disable;
	}

	mls->sd.ctrl_handler = &mls->ctrl_handler;
	mls->sd.state_lock = mls->ctrl_handler.lock;
	mls->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	mls->sd.entity.ops = &v4l2_ml_sensor_subdev_entity_ops;
	mls->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	mls->sd.internal_ops = &v4l2_ml_sensor_internal_ops;
	mls->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&mls->sd.entity, 1, &mls->pad);
	if (ret) {
		dev_err_probe(dev, ret, "initializing entity pads\n");
		goto probe_error_v4l2_ctrl_handler_free;
	}

	ret = v4l2_subdev_init_finalize(&mls->sd);
	if (ret)
		goto probe_error_media_entity_cleanup;

	ret = v4l2_async_register_subdev_sensor(&mls->sd);
	if (ret) {
		dev_err_probe(dev, ret, "registering V4L2 subdev\n");
		goto probe_error_v4l2_subdev_cleanup;
	}

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_request_autosuspend(dev);

	return mls;

probe_error_v4l2_subdev_cleanup:
	v4l2_subdev_cleanup(&mls->sd);

probe_error_media_entity_cleanup:
	media_entity_cleanup(&mls->sd.entity);

probe_error_v4l2_ctrl_handler_free:
	v4l2_ctrl_handler_free(&mls->ctrl_handler);

probe_error_pm_runtime_disable:
	pm_runtime_disable(dev);

probe_error_power_off:
	if (full_power) {
		/* See runtime_resume call comment above */
		dev->driver->pm->runtime_suspend(dev);
		pm_runtime_set_suspended(dev);
	}

	return ERR_PTR(ret);
}

static void v4l2_ml_sensor_remove(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev)) {
		/* See runtime_resume call comment in probe() */
		dev->driver->pm->runtime_suspend(dev);
		pm_runtime_set_suspended(dev);
	}
}

struct v4l2_ml_sensor_data *
v4l2_ml_sensor_probe_i2c(struct i2c_client *client,
			 const struct v4l2_ml_sensor_desc *desc,
			 size_t driver_data_size)
{
	struct device *dev = &client->dev;
	struct v4l2_ml_sensor_data *mls;

	mls = devm_kzalloc(dev, sizeof(*mls) + driver_data_size, GFP_KERNEL);
	if (!mls)
		return ERR_PTR(-ENOMEM);

	mls->desc = desc;

	mls->regmap = devm_cci_regmap_init_i2c(client, desc->cci_address_bits);
	if (IS_ERR(mls->regmap))
		return ERR_CAST(mls->regmap);

	v4l2_i2c_subdev_init(&mls->sd, client, &v4l2_ml_sensor_subdev_ops);

	return v4l2_ml_sensor_probe(mls);
}
EXPORT_SYMBOL_GPL(v4l2_ml_sensor_probe_i2c);

void v4l2_ml_sensor_remove_i2c(struct i2c_client *client)
{
	v4l2_ml_sensor_remove(&client->dev);
}
EXPORT_SYMBOL_GPL(v4l2_ml_sensor_remove_i2c);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Hans de Goede <hansg@kernel.org>");
MODULE_DESCRIPTION("V4L2 mode-list based sensor drivers helper");
