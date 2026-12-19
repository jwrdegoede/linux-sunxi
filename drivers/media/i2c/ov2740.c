// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2020 Intel Corporation.

#include <linux/acpi.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/nvmem-provider.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ml-sensor.h>

#define OV2740_LINK_FREQ_360MHZ		360000000ULL
#define OV2740_LINK_FREQ_180MHZ		180000000ULL
#define OV2740_SCLK			72000000LL
#define OV2740_MCLK			19200000
#define OV2740_DATA_LANES		2

#define OV2740_REG_CHIP_ID		CCI_REG24(0x300a)
#define OV2740_CHIP_ID			0x2740ULL

#define OV2740_REG_MODE_SELECT		CCI_REG8(0x0100)
#define OV2740_MODE_STANDBY		0x00
#define OV2740_MODE_STREAMING		0x01

#define OV2740_REG_SOFTWARE_RST		CCI_REG8(0x0103)
#define OV2740_SOFTWARE_RST		BIT(0)

/* vertical-timings from sensor */
#define OV2740_REG_VTS			CCI_REG16(0x380e)

/* horizontal-timings from sensor */
#define OV2740_REG_HTS			CCI_REG16(0x380c)

/* Exposure controls from sensor */
#define OV2740_REG_EXPOSURE		CCI_REG24(0x3500)
#define OV2740_EXPOSURE_MIN		4
#define OV2740_EXPOSURE_MAX_MARGIN	8

/* Analog gain controls from sensor */
#define OV2740_REG_ANALOG_GAIN		CCI_REG16(0x3508)
#define OV2740_ANAL_GAIN_MIN		128
#define OV2740_ANAL_GAIN_MAX		1983

/* Digital gain controls from sensor */
#define OV2740_REG_MWB_R_GAIN		CCI_REG16(0x500a)
#define OV2740_REG_MWB_G_GAIN		CCI_REG16(0x500c)
#define OV2740_REG_MWB_B_GAIN		CCI_REG16(0x500e)
#define OV2740_DGTL_GAIN_MIN		1024
#define OV2740_DGTL_GAIN_MAX		4095

/* Test Pattern Control */
#define OV2740_REG_TEST_PATTERN		CCI_REG8(0x5040)
#define OV2740_TEST_PATTERN_ENABLE	BIT(7)
#define OV2740_TEST_PATTERN_BAR_SHIFT	2

/* Group Access */
#define OV2740_REG_GROUP_ACCESS		CCI_REG8(0x3208)
#define OV2740_GROUP_HOLD_START		0x0
#define OV2740_GROUP_HOLD_END		0x10
#define OV2740_GROUP_HOLD_LAUNCH	0xa0

/* ISP CTRL00 */
#define OV2740_REG_ISP_CTRL00		CCI_REG8(0x5000)
/* ISP CTRL01 */
#define OV2740_REG_ISP_CTRL01		CCI_REG8(0x5001)
/* Customer Addresses: 0x7010 - 0x710F */
#define CUSTOMER_USE_OTP_SIZE		0x100
/* OTP registers from sensor */
#define OV2740_REG_OTP_CUSTOMER		0x7010 /* Not for CCI helper use */

static const char * const ov2740_supply_name[] = {
	"AVDD",
	"DOVDD",
	"DVDD",
};

struct nvm_data {
	struct nvmem_device *nvmem;
	struct regmap *regmap;
	char *nvm_buffer;
};

static const struct reg_sequence mipi_data_rate_720mbps[] = {
	{0x0302, 0x4b},
	{0x030d, 0x4b},
	{0x030e, 0x02},
	{0x030a, 0x01},
	{0x0312, 0x11},
};

static const struct reg_sequence mipi_data_rate_360mbps[] = {
	{0x0302, 0x4b},
	{0x0303, 0x01},
	{0x030d, 0x4b},
	{0x030e, 0x02},
	{0x030a, 0x01},
	{0x0312, 0x11},
	{0x4837, 0x2c},
};

static const struct reg_sequence mode_1932x1092_regs_360mhz[] = {
	{0x3000, 0x00},
	{0x3018, 0x32},
	{0x3031, 0x0a},
	{0x3080, 0x08},
	{0x3083, 0xB4},
	{0x3103, 0x00},
	{0x3104, 0x01},
	{0x3106, 0x01},
	{0x3500, 0x00},
	{0x3501, 0x44},
	{0x3502, 0x40},
	{0x3503, 0x88},
	{0x3507, 0x00},
	{0x3508, 0x00},
	{0x3509, 0x80},
	{0x350c, 0x00},
	{0x350d, 0x80},
	{0x3510, 0x00},
	{0x3511, 0x00},
	{0x3512, 0x20},
	{0x3632, 0x00},
	{0x3633, 0x10},
	{0x3634, 0x10},
	{0x3635, 0x10},
	{0x3645, 0x13},
	{0x3646, 0x81},
	{0x3636, 0x10},
	{0x3651, 0x0a},
	{0x3656, 0x02},
	{0x3659, 0x04},
	{0x365a, 0xda},
	{0x365b, 0xa2},
	{0x365c, 0x04},
	{0x365d, 0x1d},
	{0x365e, 0x1a},
	{0x3662, 0xd7},
	{0x3667, 0x78},
	{0x3669, 0x0a},
	{0x366a, 0x92},
	{0x3700, 0x54},
	{0x3702, 0x10},
	{0x3706, 0x42},
	{0x3709, 0x30},
	{0x370b, 0xc2},
	{0x3714, 0x63},
	{0x3715, 0x01},
	{0x3716, 0x00},
	{0x371a, 0x3e},
	{0x3732, 0x0e},
	{0x3733, 0x10},
	{0x375f, 0x0e},
	{0x3768, 0x30},
	{0x3769, 0x44},
	{0x376a, 0x22},
	{0x377b, 0x20},
	{0x377c, 0x00},
	{0x377d, 0x0c},
	{0x3798, 0x00},
	{0x37a1, 0x55},
	{0x37a8, 0x6d},
	{0x37c2, 0x04},
	{0x37c5, 0x00},
	{0x37c8, 0x00},
	{0x3800, 0x00},
	{0x3801, 0x00},
	{0x3802, 0x00},
	{0x3803, 0x00},
	{0x3804, 0x07},
	{0x3805, 0x8f},
	{0x3806, 0x04},
	{0x3807, 0x47},
	{0x3808, 0x07},
	{0x3809, 0x88},
	{0x380a, 0x04},
	{0x380b, 0x40},
	{0x380c, 0x04},
	{0x380d, 0x38},
	{0x380e, 0x04},
	{0x380f, 0x60},
	{0x3810, 0x00},
	{0x3811, 0x04},
	{0x3812, 0x00},
	{0x3813, 0x04},
	{0x3814, 0x01},
	{0x3815, 0x01},
	{0x3820, 0x80},
	{0x3821, 0x46},
	{0x3822, 0x84},
	{0x3829, 0x00},
	{0x382a, 0x01},
	{0x382b, 0x01},
	{0x3830, 0x04},
	{0x3836, 0x01},
	{0x3837, 0x08},
	{0x3839, 0x01},
	{0x383a, 0x00},
	{0x383b, 0x08},
	{0x383c, 0x00},
	{0x3f0b, 0x00},
	{0x4001, 0x20},
	{0x4009, 0x07},
	{0x4003, 0x10},
	{0x4010, 0xe0},
	{0x4016, 0x00},
	{0x4017, 0x10},
	{0x4044, 0x02},
	{0x4304, 0x08},
	{0x4307, 0x30},
	{0x4320, 0x80},
	{0x4322, 0x00},
	{0x4323, 0x00},
	{0x4324, 0x00},
	{0x4325, 0x00},
	{0x4326, 0x00},
	{0x4327, 0x00},
	{0x4328, 0x00},
	{0x4329, 0x00},
	{0x432c, 0x03},
	{0x432d, 0x81},
	{0x4501, 0x84},
	{0x4502, 0x40},
	{0x4503, 0x18},
	{0x4504, 0x04},
	{0x4508, 0x02},
	{0x4601, 0x10},
	{0x4800, 0x00},
	{0x4816, 0x52},
	{0x4837, 0x16},
	{0x5000, 0x7f},
	{0x5001, 0x00},
	{0x5005, 0x38},
	{0x501e, 0x0d},
	{0x5040, 0x00},
	{0x5901, 0x00},
	{0x3800, 0x00},
	{0x3801, 0x00},
	{0x3802, 0x00},
	{0x3803, 0x00},
	{0x3804, 0x07},
	{0x3805, 0x8f},
	{0x3806, 0x04},
	{0x3807, 0x47},
	{0x3808, 0x07},
	{0x3809, 0x8c},
	{0x380a, 0x04},
	{0x380b, 0x44},
	{0x3810, 0x00},
	{0x3811, 0x00},
	{0x3812, 0x00},
	{0x3813, 0x01},
};

static const struct reg_sequence mode_1932x1092_regs_180mhz[] = {
	{0x3000, 0x00},
	{0x3018, 0x32},	/* 0x32 for 2 lanes, 0x12 for 1 lane */
	{0x3031, 0x0a},
	{0x3080, 0x08},
	{0x3083, 0xB4},
	{0x3103, 0x00},
	{0x3104, 0x01},
	{0x3106, 0x01},
	{0x3500, 0x00},
	{0x3501, 0x44},
	{0x3502, 0x40},
	{0x3503, 0x88},
	{0x3507, 0x00},
	{0x3508, 0x00},
	{0x3509, 0x80},
	{0x350c, 0x00},
	{0x350d, 0x80},
	{0x3510, 0x00},
	{0x3511, 0x00},
	{0x3512, 0x20},
	{0x3632, 0x00},
	{0x3633, 0x10},
	{0x3634, 0x10},
	{0x3635, 0x10},
	{0x3645, 0x13},
	{0x3646, 0x81},
	{0x3636, 0x10},
	{0x3651, 0x0a},
	{0x3656, 0x02},
	{0x3659, 0x04},
	{0x365a, 0xda},
	{0x365b, 0xa2},
	{0x365c, 0x04},
	{0x365d, 0x1d},
	{0x365e, 0x1a},
	{0x3662, 0xd7},
	{0x3667, 0x78},
	{0x3669, 0x0a},
	{0x366a, 0x92},
	{0x3700, 0x54},
	{0x3702, 0x10},
	{0x3706, 0x42},
	{0x3709, 0x30},
	{0x370b, 0xc2},
	{0x3714, 0x63},
	{0x3715, 0x01},
	{0x3716, 0x00},
	{0x371a, 0x3e},
	{0x3732, 0x0e},
	{0x3733, 0x10},
	{0x375f, 0x0e},
	{0x3768, 0x30},
	{0x3769, 0x44},
	{0x376a, 0x22},
	{0x377b, 0x20},
	{0x377c, 0x00},
	{0x377d, 0x0c},
	{0x3798, 0x00},
	{0x37a1, 0x55},
	{0x37a8, 0x6d},
	{0x37c2, 0x04},
	{0x37c5, 0x00},
	{0x37c8, 0x00},
	{0x3800, 0x00},
	{0x3801, 0x00},
	{0x3802, 0x00},
	{0x3803, 0x00},
	{0x3804, 0x07},
	{0x3805, 0x8f},
	{0x3806, 0x04},
	{0x3807, 0x47},
	{0x3808, 0x07},
	{0x3809, 0x88},
	{0x380a, 0x04},
	{0x380b, 0x40},
	{0x380c, 0x08},
	{0x380d, 0x70},
	{0x380e, 0x04},
	{0x380f, 0x56},
	{0x3810, 0x00},
	{0x3811, 0x04},
	{0x3812, 0x00},
	{0x3813, 0x04},
	{0x3814, 0x01},
	{0x3815, 0x01},
	{0x3820, 0x80},
	{0x3821, 0x46},
	{0x3822, 0x84},
	{0x3829, 0x00},
	{0x382a, 0x01},
	{0x382b, 0x01},
	{0x3830, 0x04},
	{0x3836, 0x01},
	{0x3837, 0x08},
	{0x3839, 0x01},
	{0x383a, 0x00},
	{0x383b, 0x08},
	{0x383c, 0x00},
	{0x3f0b, 0x00},
	{0x4001, 0x20},
	{0x4009, 0x07},
	{0x4003, 0x10},
	{0x4010, 0xe0},
	{0x4016, 0x00},
	{0x4017, 0x10},
	{0x4044, 0x02},
	{0x4304, 0x08},
	{0x4307, 0x30},
	{0x4320, 0x80},
	{0x4322, 0x00},
	{0x4323, 0x00},
	{0x4324, 0x00},
	{0x4325, 0x00},
	{0x4326, 0x00},
	{0x4327, 0x00},
	{0x4328, 0x00},
	{0x4329, 0x00},
	{0x432c, 0x03},
	{0x432d, 0x81},
	{0x4501, 0x84},
	{0x4502, 0x40},
	{0x4503, 0x18},
	{0x4504, 0x04},
	{0x4508, 0x02},
	{0x4601, 0x10},
	{0x4800, 0x00},
	{0x4816, 0x52},
	{0x5000, 0x73},	/* 0x7f enable DPC */
	{0x5001, 0x00},
	{0x5005, 0x38},
	{0x501e, 0x0d},
	{0x5040, 0x00},
	{0x5901, 0x00},
	{0x3800, 0x00},
	{0x3801, 0x00},
	{0x3802, 0x00},
	{0x3803, 0x00},
	{0x3804, 0x07},
	{0x3805, 0x8f},
	{0x3806, 0x04},
	{0x3807, 0x47},
	{0x3808, 0x07},
	{0x3809, 0x8c},
	{0x380a, 0x04},
	{0x380b, 0x44},
	{0x3810, 0x00},
	{0x3811, 0x00},
	{0x3812, 0x00},
	{0x3813, 0x01},
	{0x4003, 0x40},	/* set Black level to 0x40 */
};

static const char * const ov2740_test_pattern_menu[] = {
	"Disabled",
	"Color Bar",
	"Top-Bottom Darker Color Bar",
	"Right-Left Darker Color Bar",
	"Bottom-Top Darker Color Bar",
};

enum {
	OV2740_LINK_FREQ_360MHZ_INDEX,
	OV2740_LINK_FREQ_180MHZ_INDEX,
};

static const s64 link_freq_menu_items[] = {
	[OV2740_LINK_FREQ_360MHZ_INDEX] = OV2740_LINK_FREQ_360MHZ,
	[OV2740_LINK_FREQ_180MHZ_INDEX] = OV2740_LINK_FREQ_180MHZ,
};

static const int link_freq_lanes_mask[] = {
	[OV2740_LINK_FREQ_360MHZ_INDEX] = BIT(OV2740_DATA_LANES),
	[OV2740_LINK_FREQ_180MHZ_INDEX] = BIT(OV2740_DATA_LANES),
};

/* From mode_1932x1092_regs_xxxmhz registers */
static const struct v4l2_rect ov2740_crop_bounds = {
	.left = 4,
	.top = 4,
	.width = 1932,
	.height = 1092
};

static const struct v4l2_ml_sensor_mode supported_modes[] = {
	{
		.width = 1932,
		.height = 1092,
		.hts = 2160,
		.vts_min = 1120,
		.vts_def = 2186,
		.vts_max = 32767,
		.crop = ov2740_crop_bounds,
		.lanes_mask = BIT(OV2740_DATA_LANES),
		.link_freq_mask = BIT(OV2740_LINK_FREQ_360MHZ_INDEX),
		.lane_link_freq_regs = {
			.regs = mipi_data_rate_720mbps,
			.len = ARRAY_SIZE(mipi_data_rate_720mbps),
		},
		.mode_regs = {
			.regs = mode_1932x1092_regs_360mhz,
			.len = ARRAY_SIZE(mode_1932x1092_regs_360mhz),
		},
	},
	{
		.width = 1932,
		.height = 1092,
		.hts = 2160,
		.vts_min = 1110,
		.vts_def = 1110,
		.vts_max = 2047,
		.crop = ov2740_crop_bounds,
		.lanes_mask = BIT(OV2740_DATA_LANES),
		.link_freq_mask = BIT(OV2740_LINK_FREQ_180MHZ_INDEX),
		.lane_link_freq_regs = {
			.regs = mipi_data_rate_360mbps,
			.len = ARRAY_SIZE(mipi_data_rate_360mbps),
		},
		.mode_regs = {
			.regs = mode_1932x1092_regs_180mhz,
			.len = ARRAY_SIZE(mode_1932x1092_regs_180mhz),
		},
	},
};

struct ov2740 {
	struct v4l2_ml_sensor_data *mls;
	struct nvm_data *nvm;
};

static int ov2740_detect(struct v4l2_ml_sensor_data *mls)
{
	struct device *dev = regmap_get_device(mls->regmap);
	int ret;
	u64 val;

	ret = cci_read(mls->regmap, OV2740_REG_CHIP_ID, &val, NULL);
	if (ret)
		return ret;

	if (val != OV2740_CHIP_ID) {
		dev_err(dev, "chip id mismatch: %llx != %llx\n",
			OV2740_CHIP_ID, val);
		return -ENXIO;
	}

	dev_dbg(dev, "chip id: 0x%llx\n", val);

	return 0;
}

static int ov2740_update_digital_gain(struct regmap *regmap, u32 d_gain)
{
	int ret = 0;

	cci_write(regmap, OV2740_REG_GROUP_ACCESS, OV2740_GROUP_HOLD_START,
		  &ret);

	cci_write(regmap, OV2740_REG_MWB_R_GAIN, d_gain, &ret);
	cci_write(regmap, OV2740_REG_MWB_G_GAIN, d_gain, &ret);
	cci_write(regmap, OV2740_REG_MWB_B_GAIN, d_gain, &ret);

	cci_write(regmap, OV2740_REG_GROUP_ACCESS, OV2740_GROUP_HOLD_END, &ret);
	cci_write(regmap, OV2740_REG_GROUP_ACCESS, OV2740_GROUP_HOLD_LAUNCH,
		  &ret);

	return ret;
}

static int ov2740_test_pattern(struct regmap *regmap, u32 pattern)
{
	if (pattern)
		pattern = (pattern - 1) << OV2740_TEST_PATTERN_BAR_SHIFT |
			  OV2740_TEST_PATTERN_ENABLE;

	return cci_write(regmap, OV2740_REG_TEST_PATTERN, pattern, NULL);
}

static int ov2740_set_ctrl(struct v4l2_ml_sensor_data *mls,
			   struct v4l2_ctrl *ctrl)
{
	struct regmap *regmap = mls->regmap;
	int ret = 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(regmap, OV2740_REG_ANALOG_GAIN, ctrl->val, &ret);
		break;

	case V4L2_CID_DIGITAL_GAIN:
		ret = ov2740_update_digital_gain(regmap, ctrl->val);
		break;

	case V4L2_CID_EXPOSURE:
		/* 4 least significant bits of exposure are fractional part */
		cci_write(regmap, OV2740_REG_EXPOSURE, ctrl->val << 4, &ret);
		break;

	case V4L2_CID_VBLANK:
		cci_write(regmap, OV2740_REG_VTS,
			  mls->cur_mode->height + ctrl->val, &ret);
		break;

	case V4L2_CID_TEST_PATTERN:
		ret = ov2740_test_pattern(regmap, ctrl->val);
		break;

	default:
		ret = -EINVAL;
		break;
	}

	return ret;
}

static int ov2740_load_otp_data(struct nvm_data *nvm)
{
	struct device *dev = regmap_get_device(nvm->regmap);
	u64 isp_ctrl00 = 0;
	u64 isp_ctrl01 = 0;
	int ret = 0;

	if (nvm->nvm_buffer)
		return 0;

	nvm->nvm_buffer = kzalloc(CUSTOMER_USE_OTP_SIZE, GFP_KERNEL);
	if (!nvm->nvm_buffer)
		return -ENOMEM;

	/* Cache old ISP CTRL00 and CTRL01 values */
	cci_read(nvm->regmap, OV2740_REG_ISP_CTRL00, &isp_ctrl00, &ret);
	cci_read(nvm->regmap, OV2740_REG_ISP_CTRL01, &isp_ctrl01, &ret);
	/* Clear bit 5 of ISP CTRL00 and cache old value */
	cci_write(nvm->regmap, OV2740_REG_ISP_CTRL00, isp_ctrl00 & ~BIT(5),
		  &ret);
	/* Clear bit 7 of ISP CTRL01 and cache old value */
	cci_write(nvm->regmap, OV2740_REG_ISP_CTRL01, isp_ctrl01 & ~BIT(7),
		  &ret);
	/* Reading OTP requires streaming, enable streaming */
	cci_write(nvm->regmap, OV2740_REG_MODE_SELECT, OV2740_MODE_STREAMING,
		  &ret);
	if (ret)
		goto out;

	/*
	 * Users are not allowed to access OTP-related registers and memory
	 * during the 20 ms period after streaming starts (0x100 = 0x01).
	 */
	msleep(20);

	ret = regmap_bulk_read(nvm->regmap, OV2740_REG_OTP_CUSTOMER,
			       nvm->nvm_buffer, CUSTOMER_USE_OTP_SIZE);
	if (ret) {
		dev_err(dev, "failed to read OTP data, ret %d\n", ret);
		goto out;
	}

	cci_write(nvm->regmap, OV2740_REG_MODE_SELECT, OV2740_MODE_STANDBY,
		  &ret);
	cci_write(nvm->regmap, OV2740_REG_ISP_CTRL01, isp_ctrl01, &ret);
	cci_write(nvm->regmap, OV2740_REG_ISP_CTRL00, isp_ctrl00, &ret);

out:
	if (ret) {
		kfree(nvm->nvm_buffer);
		nvm->nvm_buffer = NULL;
	}

	return ret;
}

static int ov2740_enable_streams(struct v4l2_ml_sensor_data *mls,
				 struct v4l2_subdev_state *state)
{
	struct ov2740 *ov2740 = v4l2_ml_sensor_driver_data(mls);
	struct regmap *regmap = mls->regmap;
	struct device *dev = regmap_get_device(regmap);
	const struct v4l2_ml_sensor_reg_seq *seq;
	int ret;

	if (ov2740->nvm)
		ov2740_load_otp_data(ov2740->nvm);

	/* Reset the sensor */
	cci_write(regmap, OV2740_REG_SOFTWARE_RST, OV2740_SOFTWARE_RST, &ret);
	if (ret)
		return ret;

	usleep_range(10000, 15000);

	seq = &mls->cur_mode->lane_link_freq_regs;
	ret = regmap_multi_reg_write(regmap, seq->regs, seq->len);
	if (ret) {
		dev_err(dev, "failed to set plls\n");
		return ret;
	}

	seq = &mls->cur_mode->mode_regs;
	ret = regmap_multi_reg_write(regmap, seq->regs, seq->len);
	if (ret) {
		dev_err(dev, "failed to set mode\n");
		return ret;
	}

	ret = __v4l2_ctrl_handler_setup(mls->sd.ctrl_handler);
	if (ret)
		return ret;

	return cci_write(regmap, OV2740_REG_MODE_SELECT, OV2740_MODE_STREAMING,
			 NULL);
}

static void ov2740_disable_streams(struct v4l2_ml_sensor_data *mls,
				   struct v4l2_subdev_state *state)
{
	cci_write(mls->regmap, OV2740_REG_MODE_SELECT, OV2740_MODE_STANDBY,
		  NULL);
}

static const int ov2740_mbus_pixelcodes[] = { MEDIA_BUS_FMT_SGRBG10_1X10 };

static unsigned long ov2740_clk_rates[] = { OV2740_MCLK };

static const struct v4l2_ml_sensor_desc ov2740_desc = {
	/* From data-sheet, bottom 20 lines are black */
	.native_size = { .width = 1936, .height = 1112 },
	.crop_bounds = ov2740_crop_bounds,
	.supported_modes = supported_modes,
	.supported_modes_count = ARRAY_SIZE(supported_modes),
	.mbus_pixelcodes = ov2740_mbus_pixelcodes,
	.mbus_pixelcodes_count = ARRAY_SIZE(ov2740_mbus_pixelcodes),
	.link_freq_menu_items = link_freq_menu_items,
	.link_freq_lanes_mask = link_freq_lanes_mask,
	.link_freq_count = ARRAY_SIZE(link_freq_menu_items),
	.supply_names = ov2740_supply_name,
	.supply_names_count = ARRAY_SIZE(ov2740_supply_name),
	.valid_clk_rates = ov2740_clk_rates,
	.valid_clk_rates_count = ARRAY_SIZE(ov2740_clk_rates),
	.pre_poweron_delay_us = 5000,
	.poweron_delay_us = 20000,
	.clk_id = "clk",
	.cci_lanes_mask = BIT(OV2740_DATA_LANES),
	.cci_address_bits = 16,
	.again_min = OV2740_ANAL_GAIN_MIN,
	.again_max = OV2740_ANAL_GAIN_MAX,
	.dgain_min = OV2740_DGTL_GAIN_MIN,
	.dgain_max = OV2740_DGTL_GAIN_MAX,
	.exposure_min = OV2740_EXPOSURE_MIN,
	.exposure_margin = OV2740_EXPOSURE_MAX_MARGIN,
	.test_pattern_menu_items = ov2740_test_pattern_menu,
	.test_pattern_menu_count = ARRAY_SIZE(ov2740_test_pattern_menu),
	.detect = ov2740_detect,
	.enable_streams = ov2740_enable_streams,
	.disable_streams = ov2740_disable_streams,
	.set_ctrl = ov2740_set_ctrl,
};

static int ov2740_nvmem_read(void *priv, unsigned int off, void *val,
			     size_t count)
{
	struct nvm_data *nvm = priv;
	struct device *dev = regmap_get_device(nvm->regmap);
	struct v4l2_ml_sensor_data *mls =
		v4l2_ml_sensor_from_sd(dev_get_drvdata(dev));
	struct v4l2_subdev_state *sd_state;
	int ret = 0;

	/* Serialise sensor access */
	sd_state = v4l2_subdev_lock_and_get_active_state(&mls->sd);

	if (nvm->nvm_buffer) {
		memcpy(val, nvm->nvm_buffer + off, count);
		goto exit;
	}

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0) {
		goto exit;
	}

	ret = ov2740_load_otp_data(nvm);
	if (!ret)
		memcpy(val, nvm->nvm_buffer + off, count);

	pm_runtime_put(dev);
exit:
	v4l2_subdev_unlock_state(sd_state);
	return ret;
}

static int ov2740_register_nvmem(struct ov2740 *ov2740)
{
	struct regmap *regmap = ov2740->mls->regmap;
	struct device *dev = regmap_get_device(regmap);
	struct nvm_data *nvm;
	struct nvmem_config nvmem_config = {
		.name = dev_name(dev),
		.dev = dev,
		.read_only = true,
		.root_only = true,
		.owner = THIS_MODULE,
		.compat = true,
		.base_dev = dev,
		.reg_read = ov2740_nvmem_read,
		.stride = 1,
		.word_size = 1,
		.size = CUSTOMER_USE_OTP_SIZE,
	};

	nvm = devm_kzalloc_obj(dev, *nvm);
	if (!nvm)
		return -ENOMEM;

	nvm->regmap = regmap;
	nvmem_config.priv = nvm;

	nvm->nvmem = devm_nvmem_register(dev, &nvmem_config);
	if (IS_ERR(nvm->nvmem))
		return PTR_ERR(nvm->nvmem);

	ov2740->nvm = nvm;
	return 0;
}

static int ov2740_probe(struct i2c_client *client)
{
	struct v4l2_ml_sensor_data *mls;
	struct ov2740 *ov2740;

	mls = v4l2_ml_sensor_probe_i2c(client, &ov2740_desc, sizeof(*ov2740));
	if (IS_ERR(mls))
		return PTR_ERR(mls);

	ov2740 = v4l2_ml_sensor_driver_data(mls);
	ov2740->mls = mls;

	if (ov2740_register_nvmem(ov2740))
		dev_warn(&client->dev, "registering nvmem failed\n");

	return 0;
}

static const struct acpi_device_id ov2740_acpi_ids[] = {
	{ .id = "INT3474" },
	{ }
};

MODULE_DEVICE_TABLE(acpi, ov2740_acpi_ids);

static struct i2c_driver ov2740_i2c_driver = {
	.driver = {
		.name = "ov2740",
		.acpi_match_table = ov2740_acpi_ids,
		.pm = pm_ptr(&v4l2_ml_sensor_pm_ops),
	},
	.probe = ov2740_probe,
	.remove = v4l2_ml_sensor_remove_i2c,
	.flags = I2C_DRV_ACPI_WAIVE_D0_PROBE,
};

module_i2c_driver(ov2740_i2c_driver);

MODULE_AUTHOR("Qiu, Tianshu <tian.shu.qiu@intel.com>");
MODULE_AUTHOR("Shawn Tu");
MODULE_AUTHOR("Bingbu Cao <bingbu.cao@amd.com>");
MODULE_DESCRIPTION("OmniVision OV2740 sensor driver");
MODULE_LICENSE("GPL v2");
