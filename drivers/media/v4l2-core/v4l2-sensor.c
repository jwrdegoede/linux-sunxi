// SPDX-License-Identifier: GPL-2.0
/*
 * v4l2 sensor driver helpers
 *
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <linux/acpi.h>
#include <linux/bitmap.h>
#include <linux/clk.h>
#include <linux/dev_printk.h>
#include <linux/device.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-common.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-sensor.h>
#include <media/v4l2-subdev.h>

struct v4l2_sensor_data *
devm_v4l2_sensor_alloc(struct device *dev, size_t driver_data_size)
{
	return devm_kzalloc(dev,
			    sizeof(struct v4l2_sensor_data) + driver_data_size,
			    GFP_KERNEL);
}
EXPORT_SYMBOL_GPL(devm_v4l2_sensor_alloc);

int v4l2_sensor_enable_streams(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *sd_state,
			       u32 pad, u64 streams_mask)
{
	struct v4l2_sensor_data *sens = v4l2_sensor_from_sd(sd);
	int ret;

	if (!(streams_mask & BIT_ULL(0)))
		return 0;

	ret = pm_runtime_resume_and_get(sd->dev);
	if (ret)
		return ret;

	if (!sens->detected && sens->ops->detect) {
		ret = sens->ops->detect(sens);
		if (ret)
			goto err_pm_runtime_put;

		sens->detected = true;
	}

	ret = sens->ops->enable_streams(sens, sd_state);
	if (ret)
		goto err_pm_runtime_put;

	return 0;

err_pm_runtime_put:
	pm_runtime_put(sd->dev);
	return ret;
}
EXPORT_SYMBOL_GPL(v4l2_sensor_enable_streams);

int v4l2_sensor_disable_streams(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *sd_state,
				u32 pad, u64 streams_mask)
{
	struct v4l2_sensor_data *sens = v4l2_sensor_from_sd(sd);

	if (!(streams_mask & BIT_ULL(0)))
		return 0;

	sens->ops->disable_streams(sens, sd_state);
	pm_runtime_put_autosuspend(sd->dev);

	return 0;
}
EXPORT_SYMBOL_GPL(v4l2_sensor_disable_streams);

int v4l2_sensor_check_hwcfg(struct v4l2_sensor_data *sens,
			    const struct v4l2_sensor_csi_caps *csi_caps)
{
	struct fwnode_handle *ep, *fwnode = dev_fwnode(sens->sd.dev);
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY
	};
	int i, extclk_idx, lanes, ret;
	unsigned long rate;

	/*
	 * Sometimes the fwnode graph is initialized by the bridge driver,
	 * wait for this.
	 */
	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return dev_err_probe(sens->sd.dev, -EPROBE_DEFER,
				     "waiting for fwnode graph endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(sens->sd.dev, ret, "parsing endpoint\n");

	lanes = bus_cfg.bus.mipi_csi2.num_data_lanes;
	if (!(csi_caps->data_lanes_mask & BIT(lanes))) {
		ret = dev_err_probe(sens->sd.dev, -EINVAL,
				    "CSI2 lane-count %d is not supported\n",
				    lanes);
		goto check_hwcfg_error;
	}

	sens->csi_data_lanes = lanes;

	if (sens->flags & V4L2_SENSOR_FL_LEGACY_CLK)
		sens->extclk =
			devm_v4l2_sensor_clk_get_legacy(sens->sd.dev,
							csi_caps->extclk_id,
							false,
							csi_caps->extclk_rate);
	else if (sens->flags & V4L2_SENSOR_FL_FIXED_LEGACY_CLK)
		sens->extclk =
			devm_v4l2_sensor_clk_get_legacy(sens->sd.dev,
							csi_caps->extclk_id,
							true,
							csi_caps->extclk_rate);
	else
		sens->extclk =
			devm_v4l2_sensor_clk_get(sens->sd.dev,
						 csi_caps->extclk_id);

	if (IS_ERR(sens->extclk))
		return dev_err_probe(sens->sd.dev, PTR_ERR(sens->extclk),
				     "getting clock\n");

	rate = clk_get_rate(sens->extclk);
	for (i = 0; i < csi_caps->extclk_rates_count; i++) {
		if (csi_caps->extclk_rates[i] == rate) {
			sens->extclk_rate_index = i;
			break;
		}
	}
	if (i == csi_caps->extclk_rates_count)
		return dev_err_probe(sens->sd.dev, -EINVAL,
				     "external clock %lu is not supported\n",
				     rate);

	ret = v4l2_link_freq_to_bitmap(sens->sd.dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       csi_caps->link_frequencies,
				       csi_caps->link_freq_count,
				       &sens->csi_link_freq_mask);
	if (ret)
		goto check_hwcfg_error;

	/* Filter freq-mask entries by CSI data lane count and extclk rates */
	for_each_set_bit(i, &sens->csi_link_freq_mask, BITS_PER_LONG) {
		if (!(csi_caps->link_freq_lanes_mask[i] & BIT(lanes)))
			sens->csi_link_freq_mask &= ~BIT(i);
		if (!(csi_caps->link_freq_clk_rates_mask[i] & BIT(extclk_idx)))
			sens->csi_link_freq_mask &= ~BIT(i);
	}

	if (!sens->csi_link_freq_mask) {
		ret = dev_err_probe(sens->sd.dev, -EINVAL,
				    "no supported link-freq lane-count combo found\n");
		goto check_hwcfg_error;
	}

check_hwcfg_error:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}
EXPORT_SYMBOL_GPL(v4l2_sensor_check_hwcfg);

static void v4l2_sensor_unregister(void *sens_data)
{
	struct v4l2_sensor_data *sens = sens_data;

	/*
	 * \todo There might still be references elsewhere in the kernel to
	 * sens->sd and its pads. v4l2_subdev-s should be refcounted (out of
	 * scope for the v4l2-sensor framework). Once subdevs are refcounted
	 * the following should be done:
	 * 1. Add a "bool registered" flag to struct v4l2_sensor_data
	 * 2. devm_v4l2_sensor_alloc() should switch to regular kzalloc() +
	 *    devm_add_action_or_reset() and the action should only kfree()
	 *    the v4l2_sensor_data struct if not registered.
	 * 3. devm_v4l2_sensor_register() should set the registered flag
	 *    after a successful v4l2_async_register_subdev_sensor()
	 * 4. A v4l2_subdev release callback should be implemented which
	 *    takes care of the cleanup() calls below + final kfree()
	 * 5. This function should mark the subdev as disconnected / set
	 *    v4l2_subdev.[internal_]ops to NULL
	 * 6. This function should call v4l2_subdev_put() as its final step.
	 */
	v4l2_async_unregister_subdev(&sens->sd);
	v4l2_subdev_cleanup(&sens->sd);
	media_entity_cleanup(&sens->sd.entity);
	pm_runtime_disable(sens->sd.dev);
	if (!pm_runtime_status_suspended(sens->sd.dev)) {
		sens->ops->power_down(sens->sd.dev);
		pm_runtime_set_suspended(sens->sd.dev);
	}
}

int devm_v4l2_sensor_register(struct v4l2_sensor_data *sens)
{
	struct device *dev = sens->sd.dev;
	bool full_power;
	int ret;

	if (!sens->ops || !sens->ops->power_up || !sens->ops->power_down)
		return dev_err_probe(dev, -EINVAL,
				     "mandatory ops are missing\n");

	/* acpi_dev_state_d0() always returns true for non ACPI devices */
	full_power = acpi_dev_state_d0(dev);
	if (full_power) {
		/* Always power the sensor here in case CONFIG_PM is disabled */
		ret = sens->ops->power_up(dev);
		if (ret)
			return dev_err_probe(dev, ret, "powering up sensor\n");

		if (sens->ops->detect) {
			ret = sens->ops->detect(sens);
			if (ret)
				goto error_power_off;

			sens->detected = true;
		}

		pm_runtime_set_active(dev);
	}

	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);

	sens->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sens->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sens->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sens->sd.entity, 1, &sens->pad);
	if (ret) {
		dev_err_probe(dev, ret, "initializing entity pads\n");
		goto error_pm_runtime_disable;
	}

	ret = v4l2_subdev_init_finalize(&sens->sd);
	if (ret)
		goto error_media_entity_cleanup;

	ret = v4l2_async_register_subdev_sensor(&sens->sd);
	if (ret) {
		dev_err_probe(dev, ret, "registering V4L2 subdev\n");
		goto error_v4l2_subdev_cleanup;
	}

	if (!(sens->flags & V4L2_SENSOR_FL_NO_AUTOSUSPEND)) {
		pm_runtime_set_autosuspend_delay(dev, 1000);
		pm_runtime_use_autosuspend(dev);
	}
	pm_runtime_put_autosuspend(dev);

	return devm_add_action_or_reset(dev, v4l2_sensor_unregister, sens);

error_v4l2_subdev_cleanup:
	v4l2_subdev_cleanup(&sens->sd);

error_media_entity_cleanup:
	media_entity_cleanup(&sens->sd.entity);

error_pm_runtime_disable:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);

error_power_off:
	if (full_power) {
		sens->ops->power_down(dev);
		pm_runtime_set_suspended(dev);
	}

	return ret;
}
EXPORT_SYMBOL_GPL(devm_v4l2_sensor_register);

int devm_v4l2_sensor_register_i2c(struct v4l2_sensor_data *sens,
				  struct i2c_client *client,
				  const struct v4l2_subdev_ops *ops,
				  int cci_address_bits)
{
	sens->regmap = devm_cci_regmap_init_i2c(client, cci_address_bits);
	if (IS_ERR(sens->regmap))
		return PTR_ERR(sens->regmap);

	v4l2_i2c_subdev_init(&sens->sd, client, ops);

	return devm_v4l2_sensor_register(sens);
}
EXPORT_SYMBOL_GPL(devm_v4l2_sensor_register_i2c);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Hans de Goede <hansg@kernel.org>");
MODULE_DESCRIPTION("V4L2 sensor driver helpers");
