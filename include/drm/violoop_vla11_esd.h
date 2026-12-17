/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __DRM_VIOLOOP_VLA11_ESD_H__
#define __DRM_VIOLOOP_VLA11_ESD_H__

#include <linux/i2c.h>
#include <linux/of.h>
#include <drm/drm_mipi_dsi.h>

/* Diagnostic history and routine messages only. Recovery is independent. */
#ifndef VLA11_ESD_DEBUG
#define VLA11_ESD_DEBUG 0
#endif

enum vla11_esd_profile {
	VLA11_ESD_NONE,
	VLA11_ESD_FPT,
	VLA11_ESD_JN,
};

/*
 * U-Boot also labels a failed or inconclusive ADC sample as FPT. Check
 * the original ADC cell as well as the selected device and its driver.
 * Never infer a panel from resolution or the generic simple-panel binding.
 */
static inline enum vla11_esd_profile
violoop_vla11_esd_profile(struct mipi_dsi_device *dsi)
{
	static const struct {
		enum vla11_esd_profile id;
		const char *name, *compatible, *driver;
		u32 low, high;
	} panels[] = {
		{ VLA11_ESD_FPT, "fpt-ttcm03921235", "simple-panel-dsi",
		  "panel-simple-dsi", 0, 450 },
		{ VLA11_ESD_JN, "jujing-jn3929595a", "jujing,jn3929595a",
		  "panel-jujing-jn3929595a", 950, 4095 },
	};
	struct device_node *np = dsi->dev.of_node;
	struct device_node *chosen;
	enum vla11_esd_profile result = VLA11_ESD_NONE;
	const char *name;
	u32 raw;
	unsigned int i;

	if (!of_machine_is_compatible("violoop,rk3576-vla11") ||
	    !of_machine_is_compatible("rockchip,rk3576") ||
	    !of_device_is_available(np) || !dsi->dev.driver || dsi->channel ||
	    of_property_count_strings(np, "compatible") != 1 ||
	    !of_property_read_bool(np, "violoop,esd-status-check") ||
	    !of_property_read_bool(np, "violoop,esd-auto-recover"))
		return VLA11_ESD_NONE;

	chosen = of_find_node_by_path("/chosen");
	if (!chosen)
		return VLA11_ESD_NONE;
	if (of_property_count_u32_elems(chosen, "violoop,lcd-id-raw") != 1 ||
	    of_property_read_u32(chosen, "violoop,lcd-id-raw", &raw) ||
	    of_property_count_strings(chosen, "violoop,lcd-panel") != 1 ||
	    of_property_read_string(chosen, "violoop,lcd-panel", &name))
		goto out;

	for (i = 0; i < ARRAY_SIZE(panels); i++) {
		if (raw >= panels[i].low && raw <= panels[i].high &&
		    !strcmp(name, panels[i].name) &&
		    of_device_is_compatible(np, panels[i].compatible) &&
		    !strcmp(dsi->dev.driver->name, panels[i].driver)) {
			result = panels[i].id;
			break;
		}
	}
out:
	of_node_put(chosen);
	return result;
}

/*
 * A high board ID is possible even with an open connector. Wait for the
 * matching, successfully probed touch controller on this panel's phandle.
 * Do not lock a device undergoing probe/removal from the DRM commit path.
 */
static inline bool vla11_esd_touch_bound(struct device_node *panel,
					  enum vla11_esd_profile profile)
{
#if IS_REACHABLE(CONFIG_I2C) && IS_ENABLED(CONFIG_OF)
	struct device_node *np, *peer;
	struct i2c_client *client;
	const char *compatible;
	bool found;

	switch (profile) {
	case VLA11_ESD_FPT:
		compatible = "focaltech,ft3519";
		break;
	case VLA11_ESD_JN:
		compatible = "hyn,cst3640";
		break;
	default:
		return false;
	}

	for_each_compatible_node(np, NULL, compatible) {
		if (!of_device_is_available(np))
			continue;
		peer = of_parse_phandle(np, "panel", 0);
		if (!peer)
			continue;
		found = peer == panel;
		of_node_put(peer);
		if (!found)
			continue;
		client = of_find_i2c_device_by_node(np);
		if (!client)
			continue;
		found = false;
		if (device_trylock(&client->dev)) {
			found = client->dev.driver != NULL;
			device_unlock(&client->dev);
		}
		put_device(&client->dev);
		if (found) {
			of_node_put(np);
			return true;
		}
	}
#endif
	return false;
}

/* 05 clears on read. Use only the last byte of the same completed sample. */
static inline bool vla11_esd_healthy(u8 power, u8 signal, u8 diagnostic,
				     u8 errors)
{
	return power == 0x9c && !(signal & 0x01) && !(diagnostic & 0x73) &&
	       !errors;
}

struct drm_panel;

#if IS_REACHABLE(CONFIG_DRM_PANEL_JUJING_JN3929595A)
int jn3929595a_esd_sample(struct drm_panel *panel, u32 *power_seq, u8 *data);
int jn3929595a_esd_begin(struct drm_panel *panel, u32 power_seq);
void jn3929595a_esd_end(struct drm_panel *panel);
#else
static inline int jn3929595a_esd_sample(struct drm_panel *panel, u32 *seq, u8 *data)
{
	return -ENODEV;
}

static inline int jn3929595a_esd_begin(struct drm_panel *panel, u32 seq)
{
	return -ENODEV;
}

static inline void jn3929595a_esd_end(struct drm_panel *panel) {}
#endif

#endif
