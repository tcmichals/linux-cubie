/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Copyright 2020-2022 Bootlin
 * Author: Paul Kocialkowski <paul.kocialkowski@bootlin.com>
 */

#ifndef _SUN6I_MIPI_CSI2_H_
#define _SUN6I_MIPI_CSI2_H_

#include <linux/interrupt.h>
#include <linux/phy/phy.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/spinlock.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define SUN6I_MIPI_CSI2_NAME	"sun6i-mipi-csi2"

enum sun6i_mipi_csi2_pad {
	SUN6I_MIPI_CSI2_PAD_SINK	= 0,
	SUN6I_MIPI_CSI2_PAD_SOURCE	= 1,
	SUN6I_MIPI_CSI2_PAD_COUNT	= 2,
};

struct sun6i_mipi_csi2_device;

#define SUN6I_MIPI_CSI2_NUM_ERRORS	8

struct sun6i_mipi_csi2_variant {
	irq_handler_t	irq_handler;
	int     (*configure)(struct sun6i_mipi_csi2_device *csi2_dev);
	void    (*enable)(struct sun6i_mipi_csi2_device *csi2_dev);
	void    (*disable)(struct sun6i_mipi_csi2_device *csi2_dev);
	unsigned long   mod_rate;
	bool    has_bus_clock;
	bool    has_mod_clock;
	bool    has_reset;
	bool    source_stream_last;
};

struct sun6i_mipi_csi2_format {
	u32	mbus_code;
	u8	data_type;
	u32	bpp;
};

struct sun6i_mipi_csi2_bridge {
	struct v4l2_subdev		subdev;
	struct media_pad		pads[SUN6I_MIPI_CSI2_PAD_COUNT];
	struct v4l2_fwnode_endpoint	endpoint;
	struct v4l2_async_notifier	notifier;
	struct v4l2_mbus_framefmt	mbus_format;
	struct mutex			lock; /* Mbus format lock. */

	struct v4l2_subdev		*source_subdev;
};

struct sun6i_mipi_csi2_device {
	struct device			*dev;
	const struct sun6i_mipi_csi2_variant *variant;

	struct regmap			*regmap;
	struct clk			*clock_mod;
	struct reset_control		*reset;
	struct phy			*dphy;

	struct sun6i_mipi_csi2_bridge	bridge;

	/* Error interrupt (A523/A733), shared by the combo ports */
	int				irq;
	spinlock_t			irq_lock; /* irq_active and counters */
	bool				irq_active;
	unsigned long			errors[SUN6I_MIPI_CSI2_NUM_ERRORS];
	struct dentry			*debugfs_dir;
};

#endif
