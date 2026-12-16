/* SPDX-License-Identifier: GPL-2.0 */
/*
 * STMicroelectronics sensor-hub ROM RAM Loader library interface
 *
 * Silicon-level firmware download helper for ST iNEMO-A sensor hubs
 * (LIS331EB, LSM6DB0). Strictly limited to reset, ROM bootloader detection,
 * and Ymodem firmware transfer; carries no knowledge of application-level
 * sensor protocols.
 */

#ifndef _LINUX_MISC_ST_HUB_RAMLOADER_H
#define _LINUX_MISC_ST_HUB_RAMLOADER_H

#include <linux/types.h>

struct device;
struct gpio_desc;
struct i2c_client;

int st_hub_ramloader_resolve_fw_name(struct device *dev,
				     const char *fallback_base,
				     char *buf, size_t len);

int st_hub_ramloader_read_version(struct i2c_client *client, u8 version[2]);

int st_hub_ramloader_reset_and_probe(struct i2c_client *client,
				     struct gpio_desc *reset_gpio,
				     u8 version[2]);

int st_hub_ramloader_download(struct i2c_client *client,
			      const u8 *data, size_t size);

#endif /* _LINUX_MISC_ST_HUB_RAMLOADER_H */
