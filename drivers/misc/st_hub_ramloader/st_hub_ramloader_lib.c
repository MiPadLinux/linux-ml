// SPDX-License-Identifier: GPL-2.0
/*
 * STMicroelectronics sensor-hub ROM RAM Loader library
 *
 * Handles the silicon-fixed ROM bootloader stage of ST iNEMO-A sensor hubs
 * (LIS331EB, LSM6DB0): reset sequencing, bootloader version query, firmware
 * filename resolution, and Ymodem transfer into SRAM.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/misc/st_hub_ramloader.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/string.h>

#include "st_hub_ymodem.h"

#define ST_HUB_RAMLOADER_NS			"ST_HUB_RAMLOADER"

/* Time the reset line is held low before being deasserted. */
#define ST_HUB_RAMLOADER_RESET_LOW_MS		1
/* Settle time for the ROM bootloader to come up after reset. */
#define ST_HUB_RAMLOADER_RESET_TO_BOOTLOADER_MS	100
/* Settle time for the application firmware to start after the jump. */
#define ST_HUB_RAMLOADER_RESET_TO_APP_MS	200

int st_hub_ramloader_resolve_fw_name(struct device *dev,
				     const char *fallback_base,
				     char *buf, size_t len)
{
	const char *dt_fw_name;
	int ret;

	if (!device_property_read_string(dev, "firmware-name", &dt_fw_name) &&
	    dt_fw_name[0] != '\0') {
		ret = strscpy(buf, dt_fw_name, len);
		return ret < 0 ? ret : 0;
	}

	ret = snprintf(buf, len, "%s.bin", fallback_base);
	if (ret < 0 || (size_t)ret >= len)
		return -ENAMETOOLONG;

	return 0;
}
EXPORT_SYMBOL_NS_GPL(st_hub_ramloader_resolve_fw_name, ST_HUB_RAMLOADER_NS);

int st_hub_ramloader_read_version(struct i2c_client *client, u8 version[2])
{
	return st_hub_read_ramloader_version(client, version);
}
EXPORT_SYMBOL_NS_GPL(st_hub_ramloader_read_version, ST_HUB_RAMLOADER_NS);

int st_hub_ramloader_reset_and_probe(struct i2c_client *client,
				     struct gpio_desc *reset_gpio,
				     u8 version[2])
{
	gpiod_set_value_cansleep(reset_gpio, 0);
	msleep(ST_HUB_RAMLOADER_RESET_LOW_MS);
	gpiod_set_value_cansleep(reset_gpio, 1);
	msleep(ST_HUB_RAMLOADER_RESET_TO_BOOTLOADER_MS);

	return st_hub_read_ramloader_version(client, version);
}
EXPORT_SYMBOL_NS_GPL(st_hub_ramloader_reset_and_probe, ST_HUB_RAMLOADER_NS);

int st_hub_ramloader_download(struct i2c_client *client,
			      const u8 *data, size_t size)
{
	int err;

	err = st_hub_send_firmware_ymodem(client, data, size);
	if (err < 0)
		return err;

	msleep(ST_HUB_RAMLOADER_RESET_TO_APP_MS);
	return 0;
}
EXPORT_SYMBOL_NS_GPL(st_hub_ramloader_download, ST_HUB_RAMLOADER_NS);

MODULE_DESCRIPTION("STMicroelectronics sensor-hub ROM RAM Loader library");
MODULE_LICENSE("GPL");
