// SPDX-License-Identifier: GPL-2.0
/*
 * STMicroelectronics sensor-hub RAM Loader driver
 *
 * LIS331EB and LSM6DB0 (iNEMO-A) sensor-hub devices embed a small
 * microcontroller that runs firmware pushed over I2C at every boot via a
 * ROM bootloader (RAM Loader). This driver only implements the RAM Loader
 * stage: it identifies the bootloader, walks it through the reset sequence
 * documented by the vendor, and hands it a firmware image via Ymodem.
 *
 * It intentionally does not implement the sensor-hub application-level
 * protocol (virtual sensor enumeration, DRDY polling, FIFO batching): once
 * the firmware has been loaded and the device has jumped to it, this
 * driver's job is done.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>

#include "st_hub_ymodem.h"

#define ST_HUB_RAMLOADER_FIRMWARE_NAME		"st-sensor-hub.bin"

#define ST_HUB_RAMLOADER_LIS331EB_NAME		"lis331eb"
#define ST_HUB_RAMLOADER_LSM6DB0_NAME		"lsm6db0"

/* Time the reset line is held low before being deasserted. */
#define ST_HUB_RAMLOADER_RESET_LOW_MS		1
/* Settle time for the ROM bootloader to come up after reset. */
#define ST_HUB_RAMLOADER_RESET_TO_BOOTLOADER_MS	100
/* Settle time for the application firmware to start after the jump. */
#define ST_HUB_RAMLOADER_RESET_TO_APPLICATION_MS	200

struct st_hub_ramloader_data {
	struct i2c_client *client;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *wakeup_gpio;

	struct mutex lock;
	u8 ram_loader_version[2];
	bool fw_loaded;
};

static ssize_t ram_loader_version_show(struct device *dev,
					struct device_attribute *attr,
					char *buf)
{
	struct st_hub_ramloader_data *hdata = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&hdata->lock);
	ret = sysfs_emit(buf, "%x - v%d.%d\n",
			  hdata->ram_loader_version[1],
			  (hdata->ram_loader_version[0] & 0xf0) >> 4,
			  hdata->ram_loader_version[0] & 0x0f);
	mutex_unlock(&hdata->lock);

	return ret;
}
static DEVICE_ATTR_RO(ram_loader_version);

static ssize_t firmware_loaded_show(struct device *dev,
				     struct device_attribute *attr,
				     char *buf)
{
	struct st_hub_ramloader_data *hdata = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", hdata->fw_loaded);
}
static DEVICE_ATTR_RO(firmware_loaded);

static struct attribute *st_hub_ramloader_attrs[] = {
	&dev_attr_ram_loader_version.attr,
	&dev_attr_firmware_loaded.attr,
	NULL,
};
ATTRIBUTE_GROUPS(st_hub_ramloader);

/*
 * Only the RAM Loader's own reset sequence is reproduced here; the wakeup
 * GPIO is not toggled during firmware download because the vendor driver
 * only pulses it while the sensor-hub application is already running
 * (e.g. to bring it out of a low-power state before an application-level
 * command), which never happens during this stage.
 */
static void st_hub_ramloader_reset_sequence(struct st_hub_ramloader_data *hdata)
{
	msleep(ST_HUB_RAMLOADER_RESET_LOW_MS);
	gpiod_set_value_cansleep(hdata->reset_gpio, 1);
	msleep(ST_HUB_RAMLOADER_RESET_TO_BOOTLOADER_MS);
}

static void st_hub_ramloader_load_firmware(const struct firmware *fw,
					    void *context)
{
	struct i2c_client *client = context;
	struct st_hub_ramloader_data *hdata = i2c_get_clientdata(client);
	u8 recheck_version[2];
	int err;

	if (!fw) {
		dev_err(&client->dev, "could not get firmware image\n");
		return;
	}

	dev_info(&client->dev, "downloading firmware (%zu bytes)\n", fw->size);

	err = st_hub_send_firmware_ymodem(client, fw->data, fw->size);
	release_firmware(fw);
	if (err < 0) {
		dev_err(&client->dev, "ymodem firmware transfer failed: %d\n",
			err);
		return;
	}

	msleep(ST_HUB_RAMLOADER_RESET_TO_APPLICATION_MS);

	/*
	 * This driver does not implement the sensor-hub application
	 * protocol, so it cannot positively confirm that the application
	 * firmware is now running correctly. It can only check that the
	 * device no longer answers the bootloader's version query, which
	 * is a reasonable (but not conclusive) signal that the jump to the
	 * application succeeded.
	 */
	err = st_hub_read_ramloader_version(client, recheck_version);
	if (err == 0) {
		dev_warn(&client->dev,
			 "device still answers as bootloader after firmware load, jump may have failed\n");
		return;
	}

	mutex_lock(&hdata->lock);
	hdata->fw_loaded = true;
	mutex_unlock(&hdata->lock);

	dev_info(&client->dev, "firmware loaded, application is running\n");
}

static int st_hub_ramloader_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct st_hub_ramloader_data *hdata;
	int err;

	hdata = devm_kzalloc(dev, sizeof(*hdata), GFP_KERNEL);
	if (!hdata)
		return -ENOMEM;

	hdata->client = client;
	mutex_init(&hdata->lock);
	i2c_set_clientdata(client, hdata);

	hdata->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(hdata->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(hdata->reset_gpio),
				      "failed to get reset GPIO\n");

	hdata->wakeup_gpio = devm_gpiod_get(dev, "wakeup", GPIOD_OUT_LOW);
	if (IS_ERR(hdata->wakeup_gpio))
		return dev_err_probe(dev, PTR_ERR(hdata->wakeup_gpio),
				      "failed to get wakeup GPIO\n");

	st_hub_ramloader_reset_sequence(hdata);

	err = st_hub_read_ramloader_version(client, hdata->ram_loader_version);
	if (err < 0)
		return dev_err_probe(dev, err,
				      "failed to read RAM Loader version\n");

	dev_info(dev, "RAM Loader v%d.%d detected\n",
		 (hdata->ram_loader_version[0] & 0xf0) >> 4,
		 hdata->ram_loader_version[0] & 0x0f);

	err = request_firmware_nowait(THIS_MODULE, true,
				       ST_HUB_RAMLOADER_FIRMWARE_NAME, dev,
				       GFP_KERNEL, client,
				       st_hub_ramloader_load_firmware);
	if (err < 0)
		return dev_err_probe(dev, err,
				      "failed to request firmware\n");

	return 0;
}

static const struct i2c_device_id st_hub_ramloader_id_table[] = {
	{ ST_HUB_RAMLOADER_LIS331EB_NAME },
	{ ST_HUB_RAMLOADER_LSM6DB0_NAME },
	{ }
};
MODULE_DEVICE_TABLE(i2c, st_hub_ramloader_id_table);

static const struct of_device_id st_hub_ramloader_of_match[] = {
	{ .compatible = "st," ST_HUB_RAMLOADER_LIS331EB_NAME },
	{ .compatible = "st," ST_HUB_RAMLOADER_LSM6DB0_NAME },
	{ }
};
MODULE_DEVICE_TABLE(of, st_hub_ramloader_of_match);

static struct i2c_driver st_hub_ramloader_driver = {
	.driver = {
		.name = "st-hub-ramloader",
		.of_match_table = st_hub_ramloader_of_match,
		.dev_groups = st_hub_ramloader_groups,
	},
	.probe = st_hub_ramloader_probe,
	.id_table = st_hub_ramloader_id_table,
};
module_i2c_driver(st_hub_ramloader_driver);

MODULE_DESCRIPTION("STMicroelectronics sensor-hub RAM Loader driver");
MODULE_LICENSE("GPL");
