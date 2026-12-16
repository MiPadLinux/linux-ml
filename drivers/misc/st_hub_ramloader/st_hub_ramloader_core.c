// SPDX-License-Identifier: GPL-2.0
/*
 * STMicroelectronics sensor-hub standalone RAM Loader driver
 *
 * Minimal I2C driver that only runs the ROM bootloader stage via
 * st_hub_loader without implementing any sensor-hub application protocol.
 */

#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/misc/st_hub_ramloader.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>

#define ST_HUB_RAMLOADER_LIS331EB_NAME		"lis331eb"
#define ST_HUB_RAMLOADER_LSM6DB0_NAME		"lsm6db0"

struct st_hub_ramloader_data {
	struct i2c_client *client;
	struct gpio_desc *reset_gpio;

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

static void st_hub_ramloader_load_firmware(const struct firmware *fw,
					    void *context)
{
	struct i2c_client *client = context;
	struct st_hub_ramloader_data *hdata = i2c_get_clientdata(client);
	int err;

	if (!fw) {
		dev_err(&client->dev, "could not get firmware image\n");
		return;
	}

	dev_info(&client->dev, "downloading firmware (%zu bytes)\n", fw->size);

	err = st_hub_ramloader_download(client, fw->data, fw->size);
	release_firmware(fw);
	if (err < 0) {
		dev_err(&client->dev, "firmware download failed: %d\n", err);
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
	char fw_name[64];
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

	err = st_hub_ramloader_reset_and_probe(client, hdata->reset_gpio,
					       hdata->ram_loader_version);
	if (err < 0)
		return dev_err_probe(dev, err,
				      "failed to read RAM Loader version\n");

	dev_info(dev, "RAM Loader v%d.%d detected\n",
		 (hdata->ram_loader_version[0] & 0xf0) >> 4,
		 hdata->ram_loader_version[0] & 0x0f);

	err = st_hub_ramloader_resolve_fw_name(dev, client->name,
					       fw_name, sizeof(fw_name));
	if (err < 0)
		return err;

	err = request_firmware_nowait(THIS_MODULE, true, fw_name, dev,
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

MODULE_IMPORT_NS("ST_HUB_RAMLOADER");
MODULE_DESCRIPTION("STMicroelectronics sensor-hub standalone RAM Loader driver");
MODULE_LICENSE("GPL");
