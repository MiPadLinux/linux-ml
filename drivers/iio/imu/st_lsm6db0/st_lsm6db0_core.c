// SPDX-License-Identifier: GPL-2.0
/*
 * STMicroelectronics LSM6DB0 / iNEMO-A 9-axis sensor-hub IIO driver
 *
 * Pure IIO data layer:
 *   - Uses st_hub_loader (Layer 1) to boot the embedded microcontroller ROM
 *   - Delegates transport and command ABI to st_lsm6db0_proto_ops (Layer 2)
 *   - Exposes unified 9-axis IIO channels (accel, gyro, magn) with per-type
 *     scale, sampling frequency, and mount matrix
 */

#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/iio/iio.h>
#include <linux/misc/st_hub_ramloader.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/property.h>

#include "st_lsm6db0.h"

static const struct iio_mount_matrix *
st_lsm6db0_get_mount_matrix(const struct iio_dev *indio_dev,
			    const struct iio_chan_spec *chan)
{
	struct st_lsm6db0_hub *hub = iio_priv(indio_dev);

	return &hub->orientation;
}

static const struct iio_chan_spec_ext_info st_lsm6db0_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_ALL, st_lsm6db0_get_mount_matrix),
	{ }
};

#define ST_LSM6DB0_AXIS_CHAN(_type, _mod, _axis, _sensor_id, _scan_idx) { \
	.type = (_type), \
	.modified = 1, \
	.channel2 = (_mod), \
	.address = (_axis), \
	.channel = (_sensor_id), \
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW), \
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) | \
				    BIT(IIO_CHAN_INFO_SAMP_FREQ), \
	.info_mask_shared_by_type_available = BIT(IIO_CHAN_INFO_SAMP_FREQ), \
	.scan_index = (_scan_idx), \
	.scan_type = { \
		.sign = 's', \
		.realbits = 16, \
		.storagebits = 16, \
		.endianness = IIO_CPU, \
	}, \
	.ext_info = st_lsm6db0_ext_info, \
}

static int st_lsm6db0_chan_to_sensor(enum iio_chan_type type,
				     enum st_lsm6db0_sensor_id *id)
{
	switch (type) {
	case IIO_ACCEL:
		*id = ST_LSM6DB0_SENSOR_ACCEL;
		return 0;
	case IIO_MAGN:
		*id = ST_LSM6DB0_SENSOR_MAGN;
		return 0;
	case IIO_ANGL_VEL:
		*id = ST_LSM6DB0_SENSOR_GYRO;
		return 0;
	default:
		return -EINVAL;
	}
}

static int st_lsm6db0_read_raw(struct iio_dev *indio_dev,
			       struct iio_chan_spec const *chan,
			       int *val, int *val2, long mask)
{
	struct st_lsm6db0_hub *hub = iio_priv(indio_dev);
	enum st_lsm6db0_sensor_id id;
	struct st_lsm6db0_sensor_info *info;
	s16 xyz[3];
	int err;

	err = st_lsm6db0_chan_to_sensor(chan->type, &id);
	if (err < 0)
		return err;

	info = &hub->sensors[id];
	if (!info->present)
		return -ENODEV;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		if (chan->address >= 3)
			return -EINVAL;
		err = hub->proto->read_xyz(hub, id, xyz);
		if (err < 0)
			return err;
		*val = xyz[chan->address];
		return IIO_VAL_INT;

	case IIO_CHAN_INFO_SCALE:
		*val = info->scale_val;
		*val2 = info->scale_val2;
		return IIO_VAL_INT_PLUS_MICRO;

	case IIO_CHAN_INFO_SAMP_FREQ:
		*val = info->odr_hz;
		return IIO_VAL_INT;

	default:
		return -EINVAL;
	}
}

static int st_lsm6db0_write_raw(struct iio_dev *indio_dev,
				struct iio_chan_spec const *chan,
				int val, int val2, long mask)
{
	struct st_lsm6db0_hub *hub = iio_priv(indio_dev);
	enum st_lsm6db0_sensor_id id;
	int err;

	if (mask != IIO_CHAN_INFO_SAMP_FREQ || val2 != 0 || val <= 0)
		return -EINVAL;

	err = st_lsm6db0_chan_to_sensor(chan->type, &id);
	if (err < 0)
		return err;

	return hub->proto->set_odr(hub, id, (unsigned int)val);
}

static int st_lsm6db0_read_avail(struct iio_dev *indio_dev,
				 struct iio_chan_spec const *chan,
				 const int **vals, int *type, int *length,
				 long mask)
{
	struct st_lsm6db0_hub *hub = iio_priv(indio_dev);
	enum st_lsm6db0_sensor_id id;
	struct st_lsm6db0_sensor_info *info;
	int err;

	if (mask != IIO_CHAN_INFO_SAMP_FREQ)
		return -EINVAL;

	err = st_lsm6db0_chan_to_sensor(chan->type, &id);
	if (err < 0)
		return err;

	info = &hub->sensors[id];
	if (!info->present || !info->odr_avl || !info->odr_count)
		return -ENODEV;

	*vals = info->odr_avl;
	*type = IIO_VAL_INT;
	*length = info->odr_count;
	return IIO_AVAIL_LIST;
}

static const struct iio_info st_lsm6db0_iio_info = {
	.read_raw = st_lsm6db0_read_raw,
	.write_raw = st_lsm6db0_write_raw,
	.read_avail = st_lsm6db0_read_avail,
};

static int st_lsm6db0_build_channels(struct device *dev,
				     struct st_lsm6db0_hub *hub,
				     struct iio_dev *indio_dev)
{
	static const struct {
		enum st_lsm6db0_sensor_id id;
		enum iio_chan_type type;
	} map[] = {
		{ ST_LSM6DB0_SENSOR_ACCEL, IIO_ACCEL },
		{ ST_LSM6DB0_SENSOR_GYRO,  IIO_ANGL_VEL },
		{ ST_LSM6DB0_SENSOR_MAGN,  IIO_MAGN },
	};
	struct iio_chan_spec *chans;
	unsigned int count = 0;
	unsigned int idx = 0;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(map); i++) {
		if (hub->sensors[map[i].id].present)
			count += 3;
	}

	if (!count)
		return -ENODEV;

	chans = devm_kcalloc(dev, count, sizeof(*chans), GFP_KERNEL);
	if (!chans)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(map); i++) {
		static const enum iio_modifier mods[3] = {
			IIO_MOD_X, IIO_MOD_Y, IIO_MOD_Z,
		};
		unsigned int axis;

		if (!hub->sensors[map[i].id].present)
			continue;

		for (axis = 0; axis < 3; axis++) {
			struct iio_chan_spec c = ST_LSM6DB0_AXIS_CHAN(
				map[i].type, mods[axis], axis, map[i].id, idx);
			chans[idx++] = c;
		}
	}

	indio_dev->channels = chans;
	indio_dev->num_channels = idx;
	return 0;
}

static void st_lsm6db0_proto_shutdown_action(void *data)
{
	struct st_lsm6db0_hub *hub = data;

	if (hub->proto && hub->proto->shutdown)
		hub->proto->shutdown(hub);
}

static int st_lsm6db0_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	const struct st_lsm6db0_proto_ops *proto;
	const struct firmware *fw;
	struct iio_dev *indio_dev;
	struct st_lsm6db0_hub *hub;
	char fw_name[64];
	int err;

	proto = device_get_match_data(dev);
	if (!proto)
		proto = &st_lsm6db0_proto_xi_ops;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*hub));
	if (!indio_dev)
		return -ENOMEM;

	hub = iio_priv(indio_dev);
	hub->client = client;
	hub->proto = proto;
	i2c_set_clientdata(client, indio_dev);

	err = iio_read_mount_matrix(dev, &hub->orientation);
	if (err)
		return err;

	hub->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(hub->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(hub->reset_gpio),
				     "failed to get reset GPIO\n");

	hub->wakeup_gpio = devm_gpiod_get_optional(dev, "wakeup", GPIOD_OUT_LOW);
	if (IS_ERR(hub->wakeup_gpio))
		return dev_err_probe(dev, PTR_ERR(hub->wakeup_gpio),
				     "failed to get wakeup GPIO\n");

	/* Layer 1: silicon ROM bootloader reset + Ymodem firmware download */
	err = st_hub_ramloader_reset_and_probe(client, hub->reset_gpio,
					       hub->ram_loader_version);
	if (err < 0)
		return dev_err_probe(dev, err,
				     "failed to detect sensor-hub ROM bootloader\n");

	dev_info(dev, "RAM Loader v%d.%d detected\n",
		 (hub->ram_loader_version[0] & 0xf0) >> 4,
		 hub->ram_loader_version[0] & 0x0f);

	err = st_hub_ramloader_resolve_fw_name(dev, client->name,
					       fw_name, sizeof(fw_name));
	if (err < 0)
		return err;

	err = request_firmware(&fw, fw_name, dev);
	if (err < 0)
		return dev_err_probe(dev, err,
				     "failed to request firmware '%s'\n",
				     fw_name);

	dev_info(dev, "downloading firmware '%s' (%zu bytes)\n",
		 fw_name, fw->size);
	err = st_hub_ramloader_download(client, fw->data, fw->size);
	release_firmware(fw);
	if (err < 0) {
		err = dev_err_probe(dev, err, "firmware download failed\n");
		goto err_hold_reset;
	}

	/* Layer 2: initialize firmware-specific protocol backend */
	err = hub->proto->init(hub);
	if (err < 0)
		goto err_hold_reset;

	err = devm_add_action_or_reset(dev, st_lsm6db0_proto_shutdown_action,
				       hub);
	if (err < 0)
		goto err_hold_reset;

	/* Layer 3: register unified 9-axis IIO device */
	err = st_lsm6db0_build_channels(dev, hub, indio_dev);
	if (err < 0) {
		err = dev_err_probe(dev, err,
				    "no supported 9-axis channels reported\n");
		goto err_hold_reset;
	}

	indio_dev->name = client->name;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->info = &st_lsm6db0_iio_info;

	err = devm_iio_device_register(dev, indio_dev);
	if (err < 0)
		goto err_hold_reset;

	return 0;

err_hold_reset:
	gpiod_set_value_cansleep(hub->reset_gpio, 0);
	return err;
}

static const struct i2c_device_id st_lsm6db0_id_table[] = {
	{ "lsm6db0" },
	{ "lis331eb" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, st_lsm6db0_id_table);

static const struct of_device_id st_lsm6db0_of_match[] = {
	{ .compatible = "xiaomi,mocha-lsm6db0", .data = &st_lsm6db0_proto_xi_ops },
	{ .compatible = "st,lsm6db0", .data = &st_lsm6db0_proto_xi_ops },
	{ .compatible = "st,lis331eb", .data = &st_lsm6db0_proto_xi_ops },
	{ }
};
MODULE_DEVICE_TABLE(of, st_lsm6db0_of_match);

static struct i2c_driver st_lsm6db0_driver = {
	.driver = {
		.name = "st-lsm6db0",
		.of_match_table = st_lsm6db0_of_match,
	},
	.probe = st_lsm6db0_probe,
	.id_table = st_lsm6db0_id_table,
};
module_i2c_driver(st_lsm6db0_driver);

MODULE_IMPORT_NS("ST_HUB_RAMLOADER");
MODULE_DESCRIPTION("STMicroelectronics LSM6DB0 / iNEMO-A 9-axis sensor-hub IIO driver");
MODULE_LICENSE("GPL");
