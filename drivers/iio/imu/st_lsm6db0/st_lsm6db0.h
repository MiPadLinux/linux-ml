/* SPDX-License-Identifier: GPL-2.0 */
/*
 * STMicroelectronics LSM6DB0 / iNEMO-A sensor-hub IIO driver internal contract
 *
 * Clean three-layer split:
 *   Layer 1 (st_hub_loader):     Silicon ROM bootloader / Ymodem firmware load
 *   Layer 2 (st_lsm6db0_proto_*): Firmware-specific transport & command ABI
 *   Layer 3 (st_lsm6db0_core):    Pure IIO 9-axis data layer
 */

#ifndef _ST_LSM6DB0_H
#define _ST_LSM6DB0_H

#include <linux/iio/iio.h>
#include <linux/mutex.h>
#include <linux/types.h>
#include <linux/workqueue.h>

struct gpio_desc;
struct i2c_client;
struct st_lsm6db0_hub;

enum st_lsm6db0_sensor_id {
	ST_LSM6DB0_SENSOR_ACCEL = 0,
	ST_LSM6DB0_SENSOR_MAGN,
	ST_LSM6DB0_SENSOR_GYRO,
	ST_LSM6DB0_SENSOR_MAX,
};

struct st_lsm6db0_sensor_info {
	bool present;
	int scale_val;
	int scale_val2;
	const int *odr_avl;
	unsigned int odr_count;
	unsigned int odr_hz;
};

struct st_lsm6db0_proto_ops {
	const char *name;
	int (*init)(struct st_lsm6db0_hub *hub);
	void (*shutdown)(struct st_lsm6db0_hub *hub);
	int (*set_odr)(struct st_lsm6db0_hub *hub,
		       enum st_lsm6db0_sensor_id id, unsigned int hz);
	int (*read_xyz)(struct st_lsm6db0_hub *hub,
			enum st_lsm6db0_sensor_id id, s16 out[3]);
};

struct st_lsm6db0_hub {
	struct i2c_client *client;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *wakeup_gpio;
	struct iio_mount_matrix orientation;

	u8 ram_loader_version[2];
	char fw_version[16];

	const struct st_lsm6db0_proto_ops *proto;
	void *proto_priv;

	struct st_lsm6db0_sensor_info sensors[ST_LSM6DB0_SENSOR_MAX];
};

extern const struct st_lsm6db0_proto_ops st_lsm6db0_proto_xi_ops;

#endif /* _ST_LSM6DB0_H */
