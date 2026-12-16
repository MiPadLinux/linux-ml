// SPDX-License-Identifier: GPL-2.0
/*
 * STMicroelectronics LSM6DB0 sensor-hub protocol backend: ST/Xiaomi XI1.x ABI
 *
 * Implements the Cortex-M0 firmware command protocol observed on Xiaomi Mi Pad 1
 * (XI1.6.0) and compatible ST sensor-hub firmware builds:
 *   - Wakeup GPIO toggling (10 ms low hold, 20 ms wakeup settle)
 *   - I2C command framing ([0x00, cmd...] and [0x80] + read)
 *   - WAI / firmware version / GLOBAL_LIST / SINGLE_SENSITIVITY discovery
 *   - Cached on-demand sample reads with automatic idle power-down
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "st_lsm6db0.h"

/* XI1.x command opcodes */
#define XI_CMD_GLOBAL_WAI		0x00
#define XI_CMD_GLOBAL_LIST		0x01
#define XI_CMD_GLOBAL_FW_VERSION	0x06
#define XI_CMD_SINGLE_ENABLE		0x40
#define XI_CMD_SINGLE_DISABLE		0x41
#define XI_CMD_SINGLE_SENSITIVITY	0x42
#define XI_CMD_SINGLE_SAMPL_FREQ	0x43
#define XI_CMD_SINGLE_READ		0x46

/* Known WAI values for ST sensor-hub firmware */
#define XI_WAI_LIS331EB			0x77
#define XI_WAI_LSM6DB0			0x78

/* Firmware sensor indices */
#define XI_IDX_ACCEL			0
#define XI_IDX_MAGN			1
#define XI_IDX_GYRO			2

/* Wakeup GPIO timings required by the M0 firmware */
#define XI_WAKEUP_LOW_HOLD_MS		10
#define XI_WAKEUP_SETTLE_MS		20

/* Auto-disable sensor after this period of read inactivity */
#define XI_IDLE_DISABLE_MS		2000

#define XI_MAX_CMD_LEN			8
#define XI_MAX_RX_LEN			16

static const int xi_odr_accel_magn[] = { 5, 15, 50, 100 };
static const int xi_odr_gyro[] = { 5, 15, 50, 200 };

struct xi_sensor_state {
	u8 hw_index;
	size_t payload_len;
	unsigned int cold_settle_min_ms;
	bool enabled;
	bool cache_valid;
	s16 cache_xyz[3];
	unsigned long cache_jiffies;
	unsigned long last_access_jiffies;
	struct delayed_work idle_work;
	struct st_lsm6db0_hub *hub;
	enum st_lsm6db0_sensor_id id;
};

struct xi_proto_priv {
	struct mutex bus_lock;
	struct mutex state_lock;
	unsigned long last_wake_drop_jiffies;
	struct xi_sensor_state ch[ST_LSM6DB0_SENSOR_MAX];
};

static void xi_wakeup_acquire(struct st_lsm6db0_hub *hub,
			      struct xi_proto_priv *priv)
{
	if (!hub->wakeup_gpio)
		return;

	if (time_before(jiffies,
			priv->last_wake_drop_jiffies +
			msecs_to_jiffies(XI_WAKEUP_LOW_HOLD_MS)))
		msleep(XI_WAKEUP_LOW_HOLD_MS);

	gpiod_set_value_cansleep(hub->wakeup_gpio, 1);
	msleep(XI_WAKEUP_SETTLE_MS);
}

static void xi_wakeup_release(struct st_lsm6db0_hub *hub,
			      struct xi_proto_priv *priv)
{
	if (!hub->wakeup_gpio)
		return;

	gpiod_set_value_cansleep(hub->wakeup_gpio, 0);
	priv->last_wake_drop_jiffies = jiffies;
}

static int xi_send(struct st_lsm6db0_hub *hub, const u8 *cmd, size_t cmd_len)
{
	struct xi_proto_priv *priv = hub->proto_priv;
	struct i2c_client *client = hub->client;
	u8 tx[XI_MAX_CMD_LEN + 1];
	struct i2c_msg msg;
	int ret;

	if (cmd_len == 0 || cmd_len > XI_MAX_CMD_LEN)
		return -EINVAL;

	tx[0] = 0x00;
	memcpy(&tx[1], cmd, cmd_len);

	msg.addr = client->addr;
	msg.flags = client->flags;
	msg.len = cmd_len + 1;
	msg.buf = tx;

	mutex_lock(&priv->bus_lock);
	xi_wakeup_acquire(hub, priv);
	ret = i2c_transfer(client->adapter, &msg, 1);
	xi_wakeup_release(hub, priv);
	mutex_unlock(&priv->bus_lock);

	if (ret < 0)
		return ret;
	return ret == 1 ? 0 : -EIO;
}

static int xi_send_recv(struct st_lsm6db0_hub *hub,
			const u8 *cmd, size_t cmd_len,
			u8 *out, size_t out_len)
{
	struct xi_proto_priv *priv = hub->proto_priv;
	struct i2c_client *client = hub->client;
	u8 tx[XI_MAX_CMD_LEN + 1];
	u8 rx[XI_MAX_RX_LEN + 1];
	u8 dummy = 0x80;
	size_t recv_len;
	struct i2c_msg msg_cmd;
	struct i2c_msg msg_rx[2];
	int ret;

	if (cmd_len == 0 || cmd_len > XI_MAX_CMD_LEN ||
	    out_len == 0 || out_len > XI_MAX_RX_LEN)
		return -EINVAL;

	tx[0] = 0x00;
	memcpy(&tx[1], cmd, cmd_len);

	/*
	 * Firmware quirk: 1-byte reads must clock 2 bytes from the slave
	 * while keeping only the first byte.
	 */
	recv_len = out_len == 1 ? 2 : out_len;

	msg_cmd.addr = client->addr;
	msg_cmd.flags = client->flags;
	msg_cmd.len = cmd_len + 1;
	msg_cmd.buf = tx;

	msg_rx[0].addr = client->addr;
	msg_rx[0].flags = client->flags;
	msg_rx[0].len = 1;
	msg_rx[0].buf = &dummy;

	msg_rx[1].addr = client->addr;
	msg_rx[1].flags = client->flags | I2C_M_RD;
	msg_rx[1].len = recv_len;
	msg_rx[1].buf = rx;

	mutex_lock(&priv->bus_lock);
	xi_wakeup_acquire(hub, priv);

	ret = i2c_transfer(client->adapter, &msg_cmd, 1);
	if (ret == 1)
		ret = i2c_transfer(client->adapter, msg_rx, 2);
	else if (ret >= 0)
		ret = -EIO;

	xi_wakeup_release(hub, priv);
	mutex_unlock(&priv->bus_lock);

	if (ret < 0)
		return ret;
	if (ret != 2)
		return -EIO;

	memcpy(out, rx, out_len);
	return 0;
}

static int xi_hw_set_enable(struct st_lsm6db0_hub *hub, u8 hw_idx, bool en)
{
	u8 cmd[2] = {
		en ? XI_CMD_SINGLE_ENABLE : XI_CMD_SINGLE_DISABLE,
		hw_idx,
	};

	return xi_send(hub, cmd, sizeof(cmd));
}

static int xi_hw_set_odr(struct st_lsm6db0_hub *hub, u8 hw_idx, unsigned int hz)
{
	u16 pollrate_ms;
	u8 cmd[4];

	if (!hz)
		return -EINVAL;

	pollrate_ms = (u16)(1000U / hz);
	cmd[0] = XI_CMD_SINGLE_SAMPL_FREQ;
	cmd[1] = hw_idx;
	cmd[2] = pollrate_ms & 0xff;
	cmd[3] = (pollrate_ms >> 8) & 0xff;

	return xi_send(hub, cmd, sizeof(cmd));
}

static void xi_idle_disable_work(struct work_struct *work)
{
	struct xi_sensor_state *st =
		container_of(work, struct xi_sensor_state, idle_work.work);
	struct st_lsm6db0_hub *hub = st->hub;
	struct xi_proto_priv *priv = hub->proto_priv;

	mutex_lock(&priv->state_lock);
	if (st->enabled &&
	    time_after_eq(jiffies,
			  st->last_access_jiffies +
			  msecs_to_jiffies(XI_IDLE_DISABLE_MS))) {
		if (xi_hw_set_enable(hub, st->hw_index, false) == 0) {
			st->enabled = false;
			st->cache_valid = false;
		}
	}
	mutex_unlock(&priv->state_lock);
}

static int xi_proto_init(struct st_lsm6db0_hub *hub)
{
	struct device *dev = &hub->client->dev;
	struct xi_proto_priv *priv;
	u8 cmd[2], data[5];
	u8 wai = 0;
	u32 slist;
	int err, i;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	mutex_init(&priv->bus_lock);
	mutex_init(&priv->state_lock);
	priv->last_wake_drop_jiffies = jiffies - msecs_to_jiffies(XI_WAKEUP_LOW_HOLD_MS);
	hub->proto_priv = priv;

	/* Verify firmware Who-Am-I */
	cmd[0] = XI_CMD_GLOBAL_WAI;
	err = xi_send_recv(hub, cmd, 1, &wai, 1);
	if (err < 0)
		return dev_err_probe(dev, err, "failed to read hub WAI\n");

	if (wai != XI_WAI_LSM6DB0 && wai != XI_WAI_LIS331EB) {
		dev_err(dev, "unsupported sensor-hub WAI 0x%02x\n", wai);
		return -ENODEV;
	}

	/* Read firmware version string */
	cmd[0] = XI_CMD_GLOBAL_FW_VERSION;
	err = xi_send_recv(hub, cmd, 1, data, 5);
	if (err < 0)
		return dev_err_probe(dev, err, "failed to read firmware version\n");

	snprintf(hub->fw_version, sizeof(hub->fw_version), "%c%c%u.%u.%u",
		 data[0], data[1], data[2], data[3], data[4]);

	/* Read supported sensor bitmask */
	cmd[0] = XI_CMD_GLOBAL_LIST;
	err = xi_send_recv(hub, cmd, 1, data, 4);
	if (err < 0)
		return dev_err_probe(dev, err, "failed to read sensor list\n");

	slist = get_unaligned_le32(data);
	dev_info(dev, "WAI=0x%02x fw=%s sensors_mask=0x%04x\n",
		 wai, hub->fw_version, slist);

	/* Static descriptors for the 9-axis sensors */
	priv->ch[ST_LSM6DB0_SENSOR_ACCEL].hw_index = XI_IDX_ACCEL;
	priv->ch[ST_LSM6DB0_SENSOR_ACCEL].payload_len = 6;
	priv->ch[ST_LSM6DB0_SENSOR_ACCEL].cold_settle_min_ms = 80;
	hub->sensors[ST_LSM6DB0_SENSOR_ACCEL].odr_avl = xi_odr_accel_magn;
	hub->sensors[ST_LSM6DB0_SENSOR_ACCEL].odr_count = ARRAY_SIZE(xi_odr_accel_magn);
	hub->sensors[ST_LSM6DB0_SENSOR_ACCEL].odr_hz = 50;

	priv->ch[ST_LSM6DB0_SENSOR_MAGN].hw_index = XI_IDX_MAGN;
	priv->ch[ST_LSM6DB0_SENSOR_MAGN].payload_len = 7; /* 3x s16 + 1B accuracy */
	priv->ch[ST_LSM6DB0_SENSOR_MAGN].cold_settle_min_ms = 150;
	hub->sensors[ST_LSM6DB0_SENSOR_MAGN].odr_avl = xi_odr_accel_magn;
	hub->sensors[ST_LSM6DB0_SENSOR_MAGN].odr_count = ARRAY_SIZE(xi_odr_accel_magn);
	hub->sensors[ST_LSM6DB0_SENSOR_MAGN].odr_hz = 50;

	priv->ch[ST_LSM6DB0_SENSOR_GYRO].hw_index = XI_IDX_GYRO;
	priv->ch[ST_LSM6DB0_SENSOR_GYRO].payload_len = 6;
	priv->ch[ST_LSM6DB0_SENSOR_GYRO].cold_settle_min_ms = 80;
	hub->sensors[ST_LSM6DB0_SENSOR_GYRO].odr_avl = xi_odr_gyro;
	hub->sensors[ST_LSM6DB0_SENSOR_GYRO].odr_count = ARRAY_SIZE(xi_odr_gyro);
	hub->sensors[ST_LSM6DB0_SENSOR_GYRO].odr_hz = 50;

	for (i = 0; i < ST_LSM6DB0_SENSOR_MAX; i++) {
		struct xi_sensor_state *st = &priv->ch[i];
		struct st_lsm6db0_sensor_info *info = &hub->sensors[i];
		u32 gain;

		st->hub = hub;
		st->id = i;
		INIT_DELAYED_WORK(&st->idle_work, xi_idle_disable_work);

		if (!(slist & BIT(st->hw_index)))
			continue;

		cmd[0] = XI_CMD_SINGLE_SENSITIVITY;
		cmd[1] = st->hw_index;
		err = xi_send_recv(hub, cmd, 2, data, 4);
		if (err < 0)
			return dev_err_probe(dev, err,
					     "failed to read sensitivity for idx %u\n",
					     st->hw_index);

		gain = get_unaligned_le32(data);
		info->present = true;
		info->scale_val = 0;
		info->scale_val2 = gain;

		err = xi_hw_set_odr(hub, st->hw_index, info->odr_hz);
		if (err < 0)
			dev_warn(dev, "failed to set initial ODR for idx %u: %d\n",
				 st->hw_index, err);

		dev_info(dev, "sensor[%u] ready: gain=%u micro, odr=%u Hz\n",
			 st->hw_index, gain, info->odr_hz);
	}

	return 0;
}

static void xi_proto_shutdown(struct st_lsm6db0_hub *hub)
{
	struct xi_proto_priv *priv = hub->proto_priv;
	int i;

	if (!priv)
		return;

	for (i = 0; i < ST_LSM6DB0_SENSOR_MAX; i++) {
		struct xi_sensor_state *st = &priv->ch[i];

		cancel_delayed_work_sync(&st->idle_work);
		mutex_lock(&priv->state_lock);
		if (st->enabled) {
			xi_hw_set_enable(hub, st->hw_index, false);
			st->enabled = false;
		}
		mutex_unlock(&priv->state_lock);
	}
}

static int xi_proto_set_odr(struct st_lsm6db0_hub *hub,
			    enum st_lsm6db0_sensor_id id, unsigned int hz)
{
	struct xi_proto_priv *priv = hub->proto_priv;
	struct st_lsm6db0_sensor_info *info = &hub->sensors[id];
	struct xi_sensor_state *st = &priv->ch[id];
	unsigned int i;
	int err;

	if (!info->present)
		return -ENODEV;

	for (i = 0; i < info->odr_count; i++) {
		if ((unsigned int)info->odr_avl[i] == hz)
			break;
	}
	if (i == info->odr_count)
		return -EINVAL;

	mutex_lock(&priv->state_lock);
	err = xi_hw_set_odr(hub, st->hw_index, hz);
	if (err == 0) {
		info->odr_hz = hz;
		st->cache_valid = false;
	}
	mutex_unlock(&priv->state_lock);

	return err;
}

static int xi_proto_read_xyz(struct st_lsm6db0_hub *hub,
			     enum st_lsm6db0_sensor_id id, s16 out[3])
{
	struct xi_proto_priv *priv = hub->proto_priv;
	struct st_lsm6db0_sensor_info *info = &hub->sensors[id];
	struct xi_sensor_state *st = &priv->ch[id];
	unsigned int period_ms, settle_ms;
	u8 cmd[2], raw[8];
	int err = 0;

	if (!info->present)
		return -ENODEV;

	period_ms = info->odr_hz ? (1000U / info->odr_hz) : 20U;

	mutex_lock(&priv->state_lock);

	/*
	 * Serve rapid X/Y/Z sysfs sweeps (such as iio-sensor-proxy) from a
	 * single fresh sample within one ODR period.
	 */
	if (st->enabled && st->cache_valid &&
	    time_before(jiffies,
			st->cache_jiffies + msecs_to_jiffies(period_ms))) {
		memcpy(out, st->cache_xyz, sizeof(st->cache_xyz));
		st->last_access_jiffies = jiffies;
		mod_delayed_work(system_wq, &st->idle_work,
				 msecs_to_jiffies(XI_IDLE_DISABLE_MS));
		mutex_unlock(&priv->state_lock);
		return 0;
	}

	bool cold_start = false;

	if (!st->enabled) {
		err = xi_hw_set_enable(hub, st->hw_index, true);
		if (err < 0)
			goto out_unlock;
		st->enabled = true;
		cold_start = true;

		settle_ms = max(2U * period_ms, st->cold_settle_min_ms);
		msleep(settle_ms);
	}

	cmd[0] = XI_CMD_SINGLE_READ;
	cmd[1] = st->hw_index;
	err = xi_send_recv(hub, cmd, 2, raw, st->payload_len);
	if (err < 0)
		goto out_unlock;

	st->cache_xyz[0] = (s16)get_unaligned_le16(&raw[0]);
	st->cache_xyz[1] = (s16)get_unaligned_le16(&raw[2]);
	st->cache_xyz[2] = (s16)get_unaligned_le16(&raw[4]);

	/* Retry once on cold start if the M0 hub has not latched its first frame yet */
	if (cold_start && !st->cache_xyz[0] && !st->cache_xyz[1] && !st->cache_xyz[2]) {
		msleep(50);
		err = xi_send_recv(hub, cmd, 2, raw, st->payload_len);
		if (err < 0)
			goto out_unlock;
		st->cache_xyz[0] = (s16)get_unaligned_le16(&raw[0]);
		st->cache_xyz[1] = (s16)get_unaligned_le16(&raw[2]);
		st->cache_xyz[2] = (s16)get_unaligned_le16(&raw[4]);
	}
	st->cache_valid = true;
	st->cache_jiffies = jiffies;
	st->last_access_jiffies = jiffies;

	memcpy(out, st->cache_xyz, sizeof(st->cache_xyz));
	mod_delayed_work(system_wq, &st->idle_work,
			 msecs_to_jiffies(XI_IDLE_DISABLE_MS));

out_unlock:
	mutex_unlock(&priv->state_lock);
	return err;
}

const struct st_lsm6db0_proto_ops st_lsm6db0_proto_xi_ops = {
	.name = "st-xi1",
	.init = xi_proto_init,
	.shutdown = xi_proto_shutdown,
	.set_odr = xi_proto_set_odr,
	.read_xyz = xi_proto_read_xyz,
};
