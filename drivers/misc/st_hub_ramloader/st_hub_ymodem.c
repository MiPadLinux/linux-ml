// SPDX-License-Identifier: GPL-2.0
/*
 * STMicroelectronics sensor-hub RAM Loader Ymodem protocol
 *
 * The sensor-hub exposes a ROM bootloader over I2C that accepts firmware
 * images via a Ymodem-like transfer. Every byte of the protocol (including
 * the non-standard 'X'/'N' control characters and the fixed inter-packet
 * delay) mirrors what the bootloader's counterpart on the sensor-hub side
 * expects; this is not a generic Ymodem implementation.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "st_hub_ymodem.h"

#define ST_HUB_YMODEM_MAX_PACKET_SIZE \
	(ST_HUB_YMODEM_PACKET_1K_SIZE + ST_HUB_YMODEM_PACKET_HEADER + 2)

static int st_hub_i2c_read_byte(struct i2c_client *client, u8 *data)
{
	int err;

	err = i2c_master_recv(client, data, 1);
	if (err < 0) {
		dev_err(&client->dev, "failed to read byte: %d\n", err);
		return err;
	}

	return 0;
}

static int st_hub_i2c_write(struct i2c_client *client, const u8 *data, u8 len)
{
	int err;

	err = i2c_master_send(client, data, len);
	if (err < 0) {
		dev_err(&client->dev, "failed to write %u bytes: %d\n",
			len, err);
		return err;
	}

	return 0;
}

static int st_hub_i2c_write_byte(struct i2c_client *client, u8 byte)
{
	return st_hub_i2c_write(client, &byte, 1);
}

static u16 st_hub_ymodem_update_crc16(u16 crc_in, u8 byte)
{
	u32 crc = crc_in;
	u32 in = byte | 0x100;

	do {
		crc <<= 1;
		in <<= 1;

		if (in & 0x100)
			++crc;

		if (crc & 0x10000)
			crc ^= 0x1021;
	} while (!(in & 0x10000));

	return crc & 0xffffu;
}

/*
 * The bootloader's CRC16 implementation feeds two extra zero bytes into the
 * running CRC after the payload. This is intentional on the device side, so
 * the two extra update_crc16(crc, 0) calls below are not a bug: dropping
 * them would make every packet fail CRC validation on real hardware.
 */
static u16 st_hub_ymodem_calc_crc16(const u8 *data, u32 size)
{
	u32 crc = 0;
	const u8 *end = data + size;

	while (data < end)
		crc = st_hub_ymodem_update_crc16(crc, *data++);

	crc = st_hub_ymodem_update_crc16(crc, 0);
	crc = st_hub_ymodem_update_crc16(crc, 0);

	return crc & 0xffffu;
}

static void st_hub_ymodem_prepare_initial_packet(u8 *packet,
						  const char *filename,
						  size_t filesize)
{
	u16 i, j;
	char size_str[16];

	packet[0] = ST_HUB_YMODEM_SOH;
	packet[1] = 0x00;
	packet[2] = 0xff;

	for (i = 0; filename[i] != '\0' && i < ST_HUB_YMODEM_FILE_NAME_LENGTH; i++)
		packet[i + ST_HUB_YMODEM_PACKET_HEADER] = filename[i];

	packet[i + ST_HUB_YMODEM_PACKET_HEADER] = 0x00;
	i++;

	snprintf(size_str, sizeof(size_str), "%zu", filesize);
	for (j = 0; size_str[j] != '\0'; j++)
		packet[i++ + ST_HUB_YMODEM_PACKET_HEADER] = size_str[j];

	for (j = i; j < ST_HUB_YMODEM_PACKET_SIZE; j++)
		packet[j + ST_HUB_YMODEM_PACKET_HEADER] = 0;
}

static u16 st_hub_ymodem_prepare_data_packet(const u8 *src, u8 *packet,
					      u8 pktno, size_t remaining)
{
	u16 packet_size, size, i;

	packet_size = remaining >= ST_HUB_YMODEM_PACKET_1K_SIZE ?
			ST_HUB_YMODEM_PACKET_1K_SIZE : ST_HUB_YMODEM_PACKET_SIZE;
	size = remaining < packet_size ? remaining : packet_size;

	packet[0] = packet_size == ST_HUB_YMODEM_PACKET_1K_SIZE ?
			ST_HUB_YMODEM_STX : ST_HUB_YMODEM_SOH;
	packet[1] = pktno;
	packet[2] = ~pktno;

	memcpy(&packet[ST_HUB_YMODEM_PACKET_HEADER], src, size);

	if (size < packet_size) {
		for (i = size; i < packet_size; i++)
			packet[i + ST_HUB_YMODEM_PACKET_HEADER] = 0x1a;
	}

	return packet_size;
}

static int st_hub_ymodem_send_packet(struct i2c_client *client,
				      const u8 *packet, u16 length)
{
	/*
	 * The bootloader side only accepts small I2C writes at a time;
	 * mirror the vendor transfer chunking exactly rather than sending
	 * the whole packet in one burst.
	 */
	const u16 chunk = 12;
	u16 sent = 0;
	int err;

	while (sent < length) {
		u16 len = min_t(u16, chunk, length - sent);

		err = st_hub_i2c_write(client, packet + sent, len);
		if (err < 0)
			return err;

		sent += len;
	}

	return 0;
}

static int st_hub_ymodem_wait_ack(struct i2c_client *client)
{
	u8 c;
	int err;

	msleep(ST_HUB_YMODEM_SLEEP_MS);

	err = st_hub_i2c_read_byte(client, &c);
	if (err < 0)
		return err;

	if (c != ST_HUB_YMODEM_ACK)
		return -EAGAIN;

	return 0;
}

static int st_hub_ymodem_send_packet_and_crc(struct i2c_client *client,
					      const u8 *packet, u16 payload_len)
{
	u16 crc;
	u8 crc_bytes[2];
	int err;

	err = st_hub_ymodem_send_packet(client, packet,
			payload_len + ST_HUB_YMODEM_PACKET_HEADER);
	if (err < 0)
		return err;

	crc = st_hub_ymodem_calc_crc16(&packet[ST_HUB_YMODEM_PACKET_HEADER],
					payload_len);
	crc_bytes[0] = crc >> 8;
	crc_bytes[1] = crc & 0xff;

	err = st_hub_i2c_write_byte(client, crc_bytes[0]);
	if (err < 0)
		return err;

	return st_hub_i2c_write_byte(client, crc_bytes[1]);
}

static int st_hub_ymodem_transmit(struct i2c_client *client,
				   const char *filename,
				   const u8 *data, size_t filesize)
{
	u8 *packet;
	const u8 *buf_ptr;
	size_t remaining;
	u8 block_number;
	u16 pkt_size;
	int err, retry;

	/*
	 * The largest packet (1024-byte data block) plus header/trailer
	 * comfortably exceeds the 1024-byte stack frame warning threshold,
	 * so this buffer is heap allocated instead of living on the stack.
	 */
	packet = kmalloc(ST_HUB_YMODEM_MAX_PACKET_SIZE, GFP_KERNEL);
	if (!packet)
		return -ENOMEM;

	st_hub_ymodem_prepare_initial_packet(packet, filename, filesize);

	for (retry = 0; retry < ST_HUB_YMODEM_MAX_ERRORS; retry++) {
		err = st_hub_ymodem_send_packet_and_crc(client, packet,
						ST_HUB_YMODEM_PACKET_SIZE);
		if (err < 0)
			goto out_free;

		if (st_hub_ymodem_wait_ack(client) == 0)
			break;
	}
	if (retry == ST_HUB_YMODEM_MAX_ERRORS) {
		err = -EIO;
		goto out_free;
	}

	buf_ptr = data;
	remaining = filesize;
	block_number = 1;

	while (remaining) {
		pkt_size = st_hub_ymodem_prepare_data_packet(buf_ptr, packet,
							block_number,
							remaining);

		for (retry = 0; retry < ST_HUB_YMODEM_MAX_ERRORS; retry++) {
			err = st_hub_ymodem_send_packet_and_crc(client, packet,
								 pkt_size);
			if (err < 0)
				goto out_free;

			if (st_hub_ymodem_wait_ack(client) == 0)
				break;
		}
		if (retry == ST_HUB_YMODEM_MAX_ERRORS) {
			err = -EIO;
			goto out_free;
		}

		if (remaining > pkt_size) {
			buf_ptr += pkt_size;
			remaining -= pkt_size;
			block_number++;
		} else {
			buf_ptr += pkt_size;
			remaining = 0;
		}
	}

	for (retry = 0; retry < ST_HUB_YMODEM_MAX_ERRORS; retry++) {
		err = st_hub_i2c_write_byte(client, ST_HUB_YMODEM_EOT);
		if (err < 0)
			goto out_free;

		if (st_hub_ymodem_wait_ack(client) == 0)
			break;
	}
	if (retry == ST_HUB_YMODEM_MAX_ERRORS) {
		err = -EIO;
		goto out_free;
	}

	/* Final zero-length filename packet terminates the Ymodem session. */
	packet[0] = ST_HUB_YMODEM_SOH;
	packet[1] = 0x00;
	packet[2] = 0xff;
	memset(&packet[ST_HUB_YMODEM_PACKET_HEADER], 0,
	       ST_HUB_YMODEM_PACKET_SIZE);

	for (retry = 0; retry < ST_HUB_YMODEM_MAX_ERRORS; retry++) {
		err = st_hub_ymodem_send_packet_and_crc(client, packet,
						ST_HUB_YMODEM_PACKET_SIZE);
		if (err < 0)
			goto out_free;

		if (st_hub_ymodem_wait_ack(client) == 0)
			break;
	}
	if (retry == ST_HUB_YMODEM_MAX_ERRORS)
		err = -EIO;
	else
		err = 0;

out_free:
	kfree(packet);
	return err;
}

static const char *st_hub_ymodem_filename(struct i2c_client *client)
{
	struct device_node *np = client->dev.of_node;

	if (np) {
		if (of_device_is_compatible(np, "st,lsm6db0"))
			return "lsm6db0";
		if (of_device_is_compatible(np, "st,lis331eb"))
			return "lis331eb";
	}

	return client->name;
}

int st_hub_send_firmware_ymodem(struct i2c_client *client,
				 const u8 *data, size_t size)
{
	int err;

	err = st_hub_i2c_write_byte(client, ST_HUB_YMODEM_START_DOWNLOAD_COMMAND);
	if (err < 0)
		return err;

	err = st_hub_ymodem_transmit(client, st_hub_ymodem_filename(client),
				     data, size);
	if (err < 0)
		return err;

	msleep(ST_HUB_YMODEM_SLEEP_MS);

	return st_hub_i2c_write_byte(client, ST_HUB_YMODEM_RUN_APPLICATION_COMMAND);
}

int st_hub_read_ramloader_version(struct i2c_client *client, u8 *fw_version)
{
	int err;

	err = st_hub_i2c_write_byte(client, ST_HUB_YMODEM_FW_VERSION_COMMAND);
	if (err < 0)
		return err;

	msleep(ST_HUB_YMODEM_SLEEP_MS);

	err = st_hub_i2c_read_byte(client, &fw_version[0]);
	if (err < 0)
		return err;

	return st_hub_i2c_read_byte(client, &fw_version[1]);
}
