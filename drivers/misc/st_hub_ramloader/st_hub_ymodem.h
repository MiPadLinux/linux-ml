/* SPDX-License-Identifier: GPL-2.0 */
/*
 * STMicroelectronics sensor-hub RAM Loader Ymodem protocol
 *
 * Ymodem transfer used to push firmware into the sensor-hub's internal
 * microcontroller ROM bootloader over I2C.
 */

#ifndef ST_HUB_YMODEM_H
#define ST_HUB_YMODEM_H

#include <linux/types.h>

struct i2c_client;

#define ST_HUB_YMODEM_SLEEP_MS		5

#define ST_HUB_YMODEM_PACKET_HEADER	3
#define ST_HUB_YMODEM_PACKET_SIZE	128
#define ST_HUB_YMODEM_PACKET_1K_SIZE	1024

#define ST_HUB_YMODEM_FILE_NAME_LENGTH	256

#define ST_HUB_YMODEM_SOH		0x01
#define ST_HUB_YMODEM_STX		0x02
#define ST_HUB_YMODEM_EOT		0x04
#define ST_HUB_YMODEM_ACK		0x06

#define ST_HUB_YMODEM_FW_VERSION_COMMAND	'V'
#define ST_HUB_YMODEM_START_DOWNLOAD_COMMAND	'X'
#define ST_HUB_YMODEM_RUN_APPLICATION_COMMAND	'N'

#define ST_HUB_YMODEM_MAX_ERRORS	10

int st_hub_send_firmware_ymodem(struct i2c_client *client,
				 const u8 *data, size_t size);

int st_hub_read_ramloader_version(struct i2c_client *client,
				   u8 *fw_version);

#endif /* ST_HUB_YMODEM_H */
